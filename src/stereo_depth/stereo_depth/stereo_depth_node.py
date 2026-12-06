"""Simulated ZED depth source: /depth/image_raw + /depth/confidence + /depth/camera_info.

The ZED SDK cannot run on Gazebo images, so in simulation this node stands in
for it and publishes the same output contract (see ``zed_model``):

``backend: gt_noise`` (default)
    Gazebo's ground-truth depth through a ZED-like error model. Optimistic:
    no texture or matching failures.
``backend: sgbm``
    OpenCV SGBM on the rendered left/right pair. Pessimistic: a classical
    matcher's holes and edge bleed, no learned fill.

Real ZED depth should fall between the two. The baseline comes from the
right camera's projection (``P[3] = −fx·B``) unless the ``baseline``
parameter is set. ``publish_downscale`` mirrors the ZED wrapper's
``pub_downscale_factor``: depth, confidence and intrinsics are subsampled
together before publishing.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from message_filters import Subscriber, TimeSynchronizer
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .image_conversions import (
    depth_to_numpy,
    downscale_camera_info,
    numpy_to_float_image,
    rgb_to_numpy,
)
from .sgbm import SgbmMatcher, SgbmParams
from .zed_model import ZedModelParams, simulate

BACKENDS = ('gt_noise', 'sgbm')


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class StereoDepthNode(Node):
    def __init__(self, **kwargs):
        super().__init__('stereo_depth', **kwargs)
        d = self.declare_parameter
        d('backend', 'gt_noise')
        d('gt_depth_topic', '/stereo/depth_gt/image_raw')
        d('gt_camera_info_topic', '/stereo/depth_gt/camera_info')
        d('left_image_topic', '/stereo/left/image_rect')
        d('right_image_topic', '/stereo/right/image_rect')
        d('left_camera_info_topic', '/stereo/left/camera_info')
        d('right_camera_info_topic', '/stereo/right/camera_info')
        d('output_depth_topic', '/depth/image_raw')
        d('output_confidence_topic', '/depth/confidence')
        d('output_camera_info_topic', '/depth/camera_info')
        d('baseline', 0.0)            # m; 0 = from the right camera_info
        d('target_fps', 0.0)          # 0 = every frame
        d('publish_downscale', 1)
        d('seed', -1)                 # -1 = nondeterministic
        model = ZedModelParams()
        for name in ('min_depth', 'max_depth', 'disparity_noise_px', 'noise_correlation_px',
                     'edge_disparity_jump_px', 'edge_band_px', 'edge_noise_gain',
                     'confidence_base', 'confidence_threshold'):
            d(name, float(getattr(model, name)))
        d('edge_invalid_px', int(model.edge_invalid_px))
        sgbm = SgbmParams()
        for name in ('downscale', 'block_size', 'uniqueness_ratio',
                     'speckle_window_size', 'speckle_range'):
            d(f'sgbm.{name}', int(getattr(sgbm, name)))
        d('sgbm.texture_ref', float(sgbm.texture_ref))

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.backend = g('backend')
        if self.backend not in BACKENDS:
            raise ValueError(f'backend must be one of {BACKENDS}, got {self.backend!r}')
        self.downscale = int(g('publish_downscale'))
        if self.downscale < 1:
            raise ValueError('publish_downscale must be >= 1')
        self.min_period = 1.0 / g('target_fps') if g('target_fps') > 0 else 0.0
        self.baseline = float(g('baseline'))
        seed = int(g('seed'))
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.model = ZedModelParams(
            min_depth=g('min_depth'), max_depth=g('max_depth'),
            disparity_noise_px=g('disparity_noise_px'),
            noise_correlation_px=g('noise_correlation_px'),
            edge_disparity_jump_px=g('edge_disparity_jump_px'),
            edge_invalid_px=int(g('edge_invalid_px')),
            edge_band_px=g('edge_band_px'), edge_noise_gain=g('edge_noise_gain'),
            confidence_base=g('confidence_base'),
            confidence_threshold=g('confidence_threshold'))
        self.model.validate()
        self.matcher = SgbmMatcher(SgbmParams(
            min_depth=g('min_depth'), max_depth=g('max_depth'),
            downscale=int(g('sgbm.downscale')), block_size=int(g('sgbm.block_size')),
            uniqueness_ratio=int(g('sgbm.uniqueness_ratio')),
            speckle_window_size=int(g('sgbm.speckle_window_size')),
            speckle_range=int(g('sgbm.speckle_range')),
            texture_ref=g('sgbm.texture_ref'),
            confidence_base=g('confidence_base'),
            confidence_threshold=g('confidence_threshold')))

        out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_depth = self.create_publisher(Image, g('output_depth_topic'), out_qos)
        self.pub_conf = self.create_publisher(Image, g('output_confidence_topic'), out_qos)
        self.pub_info = self.create_publisher(CameraInfo, g('output_camera_info_topic'), out_qos)

        self.right_info = None
        self.left_info = None
        self.create_subscription(CameraInfo, g('right_camera_info_topic'),
                                 self._on_right_info, qos_profile_sensor_data)
        if self.backend == 'gt_noise':
            self.create_subscription(CameraInfo, g('gt_camera_info_topic'),
                                     self._on_left_info, qos_profile_sensor_data)
            self.create_subscription(Image, g('gt_depth_topic'), self._on_gt_depth,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        else:
            self.create_subscription(CameraInfo, g('left_camera_info_topic'),
                                     self._on_left_info, qos_profile_sensor_data)
            pair_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
            self._sync = TimeSynchronizer(
                [Subscriber(self, Image, g('left_image_topic'), qos_profile=pair_qos),
                 Subscriber(self, Image, g('right_image_topic'), qos_profile=pair_qos)],
                queue_size=4)
            self._sync.registerCallback(self._on_pair)

        self.last_processed = -np.inf
        self.timing = []
        self.frames = 0
        self.create_timer(10.0, self._report)
        self.get_logger().info(
            f'stereo_depth: backend={self.backend}, publish_downscale={self.downscale}, '
            f'depth range {self.model.min_depth}-{self.model.max_depth} m')

    # ── inputs ─────────────────────────────────────────────────────────
    def _on_right_info(self, msg: CameraInfo) -> None:
        self.right_info = msg

    def _on_left_info(self, msg: CameraInfo) -> None:
        self.left_info = msg

    def _geometry(self):
        """(fx, baseline) or None while camera_info is missing."""
        if self.left_info is None:
            return None
        fx = float(self.left_info.k[0])
        baseline = self.baseline
        if baseline <= 0.0:
            if self.right_info is None:
                return None
            p = self.right_info.p
            if p[0] == 0.0 or p[3] == 0.0:
                self.get_logger().error(
                    'right camera_info has no Tx (P[3]); set the baseline parameter',
                    throttle_duration_sec=10.0)
                return None
            baseline = -float(p[3]) / float(p[0])
        return fx, baseline

    def _due(self, header) -> bool:
        stamp = _stamp(header)
        if stamp < self.last_processed:
            # Sim time went backwards (Gazebo restarted): start over rather
            # than rate-limiting every new frame against the old clock.
            self.get_logger().warn(
                f'input time jumped back {self.last_processed - stamp:.1f} s; resetting')
            self.last_processed = -np.inf
        if stamp - self.last_processed < self.min_period:
            return False
        self.last_processed = stamp
        return True

    def _on_gt_depth(self, msg: Image) -> None:
        geometry = self._geometry()
        if geometry is None or not self._due(msg.header):
            return
        start = time.perf_counter()
        # Model at the publish resolution directly (~1/k² of the work).
        depth, confidence = simulate(depth_to_numpy(msg), *geometry, self.model, self.rng,
                                     downscale=self.downscale)
        self._publish(msg.header, depth, confidence, start, already_downscaled=True)

    def _on_pair(self, left: Image, right: Image) -> None:
        geometry = self._geometry()
        if geometry is None or not self._due(left.header):
            return
        start = time.perf_counter()
        depth, confidence = self.matcher.compute(
            rgb_to_numpy(left), rgb_to_numpy(right), *geometry)
        self._publish(left.header, depth, confidence, start)

    # ── output ─────────────────────────────────────────────────────────
    def _publish(self, header, depth, confidence, start, already_downscaled=False) -> None:
        k = self.downscale
        if k > 1 and not already_downscaled:
            depth, confidence = depth[::k, ::k], confidence[::k, ::k]
        self.pub_depth.publish(numpy_to_float_image(depth, header))
        self.pub_conf.publish(numpy_to_float_image(confidence, header))
        self.pub_info.publish(downscale_camera_info(self.left_info, k, header))
        self.timing.append(time.perf_counter() - start)
        self.frames += 1

    def _report(self) -> None:
        if not self.timing:
            if self._geometry() is None:
                self.get_logger().warn(
                    'waiting for camera_info (left/depth intrinsics and right baseline)',
                    throttle_duration_sec=30.0)
            return
        ms = 1000.0 * np.asarray(self.timing)
        self.get_logger().info(
            f'{len(ms)} frames in 10 s; processing {ms.mean():.0f} ms mean, '
            f'{ms.max():.0f} ms max')
        self.timing.clear()


def main(args=None):
    rclpy.init(args=args)
    node = StereoDepthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
