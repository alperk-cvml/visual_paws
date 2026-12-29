"""Score depth topics against a reference depth, per range bin.

Generic: subscribe a reference (Gazebo ground truth) and any number of metric
depth estimates of the same view: the stereo backends, a monocular channel,
or anything else publishing 32FC1 metres. Frames are paired by exact stamp;
an estimate may be an integer factor smaller than the reference (published
downscaled). Running totals are logged as a table every ``report_period``
seconds, published as JSON on ``~/summary``, and written to ``summary_path``
on shutdown when set.

With ``thresholds_path`` set, each topic is also checked against the limits of
the backend named at the same position in ``estimate_backends`` ('none' = no
limits for that topic), and the summary gains ``backend``, ``passed`` and
``failures``.
"""

from __future__ import annotations

from collections import OrderedDict
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .image_conversions import depth_to_numpy
from .metrics import RangeBinErrors
from .thresholds import check, load_thresholds

REFERENCE_CACHE = 20  # frames kept while waiting for slower estimates


class DepthEvaluationNode(Node):
    def __init__(self, **kwargs):
        super().__init__('depth_evaluation', **kwargs)
        self.declare_parameter('reference_topic', '/stereo/depth_gt/image_raw')
        self.declare_parameter('estimate_topics', ['/depth/image_raw'])
        self.declare_parameter('bin_edges', [0.3, 1.0, 2.0, 3.0, 5.0, 10.0, 15.0])
        self.declare_parameter('report_period', 10.0)
        self.declare_parameter('summary_path', '')
        self.declare_parameter('thresholds_path', '')
        self.declare_parameter('estimate_backends', ['none'])
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        self.edges = [float(v) for v in g('bin_edges')]
        self.summary_path = g('summary_path')
        self.references: OrderedDict[tuple[int, int], object] = OrderedDict()
        self.errors: dict[str, RangeBinErrors] = {}
        self.unmatched: dict[str, int] = {}
        self.limits: dict[str, tuple[str, list[dict]]] = {}
        if g('thresholds_path'):
            thresholds = load_thresholds(g('thresholds_path'))
            topics, backends = g('estimate_topics'), g('estimate_backends')
            if len(topics) != len(backends):
                raise ValueError('estimate_backends needs one entry per estimate topic')
            self.limits = {
                topic: (backend, thresholds[backend])
                for topic, backend in zip(topics, backends) if backend != 'none'}

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Reliable and deep for the reference: a dropped reference frame
        # leaves every estimate of that stamp unscorable.
        reference_qos = QoSProfile(depth=REFERENCE_CACHE,
                                   reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, g('reference_topic'), self._on_reference,
                                 reference_qos)
        for topic in g('estimate_topics'):
            self.errors[topic] = RangeBinErrors(self.edges)
            self.unmatched[topic] = 0
            self.create_subscription(
                Image, topic, lambda msg, t=topic: self._on_estimate(t, msg), qos)
        self.pub = self.create_publisher(String, '~/summary', 10)
        self.create_timer(float(g('report_period')), self._report)
        self.get_logger().info(
            f'scoring {list(self.errors)} against {g("reference_topic")}, '
            f'bins {self.edges} m')

    @staticmethod
    def _key(msg: Image) -> tuple[int, int]:
        return msg.header.stamp.sec, msg.header.stamp.nanosec

    def _on_reference(self, msg: Image) -> None:
        self.references[self._key(msg)] = msg
        while len(self.references) > REFERENCE_CACHE:
            self.references.popitem(last=False)

    def _on_estimate(self, topic: str, msg: Image) -> None:
        reference = self.references.get(self._key(msg))
        if reference is None:
            self.unmatched[topic] += 1
            return
        self.errors[topic].add(depth_to_numpy(reference), depth_to_numpy(msg))

    def summary_json(self, **kwargs) -> str:
        """Strict JSON: empty bins' NaN become null."""
        def clean(value):
            if isinstance(value, float) and math.isnan(value):
                return None
            if isinstance(value, dict):
                return {k: clean(v) for k, v in value.items()}
            if isinstance(value, list):
                return [clean(v) for v in value]
            return value
        return json.dumps(clean(self.summary()), allow_nan=False, **kwargs)

    def summary(self) -> dict:
        out = {}
        for topic, errors in self.errors.items():
            bins = errors.summary()
            out[topic] = {
                'frames': errors.frames,
                'unmatched_frames': self.unmatched[topic],
                'bins': bins,
            }
            if topic in self.limits:
                backend, limits = self.limits[topic]
                out[topic].update(backend=backend, **check(bins, limits))
        return out

    def _report(self) -> None:
        for topic, errors in self.errors.items():
            if errors.frames:
                self.get_logger().info(
                    f'{topic}: {errors.frames} frames '
                    f'({self.unmatched[topic]} without a reference)\n{errors.table()}')
        self.pub.publish(String(data=self.summary_json()))

    def write_summary(self) -> None:
        if self.summary_path:
            path = Path(self.summary_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(self.summary_json(indent=2) + '\n')
            self.get_logger().info(f'wrote {path}')
        for topic, result in self.summary().items():
            if 'passed' in result:
                verdict = 'PASS' if result['passed'] else 'FAIL: ' + '; '.join(result['failures'])
                self.get_logger().info(f'{topic} against {result["backend"]} limits: {verdict}')


def main(args=None):
    rclpy.init(args=args)
    node = DepthEvaluationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
