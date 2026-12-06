"""Score depth topics against a reference depth, per range bin.

Generic: subscribe a reference (Gazebo ground truth) and any number of metric
depth estimates of the same view: the stereo backends, a monocular channel,
or anything else publishing 32FC1 metres. Frames are paired by exact stamp;
an estimate may be an integer factor smaller than the reference (published
downscaled). Running totals are logged as a table every ``report_period``
seconds, published as JSON on ``~/summary``, and written to ``summary_path``
on shutdown when set.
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

REFERENCE_CACHE = 20  # frames kept while waiting for slower estimates


class DepthEvaluationNode(Node):
    def __init__(self, **kwargs):
        super().__init__('depth_evaluation', **kwargs)
        self.declare_parameter('reference_topic', '/stereo/depth_gt/image_raw')
        self.declare_parameter('estimate_topics', ['/depth/image_raw'])
        self.declare_parameter('bin_edges', [0.3, 1.0, 2.0, 3.0, 5.0, 10.0, 15.0])
        self.declare_parameter('report_period', 10.0)
        self.declare_parameter('summary_path', '')
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        self.edges = [float(v) for v in g('bin_edges')]
        self.summary_path = g('summary_path')
        self.references: OrderedDict[tuple[int, int], object] = OrderedDict()
        self.errors: dict[str, RangeBinErrors] = {}
        self.unmatched: dict[str, int] = {}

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
        return {
            topic: {
                'frames': errors.frames,
                'unmatched_frames': self.unmatched[topic],
                'bins': errors.summary(),
            }
            for topic, errors in self.errors.items()
        }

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
