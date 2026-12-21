import json
import math
from collections import Counter

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from l3_interfaces.msg import LocalizationDiagnostic


class DiagnosticMonitor(Node):

    def __init__(self):
        super().__init__("diagnostic_monitor")

        self.total = 0
        self.violations = 0
        self.counts = Counter()

        self.subscription = self.create_subscription(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic",
            self.on_result,
            5,
        )

        self.get_logger().info("DIAGNOSTIC_MONITOR_READY")

    def on_result(self, msg):

        self.total += 1
        self.counts[msg.status] += 1

        p = msg.diagnostic_centroid_m

        xyz = [p.x, p.y, p.z]

        finite = all(math.isfinite(v) for v in xyz)

        contract_ok = not msg.publishable

        if msg.has_diagnostic_centroid:

            contract_ok = (
                contract_ok
                and finite
                and msg.status == "DIAGNOSTIC_ONLY"
                and msg.valid_point_count > 0
                and bool(msg.header.frame_id.strip())
            )

        else:

            contract_ok = (
                contract_ok
                and all(math.isnan(v) for v in xyz)
            )

        if not contract_ok:
            self.violations += 1

            self.get_logger().error(
                "OUTPUT_CONTRACT_VIOLATION"
            )

        sample = {
            "total": self.total,
            "status": msg.status,
            "reason": msg.reason,
            "points": msg.valid_point_count,
            "centroid_m": (
                xyz if msg.has_diagnostic_centroid
                and finite else None
            ),
            "frame_id": msg.header.frame_id,
            "stamp": [
                msg.header.stamp.sec,
                msg.header.stamp.nanosec,
            ],
            "publishable": msg.publishable,
            "contract_ok": contract_ok,
            "violations": self.violations,
            "counts": dict(self.counts),
        }

        self.get_logger().info(
            "MONITOR_SAMPLE "
            + json.dumps(sample, allow_nan=False)
        )


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = DiagnosticMonitor()
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()
