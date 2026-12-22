import math

import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import PointStamped

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException,
)

from tf2_geometry_msgs import do_transform_point

from l3_interfaces.msg import LocalizationDiagnostic


class CoordinateTransformer(Node):

    def __init__(self):
        super().__init__("coordinate_transformer")

        self.target_frame = "base_link"
        self.source_frame = "camera_optical_frame"

        self.buffer = Buffer()

        self.listener = TransformListener(
            self.buffer,
            self,
            spin_thread=False,
        )

        self.publisher = self.create_publisher(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic_base",
            5,
        )

        self.subscription = self.create_subscription(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic",
            self.on_diagnostic,
            5,
        )

        self.get_logger().info(
            "COORDINATE_TRANSFORMER_READY"
        )

    def on_diagnostic(self, msg):

        result = LocalizationDiagnostic()

        result.header.frame_id = msg.header.frame_id
        result.header.stamp = msg.header.stamp

        result.valid_point_count = msg.valid_point_count

        result.status = msg.status
        result.reason = msg.reason

        result.publishable = False
        result.has_diagnostic_centroid = False

        result.diagnostic_centroid_m.x = math.nan
        result.diagnostic_centroid_m.y = math.nan
        result.diagnostic_centroid_m.z = math.nan

        p = msg.diagnostic_centroid_m

        values = (p.x, p.y, p.z)

        if (
            msg.publishable
            or msg.header.frame_id != self.source_frame
            or (
                msg.header.stamp.sec == 0
                and msg.header.stamp.nanosec == 0
            )
        ):
            result.status = "INPUT_REJECTED"
            result.reason = "INVALID_DIAGNOSTIC_HEADER"

        elif not msg.has_diagnostic_centroid:

            if (
                msg.status == "DIAGNOSTIC_ONLY"
                or not all(math.isnan(v) for v in values)
            ):
                result.status = "INPUT_REJECTED"
                result.reason = "INVALID_DIAGNOSTIC"

            # Valid upstream rejection is propagated.

        elif (
            msg.status != "DIAGNOSTIC_ONLY"
            or msg.valid_point_count == 0
            or not all(math.isfinite(v) for v in values)
        ):
            result.status = "INPUT_REJECTED"
            result.reason = "INVALID_DIAGNOSTIC"

        else:
            point = PointStamped()

            point.header = msg.header
            point.point = msg.diagnostic_centroid_m

            try:

                transform = self.buffer.lookup_transform(
                    self.target_frame,
                    msg.header.frame_id,
                    Time.from_msg(msg.header.stamp),
                )

                converted = do_transform_point(
                    point, transform
                )

                q = converted.point

                if not all(
                    math.isfinite(v)
                    for v in (q.x, q.y, q.z)
                ):
                    raise ValueError(
                        "NONFINITE_TRANSFORM_RESULT"
                    )

                result.diagnostic_centroid_m = q

                result.header.frame_id = (
                    self.target_frame
                )

                result.has_diagnostic_centroid = True

            except TransformException as exc:

                result.status = "TF_UNAVAILABLE"
                result.reason = type(exc).__name__

            except Exception as exc:

                result.status = "TF_PROCESSING_ERROR"
                result.reason = type(exc).__name__

                self.get_logger().error(str(exc))

        self.publisher.publish(result)

        self.get_logger().info(
            f"STATUS={result.status} "
            f"FRAME={result.header.frame_id} "
            f"CENTROID={result.has_diagnostic_centroid} "
            f"PUBLISHABLE={result.publishable}"
        )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = CoordinateTransformer()
        rclpy.spin(node)

    except (
        KeyboardInterrupt,
        ExternalShutdownException,
    ):
        pass

    finally:

        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()
