import math

import numpy as np
import rclpy
from rclpy.node import Node

from l3_interfaces.msg import (
    RGBDFrame,
    LocalizationDiagnostic,
)

from .rgbd_adapter import localize_messages
from .level2_dependency import (
    load_localizer,
    default_level2_root,
)
from rclpy.executors import ExternalShutdownException

class PerceptionNode(Node):

    def __init__(self):
        super().__init__("perception_node")

        root = self.declare_parameter(
            "level2_root",
            str(default_level2_root()),
        ).value

        self.localizer = load_localizer(root)

        self.publisher = self.create_publisher(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic",
            5,
        )

        self.subscription = self.create_subscription(
            RGBDFrame,
            "/l3/rgbd_frame",
            self.on_frame,
            5,
        )

        self.get_logger().info("PERCEPTION_NODE_READY")

    def bounded_localizer(
        self, rgb, depth_m, mask, **kwargs
    ):
        valid = (
            mask
            & np.isfinite(depth_m)
            & (depth_m > 0)
        )

        if np.count_nonzero(valid) > 512:
            raise ValueError("POINT_BUDGET_EXCEEDED")

        return self.localizer(
            rgb, depth_m, mask, **kwargs
        )

    def on_frame(self, msg):
        result = LocalizationDiagnostic()

        # Reference header for both accepted
        # and rejected input diagnostics.
        result.header = msg.rgb.header

        result.publishable = False
        result.has_diagnostic_centroid = False

        result.diagnostic_centroid_m.x = math.nan
        result.diagnostic_centroid_m.y = math.nan
        result.diagnostic_centroid_m.z = math.nan

        try:
            for image in (msg.rgb, msg.depth, msg.mask):
                if (
                    image.height * image.width > 1000000
                    or len(image.data) > 8000000
                ):
                    raise ValueError(
                        "IMAGE_BUDGET_EXCEEDED"
                    )

            report = localize_messages(
                msg.rgb,
                msg.depth,
                msg.mask,
                msg.camera_info,
                localizer=self.bounded_localizer,
            )

            result.status = report["status"]

            result.valid_point_count = int(
                report["valid_point_count"]
            )

            centroid = report[
                "diagnostics"
            ]["centroid_camera_m"]

            if (
                result.status == "DIAGNOSTIC_ONLY"
                and centroid is not None
                and np.asarray(centroid).shape == (3,)
                and np.isfinite(centroid).all()
            ):
                x, y, z = map(float, centroid)

                result.diagnostic_centroid_m.x = x
                result.diagnostic_centroid_m.y = y
                result.diagnostic_centroid_m.z = z

                result.has_diagnostic_centroid = True

        except ValueError as exc:
            result.status = "INPUT_REJECTED"
            result.reason = str(exc)

        except Exception as exc:
            result.status = "PROCESSING_ERROR"
            result.reason = type(exc).__name__

            self.get_logger().error(
                f"Processing failed: {exc}"
            )

        self.publisher.publish(result)

        self.get_logger().info(
            f"STATUS={result.status} "
            f"POINTS={result.valid_point_count} "
            f"PUBLISHABLE={result.publishable}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = PerceptionNode()
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
