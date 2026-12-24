import math
import signal

import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from l3_interfaces.msg import (
    RGBDFrame,
    LocalizationDiagnostic,
)

from .rgbd_adapter import localize_messages, validate_headers
from .level2_dependency import (
    load_localizer,
    default_level2_root,
)
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

def validate_data_age(stamp, now_ns, max_age_ms, future_tolerance_ms):
    """Reject invalid or stale stamps using the node's ROS clock."""
    if now_ns <= 0:
        raise ValueError("CLOCK_NOT_READY")
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("INVALID_CAPTURE_TIMESTAMP")
    capture_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if capture_ns == 0:
        raise ValueError("INVALID_CAPTURE_TIMESTAMP")
    age_ns = now_ns - capture_ns
    if age_ns < -future_tolerance_ms * 1_000_000:
        raise ValueError("FUTURE_TIMESTAMP")
    if age_ns > max_age_ms * 1_000_000:
        raise ValueError("STALE_DATA")
    return age_ns


class PerceptionNode(Node):

    def __init__(self):
        super().__init__("perception_node")

        self.max_data_age_ms = self.declare_parameter(
            "max_data_age_ms", 0,
            descriptor=ParameterDescriptor(read_only=True),
        ).value
        self.future_tolerance_ms = self.declare_parameter(
            "future_tolerance_ms", 20,
            descriptor=ParameterDescriptor(read_only=True),
        ).value
        if not 0 <= self.max_data_age_ms <= 60_000:
            raise ValueError("INVALID_MAX_DATA_AGE_MS")
        if not 0 <= self.future_tolerance_ms <= 60_000:
            raise ValueError("INVALID_FUTURE_TOLERANCE_MS")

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

        self.get_logger().info(
            f"PERCEPTION_NODE_READY MAX_DATA_AGE_MS={self.max_data_age_ms} "
            f"FUTURE_TOLERANCE_MS={self.future_tolerance_ms}"
        )
        if self.max_data_age_ms == 0:
            self.get_logger().warn("DATA_FRESHNESS_GATE_DISABLED")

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
            # Check metadata before decoding or invoking the localizer.
            # Zero max age preserves historical/replay test compatibility.
            if self.max_data_age_ms > 0:
                validate_headers(msg.rgb, msg.depth, msg.mask, msg.camera_info)
                validate_data_age(
                    msg.rgb.header.stamp,
                    self.get_clock().now().nanoseconds,
                    self.max_data_age_ms,
                    self.future_tolerance_ms,
                )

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
    # Own shutdown ordering: signal handlers request stop, not context shutdown.
    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signals = (signal.SIGINT, signal.SIGTERM)
    previous = {sig: signal.getsignal(sig) for sig in signals}
    node = None
    executor = None
    initialized = False

    try:
        for sig in signals:
            signal.signal(sig, request_stop)
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = PerceptionNode()
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)

        while not stop_requested and node.context.ok():
            executor.spin_once(timeout_sec=0.1)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        try:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
        finally:
            try:
                if initialized:
                    rclpy.try_shutdown()
            finally:
                for sig, handler in previous.items():
                    signal.signal(sig, handler)


if __name__ == "__main__":
    main()
