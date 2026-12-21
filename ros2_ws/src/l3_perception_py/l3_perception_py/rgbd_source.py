import math

import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor

from l3_interfaces.msg import RGBDFrame


class RGBDSource(Node):

    def __init__(self):
        super().__init__("rgbd_source")

        self.rate_hz = self.declare_parameter(
            "rate_hz",
            5.0,
            descriptor=ParameterDescriptor(read_only=True),
        ).value

        self.fault_every_n = self.declare_parameter(
            "fault_every_n",
            0,
            descriptor=ParameterDescriptor(read_only=True),
        ).value

        if not math.isfinite(self.rate_hz):
            raise ValueError("INVALID_RATE")

        if not 0 < self.rate_hz <= 20:
            raise ValueError("INVALID_RATE")

        if not 0 <= self.fault_every_n <= 100:
            raise ValueError("INVALID_FAULT_INTERVAL")

        self.bridge = CvBridge()

        self.sequence = 0

        self.publisher = self.create_publisher(
            RGBDFrame, "/l3/rgbd_frame", 5
        )

        self.timer = self.create_timer(
            1.0 / self.rate_hz,
            self.publish_frame,
        )

        self.get_logger().info(
            f"RGBD_SOURCE_READY RATE={self.rate_hz} "
            f"FAULT_EVERY_N={self.fault_every_n}"
        )

    def publish_frame(self):

        if self.publisher.get_subscription_count() == 0:
            return

        self.sequence += 1

        rgb = np.zeros(
            (3, 3, 3), dtype=np.uint8
        )

        depth = np.full(
            (3, 3), 1000, dtype=np.uint16
        )

        depth[0, 0] = 0

        mask = np.full(
            (3, 3), 255, dtype=np.uint8
        )

        msg = RGBDFrame()

        msg.rgb = self.bridge.cv2_to_imgmsg(
            rgb, "rgb8"
        )

        msg.depth = self.bridge.cv2_to_imgmsg(
            depth, "16UC1"
        )

        msg.mask = self.bridge.cv2_to_imgmsg(
            mask, "mono8"
        )

        msg.camera_info.height = 3
        msg.camera_info.width = 3

        msg.camera_info.k = [
            200.0, 0.0, 1.0,
            0.0, 200.0, 1.0,
            0.0, 0.0, 1.0,
        ]

        stamp = self.get_clock().now().to_msg()

        for item in (
            msg.rgb,
            msg.depth,
            msg.mask,
            msg.camera_info,
        ):
            item.header.frame_id = "camera_optical_frame"
            item.header.stamp.sec = stamp.sec
            item.header.stamp.nanosec = stamp.nanosec

        inject_fault = (
            self.fault_every_n > 0
            and self.sequence % self.fault_every_n == 0
        )

        if inject_fault:
            # Add exactly 1 ns, including second rollover.
            ns = msg.depth.header.stamp.nanosec + 1

            if ns == 1000000000:
                msg.depth.header.stamp.sec += 1
                ns = 0

            msg.depth.header.stamp.nanosec = ns

        self.publisher.publish(msg)

        self.get_logger().info(
            f"FRAME_SENT SEQ={self.sequence} "
            f"FAULT={inject_fault}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = RGBDSource()
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()
