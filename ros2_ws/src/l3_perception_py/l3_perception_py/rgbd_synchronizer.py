import rclpy
import message_filters

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor

from sensor_msgs.msg import Image, CameraInfo
from l3_interfaces.msg import RGBDFrame


class RGBDSynchronizer(Node):

    def __init__(self):
        super().__init__("rgbd_synchronizer")

        self.queue_size = self.declare_parameter(
            "queue_size",
            10,
            descriptor=ParameterDescriptor(read_only=True),
        ).value

        if not 1 <= self.queue_size <= 30:
            raise ValueError("INVALID_SYNC_QUEUE_SIZE")

        self.publisher = self.create_publisher(
            RGBDFrame, "/l3/rgbd_frame", 5
        )

        self.subscribers = [
            message_filters.Subscriber(
                self, msg_type, topic, qos_profile=10
            )
            for msg_type, topic in (
                (Image, "/l3/rgb"),
                (Image, "/l3/depth"),
                (Image, "/l3/mask"),
                (CameraInfo, "/l3/camera_info"),
            )
        ]

        self.sync = message_filters.TimeSynchronizer(
            self.subscribers,
            queue_size=self.queue_size,
        )

        self.sync.registerCallback(self.on_sync)

        self.get_logger().info(
            f"RGBD_SYNCHRONIZER_READY "
            f"QUEUE_SIZE={self.queue_size}"
        )

    def on_sync(self, rgb, depth, mask, camera_info):

        frame = RGBDFrame()

        frame.rgb = rgb
        frame.depth = depth
        frame.mask = mask
        frame.camera_info = camera_info

        self.publisher.publish(frame)

        stamp = rgb.header.stamp

        self.get_logger().info(
            f"SYNC_MATCH STAMP="
            f"{stamp.sec}.{stamp.nanosec:09d}"
        )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = RGBDSynchronizer()
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()
