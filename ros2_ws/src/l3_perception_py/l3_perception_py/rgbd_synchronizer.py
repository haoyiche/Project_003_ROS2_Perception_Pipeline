import json

import rclpy
from rclpy.clock import Clock, ClockType
import message_filters

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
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

        self.watchdog_timeout_ms = self.declare_parameter(
            "watchdog_timeout_ms", 400,
            descriptor=ParameterDescriptor(read_only=True),
        ).value
        if not 100 <= self.watchdog_timeout_ms <= 10000:
            raise ValueError("INVALID_WATCHDOG_TIMEOUT_MS")

        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.started_ns = self.watchdog_clock.now().nanoseconds
        self.input_names = ("rgb", "depth", "mask", "camera_info")
        self.input_counts = dict.fromkeys(self.input_names, 0)
        self.last_input_ns = dict.fromkeys(self.input_names, None)
        self.sync_count = 0
        self.last_sync_ns = None
        self.previous_health = None
        self.health_publisher = self.create_publisher(
            String, "/l3/stream_health", 5
        )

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

        # Observe each existing subscription before the exact-time filter.
        # Do not create duplicate DDS subscriptions or copy image payloads.
        for name, subscriber in zip(self.input_names, self.subscribers):
            subscriber.registerCallback(self.on_input, name)

        self.sync = message_filters.TimeSynchronizer(
            self.subscribers,
            queue_size=self.queue_size,
        )

        self.sync.registerCallback(self.on_sync)
        self.watchdog_timer = self.create_timer(
            0.05, self.on_watchdog, clock=self.watchdog_clock
        )

        self.get_logger().info(
            f"RGBD_SYNCHRONIZER_READY "
            f"QUEUE_SIZE={self.queue_size}"
        )

    def on_input(self, _msg, name):
        self.input_counts[name] += 1
        self.last_input_ns[name] = self.watchdog_clock.now().nanoseconds

    def on_watchdog(self):
        now_ns = self.watchdog_clock.now().nanoseconds
        limit_ns = self.watchdog_timeout_ms * 1_000_000
        missing = [name for name in self.input_names
                   if self.last_input_ns[name] is None
                   or now_ns - self.last_input_ns[name] > limit_ns]
        sync_stale = (self.last_sync_ns is None
                      or now_ns - self.last_sync_ns > limit_ns)
        if not missing and not sync_stale:
            state = "HEALTHY"
        elif now_ns - self.started_ns <= limit_ns:
            state = "STARTING"
        elif missing:
            state = "INPUT_TIMEOUT"
        else:
            state = "SYNC_TIMEOUT"

        payload = {
            "state": state,
            "missing_inputs": missing,
            "input_counts": self.input_counts,
            "sync_count": self.sync_count,
            "timeout_ms": self.watchdog_timeout_ms,
        }
        text = json.dumps(payload, sort_keys=True)
        self.health_publisher.publish(String(data=text))
        key = (state, tuple(missing))
        if key != self.previous_health:
            self.get_logger().info("STREAM_HEALTH " + text)
            self.previous_health = key

    def on_sync(self, rgb, depth, mask, camera_info):

        frame = RGBDFrame()

        frame.rgb = rgb
        frame.depth = depth
        frame.mask = mask
        frame.camera_info = camera_info

        self.publisher.publish(frame)
        self.sync_count += 1
        self.last_sync_ns = self.watchdog_clock.now().nanoseconds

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
