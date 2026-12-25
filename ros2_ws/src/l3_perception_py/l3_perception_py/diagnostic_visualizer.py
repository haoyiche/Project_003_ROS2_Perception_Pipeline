"""Diagnostic visualization only; never a robot command or grasp pose."""
import math
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from visualization_msgs.msg import Marker
from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic
from .rgbd_adapter import validate_headers
from .image_contract import depth_m_from_msg, mask_from_msg, intrinsics_from_info
from .perception_node import validate_data_age


class DiagnosticVisualizer(Node):
    def __init__(self):
        super().__init__('diagnostic_visualizer')
        def param(name, default):
            return self.declare_parameter(name, default, descriptor=ParameterDescriptor(read_only=True)).value
        self.age = param('max_data_age_ms', 1000)
        self.future = param('future_tolerance_ms', 20)
        self.timeout = param('display_timeout_ms', 800)
        if not 0 <= self.age <= 60000 or not 0 <= self.future <= 60000 or not 100 <= self.timeout <= 10000:
            raise ValueError('INVALID_DISPLAY_PARAMETERS')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.cloud_header = None
        self.cloud_seen = None
        self.marker_seen = None
        self.cloud_pub = self.create_publisher(PointCloud2, '/l3/candidate_cloud', 5)
        self.marker_pub = self.create_publisher(Marker, '/l3/diagnostic_marker', 5)
        self.create_subscription(RGBDFrame, '/l3/rgbd_frame', self.on_frame, 5)
        self.create_subscription(LocalizationDiagnostic, '/l3/localization_diagnostic_base', self.on_result, 5)
        self.create_timer(.05, self.expire, clock=self.steady)

    def clear_cloud(self, header=None):
        h = self.cloud_header or header
        if h is not None:
            self.cloud_pub.publish(create_cloud_xyz32(h, []))
        self.cloud_seen = None
        self.cloud_header = None

    def on_frame(self, msg):
        try:
            validate_headers(msg.rgb, msg.depth, msg.mask, msg.camera_info)
            if msg.rgb.header.frame_id != 'camera_optical_frame':
                raise ValueError('UNEXPECTED_CAMERA_FRAME')
            if self.age:
                validate_data_age(msg.rgb.header.stamp, self.get_clock().now().nanoseconds, self.age, self.future)
            for image in (msg.rgb, msg.depth, msg.mask):
                if image.height * image.width > 1000000 or len(image.data) > 8000000:
                    raise ValueError('IMAGE_BUDGET_EXCEEDED')
            z = depth_m_from_msg(msg.depth)
            mask = mask_from_msg(msg.mask)
            if z.shape != mask.shape or z.shape != (msg.rgb.height, msg.rgb.width):
                raise ValueError('RGBD_SHAPE_MISMATCH')
            fx, fy, cx, cy = intrinsics_from_info(msg.camera_info, z.shape)
            v, u = np.nonzero(mask & np.isfinite(z) & (z > 0))
            if len(u) > 512:
                raise ValueError('POINT_BUDGET_EXCEEDED')
            if not len(u):
                self.clear_cloud(msg.rgb.header)
                return
            d = z[v, u]
            xyz = np.column_stack(((u-cx)*d/fx, (v-cy)*d/fy, d)).astype(np.float32)
            if not np.isfinite(xyz).all():
                raise ValueError('NONFINITE_CLOUD')
            self.cloud_pub.publish(create_cloud_xyz32(msg.rgb.header, xyz))
            self.cloud_header = msg.rgb.header
            self.cloud_seen = self.steady.now().nanoseconds
        except ValueError as exc:
            self.clear_cloud(msg.rgb.header)
            self.get_logger().info('CLOUD_REJECTED ' + str(exc))

    def marker(self):
        m = Marker()
        m.header = Header(frame_id='base_link')
        m.ns = 'diagnostic_centroid_only'
        m.id = 0
        m.type = Marker.SPHERE
        m.pose.orientation.w = 1.0
        return m

    def clear_marker(self):
        m = self.marker()
        m.action = Marker.DELETE
        self.marker_pub.publish(m)
        self.marker_seen = None

    def on_result(self, msg):
        p = msg.diagnostic_centroid_m
        valid = (msg.status == 'DIAGNOSTIC_ONLY' and msg.has_diagnostic_centroid
                 and not msg.publishable and msg.valid_point_count > 0
                 and msg.header.frame_id == 'base_link'
                 and all(math.isfinite(x) for x in (p.x, p.y, p.z)))
        if valid and self.age:
            try:
                validate_data_age(msg.header.stamp, self.get_clock().now().nanoseconds, self.age, self.future)
            except ValueError:
                valid = False
        if not valid:
            self.clear_marker()
            return
        m = self.marker()
        m.header = msg.header
        m.action = Marker.ADD
        m.pose.position = p
        m.scale.x = m.scale.y = m.scale.z = .015
        m.color.r, m.color.g, m.color.b, m.color.a = .2, 1.0, .3, .8
        m.lifetime.sec, m.lifetime.nanosec = divmod(self.timeout * 1000000, 1000000000)
        self.marker_pub.publish(m)
        self.marker_seen = self.steady.now().nanoseconds

    def expire(self):
        now = self.steady.now().nanoseconds
        if self.cloud_seen is not None and now - self.cloud_seen > self.timeout * 1000000:
            self.clear_cloud()
        if self.marker_seen is not None and now - self.marker_seen > self.timeout * 1000000:
            self.clear_marker()


def main(args=None):
    stop = False
    def request_stop(*_):
        nonlocal stop
        stop = True
    signals = (signal.SIGINT, signal.SIGTERM)
    previous = {sig: signal.signal(sig, request_stop) for sig in signals}
    node = executor = None
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = DiagnosticVisualizer()
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        while not stop and node.context.ok():
            executor.spin_once(timeout_sec=.1)
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
