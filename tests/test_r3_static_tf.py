import argparse
import math
import time

import numpy as np
import rclpy

from rclpy.time import Time

from geometry_msgs.msg import (
    PointStamped,
    TransformStamped,
)

from tf2_ros import (
    Buffer,
    TransformListener,
    StaticTransformBroadcaster,
)

from tf2_geometry_msgs import do_transform_point


def make_transform(
    parent, child, translation, quaternion, stamp
):
    tf = TransformStamped()

    tf.header.stamp = stamp
    tf.header.frame_id = parent
    tf.child_frame_id = child

    (
        tf.transform.translation.x,
        tf.transform.translation.y,
        tf.transform.translation.z,
    ) = translation

    (
        tf.transform.rotation.x,
        tf.transform.rotation.y,
        tf.transform.rotation.z,
        tf.transform.rotation.w,
    ) = quaternion

    return tf


def xyz(msg):
    return np.array([
        msg.point.x,
        msg.point.y,
        msg.point.z,
    ])


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--yaw-deg",
        type=int,
        choices=[0, 90],
        default=0,
    )

    args = parser.parse_args()

    rclpy.init()

    broadcaster_node = None
    listener_node = None

    try:

        broadcaster_node = rclpy.create_node(
            "exp017_tf_broadcaster"
        )

        broadcaster = StaticTransformBroadcaster(
            broadcaster_node
        )

        stamp = (
            broadcaster_node.get_clock().now().to_msg()
        )

        yaw = math.radians(args.yaw_deg)

        # Transform 1: camera mounting.
        base_to_link = make_transform(
            "base_link",
            "camera_link",
            (0.3, -0.1, 0.8),
            (
                0.0,
                0.0,
                math.sin(yaw / 2),
                math.cos(yaw / 2),
            ),
            stamp,
        )

        # Transform 2: REP 103 optical axes.
        link_to_optical = make_transform(
            "camera_link",
            "camera_optical_frame",
            (0.0, 0.0, 0.0),
            (-0.5, 0.5, -0.5, 0.5),
            stamp,
        )

        broadcaster.sendTransform([
            base_to_link,
            link_to_optical,
        ])

        print("STATIC_TRANSFORMS_SENT")

        # Listener is deliberately created
        # after publishing the static transforms.
        listener_node = rclpy.create_node(
            "exp017_tf_listener"
        )

        buffer = Buffer()

        listener = TransformListener(
            buffer,
            listener_node,
            spin_thread=False,
        )

        point = PointStamped()

        point.header.frame_id = (
            "camera_optical_frame"
        )

        point.header.stamp = stamp

        point.point.x = 0.2
        point.point.y = 0.1
        point.point.z = 1.0

        query_time = Time.from_msg(
            point.header.stamp
        )

        deadline = time.monotonic() + 10

        while not buffer.can_transform(
            "base_link",
            point.header.frame_id,
            query_time,
        ):
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    "TF_CHAIN_NOT_AVAILABLE"
                )

            rclpy.spin_once(
                listener_node,
                timeout_sec=0.1,
            )

        print("STATIC_TF_DISCOVERY_PASS")

        print("=== TF TREE ===")
        print(buffer.all_frames_as_yaml())

        # Forward transform: optical -> base.
        forward = buffer.lookup_transform(
            "base_link",
            "camera_optical_frame",
            query_time,
        )

        point_base = do_transform_point(
            point, forward
        )

        assert (
            point_base.header.frame_id == "base_link"
        )

        # Independent reference calculation.
        r_optical = np.array([
            [0, 0, 1],
            [-1, 0, 0],
            [0, -1, 0],
        ], dtype=float)

        r_mount = np.array([
            [math.cos(yaw), -math.sin(yaw), 0],
            [math.sin(yaw), math.cos(yaw), 0],
            [0, 0, 1],
        ])

        expected = (
            r_mount @ r_optical @ xyz(point)
            + np.array([0.3, -0.1, 0.8])
        )

        actual = xyz(point_base)

        print("YAW_DEG=", args.yaw_deg)
        print("POINT_OPTICAL_M=", xyz(point))
        print("EXPECTED_BASE_M=", expected)
        print("TF2_BASE_M=", actual)

        np.testing.assert_allclose(
            actual,
            expected,
            rtol=0,
            atol=1e-9,
        )

        print("TF_FORWARD_PASS")

        # Reverse transform: base -> optical.
        reverse = buffer.lookup_transform(
            "camera_optical_frame",
            "base_link",
            query_time,
        )

        recovered = do_transform_point(
            point_base,
            reverse,
        )

        assert (
            recovered.header.frame_id
            == "camera_optical_frame"
        )

        error = float(
            np.linalg.norm(
                xyz(recovered) - xyz(point)
            )
        )

        print("RECOVERED_OPTICAL_M=", xyz(recovered))
        print("ROUND_TRIP_ERROR_M=", error)

        assert error < 1e-9

        print("TF_INVERSE_PASS")

        # A missing frame must not be treated
        # as a valid identity transform.
        assert not buffer.can_transform(
            "missing_frame",
            "camera_optical_frame",
            query_time,
        )

        print("MISSING_FRAME_GATE_PASS")

    finally:

        if listener_node is not None:
            listener_node.destroy_node()

        if broadcaster_node is not None:
            broadcaster_node.destroy_node()

        rclpy.try_shutdown()

    print("EXP017_STATIC_TF_PASS")


if __name__ == "__main__":
    main()
