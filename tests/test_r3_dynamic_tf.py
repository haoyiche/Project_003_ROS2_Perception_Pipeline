import numpy as np
import rclpy

from rclpy.time import Time
from rclpy.duration import Duration

from geometry_msgs.msg import PointStamped

from tf2_ros import Buffer, ExtrapolationException
from tf2_geometry_msgs import do_transform_point

from test_r3_static_tf import make_transform


def xyz(point):
    return np.array([
        point.point.x,
        point.point.y,
        point.point.z,
    ])


def main():

    rclpy.init(args=[])

    try:

        buffer = Buffer(
            cache_time=Duration(seconds=10)
        )

        # Static optical-to-body transformation.

        optical_tf = make_transform(
            "camera_link",
            "camera_optical_frame",
            (0.0, 0.0, 0.0),
            (-0.5, 0.5, -0.5, 0.5),
            Time(seconds=100).to_msg(),
        )

        buffer.set_transform_static(
            optical_tf, "exp022"
        )

        # Dynamic camera mounting transformation.

        t0, t1 = 100, 102

        d0 = np.array([0.3, -0.1, 0.8])
        d1 = np.array([0.7, -0.1, 0.8])

        for sec, translation in (
            (t0, d0),
            (t1, d1),
        ):

            tf = make_transform(
                "base_link",
                "camera_link",
                tuple(map(float, translation)),
                (0.0, 0.0, 0.0, 1.0),
                Time(seconds=sec).to_msg(),
            )

            buffer.set_transform(tf, "exp022")

        print("DYNAMIC_TF_BUFFER_READY")

        point = PointStamped()

        point.header.frame_id = "camera_optical_frame"

        point.header.stamp = (
            Time(seconds=101).to_msg()
        )

        point.point.x = 0.2
        point.point.y = 0.1
        point.point.z = 1.0

        def convert(query_time):

            tf = buffer.lookup_transform(
                "base_link",
                point.header.frame_id,
                query_time,
            )

            result = do_transform_point(point, tf)

            assert result.header.frame_id == "base_link"

            return xyz(result), tf

        print("\n=== A: CAPTURE TIME LOOKUP ===")

        actual, tf_capture = convert(
            Time.from_msg(point.header.stamp)
        )

        # Independent analytical reference.

        r_opt = np.array([
            [0, 0, 1],
            [-1, 0, 0],
            [0, -1, 0],
        ])

        body = r_opt @ xyz(point)

        alpha = (101 - t0) / (t1 - t0)

        expected = (
            body + (1 - alpha) * d0 + alpha * d1
        )

        print("CAPTURE_BASE_M=", actual)

        np.testing.assert_allclose(
            actual, expected, rtol=0, atol=1e-9
        )

        assert tf_capture.header.stamp.sec == 101
        assert tf_capture.header.stamp.nanosec == 0

        print("DYNAMIC_INTERPOLATION_PASS")

        print("\n=== B: LATEST TF LOOKUP ===")

        latest, tf_latest = convert(Time())

        print("LATEST_BASE_M=", latest)
        print("LATEST_TF_STAMP=", tf_latest.header.stamp.sec)

        np.testing.assert_allclose(
            latest, body + d1, rtol=0, atol=1e-9
        )

        assert tf_latest.header.stamp.sec == 102

        error = float(
            np.linalg.norm(latest - actual)
        )

        expected_error = float(
            np.linalg.norm((1 - alpha) * (d1 - d0))
        )

        print("LATEST_QUERY_ERROR_M=", error)

        assert expected_error > 0
        assert abs(error - expected_error) < 1e-9

        print("LATEST_QUERY_FAULT_DETECTED")

        print("\n=== C: EXTRAPOLATION ===")

        for sec, label in (
            (99, "PAST"),
            (103, "FUTURE"),
        ):

            try:

                convert(Time(seconds=sec))

            except ExtrapolationException as exc:

                print(
                    f"{label}_EXTRAPOLATION_PASS",
                    type(exc).__name__,
                )

            else:
                raise AssertionError(
                    f"{label}_EXTRAPOLATION_NOT_REJECTED"
                )

    finally:

        rclpy.try_shutdown()

    print("EXP022_DYNAMIC_TF_PASS")


if __name__ == "__main__":
    main()
