import copy
import math
import subprocess
import tempfile
import time

from pathlib import Path

import numpy as np
import rclpy

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from tf2_ros import (
    TransformBroadcaster,
    StaticTransformBroadcaster,
)

from l3_interfaces.msg import LocalizationDiagnostic as Msg
from test_r3_static_tf import make_transform


SOURCE = "camera_optical_frame"
INPUT = "/l3/localization_diagnostic"
OUTPUT = "/l3/localization_diagnostic_base"


def xyz(msg):
    p = msg.diagnostic_centroid_m
    return np.array([p.x, p.y, p.z])


def make_input(sec, ns=0):
    msg = Msg()
    msg.header.frame_id = SOURCE
    msg.header.stamp = Time(sec=sec, nanosec=ns)
    msg.status = "DIAGNOSTIC_ONLY"
    msg.valid_point_count = 8
    msg.has_diagnostic_centroid = True
    msg.publishable = False
    msg.diagnostic_centroid_m.x = 0.2
    msg.diagnostic_centroid_m.y = 0.1
    msg.diagnostic_centroid_m.z = 1.0
    return msg


def run_tests():
    node = rclpy.create_node("t10_cpp_parity_test")
    processes = {}
    handles = []

    logs = Path(tempfile.mkdtemp(prefix="ai_lab_t10_"))
    print("LOG_DIR=", logs)

    received = {"py": [], "cpp": []}

    try:
        for key, pkg, executable in (
            ("py", "l3_perception_py",
             "coordinate_transformer"),
            ("cpp", "l3_perception_cpp",
             "coordinate_transformer_cpp"),
        ):
            path = (
                Path(get_package_prefix(pkg))
                / "lib" / pkg / executable
            )

            handle = (logs / f"{key}.log").open("w")
            handles.append(handle)

            processes[key] = subprocess.Popen(
                [
                    str(path), "--ros-args", "-r",
                    f"{OUTPUT}:={OUTPUT}_{key}"
                ],
                stdout=handle,
                stderr=subprocess.STDOUT,
            )

        pub = node.create_publisher(Msg, INPUT, 5)

        subscriptions = [
            node.create_subscription(
                Msg, f"{OUTPUT}_{key}",
                received[key].append, 5
            )
            for key in ("py", "cpp")
        ]

        dynamic = TransformBroadcaster(node)
        static = StaticTransformBroadcaster(node)

        def wait(condition, timeout=15):
            deadline = time.monotonic() + timeout
            while not condition():
                for key, process in processes.items():
                    if process.poll() is not None:
                        raise RuntimeError(
                            f"NODE_EXITED: {key}"
                        )
                if time.monotonic() >= deadline:
                    raise TimeoutError("T10_TIMEOUT")
                rclpy.spin_once(node, timeout_sec=0.05)

        wait(
            lambda:
                pub.get_subscription_count() == 2
                and all(
                    s.get_publisher_count() == 1
                    for s in subscriptions
                )
                and node.count_subscribers("/tf") >= 2
                and node.count_subscribers("/tf_static") >= 2
        )

        print("T10_DDS_DISCOVERY_PASS")

        def exchange(msg, expected_status,
                     expected_reason=None,
                     expected_point=None,
                     strict_reason=True):

            for items in received.values():
                items.clear()

            pub.publish(msg)

            wait(
                lambda: all(
                    any(
                        m.header.stamp == msg.header.stamp
                        for m in items
                    )
                    for items in received.values()
                )
            )

            py, cpp = (
                next(
                    m for m in received[key]
                    if m.header.stamp == msg.header.stamp
                )
                for key in ("py", "cpp")
            )

            for m in (py, cpp):
                assert m.status == expected_status, m
                assert not m.publishable
                assert m.header.stamp == msg.header.stamp
                assert (
                    m.valid_point_count
                    == msg.valid_point_count
                )

                if expected_reason is not None:
                    assert m.reason == expected_reason, m

                if expected_point is None:
                    assert not m.has_diagnostic_centroid
                    assert np.isnan(xyz(m)).all()
                    assert (
                        m.header.frame_id
                        == msg.header.frame_id
                    )
                else:
                    assert m.has_diagnostic_centroid
                    assert m.header.frame_id == "base_link"

                    np.testing.assert_allclose(
                        xyz(m), expected_point,
                        rtol=0, atol=1e-9
                    )

            if strict_reason:
                assert py.reason == cpp.reason

            np.testing.assert_allclose(
                xyz(py), xyz(cpp),
                rtol=0, atol=1e-9,
                equal_nan=True
            )

            print(
                "STAMP=", msg.header.stamp.sec,
                msg.header.stamp.nanosec,
                "STATUS=", cpp.status,
                "REASON=", cpp.reason,
                "PY=", xyz(py),
                "CPP=", xyz(cpp),
            )

        # Missing TF, before either broadcaster sends data.
        exchange(make_input(100), "TF_UNAVAILABLE",
                 "LookupException")

        print("MISSING_TF_PARITY_PASS")

        optical = make_transform(
            "camera_link", SOURCE,
            (0., 0., 0.),
            (-0.5, 0.5, -0.5, 0.5),
            Time(sec=100),
        )

        def mount(sec):
            # Fixed +90 degree yaw, changing translation.
            s = math.sqrt(0.5)

            return make_transform(
                "base_link", "camera_link",
                (
                    0.3 + 0.2 * (sec - 100),
                    -0.1, 0.8
                ),
                (0., 0., s, s),
                Time(sec=sec),
            )

        static.sendTransform(optical)

        dynamic.sendTransform([
            mount(100), mount(102)
        ])

        # Both listeners must receive TF before comparison.
        # Bounded settling period in an isolated ROS domain.
        deadline = time.monotonic() + 1.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        # Independent analytical reference:
        # optical -> link -> yaw +90:
        # (x,y,z) -> (x,z,-y)

        exchange(
            make_input(101),
            "DIAGNOSTIC_ONLY", "",
            [0.7, 0.9, 0.7]
        )

        exchange(
            make_input(102),
            "DIAGNOSTIC_ONLY", "",
            [0.9, 0.9, 0.7]
        )

        print("CAPTURE_TIME_NUMERICAL_PARITY_PASS")

        for sec in (99, 103):
            exchange(
                make_input(sec),
                "TF_UNAVAILABLE",
                "ExtrapolationException"
            )

        print("EXTRAPOLATION_PARITY_PASS")

        # Reject zero stamp, incorrect frame and
        # unauthorized publishable flag.

        msg = make_input(0)
        exchange(
            msg, "INPUT_REJECTED",
            "INVALID_DIAGNOSTIC_HEADER"
        )

        msg = make_input(101, 1)
        msg.header.frame_id = "wrong_frame"

        exchange(
            msg, "INPUT_REJECTED",
            "INVALID_DIAGNOSTIC_HEADER"
        )

        msg = make_input(101, 2)
        msg.publishable = True

        exchange(
            msg, "INPUT_REJECTED",
            "INVALID_DIAGNOSTIC_HEADER"
        )

        print("HEADER_GATE_PARITY_PASS")

        msg = make_input(101, 3)
        msg.diagnostic_centroid_m.x = math.nan

        exchange(
            msg, "INPUT_REJECTED",
            "INVALID_DIAGNOSTIC"
        )

        msg = make_input(101, 4)
        msg.has_diagnostic_centroid = False
        msg.valid_point_count = 0
        msg.status = "INPUT_REJECTED"
        msg.reason = "FRAME_ID_MISMATCH"

        p = msg.diagnostic_centroid_m
        p.x = p.y = p.z = math.nan

        exchange(
            msg, "INPUT_REJECTED",
            "FRAME_ID_MISMATCH"
        )

        print("DIAGNOSTIC_CONTRACT_PARITY_PASS")

        # Extend TF interval and recover.

        dynamic.sendTransform(mount(104))

        deadline = time.monotonic() + 1.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        exchange(
            make_input(103, 500_000_000),
            "DIAGNOSTIC_ONLY", "",
            [1.2, 0.9, 0.7]
        )

        print("DYNAMIC_RECOVERY_PARITY_PASS")

    finally:
        for process in processes.values():
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

        for handle in handles:
            handle.close()

        node.destroy_node()

        for key, process in processes.items():
            print(f"\n=== {key} ===")
            print((logs / f"{key}.log").read_text())
            print(f"EXIT_CODE_{key}={process.returncode}")

    assert all(
        p.returncode == 0
        for p in processes.values()
    )

    print("T10_SHUTDOWN_PASS")


def main():
    rclpy.init(args=[])

    try:
        run_tests()
    finally:
        rclpy.try_shutdown()

    print("T10_ALL_SCENARIOS_PASS")
    print("EXP028_CPP_PARITY_PASS")


if __name__ == "__main__":
    main()
