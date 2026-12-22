import argparse
import math
import subprocess
import tempfile
import time

from pathlib import Path

import numpy as np
import rclpy

from ament_index_python.packages import get_package_prefix

from tf2_ros import StaticTransformBroadcaster

from l3_interfaces.msg import (
    RGBDFrame,
    LocalizationDiagnostic,
)

from test_r2_perception_live import (
    make_frame,
    assert_normal,
    assert_no_centroid,
)

from test_r3_static_tf import make_transform


def xyz(msg):
    p = msg.diagnostic_centroid_m
    return np.array([p.x, p.y, p.z])


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--yaw-deg",
        type=int,
        choices=[90, -90],
        default=90,
    )

    args = parser.parse_args()

    root = Path(
        get_package_prefix("l3_perception_py")
    ) / "lib/l3_perception_py"

    logs = Path(
        tempfile.mkdtemp(prefix="ai_lab_t07_")
    )

    print("LOG_DIR=", logs)

    processes = {}
    handles = []

    rclpy.init(args=[])

    node = None

    try:

        node = rclpy.create_node(
            "t07_coordinate_test"
        )

        for name in (
            "perception_node",
            "coordinate_transformer",
        ):
            handle = (
                logs / f"{name}.log"
            ).open("w")

            handles.append(handle)

            processes[name] = subprocess.Popen(
                [str(root / name)],
                stdout=handle,
                stderr=subprocess.STDOUT,
            )

        publisher = node.create_publisher(
            RGBDFrame,
            "/l3/rgbd_frame",
            5,
        )

        raw = []
        base = []

        raw_sub = node.create_subscription(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic",
            raw.append,
            5,
        )

        base_sub = node.create_subscription(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic_base",
            base.append,
            5,
        )

        def wait_until(condition, timeout=15):

            deadline = time.monotonic() + timeout

            while not condition():

                for name, p in processes.items():
                    if p.poll() is not None:
                        raise RuntimeError(
                            f"NODE_EXITED: {name}"
                        )

                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        "T07_WAIT_TIMEOUT"
                    )

                rclpy.spin_once(
                    node, timeout_sec=0.1
                )

        wait_until(
            lambda:
                publisher.get_subscription_count() > 0
                and raw_sub.get_publisher_count() > 0
                and base_sub.get_publisher_count() > 0
                and node.count_subscribers(
                    "/l3/localization_diagnostic"
                ) >= 2
        )

        print("DDS_DISCOVERY_PASS")

        def exchange(frame):

            raw.clear()
            base.clear()

            stamp = frame.rgb.header.stamp

            publisher.publish(frame)

            def matched(items):
                return [
                    m for m in items
                    if m.header.stamp == stamp
                ]

            wait_until(
                lambda:
                    bool(matched(raw))
                    and bool(matched(base))
            )

            a = matched(raw)[0]
            b = matched(base)[0]

            assert a.header.stamp == b.header.stamp
            assert not a.publishable
            assert not b.publishable

            assert (
                a.valid_point_count
                == b.valid_point_count
            )

            return a, b

        print("\n=== T07-A: MISSING TF ===")

        a, b = exchange(make_frame(1))

        assert_normal(a)
        assert b.status == "TF_UNAVAILABLE"
        assert_no_centroid(b)

        assert b.header.frame_id == (
            "camera_optical_frame"
        )

        print("MISSING_TF_REJECTION_PASS")

        print("\n=== T07-B: RESTORE TF ===")

        broadcaster = StaticTransformBroadcaster(node)

        yaw = math.radians(args.yaw_deg)

        stamp = node.get_clock().now().to_msg()

        broadcaster.sendTransform([

            make_transform(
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
            ),

            make_transform(
                "camera_link",
                "camera_optical_frame",
                (0.0, 0.0, 0.0),
                (-0.5, 0.5, -0.5, 0.5),
                stamp,
            ),
        ])

        # DDS delivery and TF reception are asynchronous.
        # Retry with new input frames, without restarting.

        for seq in range(2, 42):

            a, b = exchange(make_frame(seq))

            assert_normal(a)

            if b.has_diagnostic_centroid:
                break

            assert b.status == "TF_UNAVAILABLE"
            assert_no_centroid(b)

            time.sleep(0.05)

        else:
            raise RuntimeError("TF_RECOVERY_FAILED")

        print("TF_RECOVERY_PASS")

        assert b.status == "DIAGNOSTIC_ONLY"

        assert b.header.frame_id == "base_link"

        correct_reference = np.array([
            0.300625, 0.9, 0.799375
        ])

        observed = xyz(b)

        error = float(
            np.linalg.norm(
                observed - correct_reference
            )
        )

        print("YAW_DEG=", args.yaw_deg)
        print("CAMERA_CENTROID_M=", xyz(a))
        print("BASE_CENTROID_M=", observed)
        print("REFERENCE_ERROR_M=", error)

        if args.yaw_deg == 90:

            np.testing.assert_allclose(
                observed,
                correct_reference,
                rtol=0,
                atol=1e-9,
            )

            print("BASE_COORDINATE_PASS")

        else:

            # Valid but physically incorrect rotation.
            # Compare against the intended +90 calibration.

            assert error > 1.0

            print("WRONG_DIRECTION_DETECTED_BY_REFERENCE")

        print("ORIGINAL_TIMESTAMP_PRESERVED")

        print("\n=== T07-C: UPSTREAM REJECTION ===")

        frame = make_frame(100)

        frame.depth.header.stamp.nanosec += 1

        a, b = exchange(frame)

        assert a.status == "INPUT_REJECTED"
        assert b.status == a.status
        assert b.reason == "TIMESTAMP_MISMATCH"

        assert_no_centroid(b)

        print("UPSTREAM_REJECTION_PASS")

        print("\n=== T07-D: NORMAL RECOVERY ===")

        a, b = exchange(make_frame(101))

        assert_normal(a)

        assert b.status == "DIAGNOSTIC_ONLY"
        assert b.has_diagnostic_centroid

        np.testing.assert_allclose(
            xyz(b),
            observed,
            rtol=0,
            atol=1e-9,
        )

        print("POST_REJECTION_RECOVERY_PASS")

    finally:

        for name, process in processes.items():

            if process.poll() is None:

                process.terminate()

                try:
                    process.wait(timeout=5)

                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

        for handle in handles:
            handle.close()

        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()

        for name, process in processes.items():

            output = (
                logs / f"{name}.log"
            ).read_text()

            print(f"\n=== {name} ===")
            print(output)

            print(
                f"EXIT_CODE_{name}={process.returncode}"
            )

    for name, process in processes.items():

        assert process.returncode == 0, name

        assert "Traceback (most recent call last)" not in (
            logs / f"{name}.log"
        ).read_text()

    print("T07_SHUTDOWN_PASS")
    print("T07_ALL_SCENARIOS_PASS")


if __name__ == "__main__":
    main()
