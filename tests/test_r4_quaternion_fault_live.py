import argparse
import math
import subprocess
import tempfile
import time

from pathlib import Path

import numpy as np
import rclpy

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from tf2_ros import StaticTransformBroadcaster

from test_r3_static_tf import make_transform
from test_r4_cpp_parity_live import make_input, xyz

from l3_interfaces.msg import LocalizationDiagnostic as Msg


def run_test(mutant):

    package = "l3_perception_cpp"

    good = (
        Path(get_package_prefix(package))
        / "lib" / package
        / "coordinate_transformer_cpp"
    )

    node = rclpy.create_node("t11_quaternion_test")

    logs = Path(tempfile.mkdtemp(prefix="ai_lab_t11_"))

    print("LOG_DIR=", logs)

    processes = {}
    handles = []
    received = {"good": [], "mutant": []}

    topic_in = "/l3/localization_diagnostic"
    topic_out = "/l3/localization_diagnostic_base"

    try:

        for key, path in (
            ("good", good),
            ("mutant", mutant),
        ):

            handle = (logs / f"{key}.log").open("w")
            handles.append(handle)

            processes[key] = subprocess.Popen(
                [
                    str(path),
                    "--ros-args",
                    "-r", f"__node:=t11_{key}",
                    "-r", f"{topic_out}:={topic_out}_{key}",
                ],
                stdout=handle,
                stderr=subprocess.STDOUT,
            )

        pub = node.create_publisher(
            Msg, topic_in, 5
        )

        subscriptions = [
            node.create_subscription(
                Msg,
                f"{topic_out}_{key}",
                received[key].append,
                5,
            )
            for key in ("good", "mutant")
        ]

        broadcaster = StaticTransformBroadcaster(node)

        def wait(condition, timeout=15):

            deadline = time.monotonic() + timeout

            while not condition():

                for key, process in processes.items():

                    if process.poll() is not None:

                        raise RuntimeError(
                            f"NODE_EXITED: {key}"
                        )

                if time.monotonic() >= deadline:

                    raise TimeoutError("T11_TIMEOUT")

                rclpy.spin_once(
                    node, timeout_sec=0.05
                )

        wait(
            lambda:
                pub.get_subscription_count() == 2
                and all(
                    sub.get_publisher_count() == 1
                    for sub in subscriptions
                )
                and node.count_subscribers(
                    "/tf_static"
                ) >= 2
        )

        print("T11_DDS_DISCOVERY_PASS")

        # The learner's exact prediction scenario:
        # +90 degree Z rotation, zero translation.

        s = math.sqrt(0.5)

        tf = make_transform(
            "base_link",
            "camera_optical_frame",
            (0.0, 0.0, 0.0),
            (0.0, 0.0, s, s),
            Time(sec=100),
        )

        for attempt in range(20):

            broadcaster.sendTransform(tf)

            msg = make_input(101, attempt)

            msg.diagnostic_centroid_m.x = 1.0
            msg.diagnostic_centroid_m.y = 0.0
            msg.diagnostic_centroid_m.z = 0.0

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

            a, b = (
                next(
                    m for m in received[key]
                    if m.header.stamp == msg.header.stamp
                )
                for key in ("good", "mutant")
            )

            if all(
                m.status == "DIAGNOSTIC_ONLY"
                for m in (a, b)
            ):
                break

            assert all(
                m.status in (
                    "TF_UNAVAILABLE",
                    "DIAGNOSTIC_ONLY",
                )
                for m in (a, b)
            )

        else:

            raise TimeoutError("T11_TF_NOT_READY")

        for m in (a, b):

            assert m.has_diagnostic_centroid
            assert not m.publishable
            assert m.header.frame_id == "base_link"
            assert m.header.stamp == msg.header.stamp
            assert m.valid_point_count == 8
            assert np.isfinite(xyz(m)).all()

        correct = xyz(a)
        wrong = xyz(b)

        print("CORRECT_ROTATION_M=", correct)
        print("MUTANT_ROTATION_M=", wrong)

        # Both nodes produce a valid diagnostic message.
        # Only the independent numerical reference
        # detects the semantic rotation fault.

        np.testing.assert_allclose(
            correct,
            [0.0, 1.0, 0.0],
            atol=1e-9,
            rtol=0,
        )

        np.testing.assert_allclose(
            wrong,
            [-1.0, 0.0, 0.0],
            atol=1e-9,
            rtol=0,
        )

        print("LEARNER_PREDICTION_PASS")

        error = float(
            np.linalg.norm(wrong - correct)
        )

        print("MUTANT_POSITION_ERROR_M=", error)

        assert abs(error - math.sqrt(2)) < 1e-9

        try:

            np.testing.assert_allclose(
                wrong,
                [0.0, 1.0, 0.0],
                atol=1e-9,
                rtol=0,
            )

        except AssertionError:

            print("QUATERNION_MUTATION_DETECTED")

        else:

            raise AssertionError(
                "MUTANT_ESCAPED_REFERENCE_TEST"
            )

        print("SILENT_SEMANTIC_FAULT_CONFIRMED")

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

    print("T11_MUTATION_TEST_PASS")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mutant",
        required=True,
        type=Path,
    )

    args = parser.parse_args()

    rclpy.init(args=[])

    try:

        run_test(args.mutant.resolve())

    finally:

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
