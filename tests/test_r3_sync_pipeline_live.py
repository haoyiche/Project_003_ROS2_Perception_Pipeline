import io
import time
import subprocess
import tempfile

from pathlib import Path
from contextlib import redirect_stdout

import rclpy

from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import Image, CameraInfo

from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic

from test_r2_perception_live import (
    make_frame,
    assert_normal,
    assert_no_centroid,
)

from test_r3_sync_live import run_case


def sync_regression():

    cases = [
        ("baseline", 2, [
            "BASELINE EXACT_COUNT=1 APPROX_COUNT=1",
        ]),
        ("spread", 2, [
            "GROUP_A EXACT_COUNT=0 APPROX_COUNT=0",
            "AFTER_GROUP_B EXACT_COUNT=0 APPROX_COUNT=1",
        ]),
        ("queue", 2, [
            "AFTER_DELAYED_FRAME EXACT_COUNT=0 APPROX_COUNT=0",
            "AFTER_RECOVERY EXACT_COUNT=1 APPROX_COUNT=1",
        ]),
        ("queue", 3, [
            "AFTER_DELAYED_FRAME EXACT_COUNT=1 APPROX_COUNT=1",
            "AFTER_RECOVERY EXACT_COUNT=2 APPROX_COUNT=2",
        ]),
    ]

    for case, queue_size, markers in cases:

        buffer = io.StringIO()

        try:
            with redirect_stdout(buffer):
                run_case(case, queue_size=queue_size)
        finally:
            output = buffer.getvalue()
            print(output)

        for marker in markers:
            assert marker in output, marker

    print("EXP019_EXP020_REGRESSION_PASS")


def stamp(msg):

    return (
        msg.header.stamp.sec,
        msg.header.stamp.nanosec,
    )


def run_pipeline():

    node = rclpy.create_node("t08_sync_test")

    root = (
        Path(get_package_prefix("l3_perception_py"))
        / "lib/l3_perception_py"
    )

    logs = Path(tempfile.mkdtemp(prefix="ai_lab_t08_"))

    processes = {}
    handles = []

    print("LOG_DIR=", logs)

    try:

        for name in ("rgbd_synchronizer", "perception_node"):

            handle = (logs / f"{name}.log").open("w")
            handles.append(handle)

            processes[name] = subprocess.Popen(
                [str(root / name)],
                stdout=handle,
                stderr=subprocess.STDOUT,
            )

        publishers = [
            node.create_publisher(msg_type, topic, 10)
            for msg_type, topic in (
                (Image, "/l3/rgb"),
                (Image, "/l3/depth"),
                (Image, "/l3/mask"),
                (CameraInfo, "/l3/camera_info"),
            )
        ]

        frames = []
        diagnostics = []

        frame_sub = node.create_subscription(
            RGBDFrame, "/l3/rgbd_frame", frames.append, 5
        )

        diag_sub = node.create_subscription(
            LocalizationDiagnostic,
            "/l3/localization_diagnostic",
            diagnostics.append,
            5,
        )

        def spin_once():

            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f"NODE_EXITED: {name}")

            rclpy.spin_once(node, timeout_sec=0.05)

        def wait_until(condition, timeout=15):

            deadline = time.monotonic() + timeout

            while not condition():

                if time.monotonic() >= deadline:
                    raise TimeoutError("T08_WAIT_TIMEOUT")

                spin_once()

        def observe(seconds=0.5):

            deadline = time.monotonic() + seconds

            while time.monotonic() < deadline:
                spin_once()

        wait_until(
            lambda:
                all(
                    p.get_subscription_count() > 0
                    for p in publishers
                )
                and frame_sub.get_publisher_count() > 0
                and diag_sub.get_publisher_count() > 0
                and node.count_subscribers("/l3/rgbd_frame") >= 2
        )

        print("T08_DDS_DISCOVERY_PASS")

        def send(frame, order=(2, 0, 3, 1)):

            messages = (
                frame.rgb,
                frame.depth,
                frame.mask,
                frame.camera_info,
            )

            for i in order:
                publishers[i].publish(messages[i])
                observe(0.05)

        def exchange(frame):

            target = stamp(frame.rgb)

            send(frame)

            wait_until(
                lambda:
                    any(stamp(f.rgb) == target for f in frames)
                    and any(stamp(d) == target for d in diagnostics)
            )

            result = next(
                d for d in diagnostics if stamp(d) == target
            )

            combined = next(
                f for f in frames if stamp(f.rgb) == target
            )

            assert all(
                stamp(m) == target
                for m in (
                    combined.rgb,
                    combined.depth,
                    combined.mask,
                    combined.camera_info,
                )
            )

            assert not result.publishable

            return result

        print("=== T08-A: EXACT SYNCHRONIZATION ===")

        assert_normal(exchange(make_frame(10)))

        print("EXACT_PIPELINE_PASS")

        print("=== T08-B: ONE NANOSECOND MISMATCH ===")

        bad = make_frame(20)
        bad.depth.header.stamp.nanosec += 1

        send(bad)
        observe()

        assert len(frames) == 1
        assert len(diagnostics) == 1

        print("MISMATCH_NO_OUTPUT_PASS")

        print("=== T08-C: RECOVERY ===")

        assert_normal(exchange(make_frame(30)))

        print("SYNC_RECOVERY_PASS")

        print("=== T08-D: SAME TIME WRONG FRAME ===")

        wrong = make_frame(40)
        wrong.mask.header.frame_id = "wrong_frame"

        result = exchange(wrong)

        assert result.status == "INPUT_REJECTED"
        assert result.reason == "FRAME_ID_MISMATCH"

        assert_no_centroid(result)

        print("ORIGINAL_FRAME_GATE_PASS")

        observe()

        expected = [(100, n) for n in (10, 30, 40)]

        assert sorted(stamp(f.rgb) for f in frames) == expected
        assert sorted(stamp(d) for d in diagnostics) == expected

        print("OUTPUT_COUNT_AND_TIMESTAMP_PASS")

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

        for name, process in processes.items():

            output = (logs / f"{name}.log").read_text()

            print(f"\n=== {name} ===")
            print(output)
            print(f"EXIT_CODE_{name}={process.returncode}")

    for name, process in processes.items():

        assert process.returncode == 0, name

        assert "Traceback" not in (
            logs / f"{name}.log"
        ).read_text()

    print("T08_SHUTDOWN_PASS")


def main():

    rclpy.init(args=[])

    try:
        sync_regression()
        run_pipeline()

    finally:
        rclpy.try_shutdown()

    print("T08_ALL_SCENARIOS_PASS")


if __name__ == "__main__":
    main()
