import argparse
import time
import subprocess
import tempfile

from collections import Counter
from pathlib import Path

import numpy as np
import rclpy

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, CameraInfo

from tf2_ros import (
    TransformBroadcaster,
    StaticTransformBroadcaster,
)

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


SOURCE = "camera_optical_frame"
TARGET = "base_link"


def stamp(msg):
    s = msg.header.stamp
    return s.sec, s.nanosec


def xyz(msg):
    p = msg.diagnostic_centroid_m
    return np.array([p.x, p.y, p.z])


def reference(sec, ns=0):
    # Independent analytical reference.
    # Camera moves along base X at 0.2 m/s.

    t = sec + ns / 1e9

    return np.array([
        1.0 + 0.3 + 0.2 * (t - 100),
        -0.100625,
        0.799375,
    ])


def run_pipeline(transformer="py"):

    root = (
        Path(get_package_prefix("l3_perception_py"))
        / "lib/l3_perception_py"
    )

    logs = Path(
        tempfile.mkdtemp(prefix="ai_lab_t09_")
    )

    print("LOG_DIR=", logs)

    node = rclpy.create_node(
        "t09_spatiotemporal_test"
    )

    processes = {}
    handles = []

    frames = []
    raw = []
    base = []

    expected_stamps = []

    try:

        # Start three independent business nodes.

        for name in (
            "coordinate_transformer",
            "perception_node",
            "rgbd_synchronizer",
        ):

            handle = (
                logs / f"{name}.log"
            ).open("w")

            handles.append(handle)

            executable = root / name

            if name == "coordinate_transformer" and transformer == "cpp":
                executable = (
                    Path(get_package_prefix("l3_perception_cpp"))
                    / "lib/l3_perception_cpp"
                    / "coordinate_transformer_cpp"
                )

            print("EXECUTABLE=", executable)

            processes[name] = subprocess.Popen(
                [str(executable)],
                stdout=handle,
                stderr=subprocess.STDOUT,
            )

        publishers = [
            node.create_publisher(
                msg_type, topic, 10
            )
            for msg_type, topic in (
                (Image, "/l3/rgb"),
                (Image, "/l3/depth"),
                (Image, "/l3/mask"),
                (CameraInfo, "/l3/camera_info"),
            )
        ]

        frame_sub = node.create_subscription(
            RGBDFrame,
            "/l3/rgbd_frame",
            frames.append,
            5,
        )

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

        dynamic = TransformBroadcaster(node)

        static = StaticTransformBroadcaster(node)

        def spin():

            for name, p in processes.items():

                if p.poll() is not None:
                    raise RuntimeError(
                        f"NODE_EXITED: {name}"
                    )

            rclpy.spin_once(
                node, timeout_sec=0.05
            )

        def wait_until(condition, timeout=20):

            deadline = time.monotonic() + timeout

            while not condition():

                if time.monotonic() >= deadline:
                    raise TimeoutError(
                        "T09_WAIT_TIMEOUT"
                    )

                spin()

        def observe(seconds):

            deadline = time.monotonic() + seconds

            while time.monotonic() < deadline:
                spin()

        wait_until(
            lambda:
                all(
                    p.get_subscription_count() > 0
                    for p in publishers
                )
                and frame_sub.get_publisher_count() > 0
                and raw_sub.get_publisher_count() > 0
                and base_sub.get_publisher_count() > 0
                and node.count_subscribers(
                    "/l3/rgbd_frame"
                ) >= 2
                and node.count_subscribers(
                    "/l3/localization_diagnostic"
                ) >= 2
                and node.count_subscribers("/tf") > 0
                and node.count_subscribers(
                    "/tf_static"
                ) > 0
        )

        print("T09_DDS_DISCOVERY_PASS")

        optical = make_transform(
            "camera_link",
            SOURCE,
            (0.0, 0.0, 0.0),
            (-0.5, 0.5, -0.5, 0.5),
            Time(sec=100),
        )

        def mount(sec):

            return make_transform(
                TARGET,
                "camera_link",
                (
                    0.3 + 0.2 * (sec - 100),
                    -0.1,
                    0.8,
                ),
                (0.0, 0.0, 0.0, 1.0),
                Time(sec=sec),
            )

        def send(sec, ns=0, fault=None):

            frame = make_frame(1)

            messages = (
                frame.rgb,
                frame.depth,
                frame.mask,
                frame.camera_info,
            )

            for msg in messages:
                msg.header.stamp.sec = sec
                msg.header.stamp.nanosec = ns

            if fault == "timestamp":
                frame.depth.header.stamp.nanosec += 1

            elif fault == "frame":
                frame.mask.header.frame_id = (
                    "wrong_frame"
                )

            # Different arrival order.

            for i in (2, 0, 3, 1):
                publishers[i].publish(messages[i])
                observe(0.03)

        def exchange(sec, ns=0, fault=None):

            target = (sec, ns)

            assert target not in expected_stamps

            expected_stamps.append(target)

            send(sec, ns, fault)

            def matching(items, is_frame=False):

                return [
                    m for m in items
                    if stamp(m.rgb if is_frame else m)
                    == target
                ]

            wait_until(
                lambda:
                    bool(matching(frames, True))
                    and bool(matching(raw))
                    and bool(matching(base))
            )

            frame = matching(frames, True)[0]
            a = matching(raw)[0]
            b = matching(base)[0]

            for m in (
                frame.rgb,
                frame.depth,
                frame.mask,
                frame.camera_info,
            ):
                assert stamp(m) == target

            assert stamp(a) == stamp(b) == target

            assert a.header.frame_id == SOURCE

            assert not a.publishable
            assert not b.publishable

            assert (
                a.valid_point_count
                == b.valid_point_count
            )

            print(
                f"STAMP={sec}.{ns:09d} "
                f"RAW={a.status} "
                f"BASE={b.status} "
                f"REASON={b.reason!r} "
                f"CENTROID={xyz(b).tolist()}"
            )

            return a, b

        def assert_converted(a, b, sec, ns=0):

            assert_normal(a)

            assert b.status == "DIAGNOSTIC_ONLY"
            assert b.has_diagnostic_centroid

            assert b.header.frame_id == TARGET

            assert stamp(b) == (sec, ns)

            np.testing.assert_allclose(
                xyz(b),
                reference(sec, ns),
                rtol=0,
                atol=1e-9,
            )

        def assert_tf_rejection(a, b):

            assert_normal(a)

            assert b.status == "TF_UNAVAILABLE"

            assert b.header.frame_id == SOURCE

            assert_no_centroid(b)

        print("\n=== A: TF READINESS ===")

        # Publish real /tf and /tf_static messages.
        # Confirm readiness via the full pipeline.

        for attempt in range(20):

            static.sendTransform(optical)

            dynamic.sendTransform([
                mount(100),
                mount(102),
            ])

            ns = 100_000_000 + attempt * 1_000_000

            a, b = exchange(100, ns)

            if b.has_diagnostic_centroid:

                assert_converted(a, b, 100, ns)

                break

            assert_tf_rejection(a, b)

        else:

            raise TimeoutError(
                "DYNAMIC_TF_READINESS_FAILED"
            )

        print("THREE_NODE_TF_READY_PASS")

        print("\n=== B: PAST EXTRAPOLATION ===")

        a, b = exchange(99)

        assert_tf_rejection(a, b)

        assert b.reason == "ExtrapolationException"

        print("PAST_TF_REJECTION_PASS")

        print("\n=== C: CAPTURE-TIME INTERPOLATION ===")

        a, b = exchange(101)

        assert_converted(a, b, 101)

        capture_xyz = xyz(b)

        print("CAPTURE_BASE_M=", capture_xyz)

        print("CAPTURE_TIME_INTERPOLATION_PASS")

        print("\n=== D: LATEST-TIME COMPARISON ===")

        a, b = exchange(102)

        assert_converted(a, b, 102)

        latest_xyz = xyz(b)

        delta = latest_xyz - capture_xyz

        error = float(np.linalg.norm(delta))

        np.testing.assert_allclose(
            delta,
            [0.2, 0.0, 0.0],
            rtol=0,
            atol=1e-9,
        )

        print("LATEST_BASE_M=", latest_xyz)
        print("TEMPORAL_POSITION_ERROR_M=", error)

        print("TEMPORAL_REFERENCE_PASS")

        print("\n=== E: FUTURE EXTRAPOLATION ===")

        a, b = exchange(103)

        assert_tf_rejection(a, b)

        assert b.reason == "ExtrapolationException"

        print("FUTURE_TF_REJECTION_PASS")

        print("\n=== F: TIMESTAMP MISMATCH ===")

        before = (
            len(frames),
            len(raw),
            len(base),
        )

        send(
            101,
            500_000_000,
            fault="timestamp",
        )

        observe(0.5)

        assert before == (
            len(frames),
            len(raw),
            len(base),
        )

        print("SYNC_MISMATCH_BLOCK_PASS")

        print("\n=== G: FRAME MISMATCH ===")

        a, b = exchange(
            101,
            600_000_000,
            fault="frame",
        )

        assert a.status == "INPUT_REJECTED"
        assert a.reason == "FRAME_ID_MISMATCH"

        assert b.status == a.status
        assert b.reason == a.reason

        assert_no_centroid(a)
        assert_no_centroid(b)

        print("FRAME_GATE_PROPAGATION_PASS")

        print("\n=== H: DYNAMIC TF RECOVERY ===")

        # Extend the available TF interval to 104 s.
        # Recover using new input, without restarting.

        for attempt in range(20):

            dynamic.sendTransform(mount(104))

            ns = 500_000_000 + attempt * 1_000_000

            a, b = exchange(103, ns)

            if b.has_diagnostic_centroid:

                assert_converted(a, b, 103, ns)

                print("RECOVERED_BASE_M=", xyz(b))

                break

            assert_tf_rejection(a, b)

        else:

            raise TimeoutError(
                "DYNAMIC_TF_RECOVERY_FAILED"
            )

        print("DYNAMIC_TF_RECOVERY_PASS")

        print("\n=== I: OUTPUT CONTRACT ===")

        observe(0.5)

        expected = Counter(expected_stamps)

        assert Counter(
            stamp(f.rgb) for f in frames
        ) == expected

        assert Counter(
            stamp(m) for m in raw
        ) == expected

        assert Counter(
            stamp(m) for m in base
        ) == expected

        assert all(
            not m.publishable
            for m in raw + base
        )

        print("SYNC_OUTPUT_COUNT=", len(frames))
        print("RAW_OUTPUT_COUNT=", len(raw))
        print("BASE_OUTPUT_COUNT=", len(base))

        print("TIMESTAMP_AND_OUTPUT_CONTRACT_PASS")

    finally:

        # Stop producer-side business nodes first.

        for name in reversed(list(processes)):

            p = processes[name]

            if p.poll() is None:

                p.terminate()

                try:
                    p.wait(timeout=5)

                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()

        for handle in handles:
            handle.close()

        node.destroy_node()

        for name, p in processes.items():

            print(f"\n=== {name} ===")

            print(
                (logs / f"{name}.log").read_text()
            )

            print(f"EXIT_CODE_{name}={p.returncode}")

    for name, p in processes.items():

        assert p.returncode == 0, name

        assert "Traceback" not in (
            logs / f"{name}.log"
        ).read_text()

    print("T09_THREE_NODE_SHUTDOWN_PASS")


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--transformer", choices=["py", "cpp"], default="py")
    args = parser.parse_args()

    print("TRANSFORMER_BACKEND=", args.transformer)

    rclpy.init(args=[])

    try:
        run_pipeline(args.transformer)
    finally:
        rclpy.try_shutdown()

    print("T09_ALL_SCENARIOS_PASS")
    print("EXP023_SPATIOTEMPORAL_PASS")


if __name__ == "__main__":
    main()
