import math
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy

from cv_bridge import CvBridge
from ament_index_python.packages import get_package_prefix

from l3_interfaces.msg import (
    RGBDFrame,
    LocalizationDiagnostic,
)


def make_frame(seq, encoding="16UC1",
               candidates=None, empty=False):

    bridge = CvBridge()

    size = 3 if candidates is None else 23

    rgb = np.zeros(
        (size, size, 3), dtype=np.uint8
    )

    depth = np.full(
        (size, size), 1000, dtype=np.uint16
    )

    mask = np.full(
        (size, size), 255, dtype=np.uint8
    )

    if candidates is None:
        depth[0, 0] = 0
    else:
        mask.fill(0)
        mask.flat[:candidates] = 255

    if empty:
        depth.fill(0)

    if encoding == "32FC1":
        depth = depth.astype(np.float32) / 1000
        depth[depth == 0] = np.nan

    msg = RGBDFrame()

    msg.rgb = bridge.cv2_to_imgmsg(rgb, "rgb8")
    msg.depth = bridge.cv2_to_imgmsg(depth, encoding)
    msg.mask = bridge.cv2_to_imgmsg(mask, "mono8")

    info = msg.camera_info

    info.height = size
    info.width = size

    info.k = [
        200.0, 0.0, 1.0,
        0.0, 200.0, 1.0,
        0.0, 0.0, 1.0,
    ]

    for item in (
        msg.rgb, msg.depth, msg.mask, info
    ):
        item.header.frame_id = "camera_optical_frame"
        item.header.stamp.sec = 100
        item.header.stamp.nanosec = seq

    return msg


def assert_no_centroid(result):

    assert not result.has_diagnostic_centroid

    p = result.diagnostic_centroid_m

    assert all(
        math.isnan(v)
        for v in (p.x, p.y, p.z)
    )

    assert not result.publishable


def assert_normal(result):

    assert result.status == "DIAGNOSTIC_ONLY"
    assert result.valid_point_count == 8
    assert result.has_diagnostic_centroid
    assert not result.publishable

    p = result.diagnostic_centroid_m

    np.testing.assert_allclose(
        [p.x, p.y, p.z],
        [0.000625, 0.000625, 1.0],
        rtol=0,
        atol=1e-9,
    )


def run_tests(node, server):

    received = []

    publisher = node.create_publisher(
        RGBDFrame, "/l3/rgbd_frame", 5
    )

    subscription = node.create_subscription(
        LocalizationDiagnostic,
        "/l3/localization_diagnostic",
        received.append,
        5,
    )

    def wait_until(condition, timeout=15):

        deadline = time.monotonic() + timeout

        while not condition():

            if server.poll() is not None:
                raise RuntimeError(
                    "PERCEPTION_SERVER_EXITED"
                )

            if time.monotonic() >= deadline:
                raise TimeoutError(
                    "ROS2_WAIT_TIMEOUT"
                )

            rclpy.spin_once(
                node, timeout_sec=0.1
            )

    wait_until(
        lambda:
            publisher.get_subscription_count() > 0
            and subscription.get_publisher_count() > 0
    )

    print("DDS_DISCOVERY_PASS")

    def exchange(msg):

        received.clear()

        publisher.publish(msg)

        expected_stamp = msg.rgb.header.stamp

        def matching_results():
            return [
                result for result in received
                if result.header.stamp == expected_stamp
            ]

        wait_until(
            lambda: bool(matching_results())
        )

        result = matching_results()[0]

        assert result.header.frame_id == (
            msg.rgb.header.frame_id
        )

        assert not result.publishable

        p = result.diagnostic_centroid_m

        print(
            f"STATUS={result.status} "
            f"REASON={result.reason!r} "
            f"POINTS={result.valid_point_count} "
            f"CENTROID=({p.x}, {p.y}, {p.z}) "
            f"PUBLISHABLE={result.publishable}"
        )

        return result

    print("\n=== T05-A: NORMAL INPUT ===")

    result = exchange(make_frame(1))

    assert_normal(result)

    print("PASS_T05_A")

    print("\n=== T05-B: TIMESTAMP MISMATCH ===")

    msg = make_frame(2)
    msg.depth.header.stamp.nanosec += 1

    result = exchange(msg)

    assert result.status == "INPUT_REJECTED"
    assert result.reason == "TIMESTAMP_MISMATCH"

    assert_no_centroid(result)

    print("PASS_T05_B")

    print("\n=== T05-C: NO VALID DEPTH ===")

    result = exchange(
        make_frame(3, empty=True)
    )

    assert result.status == "NO_VALID_DEPTH"
    assert result.valid_point_count == 0

    assert_no_centroid(result)

    print("PASS_T05_C")

    print("\n=== T05-D: 513 POINTS ===")

    result = exchange(
        make_frame(4, candidates=513)
    )

    assert result.status == "INPUT_REJECTED"
    assert result.reason == "POINT_BUDGET_EXCEEDED"

    assert_no_centroid(result)

    print("PASS_T05_D")

    print("\n=== T05-E: 512 POINTS ===")

    result = exchange(
        make_frame(5, candidates=512)
    )

    # Within compute budget, but the dense cluster
    # violates the original Level 2 geometry gates.

    assert result.status == "GEOMETRY_GATE_REJECTED"
    assert result.valid_point_count == 512

    assert_no_centroid(result)

    print("PASS_T05_E")

    print("\n=== T05-F: RECOVERY ===")

    result = exchange(
        make_frame(6, encoding="32FC1")
    )

    assert_normal(result)

    assert server.poll() is None

    print("PASS_T05_F")

    print("\nT05_FUNCTIONAL_SCENARIOS_PASS")


def main():

    prefix = Path(
        get_package_prefix("l3_perception_py")
    )

    executable = (
        prefix / "lib/l3_perception_py/perception_node"
    )

    log_dir = Path(
        tempfile.mkdtemp(prefix="ai_lab_t05_")
    )

    log_path = log_dir / "perception.log"

    print("LOG_DIR=", log_dir, flush=True)

    with log_path.open("w") as log:

        server = subprocess.Popen(
            [str(executable)],
            stdout=log,
            stderr=subprocess.STDOUT,
        )

        node = None

        try:
            rclpy.init()

            node = rclpy.create_node(
                "t05_perception_test"
            )

            run_tests(node, server)

        finally:
            if node is not None:
                node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()

            if server.poll() is None:
                server.terminate()

                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()

            log.flush()

            print("\n=== PERCEPTION SERVER LOG ===")

            server_output = log_path.read_text()
            print(server_output)

        print(f"SERVER_EXIT_CODE={server.returncode}")

        if server.returncode != 0:
            raise RuntimeError("SERVER_SHUTDOWN_FAILED")

        if "Traceback (most recent call last)" in server_output:
            raise RuntimeError("SERVER_TRACEBACK_DETECTED")

        print("GRACEFUL_SHUTDOWN_PASS")
        print("T05_ALL_SCENARIOS_PASS")


if __name__ == "__main__":
    main()
