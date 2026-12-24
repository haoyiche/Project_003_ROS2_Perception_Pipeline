"""EXP034: deterministic source-side omissions and DDS QoS faults."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from l3_interfaces.msg import RGBDFrame

NAMES = ("rgb", "depth", "mask", "camera_info")
TYPES = (Image, Image, Image, CameraInfo)
TIMEOUT_MS = 400


def run(node, server, drop_every=2):
    assert drop_every in (2, 3)
    health, frames = [], []
    health_sub = node.create_subscription(
        String, "/l3/stream_health", lambda m: health.append(json.loads(m.data)), 20)
    frame_sub = node.create_subscription(
        RGBDFrame, "/l3/rgbd_frame", frames.append, 20)
    pubs = {n: node.create_publisher(t, "/l3/"+n, 10)
            for n, t in zip(NAMES, TYPES)}
    seq = 0
    counts = dict.fromkeys(NAMES, 0)
    expected_stamps = []
    outcomes = {}

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert server.poll() is None, "SYNC_PROCESS_EXITED"
            rclpy.spin_once(node, timeout_sec=min(.02, max(0, end-time.monotonic())))

    def wait(cond, timeout=10):
        end = time.monotonic() + timeout
        while not cond():
            assert time.monotonic() < end, ("WAIT_TIMEOUT", health[-1:] )
            spin_for(.02)

    wait(lambda: all(p.get_subscription_count() == 1 for p in pubs.values())
         and health_sub.get_publisher_count() == 1 and frame_sub.get_publisher_count() == 1)
    # No /clock publisher: use_sim_time=true in the server, but steady watchdog runs.
    wait(lambda: health and health[-1]["state"] == "INPUT_TIMEOUT")
    assert set(health[-1]["missing_inputs"]) == set(NAMES)
    assert health[-1]["input_counts"] == counts and health[-1]["sync_count"] == 0
    print("T13_STARTUP_STEADY_WATCHDOG_PASS", flush=True)

    def phase(label, expected_state, missing=(), mode="normal"):
        nonlocal seq
        before = len(health)
        for i in range(14):
            seq += 1
            ns = seq*10
            for name, typ in zip(NAMES, TYPES):
                if mode == "silence" or (name == "mask" and
                        (mode == "omit" or (mode == "one" and i == 5)
                         or (mode == "periodic" and (i + 1) % drop_every == 0))):
                    continue
                msg = typ()
                msg.header.frame_id = "camera_optical_frame"
                msg.header.stamp.sec = 100
                msg.header.stamp.nanosec = ns + int(mode == "skew" and name == "depth")
                pubs[name].publish(msg)
                if not (mode == "qos" and name == "mask"):
                    counts[name] += 1
            if (mode == "normal" or (mode == "one" and i != 5)
                    or (mode == "periodic" and (i + 1) % drop_every != 0)):
                expected_stamps.append(ns)
            spin_for(.08)
        # Last snapshot must be newly published and reflect all sent messages.
        def ready():
            return (len(health)>before and health[-1]["input_counts"] == counts
                    and health[-1]["sync_count"] == len(expected_stamps)
                    and len(frames) == len(expected_stamps)
                    and health[-1]["state"] == expected_state
                    and set(health[-1]["missing_inputs"]) == set(missing))
        wait(ready, timeout=1.0)
        assert [f.rgb.header.stamp.nanosec for f in frames] == expected_stamps
        for f in frames:
            assert all(x.header.stamp == f.rgb.header.stamp for x in (f.depth,f.mask,f.camera_info))
        outcomes[label] = health[-1]["state"]
        print(label, json.dumps(health[-1],sort_keys=True), flush=True)

    phase("BASELINE", "HEALTHY")
    phase("DROP_ONE_MASK", "HEALTHY", mode="one")
    phase("MASK_OMISSION", "INPUT_TIMEOUT", ("mask",), "omit")
    phase("RECOVER_MASK", "HEALTHY")
    phase("ALL_INPUTS_STOP", "INPUT_TIMEOUT", NAMES, "silence")
    phase("RECOVER_ALL", "HEALTHY")

    node.destroy_publisher(pubs["mask"])
    pubs["mask"] = node.create_publisher(Image, "/l3/mask", QoSProfile(
        depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    def mask_qos_is(policy):
        pubinfo = node.get_publishers_info_by_topic("/l3/mask")
        subinfo = node.get_subscriptions_info_by_topic("/l3/mask")
        return (len(pubinfo)==1 and len(subinfo)==1
                and pubinfo[0].qos_profile.reliability == policy
                and subinfo[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE)
    wait(lambda: mask_qos_is(ReliabilityPolicy.BEST_EFFORT))
    print("T13_GRAPH_QOS_BEST_EFFORT_TO_RELIABLE_CONFIRMED", flush=True)
    phase("QOS_INCOMPATIBLE_MASK", "INPUT_TIMEOUT", ("mask",), "qos")
    node.destroy_publisher(pubs["mask"])
    pubs["mask"] = node.create_publisher(Image, "/l3/mask", 10)
    wait(lambda: mask_qos_is(ReliabilityPolicy.RELIABLE)
         and pubs["mask"].get_subscription_count() == 1)
    phase("RECOVER_QOS", "HEALTHY")
    phase("STAMP_SKEW_1NS", "SYNC_TIMEOUT", mode="skew")
    phase("RECOVER_SYNC", "HEALTHY")
    before_periodic = len(frames)
    phase("PERIODIC_MASK_OMISSION", "HEALTHY", mode="periodic")
    delta = len(frames) - before_periodic
    assert delta == 14 - 14 // drop_every
    print(f"T13_PERIODIC_DROP_RESULT={drop_every} {delta} {outcomes['PERIODIC_MASK_OMISSION']}", flush=True)
    print("T13_PERIODIC_DROP_PASS", flush=True)
    # Raw callback counts and exact emitted frame stamps are independently checked.
    print("T13_EXPECTED_SYNC_COUNT=", len(expected_stamps), sep="", flush=True)
    print("T13_ACTUAL_SYNC_COUNT=", len(frames), sep="", flush=True)
    print("T13_OBSERVED_STATES=" + " ".join(outcomes[k] for k in (
        "DROP_ONE_MASK", "MASK_OMISSION", "STAMP_SKEW_1NS")), flush=True)
    print("T13_ALL_SCENARIOS_PASS", flush=True)


def main():
    log_path = Path(sys.argv[1])
    executable = Path(get_package_prefix("l3_perception_py")) / "lib/l3_perception_py/rgbd_synchronizer"
    with log_path.open("w") as log:
        server = subprocess.Popen([str(executable), "--ros-args", "-p", "use_sim_time:=true",
                                   "-p", f"watchdog_timeout_ms:={TIMEOUT_MS}"],
                                  stdout=log, stderr=subprocess.STDOUT)
        node = None
        try:
            rclpy.init(args=[])
            node = rclpy.create_node("t13_stream_driver")
            run(node, server, int(sys.argv[2]) if len(sys.argv) > 2 else 2)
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
    text = log_path.read_text()
    print(text)
    assert server.returncode == 0, server.returncode
    assert "Traceback (most recent call last)" not in text
    print("T13_SHUTDOWN_PASS", flush=True)


if __name__ == "__main__":
    main()
