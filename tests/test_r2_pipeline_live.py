import argparse
import json
import math
import subprocess
import tempfile
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix


def read_samples(path):

    samples = []

    for line in path.read_text().splitlines():

        marker = "MONITOR_SAMPLE "

        if marker not in line:
            continue

        try:
            samples.append(
                json.loads(line.split(marker, 1)[1])
            )
        except json.JSONDecodeError:
            # A log line may still be being written.
            continue

    return samples


def verify(samples, fault_every_n):

    assert samples

    normal = 0
    rejected = 0
    recovered = False
    stamps = set()

    for s in samples:

        assert s["contract_ok"]
        assert s["violations"] == 0
        assert not s["publishable"]

        assert s["frame_id"] == "camera_optical_frame"

        stamp = tuple(s["stamp"])

        assert stamp not in stamps
        stamps.add(stamp)

        if s["status"] == "DIAGNOSTIC_ONLY":

            assert s["points"] == 8
            assert s["reason"] == ""

            xyz = s["centroid_m"]

            assert xyz is not None
            assert len(xyz) == 3

            for actual, expected in zip(
                xyz, (0.000625, 0.000625, 1.0)
            ):
                assert math.isclose(
                    actual, expected,
                    rel_tol=0,
                    abs_tol=1e-9,
                )

            normal += 1

            if rejected:
                recovered = True

        elif s["status"] == "INPUT_REJECTED":

            assert fault_every_n > 0
            assert s["reason"] == "TIMESTAMP_MISMATCH"
            assert s["centroid_m"] is None

            rejected += 1

        else:
            raise AssertionError(
                f"Unexpected status: {s['status']}"
            )

    return normal, rejected, recovered


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--fault-every-n",
        type=int,
        choices=[0, 3],
        default=0,
    )

    args = parser.parse_args()

    root = Path(
        get_package_prefix("l3_perception_py")
    ) / "lib/l3_perception_py"

    logs = Path(
        tempfile.mkdtemp(prefix="ai_lab_t06_")
    )

    processes = {}
    handles = []

    print("LOG_DIR=", logs, flush=True)

    def start(name, extra=()):

        handle = (logs / f"{name}.log").open("w")
        handles.append(handle)

        processes[name] = subprocess.Popen(
            [str(root / name), *extra],
            stdout=handle,
            stderr=subprocess.STDOUT,
        )

    def check_alive():

        for name, process in processes.items():

            if process.poll() is not None:
                raise RuntimeError(
                    f"NODE_EXITED: {name}"
                )

    def wait_for(predicate, timeout=20):

        deadline = time.monotonic() + timeout

        while not predicate():

            check_alive()

            if time.monotonic() >= deadline:
                raise TimeoutError("PIPELINE_TIMEOUT")

            time.sleep(0.1)

    monitor_log = logs / "diagnostic_monitor.log"

    def ready(name, marker):
        return marker in (
            logs / f"{name}.log"
        ).read_text()

    def enough_samples():

        samples = read_samples(monitor_log)

        if not samples:
            return False

        normal, rejected, recovered = verify(
            samples, args.fault_every_n
        )

        if args.fault_every_n == 0:
            return normal >= 6 and rejected == 0

        return (
            normal >= 6
            and rejected >= 2
            and recovered
        )

    try:

        start("diagnostic_monitor")
        start("perception_node")

        wait_for(
            lambda:
                ready(
                    "diagnostic_monitor",
                    "DIAGNOSTIC_MONITOR_READY",
                )
                and ready(
                    "perception_node",
                    "PERCEPTION_NODE_READY",
                )
        )

        start(
            "rgbd_source",
            [
                "--ros-args",
                "-p", "rate_hz:=5.0",
                "-p",
                f"fault_every_n:={args.fault_every_n}",
            ],
        )

        wait_for(enough_samples)

        print("PIPELINE_FUNCTIONAL_PASS")

    finally:

        # Stop the producer first.
        for name in (
            "rgbd_source",
            "perception_node",
            "diagnostic_monitor",
        ):
            process = processes.get(name)

            if process is None:
                continue

            if process.poll() is None:
                process.terminate()

                try:
                    process.wait(timeout=5)

                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

        for handle in handles:
            handle.close()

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

    samples = read_samples(monitor_log)

    normal, rejected, recovered = verify(
        samples, args.fault_every_n
    )

    print(f"NORMAL_COUNT={normal}")
    print(f"REJECTED_COUNT={rejected}")
    print(f"RECOVERY_OBSERVED={recovered}")

    print("OUTPUT_CONTRACT_PASS")
    print("THREE_NODE_SHUTDOWN_PASS")
    print("T06_PIPELINE_PASS")


if __name__ == "__main__":
    main()
