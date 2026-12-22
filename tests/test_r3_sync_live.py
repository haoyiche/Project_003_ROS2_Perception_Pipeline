import argparse
import time

import rclpy
import message_filters

from sensor_msgs.msg import Image, CameraInfo

from test_r2_perception_live import make_frame


NAMES = ("rgb", "depth", "mask", "camera_info")
TYPES = (Image, Image, Image, CameraInfo)

QUEUE_SIZE = 2
SLOP = 0.020


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def run_case(case, queue_size=QUEUE_SIZE):

    node = rclpy.create_node(
        f"exp019_{case}"
    )

    try:

        received = [0, 0, 0, 0]

        results = {
            "EXACT": [],
            "APPROX": [],
        }

        publishers = []
        subscribers = []

        for i, (name, msg_type) in enumerate(
            zip(NAMES, TYPES)
        ):

            topic = f"/l3/sync_test/{case}/{name}"

            publishers.append(
                node.create_publisher(
                    msg_type, topic, 10
                )
            )

            sub = message_filters.Subscriber(
                node,
                msg_type,
                topic,
                qos_profile=10,
            )

            def on_arrival(msg, index):
                received[index] += 1

            sub.registerCallback(
                on_arrival, i
            )

            subscribers.append(sub)

        exact = message_filters.TimeSynchronizer(
            subscribers,
            queue_size=queue_size,
        )

        approx = (
            message_filters.ApproximateTimeSynchronizer(
                subscribers,
                queue_size=queue_size,
                slop=SLOP,
            )
        )

        def record(policy, *msgs):

            stamps = [
                stamp_ns(m) for m in msgs
            ]

            spread = max(stamps) - min(stamps)

            results[policy].append(stamps)

            print(
                f"{policy}_MATCH "
                f"STAMPS_NS={stamps} "
                f"SPREAD_MS={spread / 1e6:.3f}"
            )

        exact.registerCallback(
            lambda *msgs: record("EXACT", *msgs)
        )

        approx.registerCallback(
            lambda *msgs: record("APPROX", *msgs)
        )

        def wait_until(condition):

            deadline = time.monotonic() + 10

            while not condition():

                if time.monotonic() >= deadline:
                    raise TimeoutError("DDS_WAIT_TIMEOUT")

                rclpy.spin_once(
                    node, timeout_sec=0.05
                )

        wait_until(
            lambda: all(
                p.get_subscription_count() > 0
                for p in publishers
            )
        )

        print(f"\n=== CASE={case} ===")
        print("DDS_DISCOVERY_PASS")

        frame = make_frame(1)

        messages = (
            frame.rgb,
            frame.depth,
            frame.mask,
            frame.camera_info,
        )

        def send(index, offset_ms):

            msg = messages[index]

            msg.header.stamp.sec = 100
            msg.header.stamp.nanosec = (
                offset_ms * 1_000_000
            )

            before = received[index]

            publishers[index].publish(msg)

            wait_until(
                lambda: received[index] > before
            )

            print(
                f"DELIVERED {NAMES[index]} "
                f"OFFSET_MS={offset_ms}"
            )

        def summary(label):

            print(
                f"{label} "
                f"EXACT_COUNT={len(results['EXACT'])} "
                f"APPROX_COUNT={len(results['APPROX'])}"
            )

        if case == "baseline":

            # Identical stamps, different arrival order.
            for i in (2, 0, 3, 1):
                send(i, 100)

            assert len(results["EXACT"]) == 1
            assert len(results["APPROX"]) == 1

            summary("BASELINE")
            print("EXP019_BASELINE_PASS")

        elif case == "spread":

            for i, offset in enumerate(
                (100, 130, 115, 115)
            ):
                send(i, offset)

            summary("GROUP_A")

            for i, offset in enumerate(
                (300, 319, 310, 310)
            ):
                send(i, offset)

            summary("AFTER_GROUP_B")

        elif case == "queue":

            for offset in (100, 200, 300):
                send(0, offset)

            for i in (1, 2, 3):
                send(i, 100)

            summary("AFTER_DELAYED_FRAME")

            for i in (1, 2, 3):
                send(i, 300)

            summary("AFTER_RECOVERY")

        print("RECEIVED_COUNTS=", received)
        print("CASE_EXECUTION_COMPLETE")

    finally:

        node.destroy_node()


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--case",
        choices=["baseline", "control", "queue"],
        default="baseline",
    )

    parser.add_argument(
        "--queue-size",
        type=int,
        choices=[2, 3],
        default=2,
    )

    args = parser.parse_args()

    rclpy.init(args=[])

    try:

        if args.case == "baseline":
            run_case("baseline", args.queue_size)
        elif args.case == "queue":
            run_case("queue", args.queue_size)
        else:
            run_case("spread", args.queue_size)
            run_case("queue", args.queue_size)

    finally:

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
