"""T12: real perception callback with controlled ROS time and DDS topics."""
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic
from l3_perception_py.perception_node import PerceptionNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from test_r2_perception_live import make_frame, assert_normal, assert_no_centroid

NS = 1_000_000_000
MS = 1_000_000


def main():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true',
                     '-p', 'max_data_age_ms:=250',
                     '-p', 'future_tolerance_ms:=20'])
    server = driver = None
    executor = SingleThreadedExecutor()
    try:
        server = PerceptionNode()
        driver = rclpy.create_node('t12_freshness_driver', use_global_arguments=False)
        executor.add_node(server)
        executor.add_node(driver)
        assert server.max_data_age_ms == 250
        assert server.future_tolerance_ms == 20
        assert server.get_parameter('use_sim_time').value is True
        calls = []
        original = server.localizer

        def counted_localizer(*args, **kwargs):
            calls.append(1)
            return original(*args, **kwargs)

        server.localizer = counted_localizer
        received = []
        pub = driver.create_publisher(RGBDFrame, '/l3/rgbd_frame', 5)
        sub = driver.create_subscription(LocalizationDiagnostic,
            '/l3/localization_diagnostic', received.append, 5)
        clock_pub = driver.create_publisher(Clock, '/clock', 10)

        def wait_until(condition, timeout=10):
            deadline = time.monotonic() + timeout
            while not condition():
                if time.monotonic() >= deadline:
                    raise TimeoutError('T12_WAIT_TIMEOUT')
                executor.spin_once(timeout_sec=0.05)

        wait_until(lambda: pub.get_subscription_count() == 1
                   and sub.get_publisher_count() == 1
                   and clock_pub.get_subscription_count() >= 1)
        print('T12_DDS_DISCOVERY_PASS')

        def set_clock(now_ns):
            clock = Clock()
            clock.clock.sec, clock.clock.nanosec = divmod(now_ns, NS)
            deadline = time.monotonic() + 10
            while server.get_clock().now().nanoseconds != now_ns:
                if time.monotonic() >= deadline:
                    raise TimeoutError('T12_CLOCK_TIMEOUT')
                clock_pub.publish(clock)
                executor.spin_once(timeout_sec=0.05)
            print(f'CLOCK_NS={now_ns}')

        def exchange(name, capture_ns, reason=None, corrupt_encoding=False,
                     mismatch=False, stamp_override=None):
            msg = make_frame(1)
            stamp = divmod(capture_ns, NS) if stamp_override is None else stamp_override
            for part in (msg.rgb, msg.depth, msg.mask, msg.camera_info):
                part.header.stamp.sec, part.header.stamp.nanosec = stamp
            if corrupt_encoding:
                msg.rgb.encoding = 'invalid_encoding_for_stale_test'
            if mismatch:
                msg.depth.header.stamp.nanosec += 1
            before = len(calls)
            received.clear()
            pub.publish(msg)
            wait_until(lambda: bool(received))
            result = received[0]
            assert result.header.stamp == msg.rgb.header.stamp, name
            assert result.header.frame_id == msg.rgb.header.frame_id, name
            assert not result.publishable, name
            if reason is None:
                assert_normal(result)
                assert len(calls) == before + 1, name
            else:
                assert result.status == 'INPUT_REJECTED', (name, result.status)
                assert result.reason == reason, (name, result.reason, reason)
                assert result.valid_point_count == 0, name
                assert_no_centroid(result)
                assert len(calls) == before, ('REJECTED_INPUT_REACHED_LOCALIZER', name)
            print(f'{name}: STATUS={result.status} REASON={result.reason!r} '
                  f'AGE_NS={server.get_clock().now().nanoseconds - capture_ns} '
                  f'LOCALIZER_CALL_DELTA={len(calls)-before}')

        # No /clock message yet: ROS time must be uninitialized.
        assert server.get_clock().now().nanoseconds == 0
        exchange('CLOCK_NOT_READY', 10*NS, 'CLOCK_NOT_READY')
        now = 1000 * NS
        set_clock(now)
        exchange('NORMAL_50MS', now - 50*MS)
        exchange('NORMAL_200MS', now - 200*MS)
        exchange('AGE_BOUNDARY_250MS', now - 250*MS)
        exchange('STALE_BOUNDARY_PLUS_1NS', now - 250*MS - 1, 'STALE_DATA')
        exchange('STALE_400MS', now - 400*MS, 'STALE_DATA')
        exchange('STALE_BEFORE_DECODE', now - 401*MS, 'STALE_DATA', corrupt_encoding=True)
        exchange('FUTURE_BOUNDARY_20MS', now + 20*MS)
        exchange('FUTURE_BOUNDARY_PLUS_1NS', now + 20*MS + 1, 'FUTURE_TIMESTAMP')
        exchange('FUTURE_100MS', now + 100*MS, 'FUTURE_TIMESTAMP')
        exchange('ZERO_CAPTURE_STAMP', 0, 'INVALID_CAPTURE_TIMESTAMP')
        exchange('INVALID_NANOSEC', 999*NS+NS, 'INVALID_CAPTURE_TIMESTAMP', stamp_override=(999,NS))
        exchange('HEADER_MISMATCH_PRECEDENCE', now - 402*MS, 'TIMESTAMP_MISMATCH', mismatch=True)
        now += NS
        set_clock(now)
        exchange('REPLAY_PREVIOUSLY_VALID_FRAME', 999950000000, 'STALE_DATA')
        exchange('RECOVERY_50MS', now - 50*MS)
        assert len(calls) == 5, len(calls)
        print('T12_LOCALIZER_CALL_COUNT=5')
        print('T12_SCENARIO_COUNT=15')
        print('T12_FRESHNESS_ALL_SCENARIOS_PASS')
    finally:
        for node in (driver, server):
            if node is not None:
                executor.remove_node(node)
                node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
