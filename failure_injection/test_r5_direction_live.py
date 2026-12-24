"""Real DDS direction fault injection; no physical robot commands."""
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from tf2_ros import TransformBroadcaster
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from test_r3_static_tf import make_transform
from test_r4_cpp_parity_live import make_input, xyz, INPUT, OUTPUT


def run(evidence, unguarded, guarded):
    node = rclpy.create_node('t14_direction_driver')
    processes, handles = {}, []
    good = Path(get_package_prefix('l3_perception_cpp')) / 'lib/l3_perception_cpp/coordinate_transformer_cpp'
    paths = {'good': good, 'reverse_unguarded': unguarded, 'reverse_guarded': guarded}
    received = {key: [] for key in paths}
    subscriptions = []
    try:
        for key, path in paths.items():
            log = (evidence / (key + '.log')).open('w')
            handles.append(log)
            processes[key] = subprocess.Popen([
                str(path), '--ros-args', '-r', f'__node:=t14_{key}',
                '-r', f'{OUTPUT}:={OUTPUT}_{key}',
            ], stdout=log, stderr=subprocess.STDOUT)
        pub = node.create_publisher(type(make_input(100)), INPUT, 5)
        for key in paths:
            subscriptions.append(node.create_subscription(
                type(make_input(100)), f'{OUTPUT}_{key}', received[key].append, 5))
        broadcaster = TransformBroadcaster(node)

        def check_alive():
            for key, proc in processes.items():
                assert proc.poll() is None, f'NODE_EXITED {key}: {proc.returncode}'

        def wait(condition, timeout=15):
            deadline = time.monotonic() + timeout
            while not condition():
                check_alive()
                if time.monotonic() >= deadline:
                    raise TimeoutError('T14_DDS_TIMEOUT')
                rclpy.spin_once(node, timeout_sec=0.05)

        wait(lambda: pub.get_subscription_count() == 3
             and all(s.get_publisher_count() == 1 for s in subscriptions)
             and node.count_subscribers('/tf') >= 3)
        print('T14_DDS_DISCOVERY_PASS', flush=True)
        s = math.sqrt(0.5)
        # Direct synthetic optical->base transform, not a physical optical mount.
        # At 102, deliberately publish inverse values under the original labels.
        broadcaster.sendTransform([
            make_transform('base_link', 'camera_optical_frame', (1.,0.,0.), (0.,0.,s,s), Time(sec=100)),
            make_transform('base_link', 'camera_optical_frame', (0.,1.,0.), (0.,0.,-s,s), Time(sec=102)),
            make_transform('base_link', 'camera_optical_frame', (1.,0.,0.), (0.,0.,s,s), Time(sec=104)),
        ])
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            check_alive()
            rclpy.spin_once(node, timeout_sec=0.05)

        def exchange(sec):
            msg = make_input(sec)
            msg.diagnostic_centroid_m.x = 1.
            msg.diagnostic_centroid_m.y = 2.
            msg.diagnostic_centroid_m.z = 3.
            for values in received.values():
                values.clear()
            pub.publish(msg)
            wait(lambda: all(any(m.header.stamp == msg.header.stamp for m in values)
                             for values in received.values()))
            # Allow already queued duplicate responses to become observable.
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline:
                check_alive()
                rclpy.spin_once(node, timeout_sec=0.02)
            result = {}
            for key, values in received.items():
                assert len(values) == 1, (key, len(values))
                m = values[0]
                assert m.header.stamp == msg.header.stamp
                assert m.valid_point_count == msg.valid_point_count
                assert not m.publishable
                result[key] = m
                print(f'SEC={sec} NODE={key} STATUS={m.status} REASON={m.reason!r} FRAME={m.header.frame_id} XYZ={xyz(m).tolist()} PUBLISHABLE={m.publishable}', flush=True)
            return result

        def valid(m, expected):
            assert m.status == 'DIAGNOSTIC_ONLY' and m.reason == ''
            assert m.has_diagnostic_centroid and m.header.frame_id == 'base_link'
            np.testing.assert_allclose(xyz(m), expected, rtol=0, atol=1e-9)

        def rejected(m):
            assert m.status == 'TF_PROCESSING_ERROR'
            assert m.reason == 'TF_DIRECTION_MISMATCH'
            assert m.header.frame_id == 'camera_optical_frame'
            assert not m.has_diagnostic_centroid and np.isnan(xyz(m)).all()

        # Independent analytic reference: Rz90(x,y,z)+t=(1-y,x,z).
        # Inverse values applied to the same source coordinates: (y,1-x,z).
        forward = np.array([-1., 1., 3.])
        reverse = np.array([2., 0., 3.])
        a = exchange(100)
        valid(a['good'], forward)
        valid(a['reverse_unguarded'], reverse)
        rejected(a['reverse_guarded'])
        error = float(np.linalg.norm(xyz(a['reverse_unguarded']) - forward))
        assert abs(error - math.sqrt(10)) < 1e-9
        print(f'REVERSE_POSITION_ERROR_M={error:.12f}')
        print('T14_SILENT_REVERSE_DETECTED_BY_REFERENCE_PASS')
        print('T14_RUNTIME_DIRECTION_GUARD_PASS')
        b = exchange(102)
        valid(b['good'], reverse)
        # Double error can accidentally mask the numeric fault.
        valid(b['reverse_unguarded'], forward)
        rejected(b['reverse_guarded'])
        assert not np.allclose(xyz(b['good']), forward, rtol=0, atol=1e-9)
        print('T14_MISLABELED_TF_LIMIT_CONFIRMED')
        c = exchange(104)
        valid(c['good'], forward)
        valid(c['reverse_unguarded'], reverse)
        rejected(c['reverse_guarded'])
        print('T14_RECOVERY_PASS')
        print('T14_FORWARD_AND_REVERSE=' + ' '.join(map(str, [*xyz(a['good']), *xyz(a['reverse_unguarded'])])))
    finally:
        for proc in processes.values():
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        for handle in handles:
            handle.close()
        node.destroy_node()
        for key, proc in processes.items():
            print(f'EXIT_CODE_{key}={proc.returncode}')
            print((evidence / (key + '.log')).read_text())
    assert len(processes) == 3 and all(proc.returncode == 0 for proc in processes.values())
    print('T14_SHUTDOWN_PASS')
    print('T14_ALL_SCENARIOS_PASS')


if __name__ == '__main__':
    rclpy.init(args=[])
    try:
        run(Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]))
    finally:
        rclpy.try_shutdown()
