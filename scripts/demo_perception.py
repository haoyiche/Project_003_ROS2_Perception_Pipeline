#!/usr/bin/env python3
"""Diagnostic-only live demo and finite rosbag2 regression entrypoint."""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))


class StopRequested(Exception):
    pass


def live(args, ev):
    import numpy as np
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from ament_index_python.packages import get_package_share_directory
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from visualization_msgs.msg import Marker
    from l3_interfaces.msg import LocalizationDiagnostic
    from tf2_ros import Buffer, TransformListener
    from test_r2_perception_live import make_frame

    stop = None
    children = []
    node = None
    initialized = False
    cleaned = []
    def request_stop(sig, _frame):
        nonlocal stop
        if stop is None:
            stop = signal.Signals(sig).name
    old = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    launch = gui = None
    reason = 'FINITE_COMPLETE'
    def start(name, cmd):
        path = ev / (name + '.log')
        with path.open('w') as log:
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        children.append((name, p, path))
        print(f'DEMO_CHILD {name} pid={p.pid}', flush=True)
        return p
    def check():
        if stop:
            raise StopRequested(stop)
        if launch is not None and launch.poll() is not None:
            raise RuntimeError(f'UNEXPECTED_LAUNCH_EXIT={launch.returncode}')
        if gui is not None and gui.poll() is not None:
            if gui.returncode == 0:
                raise StopRequested('RVIZ_WINDOW_CLOSED')
            raise RuntimeError(f'UNEXPECTED_RVIZ_EXIT={gui.returncode}')
    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            check()
            rclpy.spin_once(node, timeout_sec=min(.02, max(0., end-time.monotonic())))
        check()
    def wait(cond, timeout=15):
        end = time.monotonic() + timeout
        while not cond():
            check()
            if time.monotonic() >= end:
                raise TimeoutError('DEMO_READINESS_OR_DATA_TIMEOUT')
            spin(.02)
        check()
    def stamp(m):
        return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = rclpy.create_node('l3_delivery_demo')
        names = ('rgb', 'depth', 'mask', 'camera_info')
        pubs = [node.create_publisher(t, '/l3/'+n, 10) for t,n in zip((Image,Image,Image,CameraInfo),names)]
        cloud, markers, base = (deque(maxlen=64) for _ in range(3))
        def make_callback(queue):
            # rclpy inspects the callback signature; expose exactly one argument.
            def on_message(msg):
                queue.append(msg)
            return on_message

        subs = [node.create_subscription(t, topic, make_callback(seq), 20) for t,topic,seq in [
            (PointCloud2, '/l3/candidate_cloud', cloud),
            (Marker, '/l3/diagnostic_marker', markers),
            (LocalizationDiagnostic, '/l3/localization_diagnostic_base', base)]]
        buffer = Buffer()
        listener = TransformListener(buffer, node, spin_thread=False)
        launch = start('launch', ['ros2','launch','l3_perception_py','pipeline.launch.py',
                                  'demo_tf:=true','visualize:=true','max_data_age_ms:=1000','use_sim_time:=false'])
        wait(lambda: all(p.get_subscription_count()==1 for p in pubs)
             and all(s.get_publisher_count()==1 for s in subs)
             and buffer.can_transform('base_link','camera_optical_frame',Time()))
        if args.gui:
            import yaml
            if not shutil.which('rviz2') or not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
                raise RuntimeError('RVIZ2_OR_DISPLAY_UNAVAILABLE')
            src = Path(get_package_share_directory('l3_perception_py'))/'config'/'diagnostic.rviz'
            cfg = yaml.safe_load(src.read_text())
            view = cfg['Visualization Manager']['Views']['Current']
            view['Distance'] = .5
            view['Focal Point'] = {'X':1.3,'Y':-.1,'Z':.8}
            config = ev/'diagnostic.rviz'
            config.write_text(yaml.safe_dump(cfg,sort_keys=False))
            gui = start('rviz',['rviz2','-d',str(config)])
            wait(lambda: all(any('rviz' in s.node_name.lower() for s in node.get_subscriptions_info_by_topic(t))
                             for t in ('/l3/candidate_cloud','/l3/diagnostic_marker')))
        print('DEMO_READY',flush=True)
        cycle = 0
        while args.cycles == 0 or cycle < args.cycles:
            for label, seconds, age in [('NORMAL',args.normal_seconds,0),('STALE',args.stale_seconds,2000),('RECOVERY',args.normal_seconds,0)]:
                print('GUI_PHASE='+label,flush=True)
                end = time.monotonic()+seconds
                count = 0
                while count == 0 or time.monotonic()<end:
                    check()
                    cloud.clear(); markers.clear(); base.clear()
                    m = make_frame(1)
                    ns = time.time_ns()-age*10**6
                    for n,pub in zip(names,pubs):
                        item = getattr(m,n)
                        item.header.stamp.sec,item.header.stamp.nanosec = divmod(ns,10**9)
                        pub.publish(item)
                    wait(lambda: any(stamp(b)==ns for b in base) and
                         (any(c.width==0 for c in cloud) and any(k.action==Marker.DELETE for k in markers) if age else
                          any(c.width==8 and stamp(c)==ns for c in cloud) and any(k.action==Marker.ADD and stamp(k)==ns for k in markers)),timeout=5)
                    b = next(x for x in base if stamp(x)==ns)
                    assert not b.publishable
                    if age:
                        assert (b.status,b.reason,b.has_diagnostic_centroid)==('INPUT_REJECTED','STALE_DATA',False),b
                    else:
                        assert (b.status,b.header.frame_id,b.has_diagnostic_centroid)==('DIAGNOSTIC_ONLY','base_link',True),b
                        p=b.diagnostic_centroid_m
                        np.testing.assert_allclose([p.x,p.y,p.z],[1.3,-.100625,.799375],rtol=0,atol=1e-9)
                    count += 1
                    spin(.2)
                print(f'DEMO_PHASE_PASS {label} frames={count}',flush=True)
            cycle += 1
        print(f'DEMO_FINITE_PASS cycles={cycle}',flush=True)
    except StopRequested as exc:
        reason = str(exc)
        print('DEMO_STOP_REQUEST='+reason,flush=True)
    finally:
        # The parent owns terminal signals. Child sessions do not receive the
        # terminal's Ctrl-C, and repeated signals cannot interrupt wait().
        try:
            for name,p,path in reversed(children):
                requested = p.poll() is None
                escalated = False
                if requested:
                    try: p.send_signal(signal.SIGINT)
                    except ProcessLookupError: pass
                    try: p.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        escalated = True
                        try: os.killpg(p.pid,signal.SIGTERM)
                        except ProcessLookupError: pass
                        try: p.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            try: os.killpg(p.pid,signal.SIGKILL)
                            except ProcessLookupError: pass
                            p.wait(timeout=5)
                rc = p.returncode
                row = dict(name=name,pid=p.pid,rc=rc,requested=requested,escalated=escalated)
                cleaned.append(row)
                print('DEMO_CHILD_EXIT '+json.dumps(row,sort_keys=True),flush=True)
            (ev/'shutdown.json').write_text(json.dumps({'reason':reason,'children':cleaned},indent=2)+'\n')
        finally:
            try:
                if node is not None: node.destroy_node()
                if initialized: rclpy.try_shutdown()
            finally:
                for sig,handler in old.items(): signal.signal(sig,handler)
    # A closed window with rc=0 is normal; a requested GUI SIGINT may be -2.
    # Do not treat unexpected GUI failures, launch escalation or forced kills as pass.
    for row in cleaned:
        allowed = (0,-signal.SIGINT,130) if row['name']=='rviz' and row['requested'] else (0,)
        assert not row['escalated'] and row['rc'] in allowed, row
    if launch is not None:
        text=(ev/'launch.log').read_text()
        assert all(x not in text for x in ('process has died','Traceback (most recent call last)','escalating to')), text[-5000:]
        for n in ('rgbd_synchronizer','perception_node','coordinate_transformer_cpp','diagnostic_visualizer','static_transform_publisher'):
            assert re.search(r'\['+n+r'-\d+\]: process has finished cleanly',text),(n,text[-5000:])
    print('DEMO_SHUTDOWN_PASS reason='+reason,flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('live','replay'))
    p.add_argument('--evidence',type=Path)
    p.add_argument('--gui',action='store_true')
    p.add_argument('--cycles',type=int,default=0,help='0 means continuous')
    p.add_argument('--normal-seconds',type=float,default=30)
    p.add_argument('--stale-seconds',type=float,default=8)
    p.add_argument('--reuse-bag-from',type=Path,help='T17 evidence directory containing input_bag and manifest.json')
    args=p.parse_args()
    if args.cycles<0 or not 0<args.normal_seconds<=600 or not 0<args.stale_seconds<=600:
        p.error('invalid phase duration or cycle count')
    if args.mode=='replay' and args.gui: p.error('replay is a headless T17 regression, not a GUI player')
    if args.mode=='live' and args.reuse_bag_from: p.error('bag option is replay only')
    if 'ROS_DOMAIN_ID' not in os.environ: p.error('set a dedicated unused ROS_DOMAIN_ID first')
    ev=args.evidence.resolve() if args.evidence else Path(tempfile.mkdtemp(prefix='ai_lab_demo_'))
    ev.mkdir(parents=True,exist_ok=True)
    if any(ev.iterdir()): p.error('evidence directory must be empty')
    os.environ['ROS_LOG_DIR']=str(ev/'ros_logs')
    print('DEMO_EVIDENCE='+str(ev),flush=True)
    if args.mode=='replay':
        cmd=[sys.executable,'-B','-u',str(ROOT/'tests/test_r6_rosbag_live.py'),'--evidence',str(ev)]
        if args.reuse_bag_from: cmd+=['--reuse-bag-from',str(args.reuse_bag_from.resolve())]
        os.execv(sys.executable,cmd)
    live(args,ev)


if __name__=='__main__': main()
