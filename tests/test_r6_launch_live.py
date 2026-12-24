"""T16: installed launch entrypoint, typed parameters and observable dataflow."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from test_r2_perception_live import make_frame, assert_normal, assert_no_centroid

NAMES = ('rgb', 'depth', 'mask', 'camera_info')
NS = 1_000_000_000


def run_profile(evidence, limit, queue, demo):
    logpath = evidence / f'launch_{limit}.log'
    args = ['ros2', 'launch', 'l3_perception_py', 'pipeline.launch.py',
            f'max_data_age_ms:={limit}', f'queue_size:={queue}',
            f'demo_tf:={str(demo).lower()}', 'watchdog_timeout_ms:=400', 'use_sim_time:=false']
    env = dict(os.environ, ROS_LOG_DIR=str(evidence / f'ros_logs_{limit}'), RCUTILS_COLORIZED_OUTPUT='0')
    node = None
    proc = None
    streams = [[], [], []]
    health = []
    expected = []
    with logpath.open('w') as log:
        try:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            node = rclpy.create_node(f't16_driver_{limit}')
            pubs = {n: node.create_publisher(t, '/l3/'+n, 10) for n,t in zip(NAMES,(Image,Image,Image,CameraInfo))}
            subs = [node.create_subscription(t, topic, stream.append, 20) for t,topic,stream in zip(
                (RGBDFrame,LocalizationDiagnostic,LocalizationDiagnostic),
                ('/l3/rgbd_frame','/l3/localization_diagnostic','/l3/localization_diagnostic_base'),streams)]
            hsub=node.create_subscription(String,'/l3/stream_health',lambda m:health.append(json.loads(m.data)),20)
            buffer=Buffer(); listener=TransformListener(buffer,node,spin_thread=False)
            def spin_for(seconds):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    assert proc.poll() is None, ('LAUNCH_EXITED',proc.returncode)
                    rclpy.spin_once(node,timeout_sec=min(.02,max(0,end-time.monotonic())))
            def wait(cond, timeout=15):
                end=time.monotonic()+timeout
                while not cond():
                    assert time.monotonic()<end, ('WAIT_TIMEOUT',limit,[len(s) for s in streams],health[-1:])
                    spin_for(.02)
            wait(lambda: all(p.get_subscription_count()==1 for p in pubs.values()) and all(s.get_publisher_count()==1 for s in subs) and hsub.get_publisher_count()==1)
            print(f'T16_DDS_DISCOVERY_PASS limit={limit}',flush=True)
            for target,params in [('rgbd_synchronizer',{'queue_size':queue,'watchdog_timeout_ms':400,'use_sim_time':False}),
                                  ('perception_node',{'max_data_age_ms':limit,'future_tolerance_ms':20,'use_sim_time':False}),
                                  ('coordinate_transformer_cpp',{'use_sim_time':False})]:
                client=node.create_client(GetParameters,f'/{target}/get_parameters')
                wait(client.service_is_ready)
                req=GetParameters.Request(); req.names=list(params)
                future=client.call_async(req); wait(future.done)
                result=future.result(); assert result is not None and len(result.values)==len(params)
                for (name,want),actual in zip(params.items(),result.values):
                    assert (actual.type==1 and actual.bool_value==want) if isinstance(want,bool) else (actual.type==2 and actual.integer_value==want), (target,name,actual,want)
                node.destroy_client(client)
            print(f'T16_TYPED_PARAMETERS_PASS limit={limit} queue={queue}',flush=True)
            if demo:
                wait(lambda: buffer.can_transform('base_link','camera_optical_frame',Time()))
                assert node.count_publishers('/tf_static')==1
            else:
                assert node.count_publishers('/tf_static')==0
                assert not buffer.can_transform('base_link','camera_optical_frame',Time())
            print(f'T16_DEMO_TF_CONDITION_PASS demo={demo}',flush=True)
            def stamp(m):
                h=m.rgb.header if isinstance(m,RGBDFrame) else m.header
                return h.stamp.sec*NS+h.stamp.nanosec
            def exchange(age, raw_status, reason, base_status, base_reason):
                m=make_frame(1)
                ns=time.time_ns()-age*1_000_000
                expected.append(ns)
                for n,p in pubs.items():
                    item=getattr(m,n); item.header.stamp.sec,item.header.stamp.nanosec=divmod(ns,NS); p.publish(item)
                wait(lambda: all(any(stamp(x)==ns for x in s) for s in streams),5)
                f,r,b=(next(x for x in s if stamp(x)==ns) for s in streams)
                assert all(getattr(f,n).header.stamp==f.rgb.header.stamp and getattr(f,n).header.frame_id=='camera_optical_frame' for n in NAMES)
                assert (r.status,r.reason)==(raw_status,reason),r
                assert (b.status,b.reason)==(base_status,base_reason),b
                assert r.header.frame_id=='camera_optical_frame' and not r.publishable and not b.publishable
                assert r.valid_point_count==b.valid_point_count
                if raw_status=='DIAGNOSTIC_ONLY': assert_normal(r)
                else:
                    assert r.valid_point_count==0; assert_no_centroid(r)
                if base_status=='DIAGNOSTIC_ONLY':
                    assert b.header.frame_id=='base_link' and b.has_diagnostic_centroid
                    p=b.diagnostic_centroid_m
                    np.testing.assert_allclose([p.x,p.y,p.z],[1.3,-.100625,.799375],rtol=0,atol=1e-9)
                else:
                    assert b.header.frame_id=='camera_optical_frame'; assert_no_centroid(b)
                print(f'T16_SAMPLE limit={limit} age_ms={age} raw={r.status}/{r.reason} base={b.status}/{b.reason}',flush=True)
                return r.status
            normal_base='DIAGNOSTIC_ONLY' if demo else 'TF_UNAVAILABLE'
            normal_reason='' if demo else 'LookupException'
            exchange(0,'DIAGNOSTIC_ONLY','',normal_base,normal_reason)
            observed=exchange(200,'DIAGNOSTIC_ONLY','',normal_base,normal_reason) if limit==1000 else exchange(200,'INPUT_REJECTED','STALE_DATA','INPUT_REJECTED','STALE_DATA')
            exchange(0,'DIAGNOSTIC_ONLY','',normal_base,normal_reason)
            spin_for(.12)
            for s in streams: assert Counter(map(stamp,s))==Counter(expected)
            wait(lambda: health and health[-1]['sync_count']==len(expected) and health[-1]['state']=='HEALTHY',.25)
            print(f'T16_OUTPUT_CONTRACT_PASS limit={limit}',flush=True)
        finally:
            if proc is not None:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try: proc.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL); proc.wait(); raise RuntimeError('LAUNCH_SHUTDOWN_TIMEOUT')
                print(f'T16_LAUNCH_EXIT_CODE limit={limit} rc={proc.returncode}',flush=True)
            if node is not None: node.destroy_node()
    text=logpath.read_text()
    assert proc.returncode==0, text[-6000:]
    assert 'Traceback (most recent call last)' not in text and 'process has died' not in text, text[-6000:]
    names=['rgbd_synchronizer','perception_node','coordinate_transformer_cpp']+(['static_transform_publisher'] if demo else [])
    for name in names:
        assert re.search(r'\['+name+r'-\d+\]: process has finished cleanly',text), (name,text[-6000:])
    print(f'T16_LAUNCH_SHUTDOWN_PASS limit={limit}',flush=True)
    return observed


def main():
    p=argparse.ArgumentParser(); p.add_argument('--evidence',type=Path,required=True); args=p.parse_args()
    rclpy.init(args=[])
    try:
        # Separate ROS domains are provided by the shell for the overall test;
        # sequential launch profiles share the isolated domain but never overlap.
        a=run_profile(args.evidence,1000,10,True)
        b=run_profile(args.evidence,100,5,False)
    finally: rclpy.try_shutdown()
    print('T16_OBSERVED_STATES='+a+' '+b,flush=True)
    print('T16_ALL_SCENARIOS_PASS',flush=True)


if __name__=='__main__': main()
