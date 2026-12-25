"""T18: real launched pipeline, visualization messages, faults and expiry."""
import argparse
from pathlib import Path
import os
import re
import shutil
import signal
import struct
import subprocess
import time
import numpy as np
import rclpy
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from visualization_msgs.msg import Marker
from l3_interfaces.msg import LocalizationDiagnostic
from tf2_ros import Buffer, TransformListener
from test_r2_perception_live import make_frame

NAMES = ('rgb', 'depth', 'mask', 'camera_info')


def stamp(msg):
    h = msg.header
    return h.stamp.sec * 1000000000 + h.stamp.nanosec


def run(ev, demo):
    node = rclpy.create_node('t18_visualization_driver')
    pubs = [node.create_publisher(t, '/l3/'+n, 10) for t,n in zip((Image,Image,Image,CameraInfo),NAMES)]
    clouds, markers, raw, base = [], [], [], []
    subs = [node.create_subscription(t, topic, seq.append, 20) for t,topic,seq in [
        (PointCloud2,'/l3/candidate_cloud',clouds), (Marker,'/l3/diagnostic_marker',markers),
        (LocalizationDiagnostic,'/l3/localization_diagnostic',raw),
        (LocalizationDiagnostic,'/l3/localization_diagnostic_base',base)]]
    buffer = Buffer()
    listener = TransformListener(buffer,node,spin_thread=False)
    config = Path(get_package_share_directory('l3_perception_py'))/'config'/'diagnostic.rviz'
    assert config.is_file(), config
    args = ['ros2','launch','l3_perception_py','pipeline.launch.py','demo_tf:=true','visualize:=true','max_data_age_ms:=1000','use_sim_time:=false']
    proc = gui = None
    logpath = ev/'launch.log'
    with logpath.open('w') as log, (ev/'rviz.log').open('w') as glog:
        try:
            if demo:
                assert shutil.which('rviz2'), 'RVIZ2_NOT_INSTALLED'
                assert os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'), 'GUI_DISPLAY_UNAVAILABLE'
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            def spin(seconds):
                end = time.monotonic()+seconds
                while time.monotonic()<end:
                    assert proc.poll() is None, 'LAUNCH_EXITED'
                    if gui is not None:
                        assert gui.poll() is None, 'RVIZ_EXITED_CHECK_LOG'
                    rclpy.spin_once(node,timeout_sec=min(.02,max(0,end-time.monotonic())))
            def wait(cond, timeout=15):
                end=time.monotonic()+timeout
                while not cond():
                    assert time.monotonic()<end, ('TIMEOUT',len(clouds),len(markers),len(raw),len(base))
                    spin(.02)
            wait(lambda: all(p.get_subscription_count()==1 for p in pubs) and all(s.get_publisher_count()==1 for s in subs) and buffer.can_transform('base_link','camera_optical_frame',Time()))
            print('T18_DDS_AND_TF_READY_PASS',flush=True)
            def send(fx=200., age=0, empty=False):
                m=make_frame(1,empty=empty)
                m.camera_info.k[0]=fx
                ns=time.time_ns()-age*1000000
                for n,p in zip(NAMES,pubs):
                    item=getattr(m,n)
                    item.header.stamp.sec,item.header.stamp.nanosec=divmod(ns,1000000000)
                    p.publish(item)
                return ns
            if demo:
                gui=subprocess.Popen(['rviz2','-d',str(config)],stdout=glog,stderr=subprocess.STDOUT,start_new_session=True)
                print('GUI DEMO: normal 5s, stale 3s, recovery 5s; repeats. Ctrl-C to stop.',flush=True)
                for _ in range(3):
                    for label,seconds,age in [('NORMAL',5,0),('STALE',3,2000),('RECOVERY',5,0)]:
                        print('GUI_PHASE='+label,flush=True)
                        end=time.monotonic()+seconds
                        while time.monotonic()<end:
                            send(age=age); spin(.2)
                print('GUI_DEMO_SEQUENCE_FINISHED (visual confirmation required)',flush=True)
            else:
                def check_good(fx):
                    ns=send(fx=fx)
                    wait(lambda: any(stamp(c)==ns and c.width==8 for c in clouds) and any(stamp(m)==ns and m.action==Marker.ADD for m in markers) and any(stamp(r)==ns for r in raw) and any(stamp(b)==ns for b in base),5)
                    c=next(c for c in clouds if stamp(c)==ns and c.width==8)
                    m=next(m for m in markers if stamp(m)==ns and m.action==Marker.ADD)
                    r=next(r for r in raw if stamp(r)==ns); b=next(b for b in base if stamp(b)==ns)
                    assert c.header.frame_id=='camera_optical_frame' and c.height==1 and c.point_step==12 and c.row_step==96 and len(c.data)==96
                    assert [(f.name,f.offset,f.datatype,f.count) for f in c.fields]==[(n,i*4,PointField.FLOAT32,1) for i,n in enumerate('xyz')]
                    xyz=np.array(list(struct.iter_unpack('>fff' if c.is_bigendian else '<fff',bytes(c.data))))
                    want=np.array([((u-1)/fx,(v-1)/200.,1.) for v in range(3) for u in range(3) if (v,u)!=(0,0)])
                    np.testing.assert_allclose(xyz,want,rtol=0,atol=1e-8)
                    a=want.mean(axis=0); z=np.array([a[2]+.3,-a[0]-.1,.8-a[1]])
                    for d,target,frame in [(r,a,'camera_optical_frame'),(b,z,'base_link')]:
                        assert d.status=='DIAGNOSTIC_ONLY' and d.has_diagnostic_centroid and not d.publishable and d.valid_point_count==8 and d.header.frame_id==frame,d
                        p=d.diagnostic_centroid_m
                        np.testing.assert_allclose([p.x,p.y,p.z],target,rtol=0,atol=1e-9)
                    assert m.header.frame_id=='base_link' and m.ns=='diagnostic_centroid_only' and m.id==0 and m.type==Marker.SPHERE and m.color.a>0 and m.pose.orientation.w==1
                    p=m.pose.position
                    np.testing.assert_allclose([p.x,p.y,p.z],z,rtol=0,atol=1e-9)
                    print(f'T18_GOOD fx={fx} cloud={c.width} camera={a.tolist()} base={z.tolist()}',flush=True)
                    return r.diagnostic_centroid_m.x,b.diagnostic_centroid_m.y
                def check_bad(age=0,empty=False):
                    ci,mi=len(clouds),len(markers)
                    ns=send(age=age,empty=empty)
                    wait(lambda: any(c.width==0 for c in clouds[ci:]) and any(m.action==Marker.DELETE for m in markers[mi:]) and any(stamp(b)==ns for b in base),5)
                    b=next(b for b in base if stamp(b)==ns)
                    assert (b.status,b.reason)==(('NO_VALID_DEPTH','') if empty else ('INPUT_REJECTED','STALE_DATA')),b
                    assert not b.publishable and not b.has_diagnostic_centroid
                    print('T18_DELETE_PASS '+('empty' if empty else 'stale'),flush=True)
                check_good(200.); x,y=check_good(400.)
                print(f'T18_OBSERVED_XY={x:.9f} {y:.9f}',flush=True)
                check_bad(age=2000); check_good(200.)
                check_bad(empty=True); check_good(200.)
                ci,mi=len(clouds),len(markers)
                wait(lambda: any(c.width==0 for c in clouds[ci:]) and any(m.action==Marker.DELETE for m in markers[mi:]),3)
                print('T18_STEADY_EXPIRY_PASS',flush=True)
                check_good(200.)
                print('T18_RECOVERY_PASS',flush=True)
        finally:
            for p in (gui,proc):
                if p is not None and p.poll() is None:
                    p.send_signal(signal.SIGINT)
                    try: p.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid,signal.SIGKILL); p.wait()
            node.destroy_node()
    text=logpath.read_text()
    assert proc is not None and proc.returncode==0, text[-5000:]
    assert 'Traceback (most recent call last)' not in text and 'process has died' not in text,text[-5000:]
    for name in ('rgbd_synchronizer','perception_node','coordinate_transformer_cpp','static_transform_publisher','diagnostic_visualizer'):
        assert re.search(r'\['+name+r'-\d+\]: process has finished cleanly',text),(name,text[-5000:])
    print('T18_LAUNCH_SHUTDOWN_PASS',flush=True)
    if not demo:
        print('T18_ALL_SCENARIOS_PASS',flush=True)


def main():
    p=argparse.ArgumentParser(); p.add_argument('--evidence',type=Path,required=True); p.add_argument('--demo',action='store_true'); args=p.parse_args()
    rclpy.init(args=[])
    try:
        run(args.evidence,args.demo)
    finally:
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
