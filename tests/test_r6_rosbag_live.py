"""T17: record real DDS inputs, replay same bag with wall and ROS clocks."""
import argparse
from collections import Counter
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import time

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_check_compatible, QoSCompatibility
from sensor_msgs.msg import Image, CameraInfo
from rosgraph_msgs.msg import Clock
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from rosbag2_interfaces.srv import Resume
from tf2_ros import StaticTransformBroadcaster
from tf2_msgs.msg import TFMessage
from builtin_interfaces.msg import Time
from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic
from test_r2_perception_live import make_frame, assert_normal, assert_no_centroid
from test_r3_static_tf import make_transform

NAMES=('rgb','depth','mask','camera_info')
TOPICS={f'/l3/{n}':t for n,t in zip(NAMES,(Image,Image,Image,CameraInfo))}
TOPICS['/tf_static']=TFMessage
NS=10**9


def stamp(m):
    h=m.rgb.header if isinstance(m,RGBDFrame) else m.header
    return h.stamp.sec*NS+h.stamp.nanosec


def spin_for(node, seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=min(.02,max(0,end-time.monotonic())))


def wait(node, cond, timeout=15, alive=()):
    end=time.monotonic()+timeout
    while not cond():
        assert all(p.poll() is None for p in alive), [('PROCESS_EXITED',p.args,p.returncode) for p in alive if p.poll() is not None]
        assert time.monotonic()<end,'T17_WAIT_TIMEOUT'
        spin_for(node,.02)


@contextmanager
def process(args, logfile):
    with logfile.open('w') as log:
        p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,stdin=subprocess.DEVNULL)
        try:
            yield p
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try: p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGKILL); p.wait(); raise RuntimeError(('SHUTDOWN_TIMEOUT',args))
    assert p.returncode==0,(args,p.returncode,logfile.read_text()[-4000:])


def record(ev,bag,qos):
    node=rclpy.create_node('t17_record_source')
    pubs={n:node.create_publisher(TOPICS['/l3/'+n],'/l3/'+n,10) for n in NAMES}
    tf=StaticTransformBroadcaster(node)
    manifest=[]
    try:
        with process(['ros2','bag','record','-s','sqlite3','-o',str(bag),'--disable-keyboard-controls','--qos-profile-overrides-path',str(qos),'--topics',*TOPICS],ev/'record.log') as recorder:
            wait(node,lambda: all(p.get_subscription_count()==1 for p in pubs.values()) and node.count_subscribers('/tf_static')==1,alive=(recorder,))
            spin_for(node,.3)
            tf.sendTransform(make_transform('base_link','camera_optical_frame',(.3,-.1,.8),(-.5,.5,-.5,.5),Time(sec=1)))
            # Give replay clock and TF listener a lead before first image.
            spin_for(node,1.0)
            for label in ('normal','stale','normal','skew','normal','normal'):
                msg=make_frame(1)
                ns=time.time_ns()-(2*NS if label=='stale' else 150_000_000)
                manifest.append({'label':label,'stamp_ns':ns})
                for n,pub in pubs.items():
                    item=getattr(msg,n)
                    value=ns+int(label=='skew' and n=='depth')
                    item.header.stamp.sec,item.header.stamp.nanosec=divmod(value,NS)
                    pub.publish(item)
                spin_for(node,.2)
            spin_for(node,.5)
    finally:
        node.destroy_node()
    assert (bag/'metadata.yaml').is_file()
    (ev/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('T17_RECORD_SHUTDOWN_PASS',flush=True)
    return manifest


def inspect(ev,bag,manifest):
    dbs=list(bag.glob('*.db3')); assert len(dbs)==1,dbs
    counts=Counter(); stamps={topic:[] for topic in TOPICS}
    with sqlite3.connect(dbs[0].as_uri()+'?mode=ro',uri=True) as db:
        for topic,record_ns,blob in db.execute('SELECT topics.name,messages.timestamp,messages.data FROM messages JOIN topics ON messages.topic_id=topics.id ORDER BY messages.timestamp'):
            assert topic in TOPICS,topic
            counts[topic]+=1
            m=deserialize_message(blob,TOPICS[topic])
            if topic=='/tf_static':
                assert len(m.transforms)==1
                tf=m.transforms[0]; assert (tf.header.frame_id,tf.child_frame_id)==('base_link','camera_optical_frame')
            else:
                stamps[topic].append(stamp(m))
    assert counts==Counter({**{'/l3/'+n:6 for n in NAMES},'/tf_static':1}),counts
    for n in NAMES:
        assert Counter(stamps['/l3/'+n])==Counter(row['stamp_ns']+int(n=='depth' and row['label']=='skew') for row in manifest)
    with (ev/'bag_info.txt').open('w') as info:
        subprocess.run(['ros2','bag','info',str(bag)],check=True,stdout=info)
    print('T17_BAG_COUNTS='+json.dumps(counts,sort_keys=True),flush=True)
    print('T17_RECORDED_STAMPS_PASS',flush=True)
    return {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bag.iterdir() if p.is_file()}


def recorded_static(bag):
    dbs=list(bag.glob('*.db3')); assert len(dbs)==1, dbs
    with sqlite3.connect(dbs[0].as_uri()+'?mode=ro',uri=True) as db:
        rows=db.execute('SELECT topics.name,messages.timestamp,messages.data FROM messages JOIN topics ON messages.topic_id=topics.id ORDER BY messages.timestamp, messages.id').fetchall()
    assert len(rows)==25, len(rows)
    indices=[i for i,row in enumerate(rows) if row[0]=='/tf_static']
    assert len(indices)==1, indices
    index=indices[0]
    print('T17_BAG_ORDER='+json.dumps([{'index':i,'topic':row[0],'record_ns':row[1]} for i,row in enumerate(rows)]),flush=True)
    print(f'T17_RECORDED_STATIC_INDEX={index+1}/25 FIRST_TOPIC={rows[0][0]}',flush=True)
    msg=deserialize_message(rows[index][2],TFMessage)
    assert len(msg.transforms)==1
    t=msg.transforms[0]
    assert (t.header.frame_id,t.child_frame_id)==('base_link','camera_optical_frame')
    np.testing.assert_allclose([t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],[.3,-.1,.8],rtol=0,atol=1e-12)
    np.testing.assert_allclose([t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w],[-.5,.5,-.5,.5],rtol=0,atol=1e-12)
    print('T17_RECORDED_STATIC_PAYLOAD_PASS timestamp_ns='+str(rows[index][1]),flush=True)
    return msg


def replay(ev,bag,qos,manifest,sim):
    tag='sim' if sim else 'wall'
    logpath=ev/f'launch_{tag}.log'
    node=rclpy.create_node('t17_'+tag+'_observer')
    streams=[[],[],[]]; clocks=[]; static_msgs=[]
    inputs={n:[] for n in NAMES}; health=[]
    def observe_input(name):
        def on_message(msg):
            inputs[name].append(stamp(msg))
        return on_message
    sensor_qos=QoSProfile(depth=32,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    input_subs=[node.create_subscription(TOPICS['/l3/'+n],'/l3/'+n,observe_input(n),sensor_qos) for n in NAMES]
    health_sub=node.create_subscription(String,'/l3/stream_health',lambda m:health.append(json.loads(m.data)),20)
    play_qos=ev/'sensor_play_qos.yaml'
    play_qos.write_text(''.join('/l3/'+n+':\n  reliability: reliable\n  durability: volatile\n  history: keep_last\n  depth: 32\n' for n in NAMES))
    recorded=recorded_static(bag)
    static_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    static_sub=node.create_subscription(TFMessage,'/tf_static',static_msgs.append,static_qos)
    subs=[node.create_subscription(t,topic,items.append,20) for t,topic,items in zip((RGBDFrame,LocalizationDiagnostic,LocalizationDiagnostic),('/l3/rgbd_frame','/l3/localization_diagnostic','/l3/localization_diagnostic_base'),streams)]
    clocksub=node.create_subscription(Clock,'/clock',lambda m:clocks.append(m.clock.sec*NS+m.clock.nanosec),
                                      QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        with process(['ros2','launch','l3_perception_py','pipeline.launch.py',f'use_sim_time:={str(sim).lower()}','sync_use_sim_time:=false','demo_tf:=false','max_data_age_ms:=1000'],logpath) as launch:
            wait(node,lambda: all(s.get_publisher_count()==1 for s in subs) and all(node.count_subscribers('/l3/'+n)==2 for n in NAMES) and health_sub.get_publisher_count()==1 and node.count_subscribers('/tf_static')==2,alive=(launch,))
            # Synchronization uses message Header stamps; its watchdog uses a steady clock.
            # Keep this node off the playback clock; the age gate and TF remain on it in sim mode.
            expected_clocks = {'rgbd_synchronizer': False, 'perception_node': sim,
                               'coordinate_transformer_cpp': sim}
            actual_clocks = {}
            for name, expected in expected_clocks.items():
                param_client = node.create_client(GetParameters, '/'+name+'/get_parameters')
                wait(node, param_client.service_is_ready, alive=(launch,))
                req = GetParameters.Request(); req.names = ['use_sim_time']
                future = param_client.call_async(req)
                wait(node, future.done, alive=(launch,))
                result = future.result()
                assert result is not None and len(result.values)==1
                v = result.values[0]
                assert v.type==1 and v.bool_value==expected, (name, v, expected)
                actual_clocks[name] = v.bool_value
                node.destroy_client(param_client)
            print('T17_NODE_CLOCKS '+tag+' '+json.dumps(actual_clocks,sort_keys=True),flush=True)
            print('T17_CLOCK_ISOLATION_CONFIG_PASS '+tag,flush=True)
            assert node.count_publishers('/tf_static')==0
            # Replay sensor messages only; initialize static calibration from the original CDR record.
            # Never rewrite the bag, sensor stamps, or the stored TF message.
            cmd=['ros2','bag','play',str(bag),'--start-paused','--disable-keyboard-controls','--qos-profile-overrides-path',str(play_qos),'--wait-for-all-acked','2000','--topics',*['/l3/'+n for n in NAMES]]
            if sim: cmd+=['--clock','100']
            with process(cmd,ev/f'play_{tag}.log') as player:
                wait(node,lambda: all(node.count_publishers('/l3/'+n)==1 for n in NAMES) and all(s.get_publisher_count()==1 for s in input_subs),alive=(launch,player))
                for n in NAMES:
                    topic='/l3/'+n
                    offered=node.get_publishers_info_by_topic(topic)
                    requested=node.get_subscriptions_info_by_topic(topic)
                    assert len(offered)==1 and len(requested)==2,(topic,offered,requested)
                    assert offered[0].qos_profile.reliability==ReliabilityPolicy.RELIABLE,offered
                    for sub in requested:
                        compatibility, reason=qos_check_compatible(offered[0].qos_profile,sub.qos_profile)
                        print('T17_SENSOR_QOS',tag,topic,sub.node_name,compatibility,repr(reason),flush=True)
                        assert compatibility!=QoSCompatibility.ERROR,reason
                print('T17_SENSOR_DELIVERY_PREFLIGHT_PASS '+tag,flush=True)
                def resume_names():
                    return [name for name,types in node.get_service_names_and_types() if name.endswith('/resume') and 'rosbag2_interfaces/srv/Resume' in types]
                wait(node,lambda:len(resume_names())==1,alive=(launch,player))
                client=node.create_client(Resume,resume_names()[0]); wait(node,client.service_is_ready,alive=(launch,player))
                if sim:
                    wait(node,lambda:node.count_publishers('/clock')==1 and bool(clocks) and min(clocks)>0,alive=(launch,player))
                assert node.count_publishers('/tf_static')==0, 'PLAYER_MUST_NOT_PUBLISH_STATIC_TF'
                # Keep one transient-local publisher alive for the entire replay.
                # The payload is deserialized from the original bag, not generated.
                static_pub=node.create_publisher(TFMessage,'/tf_static',static_qos)
                wait(node,lambda:static_sub.get_publisher_count()==1 and static_pub.get_subscription_count()==2,alive=(launch,player))
                offered=node.get_publishers_info_by_topic('/tf_static')
                requested=node.get_subscriptions_info_by_topic('/tf_static')
                print('T17_TF_OFFERED',[(p.node_name,str(p.qos_profile)) for p in offered],flush=True)
                print('T17_TF_REQUESTED',[(p.node_name,str(p.qos_profile)) for p in requested],flush=True)
                assert len(offered)==1 and len(requested)==2
                assert any(s.node_name=='coordinate_transformer_cpp' for s in requested), requested
                for s in requested:
                    compatibility, reason=qos_check_compatible(offered[0].qos_profile,s.qos_profile)
                    print('T17_QOS_CHECK',s.node_name,compatibility,repr(reason),flush=True)
                    assert compatibility!=QoSCompatibility.ERROR,reason
                assert all(not s for s in streams),'PLAY_NOT_PAUSED'
                static_pub.publish(recorded)
                wait(node,lambda:bool(static_msgs),timeout=5,alive=(launch,player))
                assert len(static_msgs)==1 and static_msgs[0]==recorded, ('TF_PAYLOAD_MISMATCH',static_msgs)
                assert all(not s for s in streams),'UNEXPECTED_IMAGE_WHILE_PAUSED'
                print('T17_RECORDED_TF_PRELOAD_PASS '+tag,flush=True)
                # Independently prove the actual C++ listener has cached the TF.
                # This diagnostic probe bypasses sync/perception intentionally and
                # is counted separately from all bag-derived messages.
                probe_pub=node.create_publisher(LocalizationDiagnostic,'/l3/localization_diagnostic',5)
                wait(node,lambda:probe_pub.get_subscription_count()==2,alive=(launch,player))
                for attempt in range(10):
                    probe_ns=manifest[0]['stamp_ns']-12345-attempt
                    assert probe_ns not in {x['stamp_ns']+d for x in manifest for d in (0,1)}
                    probe=LocalizationDiagnostic()
                    probe.header.frame_id='camera_optical_frame'
                    probe.header.stamp.sec,probe.header.stamp.nanosec=divmod(probe_ns,NS)
                    probe.status='DIAGNOSTIC_ONLY'; probe.reason=''; probe.valid_point_count=8
                    probe.has_diagnostic_centroid=True; probe.publishable=False
                    probe.diagnostic_centroid_m.x=.000625; probe.diagnostic_centroid_m.y=.000625; probe.diagnostic_centroid_m.z=1.
                    probe_pub.publish(probe)
                    wait(node,lambda:len(streams[1])>=1 and len(streams[2])>=1,timeout=5,alive=(launch,player))
                    b=streams[2][0]
                    print('T17_TF_PROBE',tag,'attempt=',attempt+1,'status=',b.status,'reason=',b.reason,'frame=',b.header.frame_id,flush=True)
                    assert not streams[0] and len(streams[1])==len(streams[2])==1
                    assert stamp(streams[1][0])==stamp(b)==probe_ns
                    assert not b.publishable and b.valid_point_count==8
                    if (b.status,b.reason,b.header.frame_id)==('DIAGNOSTIC_ONLY','','base_link'):
                        assert b.has_diagnostic_centroid
                        p=b.diagnostic_centroid_m
                        np.testing.assert_allclose([p.x,p.y,p.z],[1.3,-.100625,.799375],rtol=0,atol=1e-9)
                        break
                    assert (b.status,b.reason,b.header.frame_id)==('TF_UNAVAILABLE','LookupException','camera_optical_frame'),b
                    assert not b.has_diagnostic_centroid
                    q=b.diagnostic_centroid_m
                    assert np.isnan([q.x,q.y,q.z]).all()
                    streams[1].clear(); streams[2].clear()
                    spin_for(node,.1)
                else:
                    raise RuntimeError('CPP_TF_READINESS_TIMEOUT')
                node.destroy_publisher(probe_pub)
                wait(node,lambda:subs[1].get_publisher_count()==1,alive=(launch,player))
                streams[1].clear(); streams[2].clear()
                print('T17_CPP_TF_READY_PASS '+tag,flush=True)
                assert all(not s for s in streams) and all(not s for s in inputs.values()),'PLAY_NOT_PAUSED'
                f=client.call_async(Resume.Request()); wait(node,f.done,alive=(launch,player)); assert f.result() is not None
                node.destroy_client(client)
                wait(node,lambda:player.poll() is not None,timeout=20,alive=(launch,))
                assert player.returncode==0
                wait(node,lambda:all(len(s)>=5 for s in streams),timeout=5,alive=(launch,))
                spin_for(node,.25)
                for n in NAMES:
                    want=Counter(x['stamp_ns']+int(n=='depth' and x['label']=='skew') for x in manifest)
                    assert Counter(inputs[n])==want, ('RAW_INPUT_STAMPS_MISMATCH',tag,n,inputs[n],list(want.elements()))
                wait(node,lambda:health and health[-1]['input_counts']==dict.fromkeys(NAMES,6) and health[-1]['sync_count']==5,timeout=1,alive=(launch,))
                print('T17_EXACT_SENSOR_DELIVERY_PASS '+tag,flush=True)
            player_text=(ev/f'play_{tag}.log').read_text()
            assert 'Timed out while waiting for all published messages' not in player_text and 'Exception occurred while waiting for all published messages' not in player_text, player_text[-4000:]
            assert len(static_msgs)==1 and static_msgs[0]==recorded, ('TF_REPLAY_MULTIPLICITY',len(static_msgs))
            expected=[x for x in manifest if x['label']!='skew']
            for s in streams: assert Counter(map(stamp,s))==Counter(x['stamp_ns'] for x in expected),(tag,[len(s) for s in streams])
            rows=[]
            for x in expected:
                ns=x['stamp_ns']; frame,raw,base=(next(m for m in s if stamp(m)==ns) for s in streams)
                assert all(stamp(getattr(frame,n))==ns and getattr(frame,n).header.frame_id=='camera_optical_frame' for n in NAMES)
                assert not raw.publishable and not base.publishable
                assert raw.header.frame_id=='camera_optical_frame'
                if sim and x['label']=='normal':
                    assert_normal(raw)
                    assert (base.status,base.reason,base.header.frame_id)==('DIAGNOSTIC_ONLY','','base_link'), (tag,ns,base)
                    assert base.has_diagnostic_centroid and base.valid_point_count==raw.valid_point_count
                    p=base.diagnostic_centroid_m
                    np.testing.assert_allclose([p.x,p.y,p.z],[1.3,-.100625,.799375],rtol=0,atol=1e-9)
                else:
                    for m in (raw,base):
                        assert (m.status,m.reason,m.header.frame_id,m.valid_point_count)==('INPUT_REJECTED','STALE_DATA','camera_optical_frame',0),m
                        assert_no_centroid(m)
                rows.append({**x,'raw_status':raw.status,'raw_reason':raw.reason,'base_status':base.status})
            assert bool(clocks)==sim,(tag,len(clocks))
            if sim:
                assert min(clocks)>0 and max(clocks)>=manifest[0]['stamp_ns']
            print('T17_REPLAY_'+tag.upper()+'='+json.dumps(rows),flush=True)
            print(f'T17_REPLAY_{tag.upper()}_PASS outputs=5 clock_samples={len(clocks)}',flush=True)
    finally:
        delivery={'mode':tag,'input_stamps':inputs,'output_stamps':[list(map(stamp,s)) for s in streams],
                  'latest_health':health[-1] if health else None,'clock_samples':len(clocks)}
        (ev/f'delivery_{tag}.json').write_text(json.dumps(delivery,indent=2)+'\n')
        print('T17_DELIVERY_EVIDENCE '+json.dumps(delivery,sort_keys=True),flush=True)
        node.destroy_node()
    log=logpath.read_text()
    assert 'Traceback (most recent call last)' not in log and 'process has died' not in log,log[-5000:]
    for name in ('rgbd_synchronizer','perception_node','coordinate_transformer_cpp'):
        assert re.search(r'\['+name+r'-\d+\]: process has finished cleanly',log),(name,log[-5000:])
    print('T17_LAUNCH_SHUTDOWN_PASS '+tag,flush=True)
    return rows


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--evidence',type=Path,required=True); parser.add_argument('--reuse-bag-from',type=Path); args=parser.parse_args()
    ev=args.evidence.resolve(); ev.mkdir(parents=True,exist_ok=True); bag=(args.reuse_bag_from.resolve() if args.reuse_bag_from else ev)/'input_bag'; qos=ev/'tf_static_qos.yaml'
    qos.write_text('/tf_static:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 1\n')
    rclpy.init(args=[])
    try:
        if args.reuse_bag_from:
            manifest=json.loads((args.reuse_bag_from/'manifest.json').read_text())
            assert [x['label'] for x in manifest]==['normal','stale','normal','skew','normal','normal']
            (ev/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
            print('T17_REUSE_ORIGINAL_BAG '+str(bag),flush=True)
        else:
            manifest=record(ev,bag,qos)
        hashes=inspect(ev,bag,manifest)
        time.sleep(3)
        wall=replay(ev,bag,qos,manifest,False)
        sim=replay(ev,bag,qos,manifest,True)
        assert hashes=={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bag.iterdir() if p.is_file()},'BAG_CHANGED'
    finally:
        rclpy.try_shutdown()
    observed=[wall[0]['raw_status'],sim[0]['raw_status'],next(x['raw_reason'] for x in sim if x['label']=='stale')]
    (ev/'replay_summary.json').write_text(json.dumps({'manifest':manifest,'wall':wall,'sim':sim,'bag_sha256':hashes,'observed':observed,'static_tf_mode':'preload_exact_recorded_payload','sensor_replay':'ros2 bag play --topics four sensor topics'},indent=2)+'\n')
    print('T17_SAME_BAG_HASH_PASS',flush=True)
    print('T17_OBSERVED_CODES='+' '.join(observed),flush=True)
    print('T17_ALL_SCENARIOS_PASS',flush=True)


if __name__=='__main__': main()
