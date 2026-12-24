"""T15: full live synthetic RGB-D pipeline, compound faults and short soak."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from l3_interfaces.msg import RGBDFrame, LocalizationDiagnostic as Diagnostic

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from test_r2_perception_live import make_frame, assert_normal, assert_no_centroid
from test_r3_static_tf import make_transform

NAMES = ('rgb', 'depth', 'mask', 'camera_info')
NS = 1_000_000_000


def stamp_ns(msg):
    h = msg.rgb.header if isinstance(msg, RGBDFrame) else msg.header
    return h.stamp.sec * NS + h.stamp.nanosec


def proc_sample(proc):
    fields = Path(f'/proc/{proc.pid}/stat').read_text().rsplit(')', 1)[1].split()
    ticks = int(fields[11]) + int(fields[12])
    rss = next(int(line.split()[1]) for line in Path(f'/proc/{proc.pid}/status').read_text().splitlines() if line.startswith('VmRSS:'))
    return {'cpu_ticks': ticks, 'rss_kib': rss}


def run(node, procs, rate, evidence):
    frames, raw, base, health = [], [], [], []
    arrival = {}
    def on_base(msg):
        base.append(msg)
        arrival.setdefault(stamp_ns(msg), time.monotonic_ns())
    subs = [node.create_subscription(RGBDFrame, '/l3/rgbd_frame', frames.append, 20),
            node.create_subscription(Diagnostic, '/l3/localization_diagnostic', raw.append, 20),
            node.create_subscription(Diagnostic, '/l3/localization_diagnostic_base', on_base, 20),
            node.create_subscription(String, '/l3/stream_health', lambda m: health.append(json.loads(m.data)), 20)]
    pubs = {n: node.create_publisher(t, '/l3/'+n, 10) for n,t in zip(NAMES, (Image, Image, Image, CameraInfo))}
    tf = StaticTransformBroadcaster(node)
    counts = dict.fromkeys(NAMES, 0)
    expected = []
    used = set()
    outcomes = {}
    sent_at = {}
    stage_rows = []

    def check_alive():
        for name,p in procs.items():
            assert p.poll() is None, ('NODE_EXITED', name, p.returncode)

    def spin_for(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            check_alive()
            rclpy.spin_once(node, timeout_sec=min(.01, max(0,end-time.monotonic())))

    def wait(cond, timeout=10):
        end=time.monotonic()+timeout
        while not cond():
            assert time.monotonic()<end, ('WAIT_TIMEOUT', health[-1:], len(frames), len(raw), len(base))
            spin_for(.01)

    wait(lambda: all(p.get_subscription_count()==1 for p in pubs.values())
         and all(s.get_publisher_count()==1 for s in subs)
         and node.count_subscribers('/tf_static')==1
         and node.count_subscribers('/l3/rgbd_frame')==2
         and node.count_subscribers('/l3/localization_diagnostic')==2)
    print('T15_DDS_DISCOVERY_PASS', flush=True)
    wait(lambda: health and health[-1]['state']=='INPUT_TIMEOUT')
    assert set(health[-1]['missing_inputs'])==set(NAMES)

    def send(*, stale=False, candidates=None, empty=False, omit=False, skew=False):
        m=make_frame(1, candidates=candidates, empty=empty)
        ns=time.time_ns()-(2*NS if stale else 50_000_000)
        assert ns not in used and ns+1 not in used
        used.update((ns,ns+1))
        sent_at[ns]=time.monotonic_ns()
        for n in NAMES:
            if omit and n=='mask':
                continue
            item=getattr(m,n)
            value=ns+int(skew and n=='depth')
            item.header.stamp.sec, item.header.stamp.nanosec=divmod(value,NS)
            pubs[n].publish(item)
            counts[n]+=1
        if not (omit or skew):
            expected.append(ns)
        return ns

    def find(seq,ns):
        return [m for m in seq if stamp_ns(m)==ns]

    def contract(ns, raw_status='DIAGNOSTIC_ONLY', raw_reason='', base_status=None, base_reason=None):
        wait(lambda: all(find(seq,ns) for seq in (frames,raw,base)), timeout=5)
        f,r,b=(find(seq,ns)[0] for seq in (frames,raw,base))
        assert all(stamp_ns(x)==ns for x in (r,b))
        assert all(getattr(f,n).header.stamp==f.rgb.header.stamp for n in NAMES)
        assert all(getattr(f,n).header.frame_id=='camera_optical_frame' for n in NAMES)
        assert (r.status,r.reason)==(raw_status,raw_reason), r
        assert (b.status,b.reason)==(base_status or raw_status, raw_reason if base_reason is None else base_reason), b
        assert r.header.frame_id=='camera_optical_frame'
        assert not r.publishable and not b.publishable
        assert r.valid_point_count==b.valid_point_count
        if raw_status=='DIAGNOSTIC_ONLY':
            assert_normal(r)
        else:
            assert r.valid_point_count==0
            assert_no_centroid(r)
        if b.status=='DIAGNOSTIC_ONLY':
            assert b.has_diagnostic_centroid and b.header.frame_id=='base_link'
            p=b.diagnostic_centroid_m
            np.testing.assert_allclose([p.x,p.y,p.z],[1.3,-.100625,.799375],rtol=0,atol=1e-9)
        else:
            assert b.header.frame_id=='camera_optical_frame'
            assert_no_centroid(b)
        return r,b

    def report(label,ns,r,b):
        row={'case':label,'stamp_ns':ns,'raw_status':r.status,'raw_reason':r.reason,
             'base_status':b.status,'base_reason':b.reason,'latency_ms':(arrival[ns]-sent_at[ns])/1e6}
        stage_rows.append(row)
        print(label, json.dumps(row,sort_keys=True), flush=True)

    # Missing TF before static broadcaster sends anything; raw still succeeds.
    ns=send(); r,b=contract(ns,base_status='TF_UNAVAILABLE',base_reason='LookupException')
    outcomes['missing_tf']=b.status; report('FRESH_MISSING_TF',ns,r,b)
    # Complete stale frame with an independent 513-point budget violation.
    ns=send(stale=True,candidates=513); r,b=contract(ns,'INPUT_REJECTED','STALE_DATA')
    outcomes['stale_budget']=r.reason; report('STALE_PLUS_BUDGET_PLUS_MISSING_TF',ns,r,b)
    # Install correct optical-to-body rotation and translation. Static TF valid at every stamp.
    tf.sendTransform(make_transform('base_link','camera_optical_frame',(.3,-.1,.8),(-.5,.5,-.5,.5),Time(sec=1)))
    spin_for(.8)
    ns=send(); r,b=contract(ns); report('TF_RECOVERY',ns,r,b)
    ns=send(candidates=513); r,b=contract(ns,'INPUT_REJECTED','POINT_BUDGET_EXCEEDED'); report('FRESH_BUDGET',ns,r,b)
    ns=send(empty=True); r,b=contract(ns,'NO_VALID_DEPTH',''); report('EMPTY_DEPTH',ns,r,b)
    ns=send(stale=True); r,b=contract(ns,'INPUT_REJECTED','STALE_DATA'); report('STALE_WITH_VALID_TF',ns,r,b)

    def blocked(label, state, missing, **kwargs):
        old=len(expected)
        stamps=[]
        before=len(health)
        for _ in range(9):
            stamps.append(send(**kwargs)); spin_for(.10)
        wait(lambda: len(health)>before and health[-1]['state']==state
             and set(health[-1]['missing_inputs'])==set(missing)
             and health[-1]['input_counts']==counts and health[-1]['sync_count']==old, timeout=.8)
        assert all(not find(seq,ns) for seq in (frames,raw,base) for ns in stamps)
        assert all(len(seq)==old for seq in (frames,raw,base))
        print(label,json.dumps(health[-1],sort_keys=True),flush=True)
        stage_rows.append({'case':label,'health':health[-1],'blocked_groups':len(stamps)})
        ns=send(); r,b=contract(ns); report(label+'_RECOVERY',ns,r,b)
        return state

    outcomes['stale_mask']=blocked('STALE_AND_MASK_MISSING','INPUT_TIMEOUT',('mask',),stale=True,omit=True)
    blocked('STAMP_SKEW','SYNC_TIMEOUT',(),skew=True)
    print('T15_COMPOUND_FAULTS_PASS',flush=True)
    # Independent pacing and telemetry: 300 groups, no hardware control.
    samples=[]
    def sample():
        samples.append({'time_ns':time.monotonic_ns(),'processes':{k:proc_sample(p) for k,p in procs.items()}})
    latencies=[]
    sample(); start=time.monotonic(); last_sample=start
    for i in range(300):
        step=time.monotonic()
        ns=send(); contract(ns)
        latencies.append((arrival[ns]-sent_at[ns])/1e6)
        spin_for(max(0, 1/rate-(time.monotonic()-step)))
        if time.monotonic()-last_sample>=1:
            sample(); last_sample=time.monotonic()
        if (i+1)%100==0:
            print(f'T15_SOAK_PROGRESS={i+1}/300',flush=True)
    sample(); duration=time.monotonic()-start
    wait(lambda: health and health[-1]['input_counts']==counts
         and health[-1]['sync_count']==len(expected) and health[-1]['state']=='HEALTHY',timeout=1)
    spin_for(.12)
    for seq in (frames,raw,base):
        assert Counter(map(stamp_ns,seq))==Counter(expected), 'OUTPUT_STAMP_MULTIPLICITY_MISMATCH'
    ticks_per_sec=os.sysconf('SC_CLK_TCK')
    sample_seconds=(samples[-1]['time_ns']-samples[0]['time_ns'])/NS
    resources={}
    for k in procs:
        first=samples[0]['processes'][k]; last=samples[-1]['processes'][k]
        resources[k]={'cpu_percent_one_core':100*(last['cpu_ticks']-first['cpu_ticks'])/ticks_per_sec/sample_seconds,
                      'rss_start_mib':first['rss_kib']/1024,'rss_end_mib':last['rss_kib']/1024,
                      'rss_sample_max_mib':max(s['processes'][k]['rss_kib'] for s in samples)/1024}
    summary={'rate_target_hz':rate,'normal_groups':300,'normal_duration_s':duration,'observed_hz':300/duration,
             'latency_ms':{'p50':float(np.percentile(latencies,50)),'p95':float(np.percentile(latencies,95)), 'max':max(latencies)},
             'resources':resources,'sample_count':len(samples),'input_counts':counts,'sync_raw_base_count':len(expected),
             'stages':stage_rows,'predicted_cases_observed':[outcomes[k] for k in ('stale_budget','stale_mask','missing_tf')]}
    (evidence/'metrics.json').write_text(json.dumps(summary,indent=2)+'\n')
    (evidence/'samples.json').write_text(json.dumps({'resources':samples,'latency_ms':latencies},indent=2)+'\n')
    print('T15_OBSERVED_CODES='+' '.join(summary['predicted_cases_observed']),flush=True)
    print('T15_METRICS='+json.dumps(summary,sort_keys=True),flush=True)
    print('T15_EXACT_OUTPUT_CONTRACT_PASS',flush=True)
    print('T15_SHORT_SOAK_PASS',flush=True)


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--rate',type=int,choices=(10,15),required=True); parser.add_argument('--evidence',type=Path,required=True)
    args=parser.parse_args(); args.evidence.mkdir(parents=True,exist_ok=True)
    procs={}; handles=[]; node=None
    specs=[('sync','l3_perception_py','rgbd_synchronizer',['-p','watchdog_timeout_ms:=400']),
           ('perception','l3_perception_py','perception_node',['-p','max_data_age_ms:=1000','-p','future_tolerance_ms:=20']),
           ('transformer','l3_perception_cpp','coordinate_transformer_cpp',[])]
    try:
        rclpy.init(args=[]); node=rclpy.create_node('t15_system_driver')
        for key,pkg,exe,params in specs:
            path=Path(get_package_prefix(pkg))/'lib'/pkg/exe
            log=(args.evidence/(key+'.log')).open('w'); handles.append(log)
            procs[key]=subprocess.Popen([str(path),'--ros-args','-p','use_sim_time:=false',*params],stdout=log,stderr=subprocess.STDOUT)
        run(node,procs,args.rate,args.evidence)
    finally:
        for p in procs.values():
            if p.poll() is None: p.terminate()
        for p in procs.values():
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired: p.kill(); p.wait()
        for h in handles: h.close()
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()
        for key,p in procs.items():
            print(f'EXIT_CODE_{key}={p.returncode}',flush=True)
    assert len(procs)==3 and all(p.returncode==0 for p in procs.values())
    print('T15_SHUTDOWN_PASS',flush=True)
    print('T15_ALL_SCENARIOS_PASS',flush=True)


if __name__=='__main__':
    main()
