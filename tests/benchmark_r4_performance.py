"""EXP032: local batch benchmark, ROS round-trip, and instrumented stage timing."""
import argparse
import contextlib
import json
import math
import os
import platform
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from tf2_ros import StaticTransformBroadcaster
from l3_interfaces.msg import LocalizationDiagnostic as Msg
from test_r3_static_tf import make_transform
from test_r4_cpp_parity_live import make_input, xyz

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / 'ros2_ws/src/l3_perception_cpp'
SOURCE = ROOT / 'ros2_ws/src/l3_perception_py/l3_perception_py/coordinate_transformer.py'
INPUT = '/l3/localization_diagnostic'
OUTPUT = '/l3/localization_diagnostic_base'


def stats(label, ns):
    assert ns and all(x >= 0 for x in ns), label
    s = sorted(ns)
    med = statistics.median(s) / 1000
    p95 = s[math.ceil(.95 * len(s)) - 1] / 1000
    print(f'{label}: n={len(s)} median_us={med:.3f} p95_us={p95:.3f}')
    return {'n': len(s), 'median_us': med, 'p95_us': p95}


def batch(evidence, tmp):
    exe = tmp / 'batch'
    subprocess.run(['g++','-std=c++17','-O3','-DNDEBUG','-Wall','-Wextra',
                    '-Wpedantic','-I/usr/include/eigen3',
                    str(ROOT/'src_cpp/r4_04_batch_benchmark.cpp'),'-o',str(exe)],check=True)
    raw = subprocess.check_output([str(exe)], text=True)
    (evidence/'eigen_batch.log').write_text(raw)
    cpp = [int(l.split()[1]) for l in raw.splitlines() if l.startswith('SAMPLE_NS ')]
    cpp_err = float(next(l.split()[1] for l in raw.splitlines() if l.startswith('MAX_COMPONENT_ERROR ')))
    cpp_sum = float(next(l.split()[1] for l in raw.splitlines() if l.startswith('CHECKSUM ')))
    assert len(cpp)==60 and cpp_err <= 1e-9
    i = np.arange(640*480)
    p = np.asfortranarray(np.vstack(((i%640)*.001,(i//640)*.001,1+(i%17)*.01)))
    R = np.array([[-2/3,2/15,11/15],[2/3,-1/3,2/3],[1/3,14/15,2/15]],order='F')
    t = np.array([.3,-.1,.8])[:,None]
    out = np.empty_like(p,order='F')
    x,y,z = p
    ref = np.vstack(((-10*x+2*y+11*z)/15+.3,(10*x-5*y+10*z)/15-.1,(5*x+14*y+2*z)/15+.8))
    def compute():
        np.matmul(R,p,out=out)
        np.add(out,t,out=out)
    def verify():
        assert np.isfinite(out).all()
        err = float(np.max(np.abs(out-ref)))
        assert err <= 1e-9
        return err
    compute(); verify()
    for _ in range(10): compute()
    py=[]
    for _ in range(60):
        a=time.perf_counter_ns(); compute(); b=time.perf_counter_ns()
        py.append(b-a)
    py_err=verify(); py_sum=float(out.sum())
    assert math.isclose(py_sum,cpp_sum,rel_tol=1e-12,abs_tol=1e-7)
    print(f'BATCH_REFERENCE_ERRORS eigen={cpp_err:.3e} numpy={py_err:.3e}')
    summary={'eigen':stats('EIGEN_BATCH',cpp),'numpy':stats('NUMPY_BATCH',py)}
    print('NUMPY_TO_EIGEN_MEDIAN_RATIO=',summary['numpy']['median_us']/summary['eigen']['median_us'])
    print('EXP032_BATCH_PARITY_PASS')
    return {'samples_ns':{'eigen':cpp,'numpy':py},'summary':summary,
            'max_component_error':{'eigen':cpp_err,'numpy':py_err},'checksum':{'eigen':cpp_sum,'numpy':py_sum}}


def executable(pkg,name):
    return [str(Path(get_package_prefix(pkg))/'lib'/pkg/name)]


def nodes(evidence, commands, mode, samples):
    """One outstanding request at a time; alternate order; no timing probes in baseline nodes."""
    node=rclpy.create_node('exp032_'+mode+'_driver')
    processes={}; handles={}; received={}; pubs={}; subs={}
    seq=0
    timings={k:[] for k in commands}
    def callback(key):
        def receive(msg):
            received[key]=(time.perf_counter_ns(),msg)
        return receive
    def wait(condition,timeout=20):
        deadline=time.monotonic()+timeout
        while not condition():
            for key,p in processes.items():
                if p.poll() is not None: raise RuntimeError(f'NODE_EXITED {key}: {p.returncode}')
            if time.monotonic()>=deadline: raise TimeoutError('EXP032_WAIT_TIMEOUT '+mode)
            rclpy.spin_once(node,timeout_sec=.05)
    def exchange(key,allow_missing=False):
        nonlocal seq
        seq+=1
        msg=make_input(101,seq)
        x=.2+(seq%17)*.001
        msg.diagnostic_centroid_m.x=x
        received.pop(key,None)
        start=time.perf_counter_ns()
        pubs[key].publish(msg)
        wait(lambda:key in received and received[key][1].header.stamp==msg.header.stamp)
        end,result=received.pop(key)
        assert end>=start and result.header.stamp==msg.header.stamp
        assert result.valid_point_count==8 and not result.publishable
        if allow_missing and result.status=='TF_UNAVAILABLE':
            assert not result.has_diagnostic_centroid and np.isnan(xyz(result)).all()
            return None
        assert result.status=='DIAGNOSTIC_ONLY' and result.reason=='' and result.has_diagnostic_centroid
        assert result.header.frame_id=='base_link'
        np.testing.assert_allclose(xyz(result),[.2,x-.1,1.8],rtol=0,atol=1e-9)
        return {'seq':seq,'ns':end-start}
    try:
        for key,command in commands.items():
            inp=f'/l3/bench/{mode}/{key}/in'; out=f'/l3/bench/{mode}/{key}/out'
            handles[key]=(evidence/f'{mode}_{key}.log').open('w')
            processes[key]=subprocess.Popen(command+['--ros-args','--log-level','WARN',
                '-r',f'__node:=exp032_{mode}_{key}','-r',f'{INPUT}:={inp}','-r',f'{OUTPUT}:={out}'],
                stdout=handles[key],stderr=subprocess.STDOUT)
            pubs[key]=node.create_publisher(Msg,inp,5)
            subs[key]=node.create_subscription(Msg,out,callback(key),5)
        broadcaster=StaticTransformBroadcaster(node)
        wait(lambda:all(pubs[k].get_subscription_count()==1 and subs[k].get_publisher_count()==1 for k in commands)
             and node.count_subscribers('/tf_static')>=2)
        s=math.sqrt(.5)
        tf=make_transform('base_link','camera_optical_frame',(.3,-.1,.8),(0.,0.,s,s),Time(sec=100))
        for _ in range(20):
            broadcaster.sendTransform(tf)
            ready=[exchange(k,allow_missing=True) is not None for k in commands]
            if all(ready): break
        else: raise TimeoutError('EXP032_TF_NOT_READY')
        keys=list(commands)
        for i in range(20+samples):
            for key in (keys if i%2==0 else keys[::-1]):
                result=exchange(key)
                if i>=20: timings[key].append(result)
    finally:
        for p in processes.values():
            if p.poll() is None:
                p.terminate()
                try: p.wait(timeout=5)
                except subprocess.TimeoutExpired: p.kill(); p.wait()
        for f in handles.values(): f.close()
        node.destroy_node()
    assert all(p.returncode==0 for p in processes.values()), {k:p.returncode for k,p in processes.items()}
    assert all(len(v)==samples for v in timings.values())
    return timings


def replace_once(source,old,new):
    assert source.count(old)==1, ('PROFILE_SOURCE_MISMATCH',old)
    return source.replace(old,new,1)


def profile_commands(evidence,tmp):
    # Actual source, temporary copies only. Do not patch production files.
    cp=tmp/'profile_pkg'; shutil.copytree(PKG,cp)
    path=cp/'src/coordinate_transformer_cpp.cpp'; text=path.read_text()
    text=replace_once(text,'#include "transform_math.hpp"','#include "transform_math.hpp"\n#include <chrono>\n#include <iostream>')
    old='                const auto tf = buffer_.lookupTransform('
    text=replace_once(text,old,'                const auto profile_a = std::chrono::steady_clock::now();\n'+old)
    old='                const auto& r = tf.transform.rotation;'
    text=replace_once(text,old,'                const auto profile_b = std::chrono::steady_clock::now();\n'+old)
    old='                result.diagnostic_centroid_m.x =\n                    converted.x();'
    text=replace_once(text,old,'''                const auto profile_c = std::chrono::steady_clock::now();
                std::cout << "PROFILE " << msg.header.stamp.nanosec << " "
                    << std::chrono::duration_cast<std::chrono::nanoseconds>(profile_b-profile_a).count() << " "
                    << std::chrono::duration_cast<std::chrono::nanoseconds>(profile_c-profile_b).count() << std::endl;
'''+old)
    path.write_text(text)
    build=tmp/'profile_build'
    with (evidence/'profile_build.log').open('w') as log:
        subprocess.run(['cmake','-S',str(cp),'-B',str(build),'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF'],stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['cmake','--build',str(build),'--parallel','2'],stdout=log,stderr=subprocess.STDOUT,check=True)
    text=SOURCE.read_text()
    text=replace_once(text,'import math\n','import math\nimport time\n')
    old='                transform = self.buffer.lookup_transform('
    text=replace_once(text,old,'                profile_a = time.perf_counter_ns()\n'+old)
    old='                converted = do_transform_point('
    text=replace_once(text,old,'                profile_b = time.perf_counter_ns()\n'+old)
    old='                result.diagnostic_centroid_m = q'
    text=replace_once(text,old,'''                profile_c = time.perf_counter_ns()
                print("PROFILE", msg.header.stamp.nanosec, profile_b-profile_a, profile_c-profile_b, flush=True)
'''+old)
    profile_py=tmp/'profile_py.py'
    profile_py.write_text(text+'\n\nif __name__ == "__main__":\n    main()\n')
    return {'py':[sys.executable,'-u',str(profile_py)],'cpp':[str(build/'coordinate_transformer_cpp')]}


def profile(evidence,tmp):
    commands=profile_commands(evidence,tmp)
    timings=nodes(evidence,commands,'profile',100)
    result={}
    for key,samples in timings.items():
        wanted={s['seq'] for s in samples}
        stages={}
        for l in (evidence/f'profile_{key}.log').read_text().splitlines():
            if l.startswith('PROFILE '):
                _,seq,tf,math_ns=l.split()
                if int(seq) in wanted:
                    assert int(seq) not in stages
                    stages[int(seq)]={'tf_ns':int(tf),'math_ns':int(math_ns)}
        assert set(stages)==wanted,(key,len(stages),len(wanted))
        result[key]={'samples':stages,'summary':{
            'tf':stats(key.upper()+'_TF_LOOKUP',[v['tf_ns'] for v in stages.values()]),
            'math':stats(key.upper()+'_MATH_PATH',[v['math_ns'] for v in stages.values()])}}
    print('EXP032_PROFILE_PASS')
    return result


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--evidence',type=Path,required=True)
    evidence=parser.parse_args().evidence.resolve(); evidence.mkdir(parents=True,exist_ok=True)
    with (evidence/'environment.txt').open('w') as log,contextlib.redirect_stdout(log):
        print('commit=',subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip())
        print(platform.platform()); print(sys.version); print('numpy=',np.__version__)
        print('threads=',{k:os.environ.get(k) for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS')})
        print(subprocess.check_output(['g++','--version'],text=True)); print(subprocess.check_output(['lscpu'],text=True)); np.show_config()
    def save(name,data): (evidence/name).write_text(json.dumps(data,indent=2)+'\n')
    with tempfile.TemporaryDirectory(prefix='exp032_') as name:
        tmp=Path(name)
        save('batch.json',batch(evidence,tmp))
        rclpy.init(args=[])
        try:
            commands={'py':executable('l3_perception_py','coordinate_transformer'),
                      'cpp':executable('l3_perception_cpp','coordinate_transformer_cpp')}
            timings=nodes(evidence,commands,'baseline',200)
            summary={k:stats(k.upper()+'_NODE_RTT',[s['ns'] for s in v]) for k,v in timings.items()}
            print('PY_TO_CPP_RTT_MEDIAN_RATIO=',summary['py']['median_us']/summary['cpp']['median_us'])
            save('rtt.json',{'samples':timings,'summary':summary})
            print('EXP032_NODE_PARITY_PASS')
            save('profile.json',profile(evidence,tmp))
        finally: rclpy.try_shutdown()
    print('EXP032_ALL_SCENARIOS_PASS')

if __name__=='__main__': main()
