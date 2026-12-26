"""Direct filter experiment: no DDS, executor, robot, or installed source edits."""
import json, sys, threading
from pathlib import Path
from geometry_msgs.msg import PointStamped
from message_filters import SimpleFilter, TimeSynchronizer

class InjectedFault(ValueError):
    pass

def make():
    filters=[SimpleFilter() for _ in range(4)]
    return filters, TimeSynchronizer(filters, queue_size=10)

def feed(filters, stamp):
    for i, f in enumerate(filters):
        m=PointStamped()
        m.header.stamp.sec=stamp
        m.header.frame_id='camera_optical_frame'
        m.point.x=float(i)
        f.signalMessage(m)

def validate(msgs):
    assert len(msgs)==4
    stamps=[(m.header.stamp.sec,m.header.stamp.nanosec) for m in msgs]
    assert len(set(stamps))==1
    assert [m.point.x for m in msgs]==[0.,1.,2.,3.]
    return stamps[0][0]

def lock_state(sync):
    acquired=sync.lock.acquire(blocking=False)
    if acquired:
        sync.lock.release()
    return 'FREE' if acquired else 'HELD'

def main():
    ev=Path(sys.argv[1]); mode=sys.argv[2]
    fs,sync=make(); outputs=[]; attempts=[]; inside=[]
    def callback(*msgs):
        t=validate(msgs)
        attempts.append(t)
        inside.append(lock_state(sync))
        if mode=='fault' and len(attempts)==1:
            raise InjectedFault('INTENTIONAL_CALLBACK_FAILURE')
        outputs.append(t)
    sync.registerCallback(callback)
    if mode=='normal':
        feed(fs,100); feed(fs,200)
        assert outputs==[100,200],outputs
        assert lock_state(sync)=='FREE'
        print('EXP041_NORMAL_BASELINE_PASS',outputs,flush=True)
        return
    assert mode=='fault'
    try:
        feed(fs,100)
    except InjectedFault as exc:
        print('EXP041_EXCEPTION_PROPAGATED',repr(exc),flush=True)
    else:
        raise AssertionError('EXPECTED_CALLBACK_EXCEPTION_NOT_PROPAGATED')
    assert attempts==[100] and outputs==[]
    after=lock_state(sync)
    print('EXP041_CALLBACK_LOCK='+inside[0],flush=True)
    print('EXP041_POST_EXCEPTION_LOCK='+after,flush=True)
    print('EXP041_PENDING_STAMPS='+json.dumps([sorted(q) for q in sync.queues]),flush=True)
    started=threading.Event(); errors=[]
    def next_feed():
        started.set()
        try:
            feed(fs,200)
        except Exception as exc:
            errors.append(repr(exc))
    # A stuck lock cannot hang the parent runner; worker is confined to this process.
    worker=threading.Thread(target=next_feed,daemon=True)
    worker.start(); assert started.wait(2)
    worker.join(1)
    outcome='BLOCKED' if worker.is_alive() else 'COMPLETED'
    observed=[inside[0],after,outcome]
    predicted=(ev/'prediction.txt').read_text().split()
    result={'predicted':predicted,'observed':observed,'callback_attempts':attempts,'successful_outputs':outputs,'worker_errors':errors,'pending_stamps':[sorted(q) for q in sync.queues]}
    (ev/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print('EXP041_OBSERVED='+' '.join(observed),flush=True)
    print('EXP041_RESULT='+json.dumps(result,sort_keys=True),flush=True)
    print('PREDICTION_MATCH_COUNT='+str(sum(x==y for x,y in zip(predicted,observed)))+'/3',flush=True)
    print('EXP041_FAULT_OBSERVATION_COMPLETE',flush=True)

if __name__=='__main__': main()
