"""T19: finite demo, real SIGINT and SIGTERM, repeated signal during cleanup."""
import argparse
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]


def run(ev, sig=None):
    tag=signal.Signals(sig).name if sig else 'FINITE'
    path=ev/tag
    logpath=ev/(tag+'.log')
    cmd=[sys.executable,'-B','-u',str(ROOT/'scripts/demo_perception.py'),'live','--evidence',str(path),
         '--cycles',str(0 if sig else 1),'--normal-seconds','2','--stale-seconds','1']
    with logpath.open('w') as log:
        p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        try:
            if sig:
                deadline=time.monotonic()+35
                while 'GUI_PHASE=NORMAL' not in logpath.read_text():
                    assert p.poll() is None and time.monotonic()<deadline,logpath.read_text()
                    time.sleep(.05)
                p.send_signal(sig)
                time.sleep(.05)
                if p.poll() is None: p.send_signal(sig)
            p.wait(timeout=60)
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
                try: p.wait(timeout=35)
                except subprocess.TimeoutExpired: p.kill(); p.wait()
    text=logpath.read_text(); print(text, end='',flush=True)
    assert p.returncode==0,(tag,p.returncode,text)
    want=tag if sig else 'FINITE_COMPLETE'
    assert 'DEMO_SHUTDOWN_PASS reason='+want in text,text
    if not sig:
        for label in ('NORMAL','STALE','RECOVERY'):
            assert 'DEMO_PHASE_PASS '+label in text
        assert 'DEMO_FINITE_PASS cycles=1' in text
    data=json.loads((path/'shutdown.json').read_text())
    assert data['reason']==want and len(data['children'])==1
    row=data['children'][0]
    assert row['name']=='launch' and row['rc']==0 and not row['escalated']
    launch=(path/'launch.log').read_text()
    pids=[int(x) for x in re.findall(r'process started with pid \[(\d+)\]',launch)]
    assert len(pids)==5,pids
    assert all(not Path(f'/proc/{pid}').exists() for pid in pids+[row['pid']]),pids
    print('T19_'+tag+'_PASS',flush=True)


def main():
    p=argparse.ArgumentParser(); p.add_argument('--evidence',type=Path,required=True); args=p.parse_args()
    args.evidence.mkdir(parents=True,exist_ok=True)
    for sig in (None,signal.SIGINT,signal.SIGTERM): run(args.evidence,sig)
    print('T19_ALL_SCENARIOS_PASS',flush=True)


if __name__=='__main__': main()
