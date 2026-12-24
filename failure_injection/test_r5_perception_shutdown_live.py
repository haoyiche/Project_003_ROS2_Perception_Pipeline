"""Exercise the installed perception entry point's signal lifecycle."""
import argparse
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--evidence', type=Path, required=True)
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)
    executable = Path(get_package_prefix('l3_perception_py')) / 'lib/l3_perception_py/perception_node'
    for sig in (signal.SIGTERM, signal.SIGINT):
        for attempt in range(2):
            name = f'{sig.name}_{attempt + 1}'
            log = args.evidence / (name + '.log')
            with log.open('w') as handle:
                proc = subprocess.Popen([str(executable), '--ros-args', '-p', 'max_data_age_ms:=1000'], stdout=handle, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 20
                    while 'PERCEPTION_NODE_READY' not in log.read_text():
                        assert proc.poll() is None, log.read_text()
                        assert time.monotonic() < deadline, 'STARTUP_TIMEOUT'
                        time.sleep(.02)
                    time.sleep(.04 + attempt * .07)
                    assert proc.poll() is None
                    proc.send_signal(sig)
                    rc = proc.wait(timeout=5)
                    assert rc == 0, (name, rc, log.read_text())
                    assert 'Traceback (most recent call last)' not in log.read_text()
                    print(f'T15_{name}_EXIT_PASS', flush=True)
                finally:
                    if proc.poll() is None:
                        proc.kill(); proc.wait()
    log = args.evidence / 'invalid_parameter.log'
    with log.open('w') as handle:
        proc = subprocess.run([str(executable), '--ros-args', '-p', 'max_data_age_ms:=-1'], stdout=handle, stderr=subprocess.STDOUT, timeout=20)
    assert proc.returncode != 0 and 'INVALID_MAX_DATA_AGE_MS' in log.read_text(), log.read_text()
    print('T15_INVALID_STARTUP_STILL_FAILS_PASS', flush=True)
    print('T15_SIGNAL_LIFECYCLE_PASS', flush=True)


if __name__ == '__main__':
    main()
