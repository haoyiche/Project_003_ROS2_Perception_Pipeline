# EXP041 / R7-01: message_filters exception boundary

## Goal and version
Study the real installed TimeSynchronizer implementation, not a replacement model. ROS2 Jazzy, Python 3.12.3, message_filters 4.11.17, Debian build `4.11.17-1noble.20260912.163757`, project baseline `b0cc2495f28dd20fc54739dd2e4f18e50748a9b3`. Upstream tag 4.11.17 resolves to `360e0ec6601ec7ae7ac394aec723f08d31ed43b6`. BSD license. [Pinned implementation](https://github.com/ros2/message_filters/blob/360e0ec6601ec7ae7ac394aec723f08d31ed43b6/src/message_filters/__init__.py) and [SimpleFilter](https://github.com/ros2/message_filters/blob/360e0ec6601ec7ae7ac394aec723f08d31ed43b6/src/message_filters/simple_filter.py). Relevant function bodies were reviewed against the installed excerpt; full-file identity is reported separately:

- `__init__.py`: installed Git blob `d89cb62b9da5917e41c29bc7f569a28711a7f01e`, upstream `d89cb62b9da5917e41c29bc7f569a28711a7f01e`, byte-identical = `true`.
- `simple_filter.py`: installed Git blob `7646dadd102630ffcee9d851f0e60ff0e47fb330`, upstream `7646dadd102630ffcee9d851f0e60ff0e47fb330`, byte-identical = `true`.

## Mechanism
Subscriber.callback -> SimpleFilter.signalMessage -> TimeSynchronizer.add -> TimeSynchronizer.signalMessage -> application callback. Direct filters reproduce the latter chain without DDS or an executor. Each input owns a stamp-keyed dictionary; queue_size=10 caps its entries. The tested implementation matches the intersection of stamps, calls the business callback while holding the non-reentrant lock, then removes matched entries, prunes older stamps and releases the lock. A raised exception skips both cleanup and unlock. Catching it outside add is too late. A finally or with block alone would release the lock but does not define how pending messages or partial business side effects should be handled.

## Prediction and observed evidence
Normal baseline outputs [100, 200]. Learner's original prediction HELD HELD BLOCKED exactly matched all three observed outcomes. InjectedFault at stamp 100 propagated; all four dictionaries retained 100000000000 ns; no successful output. The next feed worker did not complete within the 1 s join. Worker was daemonized inside a bounded standalone process; no installed code was edited. This demonstrates a reproducible stuck-lock path, not an arbitrary proof about all deadlocks or all ROS2 versions.

## Learner's independent modification
The learner implemented guarded_callback(*msgs) using try/business(*msgs)/except InjectedFault as exc/report_error(exc). No manual lock release. Normal stamp 100 succeeded, stamp 200 produced INVALID_DEPTH and no successful output, stamp 300 recovered. Final outputs [100, 300], errors [INVALID_DEPTH]; after each feed lock FREE and all four queues empty. A separate synchronizer propagated RuntimeError(UNEXPECTED_BUG), and was not reused. Original scripts and observed evidence are archived unchanged; this note is a mentor synthesis, not a claimed independent learner explanation.

## Transfer and limits
For Project_003, expected data validation failures should be explicitly classified and reported at the appropriate business boundary without authorizing invalid poses. The present synchronizer on_sync only packages and publishes; the injected failure is not evidence that its production callback currently raises this exception. No production callback or /opt/ros file is changed. A failing error reporter or an unknown exception can still escape the guard; a damaged synchronizer must not be reused. Use fail-fast supervision/reinitialization for unexpected faults and design explicit state consistency for upstream repair. This experiment does not establish the root cause of EXP040's clock-dependent delivery anomaly. Long callbacks and concurrent execution have not been benchmarked. Independent implementation of the small guard is evidenced; redesigning the upstream lock and queue transaction remains unverified.

## Reproduce (from repository root)
```bash
source /opt/ros/jazzy/setup.bash
EV=$(mktemp -d)
cp experiments/EXP041_message_filters/evidence/prediction.txt "$EV/"
timeout 15s python3 -B -u experiments/EXP041_message_filters/test_exp041.py "$EV" normal
timeout 15s python3 -B -u experiments/EXP041_message_filters/test_exp041.py "$EV" fault
timeout 15s python3 -B -u experiments/EXP041_message_filters/test_exp041_guard.py
```
Expected outcomes apply to the pinned implementation; a different upstream version may behave differently. Compare the new result.json and actual markers, not only the process exit code. Original evidence stays unchanged. No ROS2 hardware or live DDS input is required. Git delivery is pending until the remote SHA is verified.
