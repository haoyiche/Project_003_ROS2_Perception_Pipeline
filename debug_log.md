# Level 3 R5 - Fault injection and debug log

## R5-01 / EXP033 - Freshness gate

Baseline: 61d0faaea3d10866386f6260430e65141e72f34f.
The preceding R4 final GitHub Actions job succeeded (run 51002544242).

### Mechanism

The production perception node validates the four headers and then checks capture timestamp age against its own ROS clock before image decoding and localization. Integer nanoseconds avoid floating-point boundary ambiguity. Startup read-only max_data_age_ms=250 and future_tolerance_ms=20 were used for T12. The default max_data_age_ms=0 disables the freshness check with a warning to preserve historical synthetic regression compatibility. This is not a deployed robot safety configuration.

The learner independently predicted that matching headers and valid static TF can still allow stale data through the old pipeline. With a 250 ms gate, 400 ms old input must be rejected before localization. Corrected terminology: the current project uses Level 2 RGB-D point localization, not FoundationPose. A rejection diagnostic is still published, with no centroid and publishable=false.

### Initial observed run

T12 passed 14 scenarios, 5 localizer calls and 9 rejected inputs. The accepted age boundaries were -20 ms and 250 ms inclusive. Both boundaries exceeded by 1 ns were rejected with their corresponding reason. The 400 ms stale frame and corrupted stale image were rejected without a localizer call. Clock-not-ready, zero stamp, invalid nanoseconds and mismatching headers were rejected. Recovery at 50 ms succeeded. T05 six functional scenarios and T09 historical three-node C++ pipeline regression passed with the freshness gate disabled; all respective subprocesses exited normally. T09 preserved the timestamp and output contract, including seven sync, raw and base outputs.

### Learner replay control

Before execution the learner entered the original capture stamp (999950000000 ns), predicted replay age (1050000000 ns) and reason (STALE_DATA). The same previously accepted timestamp was replayed after the simulated clock advanced by one second. Observed: INPUT_REJECTED, STALE_DATA, zero localizer calls for this replay. T12 now passed 15 scenarios with 5 localizer calls and 10 rejected inputs. This tests age relative to current ROS time, not duplicate suppression. The learner provided the timestamp calculation and predicted outcome; the helper insertion was guided.

### Reproduction and limits

Use failure_injection/test_r5_freshness_live.py with ROS Jazzy and the existing installed workspace. T12 uses an in-process server and driver with a SingleThreadedExecutor and controlled /clock via ROS messages. It does not yet prove enabled-gate propagation through a separate transformer process, exact output multiplicity for every case, system-clock operation, clock freeze/rollback detection, freshness after processing, or safety at the robot control endpoint. The 250 ms limit is a synthetic test parameter. C++ CI does not cover the Python freshness path. Further independent implementation practice remains needed.

The initial test and regressions were observed in the user terminal log. The additional replay test was verified in the local archive runner. No other workspace edits are included in this commit.
