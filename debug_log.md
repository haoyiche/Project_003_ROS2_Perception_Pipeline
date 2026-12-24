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

## R5-02 / EXP034 - Stream watchdog and fault injection

Baseline: 40c638633a2ed7cf5fee21f087dd315d39577439. Its C++ CI run 51006307307 succeeded; it does not cover Python watchdog tests.

### Mechanism

The synchronizer observes the existing message_filters subscriptions before exact synchronization, without duplicate DDS subscriptions. It tracks per-channel callback counts and last receipt times, successful synchronization count and last sync time. A 50 ms timer uses STEADY_TIME; the read-only watchdog_timeout_ms parameter defaults to 400 (allowed 100 to 10000). STREAM_HEALTH JSON on /l3/stream_health reports state, missing inputs, counts and timeout. State changes are logged. STARTING is a startup grace state; HEALTHY means recent input callbacks and sync publication, INPUT_TIMEOUT means one or more inputs are overdue, and SYNC_TIMEOUT means inputs remain active but sync output is overdue. Timing uses greater-than comparison. The timer and subscriptions share an executor.

### Initial observed T13 and T09

The learner predicted HEALTHY INPUT_TIMEOUT SYNC_TIMEOUT for one omitted Mask, sustained Mask omission and continuous 1 ns Depth stamp mismatch. All three predictions matched. T13 used a separate installed synchronizer process, use_sim_time=true with no /clock publisher, 14 planned input groups per phase and approximately 80 ms between groups. Startup timed out with all four inputs missing. Sync counts after the ten phases were 14, 27, 27, 41, 41, 55, 55, 69, 69, 83. Final input counts were RGB=126, Depth=126, Mask=97 and CameraInfo=126. Expected and observed 83 output stamps matched exactly. One Mask omission lost one synchronized output without a final timeout; sustained omission and all-input silence reported INPUT_TIMEOUT; an actual Best Effort Mask publisher with a Reliable subscriber produced graph evidence and RELIABILITY warnings; 1 ns Depth skew with all inputs arriving produced SYNC_TIMEOUT. All recoveries succeeded without restarting the synchronizer. T13 shutdown passed. T09 existing historical C++ three-node regression passed with seven sync/raw/base outputs and normal exits.

### Guided active modification

The learner selected omission period 2 and entered the prediction before execution: 2 7 HEALTHY. The additional phase intentionally omitted every 2th Mask in 14 groups. Actual new synchronized frames: 7; final watchdog state: HEALTHY; prediction fields matched: 3/3. The extended T13 verified 90 exact output stamps and normal process exit. This experiment distinguishes frequent isolated omissions from sustained stream timeout. The test edit was guided, not independent production implementation.

### Limits and reproduction

Run failure_injection/test_r5_stream_watchdog_live.py with ROS Jazzy, the built workspace, a log path as the first argument and optional omission period 2 or 3 as the second. These are synthetic source-side omissions and QoS mismatch, not measured network packet loss. Counts are callback and publication counts, not end-to-end delivery guarantees. HEALTHY is not a frame quality or loss-rate certification. The watchdog has no separate process or executor: a blocked executor or crashed node can also stop health messages. It does not independently determine root cause, guarantee a hard 400 ms deadline, clear unmatched filter buffers, or authorize robot motion. An intentional simulation pause may trigger a steady-clock timeout. Independent implementation remains a training target.
