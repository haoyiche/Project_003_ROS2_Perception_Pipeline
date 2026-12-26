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

## R5-03 / EXP035 - TF lookup direction and mislabeled transform fault

Baseline: c4fc1a64fdf69d2dfdc7e01103654eca0b781eb7.

### Mechanism and observed results

The production C++ transformer now checks the TF response header.frame_id (target base_link) and child_frame_id (source message frame) before applying Eigen mathematics. A direction mismatch publishes TF_PROCESSING_ERROR / TF_DIRECTION_MISMATCH with the original source header, no centroid, NaN coordinates, preserved point count and publishable=false. The learner independently predicted the six coordinates before execution: -1 1 3 2 0 3. T14 used a synthetic direct optical-to-base transform, +90 degrees about Z and translation (1,0,0) m, with input (1,2,3) m. The production node returned (-1,1,3); the reverse-lookup mutant without a guard returned (2,0,3) under a base_link label; its Euclidean error was 3.162277660168 m. The guarded reverse mutant rejected the result. All six predicted components matched within 1e-9. Mutants were generated from the production source in temporary packages and compiled separately, not deployed. The test runner uses distinct output topics in an isolated ROS domain.

At stamp 102 the broadcaster intentionally used inverse rotation and translation values under the correct frame labels. The production guard accepted the mislabeled transform and produced (2,0,3); the unguarded reverse mutant accidentally produced the expected (-1,1,3) by double inversion. The independent analytical reference detected the numerical error; labels alone cannot validate calibration. Correct transform values at stamp 104 restored the production result. T14 observed three responses per case (one per node, in a bounded observation window), all with publishable=false; all three processes exited 0. T10 existing Python/C++ parity regression passed, including normal capture-time queries, TF missing/extrapolation, rejected input, and recovery, with both processes exiting 0. The guided mutant construction and broadcaster fault values are not evidence of independent C++ implementation. The Python transformer did not receive a new direction guard in this unit. No hardware calibration, physical safety or control authorization is claimed.

### CI dependency incident and proposed repair

Remote CI run 51546856856 (job 159309033351) for the baseline failed in the C++ link step on 2026-12-24. The install log recorded 11 package upgrades, including rclcpp 28.1.23 to 28.1.24, and the linker reported an undefined reference from librclcpp.so to rcl_timer_set_on_schedule_change_callback. No GTest cases ran. The baseline changed only the Python synchronizer, fault test and debug log. A mixed ROS package version is a plausible explanation, not yet proven because the failed run did not record the rcl version. The workflow now explicitly requests ros-jazzy-rcl together with ros-jazzy-rclcpp, records both versions, and checks shared-library relocations with ldd -r before compilation. A subsequent remote run must confirm compatibility and all ten C++ tests. This is not a pinned dependency lock or complete reproducibility solution. The local EXP035 result is separate from this remote incident. Current CI does not execute the live T14 DDS fault test.

### Reproduction

Source the built ROS Jazzy overlay and run failure_injection/run_r5_direction_fault.sh with an existing writable evidence directory. T10 is tests/test_r4_cpp_parity_live.py. The original T14 and T10 logs and prediction are retained in the local EXP035 evidence directory; the archive runner verifies them before staging.

## R5-04 / EXP036 - Integrated reliability and shutdown lifecycle

### Prior prediction and integrated fault behavior

The learner chose 10 Hz and predicted INPUT_EXPIRED INPUT_TIMEOUT TF_UNAVAILABLE. The actual codes were STALE_DATA INPUT_TIMEOUT TF_UNAVAILABLE (2/3 exact codes; the first correctly identified expiration conceptually). A complete stale frame with 513 points and missing TF was rejected as STALE_DATA before the budget and TF paths. Fresh over-budget input was rejected as POINT_BUDGET_EXCEEDED; empty depth propagated NO_VALID_DEPTH; fresh input without TF propagated TF_UNAVAILABLE / LookupException. Nine stale groups missing Mask and nine skewed groups yielded no sync/raw/base outputs, with INPUT_TIMEOUT and SYNC_TIMEOUT respectively. Normal input recovered without node restart. Each complete frame had exactly one sync, raw and base result (308 per stream, including 300 normal groups); no diagnostic was authorized for control.

### Observed initial failure and repair

The initial T15 functional and resource checks passed but the perception process returned 1 during SIGTERM teardown, while sync and transformer returned 0. Its traceback showed RCLError while initializing WaitSet with an invalid ROS context. This is consistent with asynchronous context shutdown racing the executor. The production perception entry point now owns SIGINT/SIGTERM handling (SignalHandlerOptions.NO): handlers set a stop flag, bounded SingleThreadedExecutor.spin_once checks the flag, executor shutdown precedes node destruction and context shutdown. No blanket RCLError suppression is added. The guided change was verified with two idle exits per signal, invalid startup still failing, a full T15 rerun and legacy T05. The independent learning evidence is the original prediction and rate selection; the shutdown implementation was guided, not independently authored. Other nodes' signal lifecycles were not changed.

### Measured runs (synthetic, 10 Hz target)

| Run | Actual Hz | Duration s | P50 ms | P95 ms | Max ms | Exit codes sync/perception/transformer |
|---|---:|---:|---:|---:|---:|---|
| Initial (failed teardown) | 9.9171 | 30.251 | 4.0876 | 4.8268 | 5.6712 | 0/1/0 |
| After repair | 9.9231 | 30.232 | 4.0215 | 5.0072 | 5.6692 | 0/0/0 |

Repaired-run sampled resource usage (single-core CPU percentage, RSS MiB):

| Process | CPU % | RSS start | RSS end | Sampled RSS max |
|---|---:|---:|---:|---:|
| sync | 4.267 | 72.2852 | 72.2852 | 72.2852 |
| perception | 2.812 | 90.7227 | 90.7500 | 90.7500 |
| transformer | 0.496 | 31.9648 | 31.9648 | 31.9648 |

Repaired run resource samples: 32. Initial and repaired local evidence directories: `ai_lab_exp036.YYPnzkm0` and `ai_lab_exp036_repair.UbWNQXXq`. Reproduce with the installed Jazzy workspace and `failure_injection/test_r5_system_reliability_live.py --rate 10 --evidence <new-directory>` and `failure_injection/test_r5_perception_shutdown_live.py --evidence <new-directory>` in isolated ROS domains.

### Limits

This is sequential synthetic small-image traffic, not hardware camera or DINO inference, saturation throughput, hard real-time, a long-duration soak or leak proof. The latency includes driver publication through received base diagnostic; RSS samples are not a continuous peak or unique memory. A signal requests cooperative shutdown, so a blocked callback can still delay exit. The timeout is not a hard deadline. T15 uses valid synthetic static TF; actual physical calibration and controller safety are unverified. R5-03 CI repair was observed successful in GitHub Actions run 51550098439: rcl 9.2.12 and rclcpp 28.1.24, linkage precheck, clean build and 10/10 C++ tests. CI does not run T15 or the Python signal tests. Dependencies are not fully pinned.

## R6-01 / EXP037 - Installed ROS 2 launch and configuration contracts

Baseline: 79f37d49ef393127ce846348709de6a82a666a1e. R5 delivery CI #7 (51552812635) completed successfully; that CI covers C++ build and math tests, not the live Python/Launch pipeline.

### Mechanism

pipeline.launch.py declares startup arguments, resolves LaunchConfiguration values through typed ParameterValue (int/bool), and starts rgbd_synchronizer, perception_node and coordinate_transformer_cpp. setup.py installs the launch entrypoint and package.xml declares runtime dependencies. demo_tf defaults to false; IfCondition enables a synthetic static TF only for tests. The legacy rgbd_source publishes an already-assembled RGBDFrame and would bypass synchronization, so it is not started by this launch. An external four-topic input and real TF are expected in non-demo mode. Launch organizes processes; DDS discovery still determines readiness. Launch arguments do not make read-only startup parameters dynamically writable.

### Evidence and learner prediction

The first attempt entered only one status token and stopped before the experiment. The subsequent pre-run prediction was DIAGNOSTIC_ONLY INPUT_REJECTED, matching both observations (2/2). T16 used ROS_DOMAIN_ID=93, system clock and synthetic 3x3 frames. Profile A: queue=10, age limit=1000 ms, watchdog=400 ms, demo_tf=true. Profile B: queue=5, age limit=100 ms, watchdog=400 ms, demo_tf=false. Actual parameter services verified integer and boolean values. TF presence/absence was checked. Each profile sent nominally fresh, 200 ms old, and fresh groups. A returned three valid diagnostic centroids; B returned raw valid/TF_UNAVAILABLE, raw and base INPUT_REJECTED/STALE_DATA, then raw valid/TF_UNAVAILABLE. Input/output stamp multiplicity, centroid/NaN, frames, point counts and publishable=false were verified. Both launch exit codes were 0 and all expected child processes finished cleanly. T16_ALL_SCENARIOS_PASS. Raw freshness behavior is isolated from TF by checking raw output; queue size, age and demo TF vary together, so this is not a controlled test of queue performance. No automatic restart or readiness guarantee, real camera calibration, sim-clock replay, long-term robustness or control authorization is demonstrated. The learner predicted the two outcomes; independent launch authoring is not yet demonstrated.

### Reproduction

Build and source the Jazzy overlay, then run ROS_DOMAIN_ID=93 python3 -B -u tests/test_r6_launch_live.py --evidence <existing-writable-directory> in an unused isolated ROS domain. The original prediction, launch arguments, T16 and per-profile logs remain in the local evidence directory. For manual startup use ros2 launch l3_perception_py pipeline.launch.py --show-args and explicitly choose demo_tf only for synthetic experiments. This archive checks existing logs and sources without rerunning the tests.

## R6-02 / EXP038 - Rosbag2 replay clocks and static TF readiness

Baseline: 1a7a52572b26662c2c53fa084779f957596cdc06. CI #8 (51556387064) succeeded for the existing C++ build/math suite; live Rosbag2 validation is local.

### Mechanism and evidence

Record six synthetic RGB-D groups (four nominally 150 ms old, one originally 2 s old, one depth header offset by 1 ns) over DDS with ros2 bag record / SQLite3: six messages per sensor topic and one /tf_static, 25 total. Record input messages only, not localization outputs. Check serialized header stamps and topic counts. ROS time follows system time when use_sim_time=false; use_sim_time=true follows /clock from the player. The 1000 ms freshness gate uses ROS time, while the synchronizer watchdog uses steady time. History is not made fresh by changing message headers.

Original prior prediction: INPUT_REJECTED DIAGNOSTIC_ONLY INPUT_EXPIRED. Actual: INPUT_REJECTED DIAGNOSTIC_ONLY STALE_DATA (2/3 exact, correct conceptual distinction; STALE_DATA is the contract). Wall playback: all five synchronized groups rejected STALE_DATA. Bag-clock playback: four normal groups produce camera and base diagnostic centroids, one originally stale group remains rejected; skewed group produces no synchronized output in either profile. Exact stamp multiplicity, coordinate frames, diagnostic/NaN contracts, and publishable=false checked. Normal camera centroid (0.000625,0.000625,1.0) m; base reference (1.3,-0.100625,0.799375) m. Clock sample counts wall=0, sim=106; both launches and expected child processes exit cleanly. Same-bag SHA256 verified before and after final dual replay, checked again at archive. T17_ALL_SCENARIOS_PASS.

### Failure and repair

Original sim replay: all four normal raw outputs valid, base TF_UNAVAILABLE/LookupException, stale rejection propagates. Initial repair incorrectly assumed static TF first; actual SQLite3 order is 24 sensor messages followed by /tf_static (25/25, 284.522 ms after the last sensor record). This supports late TF arrival as the explanation of the observed failure; reason for late recording not established. V2 static preload encountered AttributeError because installed qos_check_compatible returns a tuple, not an object with .compatibility. V3 tuple unpacking validated on the installed API, actual endpoints both OK. Extract exact original TFMessage from read-only SQLite3 and preload it via one reliable/transient-local publisher while sensor playback is paused. Check payload equality, then separate C++ diagnostic probe confirms real transform readiness (first attempt in both profiles); discard probe from bag-output accounting, destroy probe publisher, resume four sensor topics with ros2 bag play. No generated replacement TF, no header rewrite, no production algorithm change, no disabling freshness. Original failure and repair logs preserved locally. This intentionally changes cross-topic delivery order for one fixed calibration; not strict chronological replay or a general solution for dynamic TF, arbitrary bags, multi-transform static histories or clock jumps. A readiness probe is not a physical calibration check. New-record path exists but the final repaired test was run by reusing the original bag; recording evidence is from the original experiment. Independent authoring of the full replay harness is not demonstrated.

### Reproduction and evidence

In sourced ROS 2 Jazzy overlay with rosbag2, SQLite3 plugin and an unused isolated ROS domain, run `python3 -B -u tests/test_r6_rosbag_live.py --evidence <new-writable-directory> --reuse-bag-from <original-evidence-directory>` (original directory must contain manifest.json and input_bag). Without --reuse-bag-from the harness records a new synthetic bag. Final evidence includes original prediction, manifest, t17.log, launch/player logs, replay_summary.json and bag_info.txt. Original evidence: ai_lab_exp038.BlfMW2Xf; debug: ai_lab_exp038_debug.9ZRIfkbM; V1: ai_lab_exp038_repair.clcOseUd; V2: ai_lab_exp038_repair_v2.d12GFOv9; successful V3: ai_lab_exp038_repair_v3.orlzStJ9. Bag files remain local; SHA256: {"input_bag_0.db3": "c8840e82c968a30a17aa9d61c2fa5466260ee9d51de382a3e40fbb6ef0c2295d", "metadata.yaml": "fe0a7a49c160d3feec36a5d0d6297ee3f37a93278e679469ff57f1da35f4b029"}. No runtime replay performed by this archive.

## R6-03 / EXP039 - Diagnostic PointCloud2, Marker and RViz2

Baseline: cc1e1f859259ea23f2e24bd5084d8263bd72ecbe. The optional visualization node is enabled with visualize:=true; defaults remain external inputs, demo_tf=false and visualize=false. setup.py installs the RViz configuration and executable; package.xml declares sensor_msgs_py and visualization_msgs. No modification to the localization algorithm or C++ transformer.

### Mechanism and prediction

The diagnostic visualizer subscribes to /l3/rgbd_frame and /l3/localization_diagnostic_base. It validates synchronized headers, camera frame, freshness, image and point budgets, depth and intrinsics; back-projects masked finite positive depths using X=(u-cx)Z/fx and Y=(v-cy)Z/fy; publishes FLOAT32 XYZ candidates (not filtered clusters) in the original optical frame and stamp. The Marker is a 15 mm sphere, namespace diagnostic_centroid_only, id 0, in base_link; ADD only for a finite, fresh, non-publishable DIAGNOSTIC_ONLY centroid with positive point count. Invalid input clears the cloud or sends DELETE for the marker as appropriate; independent steady-clock expiry (800 ms default, 50 ms timer) clears old displays during stream loss. Marker lifetime is also set. These are diagnostics, not a grasp pose, object extent or control authorization.

Pre-run learner prediction for fx=400: camera X=0.0003125 m and base Y=-0.1003125 m, both match actual (2/2). With the same 3x3 sample, eight valid points at Z=1 m, fy=200, cx=cy=1, changing only fx=200 to 400 halves horizontal span from 10 to 5 mm. Camera centroid changes from (0.000625,0.000625,1) to (0.0003125,0.000625,1); base centroid changes from (1.3,-0.100625,0.799375) to (1.3,-0.1003125,0.799375), using (Z+0.3,-X-0.1,0.8-Y). T18 checks independently calculated XYZ, binary field layout/offsets, stamp, frame, marker identity and pose, publishable=false, stale and empty-depth clearing, steady expiry and recovery. Automated launch and all five children finished cleanly: T18_ALL_SCENARIOS_PASS.

### Actual GUI evidence and known defect

Installed config uses base_link, TF, Grid, /l3/candidate_cloud and /l3/diagnostic_marker. First bounded demo completed three cycles and shut down cleanly; its automatic 39-second closure was not a crash. Temporary continuous demo changed the view distance to 0.5 m and focal point to (1.3,-0.1,0.8), with 30s NORMAL, 8s STALE and 30s RECOVERY phases. Learner screenshot confirms Fixed Frame base_link, Global Status Ok, PointCloud2 and Marker Status Ok, blue candidates and green sphere. Learner explicitly confirmed both disappearing during STALE and reappearing during RECOVERY. GUI log records OpenGL 4.5 and cloud subscription. Continuous session ran approximately six minutes; final stream health reported 1918 synchronized inputs. Terminal transcript shows RVIZ_EXITED_CHECK_LOG followed by KeyboardInterrupt during subprocess wait at Ctrl+C. Exact RViz exit code/cause is unknown; do not claim a crash or clean driver exit. Launch escalated from SIGINT to SIGTERM after 5 s; all five children finished cleanly, and the learner's post-run ps check found no matching residual processes. This is a remaining temporary demo lifecycle defect, not a failure of the automated T18 shutdown test. The continuous driver and temporary view config are local evidence, not committed production code. Improve deterministic GUI/driver shutdown in R6-04 without masking exceptions.

### Reproduction and limits

After building and sourcing Jazzy and the overlay, run python3 -B -u tests/test_r6_visualization_live.py --evidence <existing-writable-directory> in an unused isolated ROS domain. Add --demo for the finite GUI sequence with a working display and RViz2 installed. Local evidence: ai_lab_exp039.PohqaIJ3 and ai_lab_exp039_gui.1U4tBMUN; screenshot, explicit observation confirmation and terminal transcript are in the learning conversation. The archive checks existing evidence without rerunning tests. Dynamic TF, real camera calibration, high-density clouds, all possible out-of-order display updates and independent visualizer authoring are not demonstrated; candidate cloud validity is not equivalent to a valid localization result. No robot actuation or safety guarantee. Current GitHub CI covers C++ build/math, not this GUI.

## R6-04 / EXP040 - Reproducible diagnostic demo and integration delivery

Baseline: 0904dbc35ae848106d22626a303680f2b4815aa4. Formal entry scripts/demo_perception.py supports live synthetic data (finite/headless or continuous GUI) and finite headless replay regression through T17. README documents the architecture, pinned Level 2 dependency, setup, commands and limitations. No changes to localization, synchronization or C++ transform algorithms.

### Lifecycle and callback compatibility

The supervisor owns SIGINT/SIGTERM handlers, records the first stop request, starts children in separate sessions and reaps RViz then Launch before destroying the observer and ROS context. Unexpected child exit or forced escalation is not accepted as success. The first T19 run failed before launch because rclpy signature inspection cannot inspect deque.append on this Python installation. The callback factory exposes exactly one message argument and closes over the correct deque(maxlen=64); preflight tested three independent queues with 70 entries and retention of the last 64. Actual T19 finite cycle checked 9 NORMAL, 5 STALE and 9 RECOVERY frames; finite completion, SIGINT and SIGTERM passed (repeat signal attempted if still alive). Each Launch exit rc=0, no supervisor escalation; five children finished cleanly and T19 checked their PIDs were gone. T19 ran before the subsequent launch clock-argument change; its original evidence is retained, not represented as a fresh run of all tests.

### Replay regression failure and mitigation

Original T17 regression wall mode passed; sim mode processed only two messages per input topic (8/24), producing two normal frames. Enhanced replay uses explicit reliable/volatile KEEP_LAST depth 32 and wait-for-all-acked 2000 ms, checks compatible endpoints, independently observes exact raw header stamps and checks synchronizer health counters. In the next sim run the observer received 24/24 but synchronizer callbacks counted rgb=2, depth=1, mask=1, camera_info=0, with zero synchronized frames. Wall mode remained correct. This locates the observed gap at the synchronizer input callback path, not a missing bag or missing TF; it does not uniquely identify middleware/executor root cause.

Added sync_use_sim_time to pipeline.launch.py, inheriting global use_sim_time by default. T17 explicitly uses false for the synchronizer, with perception and C++ TF set to the selected clock; exact sync uses message stamps and watchdog uses steady time. Actual parameter service results confirmed all false for wall, false/true/true for sim. Retained the previous QoS improvements, original bag, 1x playback, 1000 ms age gate and 5 s output wait. Final wall and sim runs each delivered 24/24 inputs at both observer and synchronizer and exact 5/5/5 synchronized/raw/base outputs. Wall rejected all five as STALE_DATA; sim localized four normal groups and rejected the originally stale group; the 1 ns skew group never synchronized. Sim observed 110 clock samples, wall zero. Original recorded static TF was preloaded unchanged and C++ readiness probe passed in both modes. Bag hashes unchanged. This successful controlled configuration is a mitigation, not proof of the precise cause or permanent elimination of intermittent loss. Final T18 regression passed fx=200/400 numeric contracts, stale and empty clearing, steady expiry, recovery and shutdown. T18 Launch required SIGINT-to-SIGTERM fallback for coordinate_transformer_cpp-3, diagnostic_visualizer-4, perception_node-2, rgbd_synchronizer-1, static_transform_publisher-5. All five children logged clean exits with matching start/exit PIDs; no SIGKILL, process death or traceback was found. T18 functional regression and bounded cleanup passed, but direct SIGINT shutdown did not pass for those children. This differs from the separately tested formal GUI supervisor, and is retained as a lifecycle limitation. Archive v1 rejected the fallback because its condition was stricter than T18; v2 verifies the exact fallback and clean exits rather than claiming no escalation.

### Actual GUI acceptance and remaining limits

Learner screenshot of the formal demo shows Global Status Ok, green diagnostic centroid and blue candidates. Learner pressed Ctrl+C once: DEMO_STOP_REQUEST=SIGINT, RViz and Launch both rc=0, requested=true and escalated=false; DEMO_SHUTDOWN_PASS reason=SIGINT. All five Launch children logged clean exit without escalation. This verifies the specific EXP039 Ctrl+C defect repair. Window-manager close, unexpected child failure and all possible signal races have not been independently exercised. Replay remains a synthetic fixed-static-TF headless regression, not arbitrary-bag dynamic-TF playback. No fresh independent prediction is claimed for this integration unit; prior EXP037-039 predictions and actual regression evidence are retained. Independent supervisor implementation and low-level ROS2 fault diagnosis remain learning targets. No hardware motion authorization; existing CI covers C++ only.

Local evidence directories: ai_lab_exp040.0419iF3T (original callback failure), ai_lab_exp040_repair.7KpupXoy (T19 and first replay failure), ai_lab_exp040_replay_repair.4saeMyKX (observer versus synchronizer failure), ai_lab_exp040_clock_repair.APtAYhOI (final T17/T18), ai_lab_exp040_gui.QNy1tJGU (actual GUI and shutdown). GUI screenshot and terminal transcript are in the learning conversation. Original bag remains in ai_lab_exp038.BlfMW2Xf/input_bag. Archive rechecks recorded evidence and exact source snapshots without rerunning experiments. Git delivery remains pending until commit and remote SHA verification.

## EXP041 / R7-01 - message_filters callback exception boundary

- Installed Jazzy message_filters 4.11.17, release commit 360e0ec6601ec7ae7ac394aec723f08d31ed43b6; source hash comparison and evidence in `experiments/EXP041_message_filters/`.
- Prediction HELD HELD BLOCKED matched 3/3; exception bypassed queue cleanup and lock release. Four pending 100 s stamps, no successful output, bounded next-feed observation blocked.
- Learner-written typed exception boundary passed normal/fault/recovery: outputs [100, 300], error INVALID_DEPTH, all queues empty and lock FREE. Unknown RuntimeError propagated in a separate instance.
- No production or installed-library edits. Error reporter failure and unknown exceptions remain risks; no claim of upstream repair, live DDS validation, or EXP040 root cause. Archive retains original test and guard source, prediction and logs.
