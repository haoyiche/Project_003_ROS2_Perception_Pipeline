# L3-R3-03 RGB-D Topic Synchronization

## 1. Objective

Integrate independent RGB, depth, mask and
camera_info topics into the existing
RGB-D perception pipeline.

## 2. Architecture

/l3/rgb
/l3/depth
/l3/mask
/l3/camera_info
    -> rgbd_synchronizer
    -> /l3/rgbd_frame
    -> perception_node

The existing Level 2 algorithm and input
contracts remain unchanged.

## 3. Core Knowledge

- Acquisition, arrival and processing time.
- ExactTime synchronization.
- ApproximateTime synchronization.
- Maximum timestamp spread.
- Synchronizer queue size versus DDS depth.
- Timestamp-based queue eviction.
- Preserving original acquisition timestamps.

Approximate synchronization evaluates:

    spread = max(stamps) - min(stamps)

The inspected Jazzy Python implementation
requires spread < slop.

Synchronization does not provide motion
compensation or physical calibration.

## 4. EXP019 Synchronization Results

Configuration:

    Queue size = 2
    QoS depth = 10
    Slop = 20 ms

Baseline:

    Exact count = 1
    Approximate count = 1

Group A timestamps in milliseconds:

    [100, 130, 115, 115]

Spread = 30 ms.
Exact count = 0.
Approximate count = 0.

Group B:

    [300, 319, 310, 310]

Spread = 19 ms.
Exact cumulative count = 0.
Approximate cumulative count = 1.

Queue overflow experiment:

    RGB stamps = [100, 200, 300]
    Queue size = 2

The 100 ms RGB message was evicted.

After delayed 100 ms messages:

    Exact count = 0
    Approximate count = 0

After 300 ms recovery messages:

    Exact count = 1
    Approximate count = 1

Learner answers:

    Can match, cannot match,
    cannot match, cannot match.

One of four answers was correct.
The explicit answers appeared after results
and are not counted as verified prior predictions.

## 5. EXP020 Controlled Modification

Only synchronization queue capacity changed:

    Queue size: 2 -> 3

Prior prediction:

    Delayed 100 ms frame cannot match.
    Final cumulative match count = 1.

Observed results:

    AFTER_DELAYED_FRAME
    EXACT_COUNT=1 APPROX_COUNT=1

    AFTER_RECOVERY
    EXACT_COUNT=2 APPROX_COUNT=2

Both prediction items were incorrect.

Increasing queue capacity retained the
100 ms RGB message until the other streams
arrived.

The queue mechanism requires consolidation.

## 6. Open Source Study

Repository:

    https://github.com/ros2/message_filters

Branch:

    jazzy

Source file:

    src/message_filters/__init__.py

Studied components:

- Subscriber.
- TimeSynchronizer.
- ApproximateTimeSynchronizer.
- Timestamp-indexed queues.
- Timestamp intersection.
- Candidate combination search.
- Minimum timestamp eviction.
- Maximum timestamp spread validation.

Source branch was inspected but not pinned
to a specific upstream commit.

## 7. EXP021 Pipeline Integration

New node:

    rgbd_synchronizer

Production-path policy:

    ExactTime

Default synchronization queue size:

    10

Allowed queue size:

    1 to 30

Input DDS depth:

    10

Output DDS depth:

    5

The node assembles RGBDFrame without
rewriting timestamps or performing
image decoding and localization.

ApproximateTime remains experimental.

## 8. T08 Automated Regression

Build:

    2 packages finished [3.93s]

Regression marker:

    EXP019_EXP020_REGRESSION_PASS

Input cases:

    stamp 100.000000010:
        Exact synchronization.
        DIAGNOSTIC_ONLY.
        8 valid points.

    stamp 100.000000020:
        Depth stamp differs by 1 ns.
        No synchronized output observed.

    stamp 100.000000030:
        Normal recovery.
        DIAGNOSTIC_ONLY.
        8 valid points.

    stamp 100.000000040:
        Equal timestamps.
        Incorrect mask frame_id.
        INPUT_REJECTED.
        FRAME_ID_MISMATCH.
        0 valid points.

Observed output counts:

    3 synchronized RGBDFrame messages.
    3 localization diagnostics.
    2 normal diagnostics.
    1 upstream contract rejection.

Both processes returned exit code 0.

Final markers:

    OUTPUT_COUNT_AND_TIMESTAMP_PASS
    T08_SHUTDOWN_PASS
    T08_ALL_SCENARIOS_PASS
    R3_03_INTEGRATION_PASS

## 9. Reproduction

    source /opt/ros/jazzy/setup.bash
    source ~/ai_lab_project003_colcon/install/local_setup.bash

    export ROS_DOMAIN_ID=77

    python3 -B -u tests/test_r3_sync_pipeline_live.py

## 10. Assessment and Limitations

- Guided implementation: PASS.
- Synchronization regression: PASS.
- Online pipeline integration: PASS.
- Original data contracts preserved.
- Independent prediction ability needs practice.
- No-output check uses a finite observation window.
- Receipt of every invalid input was not
  independently instrumented in T08.
- No real-camera throughput or latency benchmark.
- Default queue size is not performance-tuned.
- Exact slop boundary was not tested.
- No dynamic TF or clock-offset compensation.
- No end-to-end three-node TF test in T08.
- All localization outputs remain publishable=False.

## 11. Next Step

R3-04: integrated spatial and temporal
consistency verification.

Independent topics, synchronization,
localization and timestamped TF2 conversion
will be tested together.

Git delivery requires matching local
and remote commit hashes.
