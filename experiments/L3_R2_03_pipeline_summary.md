# L3-R2-03 Online Perception Pipeline

## 1. Objective

Build a reusable three-node ROS2 pipeline
using the validated Level 2 localization
algorithm and R2-02 perception node.

## 2. Architecture

rgbd_source
    -> /l3/rgbd_frame
    -> perception_node
    -> /l3/localization_diagnostic
    -> diagnostic_monitor

The source, localization and monitoring
components run in independent processes.

## 3. Core Concepts

- Timer-based continuous publishing.
- ROS clock and shared frame timestamp.
- Startup-only read-only parameters.
- Periodic controlled fault injection.
- Structured JSON monitoring logs.
- Independent process lifecycle management.
- Separation of producer, algorithm and consumer.

## 4. EXP016 Controlled Experiment

ROS_DOMAIN_ID: 73

Configured publication rate: 5 Hz.

Independent variable:

    fault_every_n: 0 -> 3

Other configured conditions unchanged.

The injected fault is a 1 ns depth timestamp
offset relative to the other input messages.

A separate prior prediction was not submitted
and is not counted as prediction evidence.

## 5. Experimental Results

Baseline:

    NORMAL_COUNT=6
    REJECTED_COUNT=0
    RECOVERY_OBSERVED=False

Periodic faults:

    NORMAL_COUNT=6
    REJECTED_COUNT=2
    RECOVERY_OBSERVED=True

Observed sequence:

    NORMAL NORMAL REJECTED NORMAL
    NORMAL REJECTED NORMAL NORMAL

Faults occurred at frames 3 and 6.

Recovery occurred at frames 4 and 7
without restarting the perception node.

Normal diagnostic centroid in meters:

    (0.000625, 0.000625, 1.0)

Rejected inputs:

    INPUT_REJECTED
    TIMESTAMP_MISMATCH
    centroid_m = null

All observed results preserved:

    publishable = False

No output contract violations were reported.

## 6. Short-run Publication Rate

Estimated using source log timestamps:

    frequency = (N - 1) / elapsed_time

Baseline: approximately 5.004 Hz.
Fault group: approximately 4.987 Hz.

These are short-run estimates, not production
throughput or real-time performance benchmarks.

## 7. Lifecycle and Regression

Both experiments reported:

    OUTPUT_CONTRACT_PASS
    THREE_NODE_SHUTDOWN_PASS
    T06_PIPELINE_PASS

All three processes exited with code 0
in both experimental runs.

No traceback was reported.

## 8. Reproduction

Prepare the fixed Level 2 runtime and build
l3_perception_py using the existing workspace.

    source /opt/ros/jazzy/setup.bash
    source ~/ai_lab_project003_colcon/install/local_setup.bash

    export ROS_DOMAIN_ID=73

    python3 -B -u tests/test_r2_pipeline_live.py --fault-every-n 0
    python3 -B -u tests/test_r2_pipeline_live.py --fault-every-n 3

The test automatically starts and stops
its three node processes.

## 9. Assessment and Limitations

- Multi-node integration: PASS.
- Controlled parameter modification: PASS.
- Periodic fault rejection and recovery: PASS.
- Output contract and shutdown: PASS.
- Independent implementation: not assessed.
- No physical camera or robot validation.
- Composite RGB-D messages only.
- No independent-topic synchronizer yet.
- No calibrated production performance limits.
- Exact periodic sequence observed in logs;
  the current test checks counts and recovery,
  not exact source-to-result sequence matching.
- Diagnostic output is not a robot target.
- Git delivery requires remote SHA verification.

## 10. Next Step

L3-R3:

TF2 coordinate transformations,
frame conventions, timestamped lookup,
independent-topic synchronization and
coordinate direction fault injection.

Open-source study will include geometry2
and the MoveIt 2 perception interface.
