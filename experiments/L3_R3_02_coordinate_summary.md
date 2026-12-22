# L3-R3-02 Online Coordinate Transformation

## 1. Objective

Integrate TF2 coordinate transformation
with the existing RGB-D perception pipeline.

## 2. Architecture

perception_node
    -> /l3/localization_diagnostic
    -> coordinate_transformer
    -> /l3/localization_diagnostic_base

Input frame: camera_optical_frame.
Target frame: base_link.

The node preserves the original timestamp
and diagnostic-only output contract.

## 3. Core Knowledge

- PointStamped versus PoseStamped.
- Timestamped TF2 lookup.
- Nonblocking transform lookup.
- Static transform reception and recovery.
- Frame and diagnostic validation.
- Coordinate chain composition.
- Mathematical validity versus physical correctness.

## 4. Transformation Mathematics

Optical to camera body:

    (x, y, z) -> (z, -x, -y)

Complete transformation:

    p_base = R_mount @ R_optical @ p_optical + t

Mounting translation:

    (0.3, -0.1, 0.8) m

Input diagnostic centroid:

    (0.000625, 0.000625, 1.0) m

## 5. EXP018 Prior Prediction

Learner prediction for yaw = -90 degrees:

    (0.300625, -0.100625, 1.8) m

The learner correctly derived Rz(-90 degrees)
and correctly predicted that TF2 would not
reject a mathematically valid wrong rotation.

However, the numerical prediction omitted
the optical-to-body frame conversion.

The numerical prediction was incorrect.
The qualitative TF2 prediction was correct.

Correct intermediate body-frame point:

    (1.0, -0.000625, -0.000625) m

Correct final base-frame point:

    (0.299375, -1.1, 0.799375) m

Chain composition requires further practice.

## 6. EXP018 Experimental Results

Intended mounting yaw: +90 degrees.

Reference base centroid:

    (0.300625, 0.9, 0.799375) m

The positive-yaw regression passed.

Injected mounting fault: -90 degrees.

Observed base centroid:

    (0.299375, -1.1, 0.799375) m

Reference error:

    2.0000003906249617 m

Observed marker:

    WRONG_DIRECTION_DETECTED_BY_REFERENCE

TF2 accepted the valid but incorrect rotation.
The independent reference detected the error.

The runtime node itself does not verify
physical mounting correctness.

## 7. T07 Integration Verification

Both yaw configurations passed:

- Missing TF rejection.
- Recovery after static TF publication.
- Original timestamp preservation.
- Upstream rejection propagation.
- Post-rejection recovery.
- Graceful shutdown.

Both processes returned exit code 0.

Final markers:

    T07_SHUTDOWN_PASS
    T07_ALL_SCENARIOS_PASS

The wrong-yaw test checks reference error > 1 m.
Its exact wrong-yaw coordinate was confirmed
by the observed log, not a separate assertion.

## 8. Reproduction

    source /opt/ros/jazzy/setup.bash
    source ~/ai_lab_project003_colcon/install/local_setup.bash

    export ROS_DOMAIN_ID=75

    python3 -B -u tests/test_r3_coordinate_live.py --yaw-deg 90
    python3 -B -u tests/test_r3_coordinate_live.py --yaw-deg -90

## 9. Assessment and Limitations

- Online coordinate integration: PASS.
- Missing TF and recovery: PASS.
- Direction fault injection: PASS.
- Guided implementation: PASS.
- Independent numerical prediction: incorrect.
- Qualitative fault reasoning: correct.
- Chain composition requires consolidation.
- Synthetic extrinsics, not physical calibration.
- Static TF only.
- Dynamic interpolation and stale TF not tested.
- Malformed diagnostic branches not fully tested.
- All outputs remain publishable=False.
- No physical robot execution.

## 10. Next Step

R3-03: independent RGB-D topics,
message_filters and timestamp synchronization.

Git delivery requires local and remote SHA matching.
