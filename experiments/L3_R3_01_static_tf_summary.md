# L3-R3-01 Static TF and Coordinate Transformations

## 1. Objective

Understand rigid transformations, frame conventions,
quaternions and TF2 coordinate chain queries.

## 2. Core Mathematics

Forward:

    p_target = R @ p_source + t

Inverse:

    p_source = R.T @ (p_target - t)

The inverse translation is -R.T @ t,
not simply -t.

Positive 90-degree rotation about Z:

    (x, y, z) -> (-y, x, z)

## 3. Coordinate Convention

REP 103 optical to body frame:

    (x, y, z) -> (z, -x, -y)

Frame tree:

    base_link
        -> camera_link
        -> camera_optical_frame

Camera mounting translation:

    (0.3, -0.1, 0.8) m

Optical frame test point:

    (0.2, 0.1, 1.0) m

## 4. EXP017 Results

Controlled variable: mounting yaw, 0 to 90 degrees.

Yaw = 0:

    TF2_BASE_M = [1.3, -0.3, 0.7]
    ROUND_TRIP_ERROR_M = 6.206335383118183e-17

Yaw = 90:

    TF2_BASE_M = [0.5, 0.9, 0.7]
    ROUND_TRIP_ERROR_M = 2.8441001681421824e-16

Both runs passed:

    STATIC_TF_DISCOVERY_PASS
    TF_FORWARD_PASS
    TF_INVERSE_PASS
    MISSING_FRAME_GATE_PASS
    EXP017_STATIC_TF_PASS

## 5. Prediction and Understanding

Learner response before the 90-degree run:

    y -x z

This corresponds to a negative 90-degree rotation
under the experiment's column-vector convention.

Correct positive rotation:

    (-y, x, z)

The response is not counted as a correct
independent numerical prediction.

Direction reasoning requires further assessment.

## 6. TF2 API

lookup_transform(target_frame, source_frame, time)

The returned transform maps source coordinates
into the target frame.

Static transforms were published before listener
creation and received through ROS2 transport.

## 7. Open Source Study

Repository: https://github.com/ros2/geometry2
Reference branch: jazzy

Reviewed functions and files:

- tf2_ros_py/tf2_ros/buffer.py
  lookup_transform
- tf2/src/static_cache.cpp
  static timestamp accessors
- tf2/src/buffer_core.cpp
  allFramesAsYAML

The displayed static rate of 10000 Hz follows
from the diagnostic calculation's minimum
100-microsecond denominator.

It is not a measured publication frequency.

Source branch reviewed; upstream commit not pinned.

## 8. Reproduction

    source /opt/ros/jazzy/setup.bash
    export ROS_DOMAIN_ID=74

    python3 -B -u tests/test_r3_static_tf.py --yaw-deg 0
    python3 -B -u tests/test_r3_static_tf.py --yaw-deg 90

## 9. Limitations

- Synthetic camera extrinsics.
- No real hand-eye calibration.
- Same-process broadcaster and listener.
- No dynamic TF interpolation or stale-data test.
- Numerical round-trip error is not physical accuracy.
- Guided implementation, not independent development.

## 10. Next Step

R3-02: integrate timestamped coordinate conversion
into the existing perception pipeline and verify
coordinate-direction faults.

Git delivery requires local and remote SHA matching.
