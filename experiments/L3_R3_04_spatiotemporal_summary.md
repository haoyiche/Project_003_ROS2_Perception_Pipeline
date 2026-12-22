# L3-R3-04 Spatiotemporal Consistency

## 1. Objective

Integrate independent RGB-D topics,
exact synchronization, localization,
and timestamped dynamic TF conversion.

## 2. Core Knowledge

- StaticCache versus TimeCache.
- Timestamped TF lookup.
- Linear translation interpolation.
- Quaternion SLERP theory.
- Latest transform versus capture-time transform.
- Past and future extrapolation.
- Temporal error versus spatial error.
- Nonblocking rejection and recovery.

Complete coordinate transformation:

    p_base(t) = R_mount(t) @ R_optical @ p_optical + d(t)

Translation interpolation:

    alpha = (t - t0) / (t1 - t0)
    d(t) = (1 - alpha) * d0 + alpha * d1

For fixed rotation and uniform translation:

    position_error = speed * time_error

## 3. EXP022 Dynamic TF

Direct Buffer injection isolated TF mathematics
from ROS2 communication and arrival ordering.

Optical point:

    (0.2, 0.1, 1.0) m

Camera body point:

    (1.0, -0.2, -0.1) m

Mount translation at 100 s:

    (0.3, -0.1, 0.8) m

Mount translation at 102 s:

    (0.7, -0.1, 0.8) m

Capture-time result at 101 s:

    (1.5, -0.3, 0.7) m

Latest-transform result:

    (1.7, -0.3, 0.7) m

Position error:

    0.19999999999999996 m

The learner's three numerical predictions
and coordinate-chain derivation were correct.

Prediction and output were submitted together,
so prior recording time was not independently
verified.

Past query at 99 s:
    ExtrapolationException

Future query at 103 s:
    ExtrapolationException

Final marker:

    EXP022_DYNAMIC_TF_PASS

## 4. Open Source Study

Repository:

    https://github.com/ros2/geometry2

Branch:

    jazzy

Source:

    tf2/src/cache.cpp

Studied functions:

- TimeCache::findClosest
- TimeCache::interpolate
- TimeCache::getData
- TimeCache::pruneList

The inspected source explains timestamp lookup,
translation interpolation, quaternion SLERP,
extrapolation checks and cache pruning.

The upstream source revision was not pinned.
Rotation interpolation and pruning were studied
but not experimentally verified in this unit.

## 5. EXP023 End-to-End Integration

Pipeline:

    Independent RGB-D topics
        -> rgbd_synchronizer
        -> perception_node
        -> coordinate_transformer

Dynamic mounting TF:

    base_link -> camera_link

Static optical TF:

    camera_link -> camera_optical_frame

All three existing business nodes were reused
without modifying their implementations.

The TF samples were transmitted through
actual /tf and /tf_static ROS2 topics.

## 6. T09 Observed Results

A. TF readiness at 100.1 s:

    DIAGNOSTIC_ONLY
    (1.32, -0.100625, 0.799375) m

B. Past extrapolation at 99 s:

    TF_UNAVAILABLE
    ExtrapolationException
    No valid centroid.

C. Capture-time interpolation at 101 s:

    DIAGNOSTIC_ONLY
    (1.5, -0.100625, 0.799375) m

D. Time comparison at 102 s:

    DIAGNOSTIC_ONLY
    (1.7, -0.100625, 0.799375) m

    Position difference = 0.2 m

E. Future extrapolation at 103 s:

    TF_UNAVAILABLE
    ExtrapolationException
    No valid centroid.

F. RGB-D timestamp mismatch:

    No synchronized output observed.

G. Frame mismatch at 101.6 s:

    INPUT_REJECTED
    FRAME_ID_MISMATCH
    No valid centroid.

H. Dynamic TF recovery at 103.5 s:

    Added dynamic TF sample at 104 s.

    DIAGNOSTIC_ONLY
    (2.0, -0.100625, 0.799375) m

    Recovery without node restart.

I. Output contract:

    Input groups = 8
    Synchronized outputs = 7
    Raw diagnostic outputs = 7
    Base diagnostic outputs = 7

    Valid raw centroids = 6
    Valid base centroids = 4

All three node exit codes were 0.

All diagnostic messages remained
publishable=False.

Final markers:

    TIMESTAMP_AND_OUTPUT_CONTRACT_PASS
    T09_THREE_NODE_SHUTDOWN_PASS
    T09_ALL_SCENARIOS_PASS
    EXP023_SPATIOTEMPORAL_PASS

## 7. R3 Consolidated Assessment

R3-01:
    Static TF and rigid transformations.

R3-02:
    Online coordinate transformation,
    missing TF and direction fault tests.

R3-03:
    Exact and approximate synchronization,
    timestamp matching and queue capacity.

R3-04:
    Dynamic TF and integrated spatiotemporal
    consistency tests.

Coordinate-chain transfer assessment passed.
Dynamic translation calculation matched
the observed experimental results.

Independent synchronization parameter
prediction remains an improvement area.

## 8. Limitations

- Synthetic RGB-D data and extrinsics.
- No physical calibration or robot execution.
- Fixed rotation in dynamic TF experiments.
- No experimental SLERP verification.
- Past extrapolation is not evidence of
  historical cache eviction.
- T09 compares separate timestamped inputs;
  the actual latest-query fault was tested
  directly in EXP022.
- Timestamp mismatch uses a finite
  observation window.
- No real-camera throughput benchmark.
- Rejected frames are not automatically replayed.
- All outputs are diagnostic only.

## 9. Reproduction

    source /opt/ros/jazzy/setup.bash
    source ~/ai_lab_project003_colcon/install/local_setup.bash

    export ROS_DOMAIN_ID=78
    python3 -B -u tests/test_r3_dynamic_tf.py

    export ROS_DOMAIN_ID=79
    python3 -B -u tests/test_r3_spatiotemporal_live.py

## 10. Next Step

R4: C++ and Eigen engineering.

Focus on numerical implementation,
Python/C++ parity, memory management,
performance measurement and ROS2 integration.

Git delivery requires matching local
and remote commit hashes.
