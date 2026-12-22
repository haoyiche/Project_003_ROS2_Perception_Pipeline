# L3-R4-03 C++ ROS2 Perception Pipeline

## 1. Objective

Implement and validate an independent
rclcpp / Eigen coordinate transformer
compatible with the existing Python
ROS2 diagnostic pipeline.

## 2. Environment

Ubuntu 24.04 / WSL
ROS2 Jazzy
GCC 13.3.0
Eigen 3.4.0
C++17
tf2 and tf2_ros 0.36.23
Release build

Observed initial build time: 33.5 s
Two packages finished successfully.

Build time is not runtime latency.

## 3. Architecture

Python RGBD synchronizer
    -> Python perception node
    -> C++ coordinate transformer
    -> base_link diagnostic output

The existing Python transformer is retained.

Both implementations use the same
LocalizationDiagnostic message contract.

The C++ node uses rclcpp, TF2 and Eigen.

## 4. Core Implementation

TF2 lookup uses the acquisition timestamp,
not the latest available transform.

The lookup is nonblocking.

ROS quaternion fields:

    x, y, z, w

Eigen constructor:

    Quaterniond(w, x, y, z)

Coordinate transformation:

    p_base = R * p_camera + t

Input is accessed through a const reference.
An explicit output copy preserves the input.

Buffer lifetime exceeds listener lifetime.

All outputs retain publishable=False.

## 5. EXP028 / T10

Python and C++ online comparison.

Eleven input exchanges completed:

- Missing TF.
- Capture-time interpolation.
- Exact endpoint lookup.
- Past extrapolation.
- Future extrapolation.
- Zero timestamp.
- Wrong frame.
- Unauthorized publishable flag.
- Nonfinite centroid.
- Upstream rejection propagation.
- Dynamic TF recovery.

Reference coordinates:

    t=101:   (0.7, 0.9, 0.7)
    t=102:   (0.9, 0.9, 0.7)
    t=103.5: (1.2, 0.9, 0.7)

Both processes exited with code 0.

Observed markers:

    T10_ALL_SCENARIOS_PASS
    EXP028_CPP_PARITY_PASS

## 6. EXP029 Prior Prediction

The learner independently predicted
the quaternion constructor order fault
before mutation execution.

Original ROS quaternion:

    (0, 0, sqrt(0.5), sqrt(0.5))

Correct Eigen quaternion:

    (sqrt(0.5), 0, 0, sqrt(0.5))

Incorrect Eigen quaternion:

    (0, 0, sqrt(0.5), sqrt(0.5))

Input point:

    (1, 0, 0)

Predicted correct output:

    (0, 1, 0)

Predicted mutant output:

    (-1, 0, 0)

The learner correctly explained why
the mutant remains a unit quaternion
and can compile and run without exceptions.

## 7. EXP029 / T11 Mutation Results

Actual production node source was copied
into a temporary isolated build directory.

Exactly one quaternion constructor order
was changed in the mutant.

The production source remained unchanged.

Observed correct output:

    (2.22044605e-16, 1, 0)

Observed mutant output:

    (-1, 0, 0)

Position error:

    1.4142135623730951 m

Both nodes produced diagnostic messages
and exited with code 0.

The independent reference detected
the intentionally incorrect rotation.

Observed markers:

    MUTANT_COMPILE_PASS
    LEARNER_PREDICTION_PASS
    QUATERNION_MUTATION_DETECTED
    SILENT_SEMANTIC_FAULT_CONFIRMED
    T11_MUTATION_TEST_PASS

## 8. Full C++ Pipeline Regression

The original T09 was extended with
a selectable transformer backend.

Eight input groups were sent.

One timestamp-mismatched group was blocked.

Output counts:

    Synchronizer: 7
    Raw localization: 7
    Base localization: 7

Normal capture-time result:

    (1.5, -0.100625, 0.799375)

Comparison at timestamp 102:

    (1.7, -0.100625, 0.799375)

Temporal position difference:

    approximately 0.2 m

Recovered result:

    (2.0, -0.100625, 0.799375)

Past and future extrapolation rejected.
Frame mismatch propagated.
All three processes exited with code 0.

Observed markers:

    T09_ALL_SCENARIOS_PASS
    T11_CPP_END_TO_END_PASS
    EXP029_ALL_SCENARIOS_PASS

## 9. Python Compatibility Regression

The original default Python backend
was also executed before staging.

Verified marker:

    T09_DEFAULT_PYTHON_REGRESSION_PASS

## 10. Reproduction

Source ROS2 Jazzy and the project overlay.

Build l3_perception_cpp with colcon,
using Release configuration.

Run the parity test:

    ROS_DOMAIN_ID=80 python3 -B -u \
        tests/test_r4_cpp_parity_live.py

Run isolated mutation and C++ regression:

    bash scripts/run_r4_quaternion_fault.sh

Run the original Python regression:

    ROS_DOMAIN_ID=83 python3 -B -u \
        tests/test_r3_spatiotemporal_live.py

## 11. Assessment and Limitations

Verified:

- Guided rclcpp / Eigen implementation.
- Cross-language DDS interoperability.
- Selected diagnostic contract parity.
- Independent quaternion fault prediction.
- Numerical mutation detection.
- Mixed Python/C++ pipeline integration.

Not yet established:

- Fully independent C++ implementation fluency.
- Exhaustive Python/C++ exception parity.
- Rotational interpolation coverage.
- Real sensor or Isaac Sim integration.
- Full pipeline performance improvement.
- CI and independent C++ unit-test framework.

The T09 temporal comparison uses separate
timestamped inputs, not a latest-time
lookup mutation.

The mutation is diagnostic-only.
No robot actuation was authorized.

## 12. Next Step

R4-04:
C++ unit tests, automated build CI,
Python/C++ performance comparison,
profiling and consolidated R4 assessment.
