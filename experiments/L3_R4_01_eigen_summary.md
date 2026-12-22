# L3-R4-01 C++ and Eigen Geometry

## 1. Objective

Transfer the R3 coordinate transformation
knowledge into standalone C++ and Eigen
numerical implementations.

## 2. Environment

Ubuntu 24.04 / WSL

GCC:
    13.3.0

Eigen package:
    libeigen3-dev 3.4.0-4build0.1

C++ standard:
    C++17

Compiler flags:
    -O2 -Wall -Wextra -Wpedantic

Numerical tolerance:
    1e-9 m

## 3. Core Knowledge

- Vector3d and Matrix3d.
- AngleAxisd.
- Isometry3d.
- Rigid transformation composition.
- Inverse transformation.
- Const references.
- Euclidean norm.
- C++ compilation.

Correct transformation:

    p_base = R * p + t

Incorrect transformation:

    p_wrong = R * (p + t)

Position error vector:

    delta = (R - I) * t

The transformation order fault is independent
of the input point for fixed R and t.

Identity rotation can conceal the fault.

## 4. EXP024 Baseline

Optical point:

    (0.2, 0.1, 1.0) m

Camera body point:

    (1.0, -0.2, -0.1) m

Mount yaw:

    +90 degrees

Translation:

    (0.3, -0.1, 0.8) m

Rotated point:

    (0.2, 1.0, -0.1) m

Base point:

    (0.5, 0.9, 0.7) m

Observed markers:

    CPP_COMPILE_PASS
    FORWARD_REFERENCE_PASS
    TRANSFORM_COMPOSITION_PASS
    INVERSE_TRANSFORM_PASS
    EXP024_EIGEN_BASELINE_PASS

Round-trip error printed as:

    0.000000000000 m

This is formatted numerical output,
not proof of exact zero floating-point error.

## 5. EXP025 Prior Prediction

The learner independently selected
a different input point and negative yaw
before the fault experiment.

Optical point:

    (0.1, 0.2, 0.5) m

Camera body point:

    (0.5, -0.1, -0.2) m

Yaw:

    -90 degrees

Translation:

    (0.3, -0.1, 0.8) m

Predicted correct result:

    (0.2, -0.6, 0.6) m

Predicted incorrect result:

    (-0.2, -0.8, 0.6) m

Predicted error vector:

    (-0.4, -0.2, 0) m

Predicted Euclidean error:

    approximately 0.4472 m

The learner also predicted that identity
rotation would conceal the fault.

## 6. EXP025 Observed Results

Case A: yaw = -90 degrees

    CORRECT_BASE_M = (0.2, -0.6, 0.6)
    WRONG_BASE_M = (-0.2, -0.8, 0.6)
    DELTA_M = (-0.4, -0.2, 0)
    ERROR_M = 0.447213595500
    ERROR_MM = 447.213595499958

    CORRECT_REFERENCE_PASS
    FAULT_PREDICTION_PASS
    ERROR_FORMULA_PASS
    TRANSFORM_ORDER_FAULT_DETECTED

Case B: yaw = 0 degrees

    CORRECT_BASE_M = (0.8, -0.2, 0.6)
    WRONG_BASE_M = (0.8, -0.2, 0.6)
    ERROR_M = 0

    IDENTITY_MASKS_FAULT_PASS

Final marker:

    EXP025_ALL_SCENARIOS_PASS

All prior predictions matched observations.

## 7. Reproduction

From repository root:

    BUILD_DIR=$(mktemp -d)

    g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
        -I/usr/include/eigen3 \
        src_cpp/r4_01_eigen_transform.cpp \
        -o "$BUILD_DIR/exp024"

    "$BUILD_DIR/exp024"

    g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
        -I/usr/include/eigen3 \
        src_cpp/r4_01_transform_order.cpp \
        -o "$BUILD_DIR/exp025"

    "$BUILD_DIR/exp025"

    rm -rf -- "$BUILD_DIR"

## 8. Assessment

Verified:

- Coordinate transformation mathematics.
- Guided C++ and Eigen implementation.
- Independent prior fault prediction.
- Noncommutative transformation order.
- Selection of fault-revealing test conditions.
- Automated numerical reference checks.

Remaining:

- Independent C++ implementation fluency.
- Point cloud memory management.
- Quaternion construction and validation.
- Python/C++ numerical parity.
- CMake and rclcpp integration.
- Performance profiling and CI.

No C++ performance advantage has yet
been measured.

## 9. Git Scope

Archive only the two R4-01 C++ sources
and this experiment summary.

Preserve unrelated working-tree modifications.

## 10. Next Step

R4-02: point cloud numerical computation,
memory layout, references, allocation,
and controlled performance measurement.
