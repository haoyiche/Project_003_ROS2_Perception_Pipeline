# L3-R2-01 RGB-D Data Contract and Adapter

## 1. Objective

Reuse the validated Level 2 geometry pipeline
in the ROS2 Jazzy Python environment.

Separate message decoding, input validation
and localization algorithms.

## 2. Environment

- WSL Ubuntu 24.04
- ROS2 Jazzy
- Python 3.12.3
- NumPy 1.26.4
- OpenCV 4.6.0
- rclpy and cv_bridge available

Level 2 frozen source:

    5f854126e171dbd9baaa1520577bee73c0f8c3c4

Local source differences disappeared when CRLF
differences were ignored.

Original Level 2 files were not modified.

## 3. Image Contract

- rgb8 / bgr8 -> RGB uint8
- 16UC1 -> meters under REP 118 depth convention
- 32FC1 -> meters
- Nonfinite and nonpositive depth -> NaN
- mono8 mask -> bool
- Explicit byte order and row strides
- Image dimensions and buffer length validation
- Restricted undistorted pinhole CameraInfo

K indices: fx=0, fy=4, cx=2, cy=5.

## 4. EXP013 Prior Predictions

The learner predicted before execution:

1. Both depth encodings produce equivalent
   meter-valued arrays with three valid pixels.
2. Ignoring row padding corrupts row interpretation.

Both predictions matched the observed results.

Seven independent unit tests passed.

## 5. EXP014 RGB-D Adapter

Input validation before algorithm invocation:

- Nonempty and consistent frame_id
- Exact timestamp equality
- RGB, depth and mask shape equality
- CameraInfo size and model validation

Dependency injection allows the localizer
to be tested separately from ROS2 transport.

Both depth encodings produced the same
diagnostic centroid in meters:

    [0.000625, 0.000625, 1.0]

Valid point count: 8.

Diagnostic-only constraints preserved:

    publishable = False
    position_m = None

Frame, timestamp and shape mismatch tests
confirmed the localizer was not called.

Four independent adapter tests passed.

## 6. Active Modification

Timestamp mismatch changed from 100 ms to 1 ns.

Both offsets were rejected.
The localizer was not invoked.

The 1 ns boundary test passed.

A separate prior prediction for this modification
was not submitted and is not counted.

## 7. Debugging

Initial EXP014 failed with:

    ModuleNotFoundError: No module named 'cv_bridge'

Root cause:
PYTHONPATH assignment replaced ROS2 paths.

Fix:
Append existing PYTHONPATH instead of replacing it.

Verified import path:

    /opt/ros/jazzy/lib/python3.12/site-packages/cv_bridge/__init__.py

No dependency reinstallation required.

## 8. Reproduction

    bash tests/run_r2_contract_tests.sh

Runner extracts the frozen Level 2 source
into a fresh temporary directory.

L2_ROOT may override the sibling repository path.

The runner preserves ROS2 Python paths
and cleans up its own temporary directory.

Seven image-contract tests and four adapter
tests pass through the unified runner.

## 9. Assessment and Limitations

- Data contract reasoning: PASS.
- Guided implementation and modification: PASS.
- Environment debugging: resolved with guidance.
- Independent implementation from scratch: not assessed.
- Strict timestamp checking is not a synchronizer.
- Matching headers do not prove physical registration.
- Real sensor calibration is not validated.
- Diagnostic centroid is not a robot grasp target.
- The Level 2 repository remains a dependency.
- No installed ROS2 perception node yet.
- Git delivery pending remote SHA verification.

## 10. Next Step

L3-R2-02:

- Permanent algorithm dependency management.
- Installable ament_python package.
- Perception Node.
- Typed diagnostic localization messages.
