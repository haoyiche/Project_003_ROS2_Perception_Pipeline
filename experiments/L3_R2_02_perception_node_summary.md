# L3-R2-02 Perception Node

## 1. Objective

Integrate the validated Level 2 RGB-D
localization pipeline into an installable
ROS2 Jazzy perception node.

## 2. Architecture

RGBDFrame
    -> Subscriber
    -> Image Contract
    -> RGB-D Adapter
    -> Compute Budget Gate
    -> Level 2 Localization
    -> LocalizationDiagnostic
    -> Publisher

Topics:

- /l3/rgbd_frame
- /l3/localization_diagnostic

Package: l3_perception_py
Executable: perception_node

The composite input message contains RGB,
depth, mask and CameraInfo.

## 3. Algorithm Dependency

Level 2 baseline commit:

    5f854126e171dbd9baaa1520577bee73c0f8c3c4

Six original algorithm modules are extracted
from the frozen Git commit.

Runtime directory:

    ~/.local/share/ai_lab/level2/<commit>

The preparation script records SHA256 hashes.
The loader validates the local manifest,
file hashes and import location.

The original Level 2 source remains unchanged.

This is local version and integrity tracking,
not independent supply-chain certification.

## 4. Resource Protection

The existing DBSCAN implementation constructs
an N x N x 3 float64 intermediate array.

Its theoretical memory consumption is:

    24 * N^2 bytes

The initial node limits valid candidate points
to 512 before invoking the localization algorithm.

At 512 points the intermediate array alone
requires approximately 6 MiB.

This threshold is an educational configuration,
not a production performance limit.

Compute-budget acceptance does not imply
geometric acceptance.

## 5. EXP015 Prior Predictions

The learner predicted before execution:

1. 513 candidate points:
   rejected before localization.

2. 512 candidate points:
   algorithm executes, but geometric acceptance
   is not guaranteed.

3. After rejected inputs:
   the same node can process normal input again.

All three predictions matched observed results.

## 6. Online Test Results

T05-A:
Normal RGB-D input.
DIAGNOSTIC_ONLY, 8 valid points.

T05-B:
Timestamp mismatch of 1 ns.
INPUT_REJECTED.
Reason: TIMESTAMP_MISMATCH.

T05-C:
No valid depth.
NO_VALID_DEPTH.

T05-D:
513 candidate points.
INPUT_REJECTED.
Reason: POINT_BUDGET_EXCEEDED.

T05-E:
512 candidate points.
GEOMETRY_GATE_REJECTED.

T05-F:
Recovery using 32FC1 depth.
DIAGNOSTIC_ONLY, 8 valid points.

Normal diagnostic centroid in meters:

    (0.000625, 0.000625, 1.0)

All six scenarios preserve:

    publishable = False

Rejected results have no diagnostic centroid.
Their coordinate fields contain NaN.

For input rejection, valid_point_count=0
is the default output value, not necessarily
a measured candidate count.

## 7. Shutdown Debugging

The initial functional test passed, but
server.terminate() exposed an unhandled:

    ExternalShutdownException

The original test announced success before
checking the server exit status.

A first exact-text patch stopped safely because
the expected exception-handler text did not
match the current source.

The replacement patch used AST to locate
the main function and validated syntax.

The node now handles KeyboardInterrupt and
ExternalShutdownException.

Resource cleanup uses destroy_node()
and rclpy.try_shutdown().

The test now checks server exit code
and absence of a traceback before announcing
final success.

## 8. Final Regression Evidence

Build:

    Summary: 2 packages finished [4.10s]

Functional regression:

    PASS_T05_A
    PASS_T05_B
    PASS_T05_C
    PASS_T05_D
    PASS_T05_E
    PASS_T05_F

    T05_FUNCTIONAL_SCENARIOS_PASS
    SERVER_EXIT_CODE=0
    GRACEFUL_SHUTDOWN_PASS
    T05_ALL_SCENARIOS_PASS

Final local test log:

    /tmp/ai_lab_t05_3sudzuwu/perception.log

The temporary log is not a permanent
repository artifact.

## 9. Reproduction

Prepare the Level 2 runtime:

    bash scripts/prepare_level2_runtime.sh

Build l3_perception_py and its dependencies
using the existing colcon workspace.

Source the ROS2 Jazzy and workspace environments.

Use an isolated ROS domain:

    export ROS_DOMAIN_ID=72

Run:

    python3 -B -u tests/test_r2_perception_live.py

The test starts its own perception node,
waits for DDS discovery, exchanges messages,
checks results and verifies shutdown.

## 10. Learning Assessment

- Prior predictions: 3/3 passed.
- Online functional scenarios: 6/6 passed.
- Guided implementation and debugging: passed.
- Graceful shutdown regression: passed.
- Independent implementation from scratch:
  not assessed.

## 11. Limitations

- Synthetic input only.
- No physical camera calibration.
- No independent-topic synchronization.
- No GPU inference or 6D object orientation.
- No production latency or throughput benchmark.
- No robot execution permission.
- Dependency preparation requires Level 2 source.
- level2_root is loaded at startup.
- The current diagnostic centroid is not
  a validated grasp target.

## 12. Next Step

L3-R2-03:

Build a reusable synthetic RGB-D publisher,
a diagnostic consumer and a complete
multi-node perception pipeline.

Git delivery is verified separately
using local and remote commit SHAs.
