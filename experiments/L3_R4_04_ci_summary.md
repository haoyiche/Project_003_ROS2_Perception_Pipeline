# L3-R4-04 Automated Testing and CI

## EXP030: Production Math Refactoring

The Eigen transformation function was extracted
from the ROS2 node into transform_math.hpp.

The actual production function is tested.

Initial colcon test failed to discover the
package because --base-paths was missing.

The discovery path was corrected.

The subsequent run completed:

    10 tests
    0 errors
    0 failures
    0 skipped

Verified cases:

- IdentityTranslation
- PositiveYaw
- OpticalAxes
- ScaledQuaternion
- ZeroQuaternion
- NonfiniteQuaternion
- NonfiniteTranslation
- NonfinitePoint
- OverflowResult
- NegativeQuaternion

## Independent Learner Prediction

The learner correctly predicted that q and -q
represent the same rotation.

The learner designed an Eigen GoogleTest.

The test was adapted with guidance to exercise
the actual production transformation function.

The adapted test passed.

## Local Integration Regression

Observed markers:

    EXP030_GTEST_PASS
    EXP028_CPP_PARITY_PASS
    T11_MUTATION_TEST_PASS
    T09_ALL_SCENARIOS_PASS
    EXP030_ALL_SCENARIOS_PASS

The intentional quaternion mutation produced
a position error of 1.4142135623730951 m.

The original mixed Python/C++ pipeline
continued to satisfy its diagnostic contract.

## EXP031: Continuous Integration

Workflow:

    .github/workflows/r4-cpp-ci.yml

The workflow builds l3_interfaces and
l3_perception_cpp in a fresh ROS Jazzy container.

It executes the ten required GoogleTest cases
and uploads the environment and test reports.

The explicit XML check prevents an empty
test execution from being treated as success.

Remote CI verification is pending at the
time of this initial workflow commit.

## Limitations

- CI covers the C++ build and unit tests.
- Full DDS integration remains locally tested.
- The Level 2 runtime is not required by CI.
- Container and action tags are not immutable.
- Exact dependency versions are recorded,
  but not fully pinned.
- Independent implementation fluency
  still requires further training.

## Next Step

Verify the remote CI run.

EXP032:
Python/C++ numerical performance comparison
and runtime profiling.

## EXP031 remote verification (2026-12-22)

First run 50967027975 on `96586fafd43e548be28c91fbe97aa637a9552c53`
failed at Record environment with Git dubious ownership (exit 128). Build and tests
were skipped. The CI fix `2e425daa2418ec3dfff0724cccc35a973f18af35` applies a
per-command safe.directory exception for the specific GitHub workspace.
Second run 50967314447, job 157343964440, completed successfully. Logs confirmed
CI_CPP_BUILD_PASS, 10 tests / 0 errors / 0 failures / 0 skipped,
CI_GTEST_CASE_COUNT=10, CI_GTEST_FAILURE_COUNT=0, EXP031_REMOTE_CI_PASS.
Artifact 17508508280 (r4-cpp-test-evidence, 89949 bytes) was uploaded;
retention ends 2027-01-05. Run and artifact were verified via GitHub API.
CI still covers only C++ build and unit tests, not the full RGB-D DDS pipeline.

Run: https://github.com/haoyiche/Project_003_ROS2_Perception_Pipeline/actions/runs/50967314447
