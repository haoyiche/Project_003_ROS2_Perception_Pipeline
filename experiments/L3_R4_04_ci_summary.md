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
