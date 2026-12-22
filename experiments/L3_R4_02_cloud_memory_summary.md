# L3-R4-02 Point Cloud Memory and Computation

## 1. Objective

Understand Eigen memory layout, value semantics,
references, batch transformations and copy overhead.

## 2. Environment

- Ubuntu 24.04 / WSL
- GCC 13.3.0
- Eigen 3.4.0
- C++17
- Optimization: -O2

Cloud type:

    Eigen::Matrix<double, 3,
        Eigen::Dynamic, Eigen::ColMajor>

## 3. EXP026 Results

Point count: 307200
Shape: 3 x 307200
Inner stride: 1
Outer stride: 3
Scalar bytes: 8
Payload bytes: 7372800
Payload MiB: 7.03125

Verified:

- Contiguous XYZ storage.
- Distinct memory for value copies.
- Shared memory through const references.
- Output buffer address reuse.
- Batch coordinate transformation.
- Same-object alias rejection.

Maximum analytical reference error:

    2.220446049250e-16 m

Final marker:

    EXP026_ALL_SCENARIOS_PASS

## 4. EXP027 Predictions and Results

The learner predicted before execution:

Reference mutation after two calls:

    (0.2, 0.4, 1.6)

Value-copy mutation after two calls:

    (0, 0, 1)

Both predictions matched observations.

The original range-based loop was incompatible
with the actual Eigen matrix type.

Guided correction:

    cloud.colwise() += shift;

All-point mutation and copy isolation passed.

## 5. Benchmark

Workload: sum of 307200 XYZ points.

Warmup per path: 5
Samples per path: 40
Alternating measurement order.
Timer: steady_clock

Checksum:

    503500.450000019

Value passing:

    Median: 1080.060 us
    P95: 1234.310 us

Const reference:

    Median: 454.235 us
    P95: 533.708 us

Median latency ratio:

    2.377756007

Median difference:

    625.825 us

Median reduction:

    approximately 57.94 percent

Final marker:

    EXP027_ALL_SCENARIOS_PASS

## 6. Axis Translation Assessment

The first assessment was executed with an
empty TODO function body.

Observed:

    AXIS_TRANSLATION_FAILED

The following Git delivery attempt also failed
because no assessment files had been staged.

Guided correction:

    cloud.row(0).array() += dx;

Only the X coordinates are modified.

Final verification:

    GUIDED_AXIS_TRANSLATION_PASS

Independent C++ implementation is not yet
fully demonstrated and will be reinforced
during R4-03.

## 7. Engineering Lessons

- Use const references for read-only access.
- Use mutable references for intentional mutation.
- Copy when data isolation or ownership requires it.
- Match implementation to the actual container type.
- Avoid noalias() with overlapping operands.
- Check numerical parity before comparing speed.

## 8. Limitations

- Synthetic point cloud.
- One local benchmark session.
- Raw timing samples were not archived.
- Timing difference is not isolated memcpy cost.
- No Python/C++ performance comparison yet.
- No full ROS2 throughput measurement.
- Output address reuse does not prove zero
  internal allocation.
- Existing R2 point-budget limits remain unchanged.

## 9. Reproduction

Compile each source using:

    g++ -std=c++17 -O2 -Wall -Wextra \
        -Wpedantic -I/usr/include/eigen3 \
        SOURCE.cpp -o OUTPUT

Sources:

    src_cpp/r4_02_cloud_memory.cpp
    src_cpp/r4_02_cloud_copy_benchmark.cpp
    src_cpp/r4_02_axis_translation_check.cpp

## 10. Next Step

R4-03: independent rclcpp/Eigen ROS2 node,
CMake, message contracts and numerical parity
with the existing Python pipeline.
