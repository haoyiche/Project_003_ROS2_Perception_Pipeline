#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

using Cloud = Eigen::Matrix<
    double, 3, Eigen::Dynamic, Eigen::ColMajor>;

using Eigen::Vector3d;
using Clock = std::chrono::steady_clock;

constexpr Eigen::Index N = 640 * 480;
constexpr int repeats = 40;
constexpr int warmup = 5;
constexpr double tolerance = 1e-9;

void require(bool condition, const char* label)
{
    if (!condition)
        throw std::runtime_error(label);

    std::cout << label << "\n";
}

// A1: Modify the caller's original cloud.

void translate_in_place(
    Cloud& cloud,
    const Vector3d& shift)
{
    cloud.colwise() += shift;
}

// A2: Modify only a local copy.

void translate_copy(
    Cloud cloud,
    const Vector3d& shift)
{
    cloud.colwise() += shift;

    require(
        cloud.allFinite(),
        "LOCAL_COPY_FINITE_PASS"
    );

    std::cout
        << "LOCAL_COPY_FIRST="
        << cloud.col(0).transpose()
        << "\n";
}

// Identical numerical workload.
// GCC-specific compiler barrier prevents
// repeated benchmark reads from being elided.

[[gnu::noinline]]
double sum_cloud(const Cloud& cloud)
{
    asm volatile(
        "" : : "g"(cloud.data()) : "memory"
    );

    return cloud.sum();
}

[[gnu::noinline]]
double read_by_value(Cloud cloud)
{
    return sum_cloud(cloud);
}

[[gnu::noinline]]
double read_by_reference(const Cloud& cloud)
{
    return sum_cloud(cloud);
}

struct Stats
{
    double median;
    double p95;
};

Stats summarize(std::vector<double> values)
{
    std::sort(values.begin(), values.end());

    const std::size_t n = values.size();

    const double median =
        n % 2
        ? values[n / 2]
        : (values[n / 2 - 1] + values[n / 2]) / 2.0;

    const std::size_t p95_index =
        static_cast<std::size_t>(
            std::ceil(0.95 * n)
        ) - 1;

    return {median, values[p95_index]};
}

int main()
{
    std::cout << std::fixed
              << std::setprecision(9);

    // Same deterministic dataset as EXP026.

    Cloud original(3, N);

    for (Eigen::Index i = 0; i < N; ++i)
    {
        original.col(i) = Vector3d(
            (i % 640) * 0.001,
            (i / 640) * 0.001,
            1.0 + (i % 17) * 0.01
        );
    }

    const Vector3d shift(0.1, 0.2, 0.3);

    std::cout
        << "POINT_COUNT=" << N << "\n"
        << "PAYLOAD_BYTES="
        << original.size() * sizeof(double)
        << "\n";

    std::cout
        << "\n=== A1: REFERENCE MUTATION ===\n";

    {
        Cloud working = original;

        translate_in_place(working, shift);

        std::cout
            << "AFTER_REFERENCE_CALL_1="
            << working.col(0).transpose()
            << "\n";

        require(
            (working.col(0)
             - Vector3d(0.1, 0.2, 1.3)).norm()
            < tolerance,
            "REFERENCE_FIRST_CALL_PASS"
        );

        translate_in_place(working, shift);

        std::cout
            << "AFTER_REFERENCE_CALL_2="
            << working.col(0).transpose()
            << "\n";

        require(
            (working.col(0)
             - Vector3d(0.2, 0.4, 1.6)).norm()
            < tolerance,
            "REFERENCE_SECOND_CALL_PASS"
        );

        double max_error = 0.0;

        for (Eigen::Index i = 0; i < N; ++i)
        {
            const Vector3d expected =
                original.col(i) + 2.0 * shift;

            const double error =
                (working.col(i) - expected).norm();

            if (!std::isfinite(error))
                throw std::runtime_error(
                    "NONFINITE_RESULT"
                );

            max_error = std::max(max_error, error);
        }

        require(
            max_error < tolerance,
            "ALL_POINTS_MUTATION_PASS"
        );
    }

    std::cout
        << "\n=== A2: VALUE COPY ISOLATION ===\n";

    {
        Cloud working = original;

        translate_copy(working, shift);
        translate_copy(working, shift);

        std::cout
            << "AFTER_VALUE_CALL_2="
            << working.col(0).transpose()
            << "\n";

        require(
            (working.array() == original.array()).all(),
            "VALUE_COPY_ISOLATION_PASS"
        );
    }

    std::cout
        << "\n=== B: COPY OVERHEAD BENCHMARK ===\n";

    const double expected_sum = sum_cloud(original);

    std::vector<double> value_times;
    std::vector<double> ref_times;

    value_times.reserve(repeats);
    ref_times.reserve(repeats);

    auto measure = [&](bool by_value)
    {
        const auto start = Clock::now();

        const double result =
            by_value
            ? read_by_value(original)
            : read_by_reference(original);

        const auto end = Clock::now();

        if (!std::isfinite(result)
            || std::abs(result - expected_sum) > 1e-8)
        {
            throw std::runtime_error(
                "BENCHMARK_RESULT_MISMATCH"
            );
        }

        return std::chrono::duration<
            double, std::micro>(end - start).count();
    };

    // Warm up both paths.

    for (int i = 0; i < warmup; ++i)
    {
        measure(true);
        measure(false);
    }

    // Alternate measurement order to reduce
    // systematic order bias.

    for (int i = 0; i < repeats; ++i)
    {
        if (i % 2 == 0)
        {
            value_times.push_back(measure(true));
            ref_times.push_back(measure(false));
        }
        else
        {
            ref_times.push_back(measure(false));
            value_times.push_back(measure(true));
        }
    }

    const Stats value = summarize(value_times);
    const Stats ref = summarize(ref_times);

    require(
        ref.median > 0.0 && value.median > 0.0,
        "TIMING_VALID_PASS"
    );

    std::cout
        << "WARMUP_PER_PATH=" << warmup << "\n"
        << "SAMPLES_PER_PATH=" << repeats << "\n"
        << "CHECKSUM=" << expected_sum << "\n"
        << "VALUE_MEDIAN_US=" << value.median << "\n"
        << "VALUE_P95_US=" << value.p95 << "\n"
        << "REFERENCE_MEDIAN_US=" << ref.median << "\n"
        << "REFERENCE_P95_US=" << ref.p95 << "\n"
        << "VALUE_TO_REFERENCE_RATIO="
        << value.median / ref.median << "\n"
        << "MEDIAN_DIFFERENCE_US="
        << value.median - ref.median << "\n";

    std::cout
        << "BENCHMARK_NUMERICAL_PARITY_PASS\n"
        << "EXP027_ALL_SCENARIOS_PASS\n";

    return 0;
}
