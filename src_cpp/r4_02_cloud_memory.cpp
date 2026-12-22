#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Cloud = Eigen::Matrix<
    double, 3, Eigen::Dynamic, Eigen::ColMajor>;

using Eigen::Vector3d;
using Eigen::Matrix3d;

constexpr Eigen::Index N = 640 * 480;
constexpr double tolerance = 1e-9;

void require(bool condition, const char* label)
{
    if (!condition)
        throw std::runtime_error(label);

    std::cout << label << "\n";
}

// Test 1: pass by value.

double inspect_value(
    Cloud cloud,
    const double* original_address)
{
    require(
        cloud.data() != original_address,
        "VALUE_COPY_DISTINCT_MEMORY_PASS"
    );

    cloud(0, 0) += 1.0;

    return cloud(0, 0);
}

// Test 2: pass by const reference.

void inspect_reference(
    const Cloud& cloud,
    const double* original_address)
{
    require(
        cloud.data() == original_address,
        "CONST_REFERENCE_SHARED_MEMORY_PASS"
    );
}

// Batch transformation.
// Input and output must not overlap.

void transform_cloud(
    const Cloud& input,
    const Matrix3d& R,
    const Vector3d& t,
    Cloud& output)
{
    if (&input == &output)
        throw std::invalid_argument(
            "INPUT_OUTPUT_ALIAS"
        );

    if (input.cols() != output.cols())
        throw std::invalid_argument(
            "OUTPUT_SIZE_MISMATCH"
        );

    output.noalias() = R * input;

    output.colwise() += t;
}

int main()
{
    std::cout << std::fixed
              << std::setprecision(12);

    std::cout
        << "EIGEN_VERSION="
        << EIGEN_WORLD_VERSION << "."
        << EIGEN_MAJOR_VERSION << "."
        << EIGEN_MINOR_VERSION << "\n";

    // Generate deterministic synthetic points.

    Cloud cloud(3, N);

    for (Eigen::Index i = 0; i < N; ++i)
    {
        cloud.col(i) = Vector3d(
            (i % 640) * 0.001,
            (i / 640) * 0.001,
            1.0 + (i % 17) * 0.01
        );
    }

    const auto bytes =
        cloud.size() * sizeof(double);

    std::cout
        << "POINT_COUNT=" << cloud.cols() << "\n"
        << "ROWS=" << cloud.rows() << "\n"
        << "COLS=" << cloud.cols() << "\n"
        << "INNER_STRIDE=" << cloud.innerStride() << "\n"
        << "OUTER_STRIDE=" << cloud.outerStride() << "\n"
        << "DOUBLE_BYTES=" << sizeof(double) << "\n"
        << "XYZ_PAYLOAD_BYTES=" << bytes << "\n"
        << "XYZ_PAYLOAD_MIB="
        << bytes / 1048576.0 << "\n";

    std::cout << "\n=== A: MEMORY LAYOUT ===\n";

    for (Eigen::Index i = 0; i < 6; ++i)
    {
        std::cout
            << "DATA[" << i << "]="
            << cloud.data()[i] << "\n";
    }

    require(
        cloud.innerStride() == 1
        && cloud.outerStride() == 3,
        "COLUMN_MAJOR_LAYOUT_PASS"
    );

    require(
        cloud.data()[3] == cloud(0, 1),
        "CONTIGUOUS_XYZ_PASS"
    );

    std::cout << "\n=== B: COPY VS REFERENCE ===\n";

    const double original = cloud(0, 0);

    const double copied_value =
        inspect_value(cloud, cloud.data());

    std::cout
        << "MODIFIED_COPY_X=" << copied_value << "\n"
        << "ORIGINAL_X=" << cloud(0, 0) << "\n";

    require(
        copied_value == original + 1.0
        && cloud(0, 0) == original,
        "COPY_ISOLATION_PASS"
    );

    inspect_reference(cloud, cloud.data());

    std::cout << "\n=== C: BATCH TRANSFORM ===\n";

    Matrix3d R_optical;

    R_optical <<
         0,  0,  1,
        -1,  0,  0,
         0, -1,  0;

    const Matrix3d R_mount =
        Eigen::AngleAxisd(
            std::acos(-1.0) / 2.0,
            Vector3d::UnitZ()
        ).toRotationMatrix();

    const Matrix3d R = R_mount * R_optical;

    const Vector3d t(0.3, -0.1, 0.8);

    // Preallocate independent output storage.

    Cloud output(3, N);

    const double* output_address = output.data();

    transform_cloud(cloud, R, t, output);

    require(
        output.data() == output_address,
        "OUTPUT_BUFFER_REUSE_PASS"
    );

    // Independent analytical reference for every point.
    // For optical axes and mount yaw +90 degrees:
    // (x, y, z) -> (x+0.3, z-0.1, 0.8-y)

    double max_error = 0.0;

    for (Eigen::Index i = 0; i < N; ++i)
    {
        const Vector3d expected(
            cloud(0, i) + 0.3,
            cloud(2, i) - 0.1,
            0.8 - cloud(1, i)
        );

        const double error =
            (output.col(i) - expected).norm();

        if (!std::isfinite(error))
            throw std::runtime_error(
                "NONFINITE_RESULT"
            );

        if (error > max_error)
            max_error = error;
    }

    std::cout
        << "FIRST_INPUT="
        << cloud.col(0).transpose() << "\n"
        << "FIRST_OUTPUT="
        << output.col(0).transpose() << "\n"
        << "LAST_OUTPUT="
        << output.col(N - 1).transpose() << "\n"
        << "MAX_REFERENCE_ERROR_M="
        << std::scientific << max_error << "\n";

    require(
        max_error < tolerance,
        "ALL_POINTS_REFERENCE_PASS"
    );

    std::cout << "\n=== D: ALIAS GUARD ===\n";

    bool rejected = false;

    try
    {
        transform_cloud(cloud, R, t, cloud);
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }

    require(
        rejected,
        "UNSAFE_ALIAS_REJECTED_PASS"
    );

    std::cout << "\nEXP026_ALL_SCENARIOS_PASS\n";

    return 0;
}
