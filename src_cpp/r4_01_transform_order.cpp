#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Eigen::Vector3d;
using Eigen::Matrix3d;
using Eigen::AngleAxisd;

constexpr double tolerance = 1e-9;

void check(
    const Vector3d& actual,
    const Vector3d& expected,
    const char* label)
{
    const double error =
        (actual - expected).norm();

    if (!std::isfinite(error)
        || error > tolerance)
    {
        throw std::runtime_error(label);
    }

    std::cout << label << "\n";
}

void run_case(
    double yaw_deg,
    const Vector3d& expected_correct,
    const Vector3d& expected_wrong)
{
    const Vector3d p_optical(
        0.1, 0.2, 0.5
    );

    const Vector3d translation(
        0.3, -0.1, 0.8
    );

    Matrix3d R_optical;

    R_optical <<
         0,  0,  1,
        -1,  0,  0,
         0, -1,  0;

    const Vector3d p_link =
        R_optical * p_optical;

    const Matrix3d R_mount =
        AngleAxisd(
            yaw_deg * std::acos(-1.0) / 180.0,
            Vector3d::UnitZ()
        ).toRotationMatrix();

    // Correct implementation.

    const Vector3d correct =
        R_mount * p_link + translation;

    // Intentional fault:
    // translation is incorrectly rotated.

    const Vector3d wrong =
        R_mount * (p_link + translation);

    const Vector3d delta =
        wrong - correct;

    const Vector3d theoretical_delta =
        (R_mount - Matrix3d::Identity())
        * translation;

    const double error = delta.norm();

    std::cout
        << "\n=== YAW_DEG=" << yaw_deg << " ===\n"
        << "POINT_OPTICAL_M="
        << p_optical.transpose() << "\n"
        << "POINT_LINK_M="
        << p_link.transpose() << "\n"
        << "CORRECT_BASE_M="
        << correct.transpose() << "\n"
        << "WRONG_BASE_M="
        << wrong.transpose() << "\n"
        << "DELTA_M="
        << delta.transpose() << "\n"
        << "ERROR_M=" << error << "\n"
        << "ERROR_MM=" << error * 1000.0 << "\n";

    check(
        correct,
        expected_correct,
        "CORRECT_REFERENCE_PASS"
    );

    check(
        wrong,
        expected_wrong,
        "FAULT_PREDICTION_PASS"
    );

    check(
        delta,
        theoretical_delta,
        "ERROR_FORMULA_PASS"
    );

    if (yaw_deg == 0.0)
    {
        if (error > tolerance)
            throw std::runtime_error(
                "IDENTITY_CONTROL_FAILED"
            );

        std::cout
            << "IDENTITY_MASKS_FAULT_PASS\n";
    }
    else
    {
        if (error <= tolerance)
            throw std::runtime_error(
                "FAULT_NOT_DETECTED"
            );

        std::cout
            << "TRANSFORM_ORDER_FAULT_DETECTED\n";
    }
}

int main()
{
    std::cout << std::fixed
              << std::setprecision(12);

    // A: independent learner predictions.

    run_case(
        -90.0,
        Vector3d(0.2, -0.6, 0.6),
        Vector3d(-0.2, -0.8, 0.6)
    );

    // B: identity rotation masks the fault.

    run_case(
        0.0,
        Vector3d(0.8, -0.2, 0.6),
        Vector3d(0.8, -0.2, 0.6)
    );

    std::cout
        << "\nEXP025_ALL_SCENARIOS_PASS\n";

    return 0;
}
