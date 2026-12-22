#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iomanip>
#include <iostream>

int main()
{
    using Eigen::Vector3d;
    using Eigen::Matrix3d;
    using Eigen::Isometry3d;
    using Eigen::AngleAxisd;

    constexpr double tolerance = 1e-9;

    std::cout << std::fixed
              << std::setprecision(12);

    // Stage 1: Optical point.

    const Vector3d p_optical(
        0.2, 0.1, 1.0
    );

    // Stage 2: Optical axes -> camera body axes.

    Matrix3d R_optical;

    R_optical <<
         0,  0,  1,
        -1,  0,  0,
         0, -1,  0;

    const Vector3d p_link =
        R_optical * p_optical;

    // Stage 3: Mounting rotation.

    const double pi = std::acos(-1.0);

    const double yaw_deg = 90.0;

    const double yaw_rad =
        yaw_deg * pi / 180.0;

    const Matrix3d R_mount =
        AngleAxisd(
            yaw_rad,
            Vector3d::UnitZ()
        ).toRotationMatrix();

    // Stage 4: Mounting translation.

    const Vector3d translation(
        0.3, -0.1, 0.8
    );

    const Vector3d p_rotated =
        R_mount * p_link;

    const Vector3d p_base =
        p_rotated + translation;

    std::cout
        << "POINT_OPTICAL_M="
        << p_optical.transpose() << "\n";

    std::cout
        << "POINT_LINK_M="
        << p_link.transpose() << "\n";

    std::cout
        << "POINT_ROTATED_M="
        << p_rotated.transpose() << "\n";

    std::cout
        << "POINT_BASE_M="
        << p_base.transpose() << "\n";

    // Independent analytical reference.

    const Vector3d expected(
        0.5, 0.9, 0.7
    );

    const double forward_error =
        (p_base - expected).norm();

    if (!std::isfinite(forward_error)
        || forward_error > tolerance)
    {
        std::cerr
            << "FORWARD_REFERENCE_FAILED\n";

        return 1;
    }

    std::cout
        << "FORWARD_REFERENCE_PASS\n";

    // Stage 5: Compose rigid transformations.

    Isometry3d T_link_optical =
        Isometry3d::Identity();

    T_link_optical.linear() = R_optical;

    Isometry3d T_base_link =
        Isometry3d::Identity();

    T_base_link.linear() = R_mount;

    T_base_link.translation() =
        translation;

    const Isometry3d T_base_optical =
        T_base_link * T_link_optical;

    const Vector3d p_composed =
        T_base_optical * p_optical;

    std::cout
        << "\nT_BASE_OPTICAL=\n"
        << T_base_optical.matrix()
        << "\n";

    const double composition_error =
        (p_composed - p_base).norm();

    if (!std::isfinite(composition_error)
        || composition_error > tolerance)
    {
        std::cerr
            << "TRANSFORM_COMPOSITION_FAILED\n";

        return 2;
    }

    std::cout
        << "TRANSFORM_COMPOSITION_PASS\n";

    // Stage 6: Inverse transformation.

    const Vector3d recovered =
        T_base_optical.inverse()
        * p_composed;

    const double inverse_error =
        (recovered - p_optical).norm();

    std::cout
        << "RECOVERED_OPTICAL_M="
        << recovered.transpose() << "\n";

    std::cout
        << "ROUND_TRIP_ERROR_M="
        << inverse_error << "\n";

    if (!std::isfinite(inverse_error)
        || inverse_error > tolerance)
    {
        std::cerr
            << "INVERSE_TRANSFORM_FAILED\n";

        return 3;
    }

    std::cout
        << "INVERSE_TRANSFORM_PASS\n";

    std::cout
        << "EXP024_EIGEN_BASELINE_PASS\n";

    return 0;
}
