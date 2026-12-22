#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <stdexcept>

namespace l3_math
{

inline Eigen::Vector3d transform_point(
    const Eigen::Vector3d& point,
    const Eigen::Vector4d& xyzw,
    const Eigen::Vector3d& translation)
{
    if (!point.allFinite())
    {
        throw std::invalid_argument(
            "INVALID_POINT"
        );
    }

    // ROS field order: x, y, z, w.
    // Eigen constructor: w, x, y, z.

    const Eigen::Quaterniond q(
        xyzw.w(), xyzw.x(), xyzw.y(), xyzw.z()
    );

    const double norm = q.norm();

    if (
        !q.coeffs().allFinite() ||
        !std::isfinite(norm) ||
        norm < 1e-12 ||
        !translation.allFinite()
    )
    {
        throw std::invalid_argument(
            "INVALID_TRANSFORM"
        );
    }

    const Eigen::Matrix3d R =
        q.normalized().toRotationMatrix();

    const Eigen::Vector3d result =
        R * point + translation;

    if (!result.allFinite())
    {
        throw std::invalid_argument(
            "NONFINITE_TRANSFORM_RESULT"
        );
    }

    return result;
}

}  // namespace l3_math
