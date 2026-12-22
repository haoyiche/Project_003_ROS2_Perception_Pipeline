#include <gtest/gtest.h>

#include "transform_math.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

using Eigen::Vector3d;
using Eigen::Vector4d;
using l3_math::transform_point;

namespace
{

constexpr double tolerance = 1e-9;

const double s = std::sqrt(0.5);

const Vector4d identity(
    0.0, 0.0, 0.0, 1.0
);

const Vector3d zero =
    Vector3d::Zero();

void expect_point(
    const Vector3d& actual,
    const Vector3d& expected)
{
    ASSERT_TRUE(actual.allFinite());

    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(
            actual(i),
            expected(i),
            tolerance
        );
    }
}

}  // namespace

TEST(TransformMath, IdentityTranslation)
{
    expect_point(
        transform_point(
            Vector3d(1, 2, 3),
            identity,
            Vector3d(0.3, -0.1, 0.8)
        ),
        Vector3d(1.3, 1.9, 3.8)
    );
}

TEST(TransformMath, PositiveYaw)
{
    expect_point(
        transform_point(
            Vector3d(1, 0, 0),
            Vector4d(0, 0, s, s),
            zero
        ),
        Vector3d(0, 1, 0)
    );
}

TEST(TransformMath, OpticalAxes)
{
    expect_point(
        transform_point(
            Vector3d(0.2, 0.1, 1),
            Vector4d(-0.5, 0.5, -0.5, 0.5),
            zero
        ),
        Vector3d(1, -0.2, -0.1)
    );
}

TEST(TransformMath, ScaledQuaternion)
{
    expect_point(
        transform_point(
            Vector3d(1, 0, 0),
            Vector4d(0, 0, 3*s, 3*s),
            zero
        ),
        Vector3d(0, 1, 0)
    );
}

TEST(TransformMath, ZeroQuaternion)
{
    EXPECT_THROW(
        transform_point(
            Vector3d(1, 0, 0),
            Vector4d::Zero(),
            zero
        ),
        std::invalid_argument
    );
}

TEST(TransformMath, NonfiniteQuaternion)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_THROW(
        transform_point(
            Vector3d(1, 0, 0),
            Vector4d(nan, 0, 0, 1),
            zero
        ),
        std::invalid_argument
    );
}

TEST(TransformMath, NonfiniteTranslation)
{
    const double inf =
        std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        transform_point(
            Vector3d(1, 0, 0),
            identity,
            Vector3d(0, inf, 0)
        ),
        std::invalid_argument
    );
}

TEST(TransformMath, NonfinitePoint)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_THROW(
        transform_point(
            Vector3d(nan, 0, 0),
            identity,
            zero
        ),
        std::invalid_argument
    );
}

TEST(TransformMath, OverflowResult)
{
    const double largest =
        std::numeric_limits<double>::max();

    EXPECT_THROW(
        transform_point(
            Vector3d(largest, 0, 0),
            identity,
            Vector3d(largest, 0, 0)
        ),
        std::invalid_argument
    );
}

TEST(TransformMath, NegativeQuaternion)
{
    const Vector3d input(1, 0, 0);
    const Vector3d expected(0, 1, 0);

    // ROS field order: x, y, z, w.
    const Vector4d q(0, 0, s, s);
    const Vector4d neg_q = -q;

    ASSERT_NEAR(q.norm(), 1.0, 1e-12);
    ASSERT_NEAR(neg_q.norm(), 1.0, 1e-12);

    const Vector3d p_pos =
        transform_point(input, q, zero);

    const Vector3d p_neg =
        transform_point(input, neg_q, zero);

    expect_point(p_pos, expected);
    expect_point(p_neg, expected);
    expect_point(p_neg, p_pos);
}
