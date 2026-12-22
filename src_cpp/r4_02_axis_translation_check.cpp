#include <Eigen/Dense>
#include <iostream>

using Cloud = Eigen::Matrix<
    double, 3, Eigen::Dynamic, Eigen::ColMajor>;

void translate_x(Cloud& cloud, double dx)
{
    cloud.row(0).array() += dx;
}

int main()
{
    Cloud cloud(3, 2);

    cloud <<
        1.0, 4.0,
        2.0, 5.0,
        3.0, 6.0;

    translate_x(cloud, 0.5);

    Cloud expected(3, 2);

    expected <<
        1.5, 4.5,
        2.0, 5.0,
        3.0, 6.0;

    std::cout << "ACTUAL=\n"
              << cloud << "\n";

    if (!cloud.allFinite()
        || (cloud - expected).norm() > 1e-9)
    {
        std::cerr
            << "AXIS_TRANSLATION_FAILED\n";

        return 1;
    }

    std::cout
        << "GUIDED_AXIS_TRANSLATION_PASS\n";

    return 0;
}
