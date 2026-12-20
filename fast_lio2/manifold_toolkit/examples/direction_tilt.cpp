// 定长方向。切空间增量是二维的，oplus 才接收三维旋转向量。模长保持不变。
#include <manifold_toolkit/types/s2.hpp>

#include <cmath>
#include <iostream>

using Direction = mtk::S2<double, 1, 1, 3>;

int main()
{
    Direction direction;
    std::cout << "before " << direction.get_vect().transpose() << '\n';

    Eigen::Matrix<double, 2, 1> tilt;
    tilt << 0.2, -0.05;
    direction.boxplus(tilt);
    std::cout << "after  " << direction.get_vect().transpose()
              << "  length " << direction.get_vect().norm() << '\n';

    Eigen::Matrix<double, 2, 1> recovered;
    direction.boxminus(recovered, Direction());
    std::cout << "tilt   " << recovered.transpose() << '\n';

    const bool length_ok = std::abs(direction.get_vect().norm() - 1.0) < 1e-12;
    const bool moved = std::abs(direction[2] - 1.0) > 1e-3;
    const bool chart_ok = (recovered - tilt).norm() < 1e-9;
    if (!length_ok || !moved || !chart_ok)
    {
        std::cerr << "direction tilt check failed\n";
        return 1;
    }
    return 0;
}
