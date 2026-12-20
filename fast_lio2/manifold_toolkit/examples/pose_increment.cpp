// 给位姿加切空间增量。平移是加法，旋转是右乘 Exp(δ)。
#include <manifold_toolkit/build_manifold.hpp>
#include <manifold_toolkit/types/son.hpp>
#include <manifold_toolkit/types/vect.hpp>

#include <cmath>
#include <iostream>

using Vec3 = mtk::vect<3, double>;
using Rotation = mtk::SO3<double>;

MTK_BUILD_MANIFOLD(Pose, ((Vec3, position))((Rotation, rotation)))

int main()
{
    Pose pose;
    Eigen::Matrix<double, Pose::DOF, 1> delta;
    delta << 0.4, -0.1, 0.2, 0.0, 0.0, 0.3;
    pose.boxplus(delta);

    Eigen::Vector3d angle = Rotation::log(pose.rotation);
    std::cout << "position  " << pose.position.transpose() << '\n';
    std::cout << "angle     " << angle.transpose() << '\n';

    Eigen::Matrix<double, Pose::DOF, 1> recovered;
    pose.boxminus(recovered, Pose());
    std::cout << "recovered " << recovered.transpose() << '\n';

    const bool position_ok = std::abs(pose.position[0] - 0.4) < 1e-12
        && std::abs(pose.position[1] + 0.1) < 1e-12
        && std::abs(pose.position[2] - 0.2) < 1e-12;
    const bool angle_ok = (angle - Eigen::Vector3d(0.0, 0.0, 0.3)).norm() < 1e-12;
    const bool unit_ok = std::abs(pose.rotation.norm() - 1.0) < 1e-12;
    const bool recovered_ok = (recovered - delta).norm() < 1e-12;
    if (!position_ok || !angle_ok || !unit_ok || !recovered_ok)
    {
        std::cerr << "pose increment check failed\n";
        return 1;
    }
    return 0;
}
