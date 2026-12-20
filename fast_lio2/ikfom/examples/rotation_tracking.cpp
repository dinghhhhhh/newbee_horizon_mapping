// 用角速度预测姿态，再用姿态测量把 SO3 拉回去。
// 名义旋转走右乘 Exp(ω dt)，协方差留在三维切空间上。
#include <ikfom/esekfom.hpp>

#include <cmath>
#include <iostream>

using Vec3 = mtk::vect<3, double>;
using SO3 = mtk::SO3<double>;

MTK_BUILD_MANIFOLD(Attitude, ((SO3, rotation)))

MTK_BUILD_MANIFOLD(RateInput, ((Vec3, omega)))

namespace
{

Eigen::Matrix<double, 3, 1> angularRate(Attitude &, const RateInput &input)
{
    return input.omega;
}

Eigen::Matrix<double, 3, 3> rateJacobian(Attitude &, const RateInput &)
{
    return Eigen::Matrix<double, 3, 3>::Zero();
}

Eigen::Matrix<double, 3, 3> rateNoise(Attitude &, const RateInput &)
{
    return Eigen::Matrix<double, 3, 3>::Identity();
}

Attitude predictAttitude(Attitude &state, bool &valid)
{
    valid = true;
    return state;
}

Eigen::Matrix<double, 3, 3> attitudeJacobian(Attitude &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 3, 3>::Identity();
}

Eigen::Matrix<double, 3, 3> attitudeNoise(Attitude &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 3, 3>::Identity();
}

}  // namespace

int main()
{
    constexpr double kDt = 0.05;
    constexpr int kSteps = 10;
    const Eigen::Vector3d omega(0.0, 0.0, 0.4);

    esekfom::Esekf<Attitude, 3, RateInput, Attitude, 3> filter;
    double limit[Attitude::DOF] = {1e-9, 1e-9, 1e-9};
    filter.init(angularRate, rateJacobian, rateNoise, predictAttitude, attitudeJacobian, attitudeNoise,
                4, limit);

    RateInput input;
    input.omega = omega;
    Eigen::Matrix<double, 3, 3> process_noise = Eigen::Matrix<double, 3, 3>::Identity() * 1e-4;
    Eigen::Matrix<double, 3, 3> measurement_noise = Eigen::Matrix<double, 3, 3>::Identity() * 1e-3;

    std::cout << "step  angle_error\n";
    for (int step = 1; step <= kSteps; ++step)
    {
        double dt = kDt;
        filter.predict(dt, process_noise, input);

        Attitude measurement;
        measurement.rotation = SO3::exp(omega * (kDt * step));
        filter.updateIterated(measurement, measurement_noise);

        const Attitude estimate = filter.getX();
        const Eigen::Vector3d error =
            SO3::log(measurement.rotation.conjugate() * estimate.rotation);
        std::cout << step << "  " << error.norm() << '\n';
        if (std::abs(estimate.rotation.norm() - 1.0) > 1e-9 || error.norm() > 1e-3)
        {
            std::cerr << "rotation left the manifold or lagged the measurement\n";
            return 1;
        }
    }
    return 0;
}
