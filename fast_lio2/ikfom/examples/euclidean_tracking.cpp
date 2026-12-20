// 常速度模型跟踪一维位置。输入不用，过程噪声加在加速度上，测量只看位置。
// dt 和 Q 要先放进变量：predict 接的是非 const 引用。
#include <ikfom/esekfom.hpp>

#include <cmath>
#include <iostream>

using Vec1 = mtk::vect<1, double>;

MTK_BUILD_MANIFOLD(TrackState, ((Vec1, position))((Vec1, velocity)))

MTK_BUILD_MANIFOLD(PositionMeas, ((Vec1, position)))

namespace
{

Eigen::Matrix<double, 2, 1> constantVelocity(TrackState &state, const TrackState &)
{
    Eigen::Matrix<double, 2, 1> derivative;
    derivative << state.velocity[0], 0.0;
    return derivative;
}

Eigen::Matrix<double, 2, 2> constantVelocityJacobian(TrackState &, const TrackState &)
{
    Eigen::Matrix<double, 2, 2> jacobian;
    jacobian << 0.0, 1.0, 0.0, 0.0;
    return jacobian;
}

Eigen::Matrix<double, 2, 1> accelerationNoise(TrackState &, const TrackState &)
{
    Eigen::Matrix<double, 2, 1> noise;
    noise << 0.0, 1.0;
    return noise;
}

PositionMeas measurePosition(TrackState &state, bool &valid)
{
    valid = true;
    PositionMeas measurement;
    measurement.position = state.position;
    return measurement;
}

Eigen::Matrix<double, 1, 2> positionJacobian(TrackState &, bool &valid)
{
    valid = true;
    Eigen::Matrix<double, 1, 2> jacobian;
    jacobian << 1.0, 0.0;
    return jacobian;
}

Eigen::Matrix<double, 1, 1> positionNoise(TrackState &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 1, 1>::Identity();
}

}  // namespace

int main()
{
    constexpr double kDt = 0.1;
    constexpr double kVelocity = 1.0;
    constexpr int kSteps = 20;

    esekfom::Esekf<TrackState, 1, TrackState, PositionMeas, 1> filter;
    double limit[TrackState::DOF] = {1e-9, 1e-9};
    filter.init(constantVelocity, constantVelocityJacobian, accelerationNoise, measurePosition,
                positionJacobian, positionNoise, 4, limit);

    TrackState state;
    state.velocity[0] = 0.0;
    filter.changeX(state);

    Eigen::Matrix<double, 1, 1> process_noise;
    process_noise << 0.01;
    Eigen::Matrix<double, 1, 1> measurement_noise;
    measurement_noise << 0.05;

    std::cout << "step  position  velocity  truth\n";
    for (int step = 1; step <= kSteps; ++step)
    {
        double dt = kDt;
        filter.predict(dt, process_noise, state);

        const double truth = kVelocity * kDt * step;
        PositionMeas measurement;
        measurement.position[0] = truth;
        filter.updateIterated(measurement, measurement_noise);

        state = filter.getX();
        std::cout << step << "  " << state.position[0] << "  " << state.velocity[0] << "  " << truth
                  << '\n';
    }

    const double truth = kVelocity * kDt * kSteps;
    const double position_error = std::abs(state.position[0] - truth);
    const double velocity_error = std::abs(state.velocity[0] - kVelocity);
    if (position_error > 0.05 || velocity_error > 0.05)
    {
        std::cerr << "tracking error is too large: position " << position_error << ", velocity "
                  << velocity_error << '\n';
        return 1;
    }
    return 0;
}
