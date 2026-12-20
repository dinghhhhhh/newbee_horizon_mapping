#include <ikfom/esekfom.hpp>

#include <cmath>
#include <iostream>

using Vec1 = mtk::vect<1, double>;
using Vec2 = mtk::vect<2, double>;
using Vec3 = mtk::vect<3, double>;
using SO3 = mtk::SO3<double>;
using Direction = mtk::S2<double, 1, 1, 3>;

MTK_BUILD_MANIFOLD(CvState, ((Vec1, position))((Vec1, velocity)))
MTK_BUILD_MANIFOLD(PositionMeas, ((Vec1, position)))
MTK_BUILD_MANIFOLD(PlanarState, ((Vec2, position)))
MTK_BUILD_MANIFOLD(Attitude, ((SO3, rotation)))
MTK_BUILD_MANIFOLD(RateInput, ((Vec3, omega)))
MTK_BUILD_MANIFOLD(DirectionState, ((Direction, direction)))

namespace
{

int g_failures = 0;

void expect(bool condition, const char *expression, int line)
{
    if (!condition)
    {
        std::cerr << "FAIL " << line << ": " << expression << '\n';
        ++g_failures;
    }
}

#define EXPECT(cond) expect((cond), #cond, __LINE__)

bool near(double actual, double expected, double tolerance = 1e-8)
{
    return std::abs(actual - expected) <= tolerance;
}

Eigen::Matrix<double, 2, 1> constantVelocity(CvState &state, const CvState &)
{
    Eigen::Matrix<double, 2, 1> derivative;
    derivative << state.velocity[0], 0.0;
    return derivative;
}

Eigen::Matrix<double, 2, 2> constantVelocityJacobian(CvState &, const CvState &)
{
    Eigen::Matrix<double, 2, 2> jacobian;
    jacobian << 0.0, 1.0, 0.0, 0.0;
    return jacobian;
}

Eigen::Matrix<double, 2, 1> accelerationNoise(CvState &, const CvState &)
{
    Eigen::Matrix<double, 2, 1> noise;
    noise << 0.0, 1.0;
    return noise;
}

PositionMeas measurePosition(CvState &state, bool &valid)
{
    valid = true;
    PositionMeas measurement;
    measurement.position = state.position;
    return measurement;
}

Eigen::Matrix<double, 1, 2> positionJacobian(CvState &, bool &valid)
{
    valid = true;
    Eigen::Matrix<double, 1, 2> jacobian;
    jacobian << 1.0, 0.0;
    return jacobian;
}

Eigen::Matrix<double, 1, 1> positionNoiseJacobian(CvState &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 1, 1>::Identity();
}

Eigen::Matrix<double, 1, 1> rejectNoise(CvState &, bool &valid)
{
    valid = false;
    return Eigen::Matrix<double, 1, 1>::Identity();
}

PositionMeas sharePosition(CvState &state, esekfom::ShareDataStruct<CvState, PositionMeas, 1> &share)
{
    share.valid_ = true;
    share.z_.position[0] = 1.0;
    share.h_x_ = positionJacobian(state, share.valid_);
    share.h_v_.setIdentity();
    share.r_.setIdentity();
    return measurePosition(state, share.valid_);
}

Eigen::Matrix<double, 2, 1> stationary(PlanarState &, const PlanarState &)
{
    return Eigen::Matrix<double, 2, 1>::Zero();
}

Eigen::Matrix<double, 2, 2> zeroJacobian(PlanarState &, const PlanarState &)
{
    return Eigen::Matrix<double, 2, 2>::Zero();
}

Eigen::Matrix<double, 2, 2> identityNoise(PlanarState &, const PlanarState &)
{
    return Eigen::Matrix<double, 2, 2>::Identity();
}

void planarMeasurement(PlanarState &state, esekfom::DynShareDataStruct<double> &share)
{
    share.valid_ = true;
    share.z_.resize(2);
    share.z_ << 1.0, -2.0;
    share.h_.resize(2);
    share.h_ << state.position[0], state.position[1];
    share.h_x_.setIdentity(2, 2);
    share.h_v_.setIdentity(2, 2);
    share.r_.setIdentity(2, 2);
}

Eigen::Matrix<double, 3, 1> angularRate(Attitude &, const RateInput &input)
{
    return input.omega;
}

Eigen::Matrix<double, 3, 3> zeroRateJacobian(Attitude &, const RateInput &)
{
    return Eigen::Matrix<double, 3, 3>::Zero();
}

Eigen::Matrix<double, 3, 3> zeroRateNoise(Attitude &, const RateInput &)
{
    return Eigen::Matrix<double, 3, 3>::Zero();
}

Attitude identityAttitude(Attitude &state, bool &valid)
{
    valid = true;
    return state;
}

Eigen::Matrix<double, 3, 3> attitudeJacobian(Attitude &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 3, 3>::Identity();
}

Eigen::Matrix<double, 3, 1> rotateDirection(DirectionState &, const DirectionState &)
{
    Eigen::Matrix<double, 3, 1> rate;
    rate << 0.2, -0.1, 0.05;
    return rate;
}

Eigen::Matrix<double, 3, 2> zeroDirectionJacobian(DirectionState &, const DirectionState &)
{
    return Eigen::Matrix<double, 3, 2>::Zero();
}

DirectionState copyDirection(DirectionState &state, bool &valid)
{
    valid = true;
    return state;
}

Eigen::Matrix<double, 2, 2> directionJacobian(DirectionState &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 2, 2>::Identity();
}

using CvFilter = esekfom::Esekf<CvState, 1, CvState, PositionMeas, 1>;

CvFilter makeCvFilter(CvFilter::measurementMatrix1 *jacobian)
{
    CvFilter filter;
    double limit[CvState::DOF] = {1e-9, 1e-9};
    filter.init(constantVelocity, constantVelocityJacobian, accelerationNoise, measurePosition, jacobian,
                positionNoiseJacobian, 4, limit);
    return filter;
}

void testConstantVelocityPredict()
{
    CvFilter filter = makeCvFilter(positionJacobian);
    CvState state;
    state.velocity[0] = 2.0;
    filter.changeX(state);

    double dt = 0.5;
    Eigen::Matrix<double, 1, 1> process_noise;
    process_noise << 1.0;
    filter.predict(dt, process_noise, state);

    const CvState predicted = filter.getX();
    const auto covariance = filter.getP();
    EXPECT(near(predicted.position[0], 1.0));
    EXPECT(near(predicted.velocity[0], 2.0));
    EXPECT(near(covariance(0, 0), 1.25));
    EXPECT(near(covariance(0, 1), 0.5));
    EXPECT(near(covariance(1, 0), 0.5));
    EXPECT(near(covariance(1, 1), 1.25));
}

void testPositionUpdateMatchesKalman()
{
    CvFilter filter = makeCvFilter(positionJacobian);
    PositionMeas measurement;
    measurement.position[0] = 1.0;
    Eigen::Matrix<double, 1, 1> measurement_noise;
    measurement_noise << 1.0;
    filter.updateIterated(measurement, measurement_noise);

    const CvState updated = filter.getX();
    const auto covariance = filter.getP();
    EXPECT(near(updated.position[0], 0.5));
    EXPECT(near(updated.velocity[0], 0.0));
    EXPECT(near(covariance(0, 0), 0.5));
    EXPECT(near(covariance(1, 1), 1.0));
    EXPECT(near(covariance(0, 1), 0.0));
    EXPECT(near(covariance(1, 0), 0.0));
}

void testShareUpdateMatchesSeparateModels()
{
    CvFilter filter;
    double limit[CvState::DOF] = {1e-9, 1e-9};
    filter.initShare(constantVelocity, constantVelocityJacobian, accelerationNoise, sharePosition, 4, limit);
    filter.updateIteratedShare();

    const CvState updated = filter.getX();
    EXPECT(near(updated.position[0], 0.5));
    EXPECT(near(updated.velocity[0], 0.0));
    EXPECT(near(filter.getP()(0, 0), 0.5));
}

void testDynamicMeasurementUpdate()
{
    esekfom::Esekf<PlanarState, 2> filter;
    double limit[PlanarState::DOF] = {1e-9, 1e-9};
    filter.initDynShare(stationary, zeroJacobian, identityNoise, planarMeasurement, 4, limit);
    filter.updateIteratedDynShare();

    const PlanarState updated = filter.getX();
    EXPECT(near(updated.position[0], 0.5));
    EXPECT(near(updated.position[1], -1.0));
    EXPECT(near(filter.getP()(0, 0), 0.5));
    EXPECT(near(filter.getP()(1, 1), 0.5));
    EXPECT(near(filter.getP()(0, 1), 0.0));
}

void testRejectedMeasurementLeavesState()
{
    CvFilter filter;
    double limit[CvState::DOF] = {1e-9, 1e-9};
    filter.init(constantVelocity, constantVelocityJacobian, accelerationNoise, measurePosition, positionJacobian,
                rejectNoise, 4, limit);
    CvState state;
    state.position[0] = 4.0;
    state.velocity[0] = -1.0;
    filter.changeX(state);

    PositionMeas measurement;
    measurement.position[0] = 20.0;
    Eigen::Matrix<double, 1, 1> measurement_noise;
    measurement_noise << 0.1;
    filter.updateIterated(measurement, measurement_noise);

    const CvState kept = filter.getX();
    EXPECT(near(kept.position[0], 4.0));
    EXPECT(near(kept.velocity[0], -1.0));
    EXPECT(near(filter.getP()(0, 0), 1.0));
    EXPECT(near(filter.getP()(1, 1), 1.0));
}

void testSo3PredictRotatesAndKeepsCovariance()
{
    esekfom::Esekf<Attitude, 3, RateInput, Attitude, 3> filter;
    double limit[Attitude::DOF] = {1e-9, 1e-9, 1e-9};
    filter.init(angularRate, zeroRateJacobian, zeroRateNoise, identityAttitude, attitudeJacobian,
                attitudeJacobian, 4, limit);

    RateInput input;
    input.omega = Eigen::Vector3d(0.0, 0.3, 0.0);
    double dt = 0.2;
    Eigen::Matrix<double, 3, 3> process_noise = Eigen::Matrix<double, 3, 3>::Identity();
    filter.predict(dt, process_noise, input);

    const Attitude predicted = filter.getX();
    const Eigen::Vector3d angle = SO3::log(predicted.rotation);
    EXPECT(near(predicted.rotation.norm(), 1.0));
    EXPECT(near(angle[0], 0.0));
    EXPECT(near(angle[1], 0.06));
    EXPECT(near(angle[2], 0.0));
    EXPECT(near(filter.getP()(0, 0), 1.0));
    EXPECT(near(filter.getP()(1, 2), 0.0));
}

void testSo3UpdateReducesAttitudeError()
{
    esekfom::Esekf<Attitude, 3, RateInput, Attitude, 3> filter;
    double limit[Attitude::DOF] = {1e-10, 1e-10, 1e-10};
    filter.init(angularRate, zeroRateJacobian, zeroRateNoise, identityAttitude, attitudeJacobian,
                attitudeJacobian, 6, limit);

    Attitude measurement;
    const Eigen::Vector3d target(0.05, 0.0, 0.0);
    measurement.rotation = SO3::exp(target);
    Eigen::Matrix<double, 3, 3> measurement_noise = Eigen::Matrix<double, 3, 3>::Identity();
    filter.updateIterated(measurement, measurement_noise);

    const Attitude updated = filter.getX();
    const Eigen::Vector3d estimate = SO3::log(updated.rotation);
    const double remaining = (estimate - target).norm();
    EXPECT(near(updated.rotation.norm(), 1.0));
    EXPECT(near(estimate[1], 0.0));
    EXPECT(near(estimate[2], 0.0));
    EXPECT(estimate[0] > 0.01);
    EXPECT(estimate[0] < target[0]);
    EXPECT(remaining < target.norm());
}

void testS2PredictKeepsLength()
{
    esekfom::Esekf<DirectionState, 2, DirectionState, DirectionState, 2> filter;
    double limit[DirectionState::DOF] = {1e-9, 1e-9};
    filter.init(rotateDirection, zeroDirectionJacobian, zeroDirectionJacobian, copyDirection, directionJacobian,
                directionJacobian, 2, limit);

    const Eigen::Vector3d before = filter.getX().direction.get_vect();
    double dt = 1.0;
    Eigen::Matrix<double, 2, 2> process_noise = Eigen::Matrix<double, 2, 2>::Zero();
    DirectionState input;
    filter.predict(dt, process_noise, input);

    const Eigen::Vector3d after = filter.getX().direction.get_vect();
    EXPECT(near(before.norm(), 1.0));
    EXPECT(near(after.norm(), 1.0, 1e-12));
    EXPECT((after - before).norm() > 1e-3);
}

void testChangeStateAndCovariance()
{
    CvFilter filter = makeCvFilter(positionJacobian);
    CvState state;
    state.position[0] = 3.5;
    state.velocity[0] = -0.25;
    filter.changeX(state);
    CvFilter::cov covariance = CvFilter::cov::Identity() * 2.0;
    filter.changeP(covariance);

    const CvState stored = filter.getX();
    EXPECT(near(stored.position[0], 3.5));
    EXPECT(near(stored.velocity[0], -0.25));
    EXPECT(near(filter.getP()(0, 0), 2.0));
    EXPECT(near(filter.getP()(1, 1), 2.0));
}

}  // namespace

int main()
{
    testConstantVelocityPredict();
    testPositionUpdateMatchesKalman();
    testShareUpdateMatchesSeparateModels();
    testDynamicMeasurementUpdate();
    testRejectedMeasurementLeavesState();
    testSo3PredictRotatesAndKeepsCovariance();
    testSo3UpdateReducesAttitudeError();
    testS2PredictKeepsLength();
    testChangeStateAndCovariance();

    if (g_failures != 0)
    {
        std::cerr << g_failures << " assertion(s) failed\n";
        return 1;
    }
    std::cout << "ikfom tests passed\n";
    return 0;
}
