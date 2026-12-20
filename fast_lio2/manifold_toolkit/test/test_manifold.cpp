#include <manifold_toolkit/build_manifold.hpp>
#include <manifold_toolkit/types/s2.hpp>
#include <manifold_toolkit/types/son.hpp>
#include <manifold_toolkit/types/vect.hpp>

#include <cmath>
#include <iostream>

using Vec3 = mtk::vect<3, double>;
using Rotation = mtk::SO3<double>;
using Heading = mtk::SO2<double>;
using Direction = mtk::S2<double, 1, 1, 3>;
using Gravity = mtk::S2<double, 98090, 10000, 1>;

MTK_BUILD_MANIFOLD(NavState, ((Vec3, position))((Direction, gravity))((Vec3, velocity)))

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

bool near(double actual, double expected, double tolerance = 1e-9)
{
    return std::abs(actual - expected) <= tolerance;
}

void testVectIsAddition()
{
    EXPECT(Vec3::DOF == 3);
    EXPECT(Vec3::DIM == 3);
    EXPECT(Vec3::TYP == 0);

    Vec3 value;
    value << 1.0, 2.0, 3.0;
    Eigen::Matrix<double, 3, 1> delta;
    delta << 0.5, -1.0, 4.0;
    value.boxplus(delta);
    EXPECT(near(value[0], 1.5));
    EXPECT(near(value[1], 1.0));
    EXPECT(near(value[2], 7.0));

    Vec3 other;
    other << 1.0, 2.0, 3.0;
    Eigen::Matrix<double, 3, 1> difference;
    value.boxminus(difference, other);
    EXPECT((difference - delta).norm() < 1e-12);

    Vec3 scaled;
    scaled << 1.0, 2.0, 3.0;
    scaled.oplus(delta, 2.0);
    EXPECT(near(scaled[0], 2.0));
    EXPECT(near(scaled[1], 0.0));
    EXPECT(near(scaled[2], 11.0));
}

void testSo3RoundTrip()
{
    EXPECT(Rotation::DOF == 3);
    EXPECT(Rotation::TYP == 2);

    const Eigen::Vector3d angle(0.2, -0.1, 0.05);
    const Rotation rotation = Rotation::exp(angle);
    EXPECT(near(rotation.norm(), 1.0));
    EXPECT((Rotation::log(rotation) - angle).norm() < 1e-10);
    EXPECT(Rotation::log(Rotation()).norm() < 1e-12);

    Rotation moved;
    Eigen::Matrix<double, 3, 1> delta = angle;
    moved.boxplus(delta);
    EXPECT((Rotation::log(moved) - angle).norm() < 1e-10);

    Eigen::Matrix<double, 3, 1> recovered;
    moved.boxminus(recovered, Rotation());
    EXPECT((recovered - angle).norm() < 1e-10);

    Rotation base = Rotation::exp(Eigen::Vector3d(0.3, 0.1, -0.2));
    Rotation shifted = base;
    Eigen::Matrix<double, 3, 1> step;
    step << 0.05, -0.02, 0.01;
    shifted.boxplus(step, 1.0);
    shifted.boxminus(recovered, base);
    EXPECT((recovered - step).norm() < 1e-10);
}

void testSo2WrapsToPi()
{
    EXPECT(Heading::DOF == 1);
    EXPECT(Heading::DIM == 2);
    EXPECT(Heading::TYP == 3);

    Heading heading(0.4);
    Eigen::Matrix<double, 1, 1> delta;
    delta << 0.25;
    heading.boxplus(delta);
    EXPECT(near(heading.angle(), 0.65));

    Heading other(-0.2);
    Eigen::Matrix<double, 1, 1> difference;
    heading.boxminus(difference, other);
    EXPECT(near(difference[0], 0.85));

    Heading left(3.0);
    Heading right(-3.0);
    left.boxminus(difference, right);
    EXPECT(near(difference[0], 6.0 - 2.0 * mtk::pi));
}

void testS2KeepsLength()
{
    EXPECT(Direction::DOF == 2);
    EXPECT(Direction::DIM == 3);
    EXPECT(Direction::TYP == 1);

    Direction direction;
    EXPECT(near(direction[0], 0.0));
    EXPECT(near(direction[1], 0.0));
    EXPECT(near(direction[2], 1.0));

    mtk::S2<double, 1, 1, 1> along_x;
    mtk::S2<double, 1, 1, 2> along_y;
    EXPECT(near(along_x[0], 1.0));
    EXPECT(near(along_y[1], 1.0));

    Direction from_vector(3.0, 0.0, 0.0);
    EXPECT(near(from_vector.get_vect().norm(), 1.0));
    EXPECT(near(from_vector[0], 1.0));

    Eigen::Matrix<double, 2, 1> tilt;
    tilt << 0.2, -0.05;
    direction.boxplus(tilt);
    EXPECT(near(direction.get_vect().norm(), 1.0, 1e-12));

    Eigen::Matrix<double, 2, 1> recovered;
    direction.boxminus(recovered, Direction());
    EXPECT((recovered - tilt).norm() < 1e-9);

    Direction same;
    same.boxminus(recovered, Direction());
    EXPECT(recovered.norm() < 1e-12);

    Direction opposite(0.0, 0.0, -1.0);
    opposite.boxminus(recovered, Direction());
    EXPECT(near(recovered[0], 3.1415926));
    EXPECT(near(recovered[1], 0.0));

    Direction spun;
    Eigen::Matrix<double, 3, 1> rate;
    rate << 0.0, 0.3, 0.0;
    spun.oplus(rate);
    EXPECT(near(spun[0], std::sin(0.3)));
    EXPECT(near(spun[1], 0.0));
    EXPECT(near(spun[2], std::cos(0.3)));
    EXPECT(near(spun.get_vect().norm(), 1.0, 1e-12));

    Gravity gravity;
    EXPECT(near(gravity.length, 98090.0 / 10000.0));
    EXPECT(near(gravity.get_vect().norm(), gravity.length));
    EXPECT(near(gravity[0], gravity.length));
    EXPECT(near(gravity[1], 0.0));
    EXPECT(near(gravity[2], 0.0));
}

void testCompoundIndices()
{
    EXPECT(NavState::DOF == 8);
    EXPECT(NavState::DIM == 9);
    EXPECT(mtk::getStartIdx(&NavState::position) == 0);
    EXPECT(mtk::getStartIdx_(&NavState::position) == 0);
    EXPECT(mtk::getStartIdx(&NavState::gravity) == 3);
    EXPECT(mtk::getStartIdx_(&NavState::gravity) == 3);
    EXPECT(mtk::getDof(&NavState::gravity) == 2);
    EXPECT(mtk::getDim(&NavState::gravity) == 3);
    EXPECT(mtk::getStartIdx(&NavState::velocity) == 5);
    EXPECT(mtk::getStartIdx_(&NavState::velocity) == 6);

    NavState state;
    state.build_vect_state();
    state.build_SO3_state();
    state.build_S2_state();
    EXPECT(state.vect_state.size() == 2);
    EXPECT(state.SO3_state.empty());
    EXPECT(state.S2_state.size() == 1);
    EXPECT(state.vect_state[0].first.first == 0);
    EXPECT(state.vect_state[0].first.second == 0);
    EXPECT(state.vect_state[0].second == 3);
    EXPECT(state.vect_state[1].first.first == 5);
    EXPECT(state.vect_state[1].first.second == 6);
    EXPECT(state.vect_state[1].second == 3);
    EXPECT(state.S2_state[0].first == 3);
    EXPECT(state.S2_state[0].second == 3);

    Eigen::Matrix<double, NavState::DOF, 1> delta;
    delta.setZero();
    delta[0] = 1.5;
    state.boxplus(delta);
    EXPECT(near(state.position[0], 1.5));
    EXPECT(near(state.velocity.norm(), 0.0));
    EXPECT(near(state.gravity[2], 1.0));

    Eigen::Matrix<double, NavState::DOF, 1> difference;
    state.boxminus(difference, NavState());
    EXPECT(near(difference[0], 1.5));
    EXPECT(near(difference.tail<7>().norm(), 0.0));

    Eigen::Matrix<double, NavState::DIM, 1> rate;
    rate.setZero();
    rate[4] = 0.3;
    NavState spun;
    spun.oplus(rate);
    EXPECT(near(spun.position.norm(), 0.0));
    EXPECT(near(spun.velocity.norm(), 0.0));
    EXPECT(near(spun.gravity[0], std::sin(0.3)));
    EXPECT(near(spun.gravity[2], std::cos(0.3)));
}

void testSubvectorAndCovariance()
{
    Eigen::Matrix<double, NavState::DOF, 1> tangent;
    tangent << 1, 2, 3, 4, 5, 6, 7, 8;
    const auto velocity = mtk::subvector(tangent, &NavState::velocity);
    const auto gravity = mtk::subvector(tangent, &NavState::gravity);
    EXPECT(near(velocity[0], 6.0));
    EXPECT(near(velocity[2], 8.0));
    EXPECT(near(gravity[0], 4.0));
    EXPECT(near(gravity[1], 5.0));

    Eigen::Matrix<double, NavState::DIM, 1> embedded;
    embedded << 1, 2, 3, 4, 5, 6, 7, 8, 9;
    const auto embedded_velocity = mtk::subvector_(embedded, &NavState::velocity);
    const auto embedded_gravity = mtk::subvector_(embedded, &NavState::gravity);
    EXPECT(near(embedded_velocity[0], 7.0));
    EXPECT(near(embedded_velocity[2], 9.0));
    EXPECT(near(embedded_gravity[0], 4.0));
    EXPECT(near(embedded_gravity[2], 6.0));

    mtk::get_cov<NavState>::type covariance = mtk::get_cov<NavState>::type::Zero();
    mtk::setDiagonal(covariance, &NavState::gravity, 3.0);
    EXPECT(near(covariance(3, 3), 3.0));
    EXPECT(near(covariance(4, 4), 3.0));
    EXPECT(near(covariance(2, 2), 0.0));
    EXPECT(near(covariance(5, 5), 0.0));

    mtk::subblock(covariance, &NavState::velocity, &NavState::position).setOnes();
    EXPECT(near(covariance(5, 0), 1.0));
    EXPECT(near(covariance(7, 2), 1.0));
    EXPECT(near(covariance(4, 0), 0.0));
    EXPECT(covariance.rows() == NavState::DOF);
}

void testHatAndRightJacobian()
{
    Vec3 vector;
    vector << 1.0, 2.0, 3.0;
    const Eigen::Matrix3d skew = mtk::hat(vector);
    EXPECT((skew.transpose() + skew).norm() < 1e-12);
    EXPECT((skew * vector).norm() < 1e-12);

    Vec3 zero;
    zero.setZero();
    EXPECT((mtk::A_matrix(zero) - Eigen::Matrix3d::Identity()).norm() < 1e-12);

    Vec3 axis;
    axis << 0.2, -0.1, 0.05;
    EXPECT((mtk::A_matrix(axis) * axis - axis).norm() < 1e-10);
}

}  // namespace

int main()
{
    testVectIsAddition();
    testSo3RoundTrip();
    testSo2WrapsToPi();
    testS2KeepsLength();
    testCompoundIndices();
    testSubvectorAndCovariance();
    testHatAndRightJacobian();
    if (g_failures != 0)
    {
        std::cerr << g_failures << " manifold_toolkit test(s) failed\n";
        return 1;
    }
    std::cout << "manifold_toolkit tests passed\n";
    return 0;
}
