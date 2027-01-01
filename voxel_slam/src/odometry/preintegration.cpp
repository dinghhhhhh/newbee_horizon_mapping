#include "odometry/preintegration.hpp"

using namespace std;

ImuPreintegration::ImuPreintegration(const Eigen::Vector3d & bg1,
                                     const Eigen::Vector3d & ba1,
                                     ImuPreintegrationParams * imu_params)
{
  imu_params_ = imu_params;
  bg = bg1;
  ba = ba1;
  r_delta_.setIdentity();
  p_delta_.setZero();
  v_delta_.setZero();

  r_bg_.setZero();
  p_bg_.setZero();
  p_ba_.setZero();
  v_bg_.setZero();
  v_ba_.setZero();

  dtime_ = 0;

  dbg.setZero();
  dba.setZero();
  dbg_buf_.setZero();
  dba_buf_.setZero();

  cov.setZero();
}

void ImuPreintegration::pushImu(std::deque<ImuSamplePtr> & imus)
{
  imus_.insert(imus_.end(), imus.begin(), imus.end());
  Eigen::Vector3d cur_gyr, cur_acc;
  for (auto it_imu = imus.begin() + 1; it_imu != imus.end(); it_imu++)
  {
    ImuSample & imu1 = **(it_imu - 1);
    ImuSample & imu2 = **it_imu;

    double dt = imu2.t - imu1.t;

    cur_gyr << 0.5 * (imu1.gyr.x() + imu2.gyr.x()), 0.5 * (imu1.gyr.y() + imu2.gyr.y()),
      0.5 * (imu1.gyr.z() + imu2.gyr.z());
    cur_acc << 0.5 * (imu1.acc.x() + imu2.acc.x()), 0.5 * (imu1.acc.y() + imu2.acc.y()),
      0.5 * (imu1.acc.z() + imu2.acc.z());

    cur_gyr = cur_gyr - bg;
    cur_acc = cur_acc * imu_params_->scale_gravity - ba;

    addImu(cur_gyr, cur_acc, dt);
  }
}

void ImuPreintegration::addImu(Eigen::Vector3d & cur_gyr, Eigen::Vector3d & cur_acc, double dt)
{
  dtime_ += dt;
  Eigen::Matrix3d r_inc = expMap(cur_gyr, dt);
  Eigen::Matrix3d r_jr(jr(cur_gyr * dt));

  Eigen::Matrix3d r_dt = dt * r_delta_;
  Eigen::Matrix3d r_dt2_2 = 0.5 * dt * dt * r_delta_;

  Eigen::Matrix3d acc_skew;
  acc_skew << SKEW_SYM_MATRX(cur_acc);

  p_ba_ = p_ba_ + v_ba_ * dt - r_dt2_2;
  p_bg_ = p_bg_ + v_bg_ * dt - r_dt2_2 * acc_skew * r_bg_;
  v_ba_ = v_ba_ - r_dt;
  v_bg_ = v_bg_ - r_dt * acc_skew * r_bg_;
  r_bg_ = r_inc.transpose() * r_bg_ - r_jr * dt;

  Eigen::Matrix<double, 9, 9> a;
  Eigen::Matrix<double, 9, 6> b;
  a.setIdentity();
  b.setZero();

  a.block<3, 3>(0, 0) = r_inc.transpose();
  a.block<3, 3>(3, 0) = -r_dt2_2 * acc_skew;
  a.block<3, 3>(3, 6) = i33 * dt;
  a.block<3, 3>(6, 0) = -r_dt * acc_skew;

  b.block<3, 3>(0, 0) = r_jr * dt;
  b.block<3, 3>(3, 3) = r_dt2_2;
  b.block<3, 3>(6, 3) = r_dt;

  cov.block<9, 9>(0, 0) =
    a * cov.block<9, 9>(0, 0) * a.transpose() + b * imu_params_->noise_meas * b.transpose();
  cov.block<6, 6>(9, 9) += imu_params_->noise_walk * dt;

  p_delta_ += v_delta_ * dt + r_dt2_2 * cur_acc;
  v_delta_ += r_dt * cur_acc;
  r_delta_ = r_delta_ * r_inc;
}

double ImuPreintegration::giveEvaluate(ImuState & st1,
                                       ImuState & st2,
                                       Eigen::MatrixXd & jtj,
                                       Eigen::VectorXd & gg,
                                       bool jac_enable)
{
  Eigen::Matrix<double, kDim, kDim> joca, jocb;
  Eigen::Matrix<double, kDim, 1> rr;
  joca.setZero();
  jocb.setZero();
  rr.setZero();

  Eigen::Matrix3d r_correct = r_delta_ * expMap(r_bg_ * dbg);
  Eigen::Vector3d t_correct = p_delta_ + p_bg_ * dbg + p_ba_ * dba;
  Eigen::Vector3d v_correct = v_delta_ + v_bg_ * dbg + v_ba_ * dba;

  Eigen::Matrix3d res_r = r_correct.transpose() * st1.R.transpose() * st2.R;
  Eigen::Vector3d exp_v = st1.R.transpose() * (st2.v - st1.v - dtime_ * st1.g);
  Eigen::Vector3d res_v = exp_v - v_correct;
  Eigen::Vector3d exp_t =
    st1.R.transpose() * (st2.p - st1.p - st1.v * dtime_ - 0.5 * dtime_ * dtime_ * st1.g);
  Eigen::Vector3d res_t = exp_t - t_correct;

  Eigen::Vector3d res_bg = st2.bg - st1.bg;
  Eigen::Vector3d res_ba = st2.ba - st1.ba;

  double b_wei = 1;

  rr.block<3, 1>(0, 0) = logMap(res_r);
  rr.block<3, 1>(3, 0) = res_t;
  rr.block<3, 1>(6, 0) = res_v;
  rr.block<3, 1>(9, 0) = res_bg * b_wei;
  rr.block<3, 1>(12, 0) = res_ba * b_wei;

  Eigen::Matrix<double, 15, 15> cov_inv = cov.inverse();

  if (jac_enable)
  {
    Eigen::Matrix3d jr_inv = jrInv(res_r);
    joca.block<3, 3>(0, 0) = -jr_inv * st2.R.transpose() * st1.R;
    jocb.block<3, 3>(0, 0) = jr_inv;
    joca.block<3, 3>(0, 9) = -jr_inv * res_r.transpose() * jr(r_bg_ * dbg) * r_bg_;

    joca.block<3, 3>(3, 0) = hat(exp_t);
    joca.block<3, 3>(3, 3) = -st1.R.transpose();
    joca.block<3, 3>(3, 6) = -st1.R.transpose() * dtime_;
    joca.block<3, 3>(3, 9) = -p_bg_;
    joca.block<3, 3>(3, 12) = -p_ba_;
    jocb.block<3, 3>(3, 3) = st1.R.transpose();

    joca.block<3, 3>(6, 0) = hat(exp_v);
    joca.block<3, 3>(6, 6) = -st1.R.transpose();
    joca.block<3, 3>(6, 9) = -v_bg_;
    joca.block<3, 3>(6, 12) = -v_ba_;
    jocb.block<3, 3>(6, 6) = st1.R.transpose();

    joca.block<3, 3>(9, 9) = -i33 * b_wei;
    joca.block<3, 3>(12, 12) = -i33 * b_wei;
    jocb.block<3, 3>(9, 9) = i33 * b_wei;
    jocb.block<3, 3>(12, 12) = i33 * b_wei;

    Eigen::Matrix<double, kDim, 2 * kDim> joc;
    joc.block<kDim, kDim>(0, 0) = joca;
    joc.block<kDim, kDim>(0, kDim) = jocb;

    jtj = joc.transpose() * cov_inv * joc;
    gg = joc.transpose() * cov_inv * rr;
  }

  return rr.dot(cov_inv * rr);
}

double ImuPreintegration::giveEvaluateG(ImuState & st1,
                                        ImuState & st2,
                                        Eigen::MatrixXd & jtj,
                                        Eigen::VectorXd & gg,
                                        bool jac_enable)
{
  Eigen::Matrix<double, kDim, kDim> joca, jocb;
  Eigen::Matrix<double, kDim, 1> rr;
  joca.setZero();
  jocb.setZero();
  rr.setZero();
  Eigen::Matrix<double, kDim, 3> jocg;
  jocg.setZero();

  Eigen::Matrix3d r_correct = r_delta_ * expMap(r_bg_ * dbg);
  Eigen::Vector3d t_correct = p_delta_ + p_bg_ * dbg + p_ba_ * dba;
  Eigen::Vector3d v_correct = v_delta_ + v_bg_ * dbg + v_ba_ * dba;

  Eigen::Matrix3d res_r = r_correct.transpose() * st1.R.transpose() * st2.R;
  Eigen::Vector3d exp_v = st1.R.transpose() * (st2.v - st1.v - dtime_ * st1.g);
  Eigen::Vector3d res_v = exp_v - v_correct;
  Eigen::Vector3d exp_t =
    st1.R.transpose() * (st2.p - st1.p - st1.v * dtime_ - 0.5 * dtime_ * dtime_ * st1.g);
  Eigen::Vector3d res_t = exp_t - t_correct;

  Eigen::Vector3d res_bg = st2.bg - st1.bg;
  Eigen::Vector3d res_ba = st2.ba - st1.ba;

  double b_wei = 1;

  rr.block<3, 1>(0, 0) = logMap(res_r);
  rr.block<3, 1>(3, 0) = res_t;
  rr.block<3, 1>(6, 0) = res_v;
  rr.block<3, 1>(9, 0) = res_bg * b_wei;
  rr.block<3, 1>(12, 0) = res_ba * b_wei;

  Eigen::Matrix<double, 15, 15> cov_inv = cov.inverse();

  if (jac_enable)
  {
    Eigen::Matrix3d jr_inv = jrInv(res_r);
    joca.block<3, 3>(0, 0) = -jr_inv * st2.R.transpose() * st1.R;
    jocb.block<3, 3>(0, 0) = jr_inv;
    joca.block<3, 3>(0, 9) = -jr_inv * res_r.transpose() * jr(r_bg_ * dbg) * r_bg_;

    joca.block<3, 3>(3, 0) = hat(exp_t);
    joca.block<3, 3>(3, 3) = -st1.R.transpose();
    joca.block<3, 3>(3, 6) = -st1.R.transpose() * dtime_;
    joca.block<3, 3>(3, 9) = -p_bg_;
    joca.block<3, 3>(3, 12) = -p_ba_;
    jocb.block<3, 3>(3, 3) = st1.R.transpose();

    joca.block<3, 3>(6, 0) = hat(exp_v);
    joca.block<3, 3>(6, 6) = -st1.R.transpose();
    joca.block<3, 3>(6, 9) = -v_bg_;
    joca.block<3, 3>(6, 12) = -v_ba_;
    jocb.block<3, 3>(6, 6) = st1.R.transpose();

    joca.block<3, 3>(9, 9) = -i33 * b_wei;
    joca.block<3, 3>(12, 12) = -i33 * b_wei;
    jocb.block<3, 3>(9, 9) = i33 * b_wei;
    jocb.block<3, 3>(12, 12) = i33 * b_wei;

    jocg.block<3, 3>(3, 0) = st1.R.transpose() * (-0.5 * dtime_ * dtime_);
    jocg.block<3, 3>(6, 0) = st1.R.transpose() * (-dtime_);

    Eigen::Matrix<double, kDim, 2 * kDim + 3> joc;
    joc.block<kDim, kDim>(0, 0) = joca;
    joc.block<kDim, kDim>(0, kDim) = jocb;
    joc.block<kDim, 3>(0, 2 * kDim) = jocg;

    jtj = joc.transpose() * cov_inv * joc;
    gg = joc.transpose() * cov_inv * rr;
  }

  return rr.dot(cov_inv * rr);
}

void ImuPreintegration::updateState(const Eigen::Matrix<double, kDim, 1> & dxi)
{
  dbg_buf_ = dbg;
  dba_buf_ = dba;

  dbg += dxi.block<3, 1>(9, 0);
  dba += dxi.block<3, 1>(12, 0);
}

void ImuPreintegration::merge(ImuPreintegration & imu2)
{
  p_bg_ += v_bg_ * imu2.dtime_ + r_delta_ * (imu2.p_bg_ - hat(imu2.p_delta_) * r_bg_);
  p_ba_ += v_ba_ * imu2.dtime_ + r_delta_ * imu2.p_ba_;
  v_bg_ += r_delta_ * (imu2.v_bg_ - hat(imu2.v_delta_) * r_bg_);
  v_ba_ += r_delta_ * imu2.v_ba_;
  r_bg_ = imu2.r_delta_.transpose() * r_bg_ + imu2.r_bg_;

  Eigen::Matrix<double, kDim, kDim> ai, bi;
  ai.setIdentity();
  bi.setIdentity();
  ai.block<3, 3>(0, 0) = imu2.r_delta_.transpose();
  ai.block<3, 3>(3, 0) = -r_delta_ * hat(imu2.p_delta_);
  ai.block<3, 3>(3, 6) = i33 * imu2.dtime_;
  ai.block<3, 3>(6, 0) = -r_delta_ * hat(imu2.v_delta_);

  bi.block<3, 3>(3, 3) = r_delta_;
  bi.block<3, 3>(6, 6) = r_delta_;
  cov = ai * cov * ai.transpose() + bi * imu2.cov * bi.transpose();

  p_delta_ += v_delta_ * imu2.dtime_ + r_delta_ * imu2.p_delta_;
  v_delta_ += r_delta_ * imu2.v_delta_;
  r_delta_ = r_delta_ * imu2.r_delta_;

  dtime_ += imu2.dtime_;
}
