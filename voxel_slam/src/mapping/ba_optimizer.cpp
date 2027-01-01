#include "mapping/ba_optimizer.hpp"
#include "common/slam_runtime.hpp"

using namespace std;

double LidarBaOptimizer::divideThread(vector<ImuState> & x_stats,
                                      LidarFactor & voxhess,
                                      Eigen::MatrixXd & Hess,
                                      Eigen::VectorXd & JacT)
{
  // int thd_num_ = 4;
  double residual = 0;
  Hess.setZero();
  JacT.setZero();
  PLM(-1) hessians(thd_num_);
  PLV(-1) jacobins(thd_num_);

  for (int i = 0; i < thd_num_; i++)
  {
    hessians[i].resize(jac_leng_, jac_leng_);
    jacobins[i].resize(jac_leng_);
  }

  int tthd_num = thd_num_;
  vector<double> resis(tthd_num, 0);
  int g_size = voxhess.plvec_voxels_.size();
  if (g_size < tthd_num)
    tthd_num = 1;

  vector<thread> mthreads(tthd_num);
  double part = 1.0 * g_size / tthd_num;
  // for(int i=0; i<tthd_num; i++)
  for (int i = 1; i < tthd_num; i++)
    mthreads[i] = thread(&LidarFactor::accEvaluate2, &voxhess, x_stats, part * i, part * (i + 1),
                         ref(hessians[i]), ref(jacobins[i]), ref(resis[i]));

  for (int i = 0; i < tthd_num; i++)
  {
    if (i != 0)
      mthreads[i].join();
    else
      voxhess.accEvaluate2(x_stats, 0, part, hessians[0], jacobins[0], resis[0]);
    Hess += hessians[i];
    JacT += jacobins[i];
    residual += resis[i];
  }

  return residual;
}

double LidarBaOptimizer::onlyResidual(vector<ImuState> & x_stats, LidarFactor & voxhess)
{
  double residual1 = 0;
  // voxhess.evaluateOnlyResidual(x_stats, 0, voxhess.plvec_voxels_.size(), residual1);

  // int thd_num_ = 2;
  int thd_num = thd_num_;
  int g_size = voxhess.plvec_voxels_.size();
  if (g_size <= 0)
  {
    return 0;
  }
  if (g_size < thd_num)
  {
    thd_num = 1;
  }
  vector<double> residuals(thd_num, 0);
  vector<thread> mthreads(thd_num);
  double part = 1.0 * g_size / thd_num;
  for (int i = 1; i < thd_num; i++)
    mthreads[i] = thread(&LidarFactor::evaluateOnlyResidual, &voxhess, x_stats, part * i,
                         part * (i + 1), ref(residuals[i]));

  for (int i = 0; i < thd_num; i++)
  {
    if (i != 0)
      mthreads[i].join();
    else
      voxhess.evaluateOnlyResidual(x_stats, part * i, part * (i + 1), residuals[i]);
    residual1 += residuals[i];
  }

  return residual1;
}

bool LidarBaOptimizer::dampingIter(vector<ImuState> & x_stats,
                                   LidarFactor & voxhess,
                                   Eigen::MatrixXd * hess,
                                   vector<double> & resis,
                                   int max_iter,
                                   bool is_display)
{
  win_size_ = voxhess.win_size_;
  jac_leng_ = win_size_ * 6;

  // LM 阻尼参数
  double u = 0.01, v = 2;
  Eigen::MatrixXd D(jac_leng_, jac_leng_), Hess(jac_leng_, jac_leng_);
  Eigen::VectorXd JacT(jac_leng_), dxi(jac_leng_);
  hess->resize(jac_leng_, jac_leng_);

  D.setIdentity();
  double residual1, residual2, q;
  bool is_calc_hess = true;
  vector<ImuState> x_stats_temp = x_stats;

  bool is_converge = true;

  // double tt1 = nowSec();
  // for(int i=0; i<10; i++)
  for (int i = 0; i < max_iter; i++)
  {
    if (is_calc_hess)
    {
      residual1 = divideThread(x_stats, voxhess, Hess, JacT);
      *hess = Hess;
    }

    if (i == 0)
      resis.push_back(residual1);

    // 固定窗口首帧位姿：对应 6 维块置单位阵，雅可比清零
    Hess.topRows(6).setZero();
    Hess.leftCols(6).setZero();
    Hess.block<6, 6>(0, 0).setIdentity();
    JacT.head(6).setZero();

    D.diagonal() = Hess.diagonal();
    dxi = (Hess + u * D).ldlt().solve(-JacT);

    for (int j = 0; j < win_size_; j++)
    {
      x_stats_temp[j].R = x_stats[j].R * expMap(dxi.block<3, 1>(6 * j, 0));
      x_stats_temp[j].p = x_stats[j].p + dxi.block<3, 1>(6 * j + 3, 0);
    }
    double q1 = 0.5 * dxi.dot(u * D * dxi - JacT);

    residual2 = onlyResidual(x_stats_temp, voxhess);

    q = (residual1 - residual2);
    if (is_display)
      printf("iter%d: (%lf %lf) u: %lf v: %.1lf q: %.2lf %lf %lf\n", i, residual1, residual2, u, v,
             q / q1, q1, q);

    if (q > 0)
    {
      x_stats = x_stats_temp;
      double one_three = 1.0 / 3;

      q = q / q1;
      v = 2;
      q = 1 - pow(2 * q - 1, 3);
      u *= (q < one_three ? one_three : q);
      is_calc_hess = true;
    }
    else
    {
      u = u * v;
      v = 2 * v;
      is_calc_hess = false;
      is_converge = false;
    }

    if (fabs((residual1 - residual2) / residual1) < 1e-6)
      break;
  }
  resis.push_back(residual2);
  return is_converge;
}

void LidarInertialBaOptimizer::hessPlus(Eigen::MatrixXd & Hess,
                                        Eigen::VectorXd & JacT,
                                        Eigen::MatrixXd & hs,
                                        Eigen::VectorXd & js)
{
  for (int i = 0; i < win_size_; i++)
  {
    JacT.block<kDvel, 1>(i * kDim, 0) += js.block<kDvel, 1>(i * kDvel, 0);
    for (int j = 0; j < win_size_; j++)
      Hess.block<kDvel, kDvel>(i * kDim, j * kDim) += hs.block<kDvel, kDvel>(i * kDvel, j * kDvel);
  }
}

double LidarInertialBaOptimizer::divideThread(vector<ImuState> & x_stats,
                                              LidarFactor & voxhess,
                                              deque<unique_ptr<ImuPreintegration>> & imus_factor,
                                              Eigen::MatrixXd & Hess,
                                              Eigen::VectorXd & JacT)
{
  int thd_num_ = 5;
  double residual = 0;
  Hess.setZero();
  JacT.setZero();
  PLM(-1) hessians(thd_num_);
  PLV(-1) jacobins(thd_num_);
  vector<double> resis(thd_num_, 0);

  for (int i = 0; i < thd_num_; i++)
  {
    hessians[i].resize(jac_leng_, jac_leng_);
    jacobins[i].resize(jac_leng_);
  }

  int tthd_num = thd_num_;
  int g_size = voxhess.plvec_voxels_.size();
  if (g_size < tthd_num)
    tthd_num = 1;
  double part = 1.0 * g_size / tthd_num;

  vector<thread> mthreads(tthd_num);
  // for(int i=0; i<tthd_num; i++)
  for (int i = 1; i < tthd_num; i++)
    mthreads[i] = thread(&LidarFactor::accEvaluate2, &voxhess, x_stats, part * i, part * (i + 1),
                         ref(hessians[i]), ref(jacobins[i]), ref(resis[i]));

  Eigen::MatrixXd jtj(2 * kDim, 2 * kDim);
  Eigen::VectorXd gg(2 * kDim);

  // 相邻帧 IMU 预积分因子先写入，再按 imu_coef_ 加权
  for (int i = 0; i < win_size_ - 1; i++)
  {
    jtj.setZero();
    gg.setZero();
    residual += imus_factor[i]->giveEvaluate(x_stats[i], x_stats[i + 1], jtj, gg, true);
    Hess.block<kDim * 2, kDim * 2>(i * kDim, i * kDim) += jtj;
    JacT.block<kDim * 2, 1>(i * kDim, 0) += gg;
  }

  Eigen::Matrix<double, kDim, kDim> joc;
  Eigen::Matrix<double, kDim, 1> rr;
  joc.setIdentity();
  rr.setZero();

  Hess *= imu_coef_;
  JacT *= imu_coef_;
  residual *= (imu_coef_ * 0.5);

  // printf("resi: %lf\n", residual);

  for (int i = 0; i < tthd_num; i++)
  {
    // mthreads[i].join();
    if (i != 0)
      mthreads[i].join();
    else
      voxhess.accEvaluate2(x_stats, 0, part, hessians[0], jacobins[0], resis[0]);
    hessPlus(Hess, JacT, hessians[i], jacobins[i]);
    residual += resis[i];
  }

  return residual;
}

double LidarInertialBaOptimizer::onlyResidual(vector<ImuState> & x_stats,
                                              LidarFactor & voxhess,
                                              deque<unique_ptr<ImuPreintegration>> & imus_factor)
{
  double residual1 = 0, residual2 = 0;
  Eigen::MatrixXd jtj(2 * kDim, 2 * kDim);
  Eigen::VectorXd gg(2 * kDim);

  int thd_num_ = 5;
  vector<double> residuals(thd_num_, 0);
  int g_size = voxhess.plvec_voxels_.size();
  if (g_size < thd_num_)
  {
    // printf("Too Less Voxel"); exit(0);
    thd_num_ = 1;
  }
  vector<thread> mthreads(thd_num_);
  double part = 1.0 * g_size / thd_num_;
  for (int i = 1; i < thd_num_; i++)
    mthreads[i] = thread(&LidarFactor::evaluateOnlyResidual, &voxhess, x_stats, part * i,
                         part * (i + 1), ref(residuals[i]));

  for (int i = 0; i < win_size_ - 1; i++)
    residual1 += imus_factor[i]->giveEvaluate(x_stats[i], x_stats[i + 1], jtj, gg, false);
  residual1 *= (imu_coef_ * 0.5);

  for (int i = 0; i < thd_num_; i++)
  {
    if (i != 0)
    {
      mthreads[i].join();
    }
    else
      voxhess.evaluateOnlyResidual(x_stats, part * i, part * (i + 1), residuals[i]);
    residual2 += residuals[i];
  }

  return (residual1 + residual2);
}

void LidarInertialBaOptimizer::dampingIter(vector<ImuState> & x_stats,
                                           LidarFactor & voxhess,
                                           deque<unique_ptr<ImuPreintegration>> & imus_factor,
                                           Eigen::MatrixXd * hess)
{
  win_size_ = voxhess.win_size_;
  jac_leng_ = win_size_ * 6;
  imu_leng_ = win_size_ * kDim;
  double u = 0.01, v = 2;
  Eigen::MatrixXd D(imu_leng_, imu_leng_), Hess(imu_leng_, imu_leng_);
  Eigen::VectorXd JacT(imu_leng_), dxi(imu_leng_);
  hess->resize(imu_leng_, imu_leng_);

  D.setIdentity();
  double residual1, residual2, q;
  bool is_calc_hess = true;
  vector<ImuState> x_stats_temp = x_stats;

  double hesstime = 0;
  double resitime = 0;

  // for(int i=0; i<10; i++)
  for (int i = 0; i < 3; i++)
  {
    if (is_calc_hess)
    {
      double tm = nowSec();
      residual1 = divideThread(x_stats, voxhess, imus_factor, Hess, JacT);
      hesstime += nowSec() - tm;
      *hess = Hess;
    }

    Hess.topRows(kDim).setZero();
    Hess.leftCols(kDim).setZero();
    Hess.block<kDim, kDim>(0, 0).setIdentity();
    JacT.head(kDim).setZero();

    D.diagonal() = Hess.diagonal();
    dxi = (Hess + u * D).ldlt().solve(-JacT);

    for (int j = 0; j < win_size_; j++)
    {
      x_stats_temp[j].R = x_stats[j].R * expMap(dxi.block<3, 1>(kDim * j, 0));
      x_stats_temp[j].p = x_stats[j].p + dxi.block<3, 1>(kDim * j + 3, 0);
      x_stats_temp[j].v = x_stats[j].v + dxi.block<3, 1>(kDim * j + 6, 0);
      x_stats_temp[j].bg = x_stats[j].bg + dxi.block<3, 1>(kDim * j + 9, 0);
      x_stats_temp[j].ba = x_stats[j].ba + dxi.block<3, 1>(kDim * j + 12, 0);
    }

    for (int j = 0; j < win_size_ - 1; j++)
      imus_factor[j]->updateState(dxi.block<kDim, 1>(kDim * j, 0));

    double q1 = 0.5 * dxi.dot(u * D * dxi - JacT);

    double tl1 = nowSec();
    residual2 = onlyResidual(x_stats_temp, voxhess, imus_factor);
    double tl2 = nowSec();
    // printf("onlyresi: %lf\n", tl2-tl1);
    resitime += tl2 - tl1;

    q = (residual1 - residual2);
    // printf("iter%d: (%lf %lf) u: %lf v: %.1lf q: %.2lf %lf %lf\n", i, residual1, residual2, u, v, q/q1, q1, q);

    if (q > 0)
    {
      x_stats = x_stats_temp;
      double one_three = 1.0 / 3;

      q = q / q1;
      v = 2;
      q = 1 - pow(2 * q - 1, 3);
      u *= (q < one_three ? one_three : q);
      is_calc_hess = true;
    }
    else
    {
      u = u * v;
      v = 2 * v;
      is_calc_hess = false;

      for (int j = 0; j < win_size_ - 1; j++)
      {
        imus_factor[j]->dbg = imus_factor[j]->dbg_buf_;
        imus_factor[j]->dba = imus_factor[j]->dba_buf_;
      }
    }

    if (fabs((residual1 - residual2) / residual1) < 1e-6)
      break;
  }

  // printf("ba: %lf %lf %zu\n", hesstime, resitime, voxhess.plvec_voxels_.size());
}
