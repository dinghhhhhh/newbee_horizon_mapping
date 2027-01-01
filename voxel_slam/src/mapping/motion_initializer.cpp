#include "mapping/motion_initializer.hpp"

using namespace std;

void MotionInitializer::alignGravity(vector<ImuState> & xs)
{
  // 计算将估计重力旋到世界 Z 轴的旋转，并对整窗位姿统一施加
  if (xs.empty())
  {
    return;
  }

  Eigen::Vector3d g0 = xs[0].g;
  const double gnorm = g0.norm();
  if (gnorm < 1e-12)
  {
    return;
  }

  Eigen::Vector3d n0 = g0 / gnorm;
  Eigen::Vector3d n1(0, 0, 1);
  if (n0[2] < 0)
    n1[2] = -1;

  Eigen::Vector3d rotvec = n0.cross(n1);
  double rnorm = rotvec.norm();
  Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
  // 重力已平行于 Z 轴时叉积为 0，不能再归一化旋转轴
  if (rnorm >= 1e-8)
  {
    rotvec = rotvec / rnorm;
    Eigen::AngleAxisd angaxis(asin(rnorm), rotvec);
    rot = angaxis.matrix();
    g0 = rot * g0;
  }
  else
  {
    g0 = n1 * gnorm;
  }

  Eigen::Vector3d p0 = xs[0].p;
  for (int i = 0; i < xs.size(); i++)
  {
    xs[i].p = rot * (xs[i].p - p0) + p0;
    xs[i].R = rot * xs[i].R;
    xs[i].v = rot * xs[i].v;
    xs[i].g = g0;
  }
}

void MotionInitializer::motionBlur(pcl::PointCloud<PointType> & pl,
                                   PVec & pvec,
                                   ImuState xc,
                                   ImuState xl,
                                   deque<ImuSamplePtr> & imus,
                                   double pcl_beg_time_,
                                   ImuState & extrin_para_,
                                   double scale_gravity,
                                   int point_notime)
{
  xc.bg = xl.bg;
  xc.ba = xl.ba;
  Eigen::Vector3d acc_imu, angvel_avr, acc_avr, vel_imu(xc.v), pos_imu(xc.p);
  Eigen::Matrix3d R_imu(xc.R);
  vector<ImuState> imu_poses_;

  // Step1: 自帧尾向帧头反向积分 IMU，得到各时刻位姿
  for (auto it_imu = imus.end() - 1; it_imu != imus.begin(); it_imu--)
  {
    ImuSample & head = **(it_imu - 1);
    ImuSample & tail = **(it_imu);

    angvel_avr << 0.5 * (head.gyr.x() + tail.gyr.x()), 0.5 * (head.gyr.y() + tail.gyr.y()),
      0.5 * (head.gyr.z() + tail.gyr.z());
    acc_avr << 0.5 * (head.acc.x() + tail.acc.x()), 0.5 * (head.acc.y() + tail.acc.y()),
      0.5 * (head.acc.z() + tail.acc.z());

    angvel_avr -= xc.bg;
    acc_avr = acc_avr * scale_gravity - xc.ba;

    double dt = head.t - tail.t;
    Eigen::Matrix3d acc_avr_skew = hat(acc_avr);
    Eigen::Matrix3d Exp_f = expMap(angvel_avr, dt);

    acc_imu = R_imu * acc_avr + xc.g;
    pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
    vel_imu = vel_imu + acc_imu * dt;
    R_imu = R_imu * Exp_f;

    double offt = head.t - pcl_beg_time_;
    imu_poses_.emplace_back(offt, R_imu, pos_imu, vel_imu, angvel_avr, acc_imu);
  }

  PointVar pv;
  pv.var.setIdentity();
  // 无时间戳点云：仅做外参变换，不做去畸变
  if (point_notime)
  {
    for (PointType & ap : pl.points)
    {
      pv.pnt << ap.x, ap.y, ap.z;
      pv.pnt = extrin_para_.R * pv.pnt + extrin_para_.p;
      pvec.push_back(pv);
    }
    return;
  }
  // Step2: 按点时间插值 IMU 位姿，将点补偿到帧尾坐标系
  auto it_pcl = pl.end() - 1;
  // for(auto it_kp=imu_poses_.end(); it_kp!=imu_poses_.begin(); it_kp--)
  for (auto it_kp = imu_poses_.begin(); it_kp != imu_poses_.end(); it_kp++)
  {
    // ImuState &head = *(it_kp - 1);
    ImuState & head = *it_kp;
    R_imu = head.R;
    acc_imu = head.ba;
    vel_imu = head.v;
    pos_imu = head.p;
    angvel_avr = head.bg;

    for (; it_pcl->curvature > head.t; it_pcl--)
    {
      double dt = it_pcl->curvature - head.t;
      Eigen::Matrix3d R_i = R_imu * expMap(angvel_avr, dt);
      Eigen::Vector3d T_ei = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - xc.p;

      Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
      Eigen::Vector3d P_compensate =
        xc.R.transpose() * (R_i * (extrin_para_.R * P_i + extrin_para_.p) + T_ei);

      pv.pnt = P_compensate;
      pvec.push_back(pv);
      if (it_pcl == pl.begin())
        break;
    }
  }
}

int MotionInitializer::motionInit(vector<pcl::PointCloud<PointType>::Ptr> & pl_origs,
                                  vector<deque<ImuSamplePtr>> & vec_imus,
                                  vector<double> & beg_times,
                                  Eigen::MatrixXd * hess,
                                  LidarFactor & voxhess,
                                  vector<ImuState> & x_buf_,
                                  OctoTreeMap & surf_map_,
                                  OctoTreeView & surf_map_slide_,
                                  vector<PVecPtr> & pvec_buf_,
                                  int win_size_,
                                  vector<vector<SlideWindow *>> & sws,
                                  ImuState & x_curr_,
                                  deque<unique_ptr<ImuPreintegration>> & imu_pre_buf_,
                                  ImuState & extrin_para_,
                                  SlamParams & params,
                                  int point_notime)
{
  PLV(3) pwld;
  double last_g_norm = x_buf_[0].g.norm();
  int converge_flag = 0;

  double min_eigen_value_orig = params.voxel_map.min_eigen_value;
  vector<double> eigen_value_array_orig = params.voxel_map.plane_eigen_value_thre;

  // 冷启动阶段放宽平面阈值，收敛后再恢复正式阈值
  params.voxel_map.min_eigen_value = 0.02;
  for (double & iter : params.voxel_map.plane_eigen_value_thre)
    iter = 1.0 / 4;

  double t0 = nowSec();
  double converge_thre = 0.05;
  int converge_times = 0;
  bool is_degrade = true;
  Eigen::Vector3d eigvalue;
  eigvalue.setZero();
  for (int iterCnt = 0; iterCnt < 10; iterCnt++)
  {
    if (converge_flag == 1)
    {
      params.voxel_map.min_eigen_value = min_eigen_value_orig;
      params.voxel_map.plane_eigen_value_thre = eigen_value_array_orig;
    }

    // 每轮重建体素地图，避免上一轮平面约束污染
    for (auto iter = surf_map_.begin(); iter != surf_map_.end(); ++iter)
    {
      iter->second->clearSlwd(sws[0]);
    }
    surf_map_.clear();
    surf_map_slide_.clear();

    // 去畸变 → 投影到世界系 → 切体素
    for (int i = 0; i < win_size_; i++)
    {
      pwld.clear();
      pvec_buf_[i]->clear();
      int l = i == 0 ? i : i - 1;
      motionBlur(*pl_origs[i], *pvec_buf_[i], x_buf_[i], x_buf_[l], vec_imus[i], beg_times[i],
                 extrin_para_, params.imu_pre.scale_gravity, point_notime);

      if (converge_flag == 1)
      {
        for (PointVar & pv : *pvec_buf_[i])
          calcBodyVar(pv.pnt, params.lidar_noise.dept_err, params.lidar_noise.beam_err, pv.var);
        pvecUpdate(pvec_buf_[i], x_buf_[i], pwld);
      }
      else
      {
        for (PointVar & pv : *pvec_buf_[i])
          pwld.push_back(x_buf_[i].R * pv.pnt + x_buf_[i].p);
      }

      cutVoxel(surf_map_, pvec_buf_[i], i, surf_map_slide_, win_size_, pwld, sws[0],
               &params.voxel_map, params.mp.data());
    }

    // LidarFactor voxhess(win_size_);
    // 平面再切分并组装激光因子，联合重力做阻尼 BA
    voxhess.clear();
    voxhess.win_size_ = win_size_;
    for (auto iter = surf_map_.begin(); iter != surf_map_.end(); ++iter)
    {
      iter->second->recut(win_size_, x_buf_, sws[0]);
      iter->second->trasOpt(voxhess);
    }

    if (voxhess.plvec_voxels_.size() < 10)
      break;
    LidarInertialGravityBaOptimizer opt_lsv;
    opt_lsv.imu_coef_ = params.imu_coef;
    vector<double> resis;
    opt_lsv.dampingIter(x_buf_, voxhess, imu_pre_buf_, resis, hess, 3);
    Eigen::Matrix3d nnt;
    nnt.setZero();

    printf("%d: %lf %lf %lf: %lf %lf\n", iterCnt, x_buf_[0].g[0], x_buf_[0].g[1], x_buf_[0].g[2],
           x_buf_[0].g.norm(), fabs(resis[0] - resis[1]) / resis[0]);

    imu_pre_buf_.clear();

    for (int i = 1; i < win_size_; i++)
    {
      imu_pre_buf_.push_back(
        std::make_unique<ImuPreintegration>(x_buf_[i - 1].bg, x_buf_[i - 1].ba, &params.imu_pre));
      imu_pre_buf_.back()->pushImu(vec_imus[i]);
    }

    if (fabs(resis[0] - resis[1]) / resis[0] < converge_thre && iterCnt >= 2)
    {
      for (Eigen::Matrix3d & iter : voxhess.eig_vectors_)
      {
        Eigen::Vector3d v3 = iter.col(0);
        nnt += v3 * v3.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
      eigvalue = saes.eigenvalues();
      is_degrade = eigvalue[0] < 15 ? true : false;

      converge_thre = 0.01;
      if (converge_flag == 0)
      {
        alignGravity(x_buf_);
        converge_flag = 1;
        continue;
      }
      else
        break;
    }
  }

  x_curr_ = x_buf_[win_size_ - 1];
  double gnm = x_curr_.g.norm();
  if (is_degrade || gnm < 9.6 || gnm > 10.0)
  {
    converge_flag = 0;
  }
  if (converge_flag == 0)
  {
    for (auto iter = surf_map_.begin(); iter != surf_map_.end(); ++iter)
    {
      iter->second->clearSlwd(sws[0]);
    }
    surf_map_.clear();
    surf_map_slide_.clear();
  }

  printf("mn: %lf %lf %lf\n", eigvalue[0], eigvalue[1], eigvalue[2]);
  Eigen::Vector3d angv = vec_imus[0][0]->gyr;
  Eigen::Vector3d acc = vec_imus[0][0]->acc;
  acc *= 9.8;

  pl_origs.clear();
  vec_imus.clear();
  beg_times.clear();
  double t1 = nowSec();
  printf("init time: %lf\n", t1 - t0);

  // alignGravity(x_buf_);
  pcl::PointCloud<PointType> pcl_send;
  PointType pt;
  for (int i = 0; i < win_size_; i++)
    for (PointVar & pv : *pvec_buf_[i])
    {
      Eigen::Vector3d vv = x_buf_[i].R * pv.pnt + x_buf_[i].p;
      pt.x = vv[0];
      pt.y = vv[1];
      pt.z = vv[2];
      pcl_send.push_back(pt);
    }
  pubPlFunc(pcl_send, CloudId::Init);

  return converge_flag;
}
