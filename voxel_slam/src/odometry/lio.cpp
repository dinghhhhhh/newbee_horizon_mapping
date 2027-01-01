#include "io/visual_publisher.hpp"
#include "mapping/motion_initializer.hpp"
#include "engine/voxel_slam_engine.hpp"

using namespace std;

bool VoxelSlamEngine::lioStateEstimation(PVecPtr pptr)
{
  ImuState x_prop = x_curr_;

  const int num_max_iter = 4;
  bool EKF_stop_flg = 0, flg_EKF_converged = 0;
  Eigen::Matrix<double, kDim, kDim> G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();
  int rematch_num = 0;
  int match_num = 0;

  int psize = pptr->size();
  vector<OctoTree *> octos;
  octos.resize(psize, nullptr);

  Eigen::Matrix3d nnt;
  Eigen::Matrix<double, kDim, kDim> cov_inv = x_curr_.cov.inverse();
  // 迭代最近点-平面匹配 + EKF 更新
  for (int iterCount = 0; iterCount < num_max_iter; iterCount++)
  {
    Eigen::Matrix<double, 6, 6> HTH;
    HTH.setZero();
    Eigen::Matrix<double, 6, 1> HTz;
    HTz.setZero();
    Eigen::Matrix3d rot_var = x_curr_.cov.block<3, 3>(0, 0);
    Eigen::Matrix3d tsl_var = x_curr_.cov.block<3, 3>(3, 3);
    match_num = 0;
    nnt.setZero();

    // 点到平面残差累积
    for (int i = 0; i < psize; i++)
    {
      PointVar & pv = pptr->at(i);
      Eigen::Matrix3d phat = hat(pv.pnt);
      Eigen::Matrix3d var_world =
        x_curr_.R * pv.var * x_curr_.R.transpose() + phat * rot_var * phat.transpose() + tsl_var;
      Eigen::Vector3d wld = x_curr_.R * pv.pnt + x_curr_.p;

      double sigma_d = 0;
      Plane * pla = nullptr;
      int flag = 0;
      if (octos[i] != nullptr && octos[i]->inside(wld))
      {
        double max_prob = 0;
        flag = octos[i]->match(wld, pla, max_prob, var_world, sigma_d, octos[i]);
      }
      else
      {
        flag = match(surf_map_, wld, pla, var_world, sigma_d, octos[i], params_.voxel_map);
      }

      if (flag)
      // if(pla != nullptr)
      {
        Plane & pp = *pla;
        double R_inv = 1.0 / (0.0005 + sigma_d);
        double resi = pp.normal.dot(wld - pp.center);

        Eigen::Matrix<double, 6, 1> jac;
        jac.head(3) = phat * x_curr_.R.transpose() * pp.normal;
        jac.tail(3) = pp.normal;
        HTH += R_inv * jac * jac.transpose();
        HTz -= R_inv * jac * resi;
        nnt += pp.normal * pp.normal.transpose();
        match_num++;
      }
    }

    // 卡尔曼增益与状态/协方差更新
    H_T_H.block<6, 6>(0, 0) = HTH;
    Eigen::Matrix<double, kDim, kDim> K_1 = (H_T_H + cov_inv).inverse();
    G.block<kDim, 6>(0, 0) = K_1.block<kDim, 6>(0, 0) * HTH;
    Eigen::Matrix<double, kDim, 1> vec = x_prop - x_curr_;
    Eigen::Matrix<double, kDim, 1> solution =
      K_1.block<kDim, 6>(0, 0) * HTz + vec - G.block<kDim, 6>(0, 0) * vec.block<6, 1>(0, 0);

    x_curr_ += solution;
    Eigen::Vector3d rot_add = solution.block<3, 1>(0, 0);
    Eigen::Vector3d tra_add = solution.block<3, 1>(3, 0);

    EKF_stop_flg = false;
    flg_EKF_converged = false;

    if ((rot_add.norm() * 57.3 < 0.01) && (tra_add.norm() * 100 < 0.015))
      flg_EKF_converged = true;

    if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == num_max_iter - 2)))
    {
      rematch_num++;
    }

    if (rematch_num >= 2 || (iterCount == num_max_iter - 1))
    {
      x_curr_.cov = (I_STATE - G) * x_curr_.cov;
      EKF_stop_flg = true;
    }

    if (EKF_stop_flg)
      break;
  }

  // 用法向分布特征值判断是否退化
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
  Eigen::Vector3d evalue = saes.eigenvalues();
  // printf("eva %d: %lf\n", match_num, evalue[0]);

  if (evalue[0] < 14)
    return false;
  else
    return true;
}

/** @brief KD-tree 版本的点到平面 LIO 估计（地图稀疏时先建树） */
void VoxelSlamEngine::lioStateEstimationKdtree(PVecPtr pptr)
{
  static pcl::KdTreeFLANN<PointType> kd_map;
  if (pl_tree_->size() < 100)
  {
    for (PointVar pv : *pptr)
    {
      PointType pp;
      pv.pnt = x_curr_.R * pv.pnt + x_curr_.p;
      pp.x = pv.pnt[0];
      pp.y = pv.pnt[1];
      pp.z = pv.pnt[2];
      pl_tree_->push_back(pp);
    }
    kd_map.setInputCloud(pl_tree_);
    return;
  }

  const int num_max_iter = 4;
  ImuState x_prop = x_curr_;
  int psize = pptr->size();
  bool EKF_stop_flg = 0, flg_EKF_converged = 0;
  Eigen::Matrix<double, kDim, kDim> G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();

  double max_dis = 2 * 2;
  vector<float> sqdis(kNmatch);
  vector<int> nearInd(kNmatch);
  PLV(3) vecs(kNmatch);
  int rematch_num = 0;
  Eigen::Matrix<double, kDim, kDim> cov_inv = x_curr_.cov.inverse();

  Eigen::Matrix<double, kNmatch, 1> b;
  b.setOnes();
  b *= -1.0f;

  vector<double> ds(psize, -1);
  PLV(3) directs(psize);
  bool refind = true;

  for (int iterCount = 0; iterCount < num_max_iter; iterCount++)
  {
    Eigen::Matrix<double, 6, 6> HTH;
    HTH.setZero();
    Eigen::Matrix<double, 6, 1> HTz;
    HTz.setZero();
    int valid = 0;
    for (int i = 0; i < psize; i++)
    {
      PointVar & pv = pptr->at(i);
      Eigen::Matrix3d phat = hat(pv.pnt);
      Eigen::Vector3d wld = x_curr_.R * pv.pnt + x_curr_.p;

      if (refind)
      {
        PointType apx;
        apx.x = wld[0];
        apx.y = wld[1];
        apx.z = wld[2];
        kd_map.nearestKSearch(apx, kNmatch, nearInd, sqdis);

        Eigen::Matrix<double, kNmatch, 3> A;
        for (int i = 0; i < kNmatch; i++)
        {
          PointType & pp = pl_tree_->points[nearInd[i]];
          A.row(i) << pp.x, pp.y, pp.z;
        }
        Eigen::Vector3d direct = A.colPivHouseholderQr().solve(b);
        bool check_flag = false;
        for (int i = 0; i < kNmatch; i++)
        {
          if (fabs(direct.dot(A.row(i)) + 1.0) > 0.1)
            check_flag = true;
        }

        if (check_flag)
        {
          ds[i] = -1;
          continue;
        }

        double d = 1.0 / direct.norm();
        // direct *= d;
        ds[i] = d;
        directs[i] = direct * d;
      }

      if (ds[i] >= 0)
      {
        double pd2 = directs[i].dot(wld) + ds[i];
        Eigen::Matrix<double, 6, 1> jac_s;
        jac_s.head(3) = phat * x_curr_.R.transpose() * directs[i];
        jac_s.tail(3) = directs[i];

        HTH += jac_s * jac_s.transpose();
        HTz += jac_s * (-pd2);
        valid++;
      }
    }

    H_T_H.block<6, 6>(0, 0) = HTH;
    Eigen::Matrix<double, kDim, kDim> K_1 = (H_T_H + cov_inv / 1000).inverse();
    G.block<kDim, 6>(0, 0) = K_1.block<kDim, 6>(0, 0) * HTH;
    Eigen::Matrix<double, kDim, 1> vec = x_prop - x_curr_;
    Eigen::Matrix<double, kDim, 1> solution =
      K_1.block<kDim, 6>(0, 0) * HTz + vec - G.block<kDim, 6>(0, 0) * vec.block<6, 1>(0, 0);

    x_curr_ += solution;
    Eigen::Vector3d rot_add = solution.block<3, 1>(0, 0);
    Eigen::Vector3d tra_add = solution.block<3, 1>(3, 0);

    refind = false;
    if ((rot_add.norm() * 57.3 < 0.01) && (tra_add.norm() * 100 < 0.015))
    {
      refind = true;
      flg_EKF_converged = true;
      rematch_num++;
    }

    if (iterCount == num_max_iter - 2 && !flg_EKF_converged)
    {
      refind = true;
    }

    if (rematch_num >= 2 || (iterCount == num_max_iter - 1))
    {
      x_curr_.cov = (I_STATE - G) * x_curr_.cov;
      EKF_stop_flg = true;
    }

    if (EKF_stop_flg)
      break;
  }

  double tt1 = nowSec();
  for (PointVar pv : *pptr)
  {
    pv.pnt = x_curr_.R * pv.pnt + x_curr_.p;
    PointType ap;
    ap.x = pv.pnt[0];
    ap.y = pv.pnt[1];
    ap.z = pv.pnt[2];
    pl_tree_->push_back(ap);
  }
  downSamplingVoxel(*pl_tree_, 0.5);
  kd_map.setInputCloud(pl_tree_);
  double tt2 = nowSec();
}

/** @brief 攒够窗口帧后调用 motionInit；成功返回 1，失败返回 -1 */
int VoxelSlamEngine::initialization(deque<ImuSamplePtr> & imus,
                                    Eigen::MatrixXd & hess,
                                    LidarFactor & voxhess,
                                    PLV(3) & pwld,
                                    pcl::PointCloud<PointType>::Ptr pcl_curr)
{
  static vector<pcl::PointCloud<PointType>::Ptr> pl_origs;
  static vector<double> beg_times;
  static vector<deque<ImuSamplePtr>> vec_imus;

  pcl::PointCloud<PointType>::Ptr orig(new pcl::PointCloud<PointType>(*pcl_curr));
  if (odom_ekf_.process(x_curr_, *pcl_curr, imus) == 0)
    return 0;

  if (win_count_ == 0)
    params_.imu_pre.scale_gravity = odom_ekf_.scale_gravity_;

  PVecPtr pptr(new PVec);
  double downkd = down_size_ >= 0.5 ? down_size_ : 0.5;
  downSamplingVoxel(*pcl_curr, downkd);
  varInit(extrin_para_, *pcl_curr, pptr, params_.lidar_noise.dept_err,
          params_.lidar_noise.beam_err);
  lioStateEstimationKdtree(pptr);

  pwld.clear();
  pvecUpdate(pptr, x_curr_, pwld);

  win_count_++;
  x_buf_.push_back(x_curr_);
  pvec_buf_.push_back(pptr);
  visual_->pubLocaltraj(pwld, 0, x_curr_, session_names_.size() - 1, pcl_path_);

  if (win_count_ > 1)
  {
    imu_pre_buf_.push_back(std::make_unique<ImuPreintegration>(
      x_buf_[win_count_ - 2].bg, x_buf_[win_count_ - 2].ba, &params_.imu_pre));
    imu_pre_buf_[win_count_ - 2]->pushImu(imus);
  }

  pcl::PointCloud<PointType> pl_mid = *orig;
  downSamplingClose(*orig, down_size_);
  if (orig->size() < 1000)
  {
    *orig = pl_mid;
    downSamplingClose(*orig, down_size_ / 2);
  }

  sort(orig->begin(), orig->end(),
       [](PointType & x, PointType & y)
       {
         return x.curvature < y.curvature;
       });

  pl_origs.push_back(orig);
  beg_times.push_back(odom_ekf_.pcl_beg_time_);
  vec_imus.push_back(imus);

  int is_success = 0;
  if (win_count_ >= win_size_)
  {
    is_success = initializer_->motionInit(
      pl_origs, vec_imus, beg_times, &hess, voxhess, x_buf_, surf_map_, surf_map_slide_, pvec_buf_,
      win_size_, sws_, x_curr_, imu_pre_buf_, extrin_para_, params_, point_notime_);

    if (is_success == 0)
      return -1;
    return 1;
  }
  return 0;
}

/** @brief 清空体素地图与窗口缓冲，重置 EKF，准备重新初始化 */
void VoxelSlamEngine::systemReset(deque<ImuSamplePtr> & imus)
{
  for (auto iter = surf_map_.begin(); iter != surf_map_.end(); iter++)
  {
    iter->second->clearSlwd(sws_[0]);
  }
  surf_map_.clear();
  surf_map_slide_.clear();

  x_curr_.setZero();
  x_curr_.p = Eigen::Vector3d(0, 0, 30);
  // 复位后必须重新走 IMU 冷启动，否则会沿用旧 init_flag_ 和上一帧时间
  odom_ekf_.reset();
  if (!imus.empty())
  {
    odom_ekf_.imuInit(imus);
    x_curr_.g = -odom_ekf_.mean_acc_ * params_.imu_pre.scale_gravity;
  }

  x_buf_.clear();
  pvec_buf_.clear();
  imu_pre_buf_.clear();
  if (pl_tree_)
  {
    pl_tree_->clear();
  }

  params_.mp.reset();
  win_base_ = 0;
  win_count_ = 0;
  pcl_path_.clear();
  pubPlFunc(pcl_path_, CloudId::Cmap);
  resetPath({});
  slamLogWarn("Reset");
}
