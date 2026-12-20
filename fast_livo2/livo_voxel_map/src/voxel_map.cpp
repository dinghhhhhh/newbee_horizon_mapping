/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_voxel_map/voxel_map.h>

// 体素平面地图。根节点按世界坐标哈希，节点内 PCA 拟合平面，LIO 用点到面残差做迭代更新。

// 迭代误差状态更新。每轮用当前位姿把点变到世界系，匹配平面，只更新姿态和位置（雅可比 6 列）。
// 协方差在最后一轮写成 (I - G) P。
void VoxelMapManager::stateEstimation(FilterState & state_propagat_)
{
  cross_mat_list_.clear();
  cross_mat_list_.reserve(feats_down_size_);
  body_cov_list_.clear();
  body_cov_list_.reserve(feats_down_size_);

  // build_residual_time = 0.0;
  // ekf_time = 0.0;
  // double t0 = omp_get_wtime();

  for (size_t i = 0; i < feats_down_body_->size(); i++)
  {
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    if (point_this[2] == 0) { point_this[2] = 0.001; }
    M3D var;
    calc_body_cov(point_this, config_setting_.dept_err, config_setting_.beam_err, var);
    body_cov_list_.push_back(var);
    point_this = ext_r_ * point_this + ext_t_;
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    cross_mat_list_.push_back(point_crossmat);
  }

  vector<CovariancePoint>().swap(pv_list_);
  pv_list_.resize(feats_down_size_);

  int rematch_num = 0;
  MD(DIM_STATE, DIM_STATE) g, h_t_h_, i_state;
  g.setZero();
  h_t_h_.setZero();
  i_state.setIdentity();

  bool flg_ekf_inited, flg_ekf_converged, ekf_stop_flg = 0;
  for (int iter_count = 0; iter_count < config_setting_.max_iterations; iter_count++)
  {
    double total_residual = 0.0;
    pcl::PointCloud<pcl::PointXYZI>::Ptr world_lidar(new pcl::PointCloud<pcl::PointXYZI>);
    transformLidar(state_.rot_end, state_.pos_end, feats_down_body_, world_lidar);
    M3D rot_var = state_.cov.block<3, 3>(0, 0);
    M3D t_var = state_.cov.block<3, 3>(3, 3);
    for (size_t i = 0; i < feats_down_body_->size(); i++)
    {
      CovariancePoint &pv = pv_list_[i];
      pv.point_b << feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z;
      pv.point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;

      M3D cov = body_cov_list_[i];
      M3D point_crossmat = cross_mat_list_[i];
      cov = state_.rot_end * cov * state_.rot_end.transpose() + (-point_crossmat) * rot_var * (-point_crossmat.transpose()) + t_var;
      pv.var = cov;
      pv.body_var = body_cov_list_[i];
    }
    ptpl_list_.clear();

    // double t1 = omp_get_wtime();

    buildResidualListOmp(pv_list_, ptpl_list_);

    // build_residual_time += omp_get_wtime() - t1;

    for (int i = 0; i < ptpl_list_.size(); i++)
    {
      total_residual += fabs(ptpl_list_[i].dis_to_plane);
    }
    effct_feat_num_ = ptpl_list_.size();
    cout << "[ LIO ] Raw feature num: " << feats_undistort_->size() << ", downsampled feature num:" << feats_down_size_ 
         << " effective feature num: " << effct_feat_num_ << " average residual: " << total_residual / effct_feat_num_ << endl;

    // 构造测量雅可比 H 和测量方差。LIO 只更新姿态和位置，H 是 N×6。
    MatrixXd hsub(effct_feat_num_, 6);
    MatrixXd hsub_t_r_inv(6, effct_feat_num_);
    VectorXd R_inv(effct_feat_num_);
    VectorXd meas_vec(effct_feat_num_);
    meas_vec.setZero();
    for (int i = 0; i < effct_feat_num_; i++)
    {
      auto &ptpl = ptpl_list_[i];
      V3D point_this(ptpl.point_b);
      point_this = ext_r_ * point_this + ext_t_;
      V3D point_body(ptpl.point_b);
      M3D point_crossmat;
      point_crossmat << SKEW_SYM_MATRX(point_this);

      // 用传播位姿把点变到世界系，再算点到面距离对平面参数 [n, q] 的雅可比。
      V3D point_world = state_propagat_.rot_end * point_this + state_propagat_.pos_end;
      Eigen::Matrix<double, 1, 6> j_nq;
      j_nq.block<1, 3>(0, 0) = point_world - ptpl_list_[i].center;
      j_nq.block<1, 3>(0, 3) = -ptpl_list_[i].normal;

      M3D var;
      // V3D normal_b = state_.rot_end.inverse() * ptpl_list_[i].normal;
      // V3D point_b = ptpl_list_[i].point_b_;
      // double cos_theta = fabs(normal_b.dot(point_b) / point_b.norm());
      // ptpl_list_[i].body_cov_ = ptpl_list_[i].body_cov_ * (1.0 / cos_theta) * (1.0 / cos_theta);

      // 世界系点协方差（旧写法，含姿态和位置不确定度）
      // var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot_end * extR_).transpose() +
      //       state_propagat.cov_.block<3, 3>(3, 3) + (-point_crossmat) * state_propagat_.cov_.block<3, 3>(0, 0) * (-point_crossmat).transpose();

      // 世界系点协方差（另一种符号约定）
      // var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot_end * extR_).transpose() +
      //       state_propagat.cov_.block<3, 3>(3, 3) - point_crossmat * state_propagat_.cov_.block<3, 3>(0, 0) * point_crossmat;

      // 当前实现只用雷达系测量噪声转到世界系，状态不确定度已进入平面匹配门限。
      var = state_propagat_.rot_end * ext_r_ * ptpl_list_[i].body_cov * (state_propagat_.rot_end * ext_r_).transpose();

      double sigma_l = j_nq * ptpl_list_[i].plane_var * j_nq.transpose();

      // 测量方差 = 平面不确定度 + 点不确定度在法向上的投影。
      R_inv(i) = 1.0 / (0.001 + sigma_l + ptpl_list_[i].normal.transpose() * var * ptpl_list_[i].normal);
      // R_inv(i) = 1.0 / (sigma_l + ptpl_list_[i].normal.transpose() * var * ptpl_list_[i].normal);

      // 点到面距离对姿态、位置的雅可比。姿态用 IMU 系点的反对称矩阵。
      V3D A(point_crossmat * state_.rot_end.transpose() * ptpl_list_[i].normal);
      hsub.row(i) << VEC_FROM_ARRAY(A), ptpl_list_[i].normal[0], ptpl_list_[i].normal[1], ptpl_list_[i].normal[2];
      hsub_t_r_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i), ptpl_list_[i].normal[0] * R_inv(i),
          ptpl_list_[i].normal[1] * R_inv(i), ptpl_list_[i].normal[2] * R_inv(i);
      meas_vec(i) = -ptpl_list_[i].dis_to_plane; // 测量值为 0，新息取距离的相反数
    }
    ekf_stop_flg = false;
    flg_ekf_converged = false;
    // 迭代误差状态卡尔曼更新。
    MatrixXd K(DIM_STATE, effct_feat_num_);
    // auto &&Hsub_T = hsub.transpose();
    auto &&htz = hsub_t_r_inv * meas_vec;
    // fout_dbg<<"htz: "<<htz<<endl;
    h_t_h_.block<6, 6>(0, 0) = hsub_t_r_inv * hsub;
    // EigenSolver<Matrix<double, 6, 6>> es(H_T_H.block<6,6>(0,0));
    MD(DIM_STATE, DIM_STATE) &&k_1 = (h_t_h_.block<DIM_STATE, DIM_STATE>(0, 0) + state_.cov.block<DIM_STATE, DIM_STATE>(0, 0).inverse()).inverse();
    g.block<DIM_STATE, 6>(0, 0) = k_1.block<DIM_STATE, 6>(0, 0) * h_t_h_.block<6, 6>(0, 0);
    // 迭代误差状态：K z + (x_prop ⊖ x) - G (x_prop ⊖ x) 的前 6 维。
    auto vec = state_propagat_ - state_;
    VD(DIM_STATE)
    solution = k_1.block<DIM_STATE, 6>(0, 0) * htz + vec.block<DIM_STATE, 1>(0, 0) - g.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
    int min_row, min_col;
    state_ += solution;
    auto rot_add = solution.block<3, 1>(0, 0);
    auto t_add = solution.block<3, 1>(3, 0);
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { flg_ekf_converged = true; }
    V3D euler_cur_ = state_.rot_end.eulerAngles(2, 1, 0);

    // 收敛后或倒数第二轮再匹配一次平面。
    if (flg_ekf_converged || ((rematch_num == 0) && (iter_count == (config_setting_.max_iterations - 2)))) { rematch_num++; }

    // 再匹配过一次，或已经到最后一轮，则更新协方差并结束迭代。
    if (!ekf_stop_flg && (rematch_num >= 2 || (iter_count == config_setting_.max_iterations - 1)))
    {
      // 协方差写成 (I - G) P。
      // _state.cov_ = (i_state - G) * _state.cov_;
      state_.cov.block<DIM_STATE, DIM_STATE>(0, 0) =
          (i_state.block<DIM_STATE, DIM_STATE>(0, 0) - g.block<DIM_STATE, DIM_STATE>(0, 0)) * state_.cov.block<DIM_STATE, DIM_STATE>(0, 0);
      // total_distance += (_state.pos_end - position_last).norm();
      position_last_ = state_.pos_end;
      geo_quat_ = quaternion_from_rpy(euler_cur_(0), euler_cur_(1), euler_cur_(2));

      // VD(DIM_STATE) K_sum  = K.rowwise().sum();
      // VD(DIM_STATE) P_diag = _state.cov_.diagonal();
      ekf_stop_flg = true;
    }
    if (ekf_stop_flg) break;
  }

  // double t2 = omp_get_wtime();
  // scan_count++;
  // ekf_time = t2 - t0 - build_residual_time;

  // ave_build_residual_time = ave_build_residual_time * (scan_count - 1) / scan_count + build_residual_time / scan_count;
  // ave_ekf_time = ave_ekf_time * (scan_count - 1) / scan_count + ekf_time / scan_count;

  // cout << "[ Mapping ] ekf_time: " << ekf_time << "s, build_residual_time: " << build_residual_time << "s" << endl;
  // cout << "[ Mapping ] ave_ekf_time: " << ave_ekf_time << "s, ave_build_residual_time: " << ave_build_residual_time << "s" << endl;
}

// 雷达系点先乘外参到 IMU 系，再用当前姿态和平移变到世界系。
void VoxelMapManager::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud,
                                     pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud)
{
  pcl::PointCloud<pcl::PointXYZI>().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (ext_r_ * p + ext_t_) + t);
    pcl::PointXYZI pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

// 首帧：把世界系点按根体素分桶，再对每个根节点初始化八叉树。
void VoxelMapManager::buildVoxelMap()
{
  float voxel_size = config_setting_.max_voxel_size;
  float planer_threshold = config_setting_.planner_threshold;
  int max_layer = config_setting_.max_layer;
  int max_points_num = config_setting_.max_points_num;
  std::vector<int> layer_init_num = config_setting_.layer_init_num;

  std::vector<CovariancePoint> input_points;

  for (size_t i = 0; i < feats_down_world_->size(); i++)
  {
    CovariancePoint pv;
    pv.point_w << feats_down_world_->points[i].x, feats_down_world_->points[i].y, feats_down_world_->points[i].z;
    V3D point_this(feats_down_body_->points[i].x, feats_down_body_->points[i].y, feats_down_body_->points[i].z);
    M3D var;
    calc_body_cov(point_this, config_setting_.dept_err, config_setting_.beam_err, var);
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);
    var = (state_.rot_end * ext_r_) * var * (state_.rot_end * ext_r_).transpose() +
          (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + state_.cov.block<3, 3>(3, 3);
    pv.var = var;
    input_points.push_back(pv);
  }

  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const CovariancePoint p_v = input_points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VoxelIndex position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
    }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x_) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y_) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z_) * voxel_size;
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
    }
  }
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); ++iter)
  {
    iter->second->initOctoTree();
  }
}

// 后续帧：把更新后的世界系点插入已有根体素，没有则新建。
void VoxelMapManager::updateVoxelMap(const std::vector<CovariancePoint> &input_points)
{
  float voxel_size = config_setting_.max_voxel_size;
  float planer_threshold = config_setting_.planner_threshold;
  int max_layer = config_setting_.max_layer;
  int max_points_num = config_setting_.max_points_num;
  std::vector<int> layer_init_num = config_setting_.layer_init_num;
  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++)
  {
    const CovariancePoint p_v = input_points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VoxelIndex position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end()) { voxel_map_[position]->updateOctoTree(p_v); }
    else
    {
      VoxelOctoTree *octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x_) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y_) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z_) * voxel_size;
      voxel_map_[position]->updateOctoTree(p_v);
    }
  }
}

// 并行给每个点找平面。先查所在根体素，失败再试相邻根体素。
void VoxelMapManager::buildResidualListOmp(std::vector<CovariancePoint> &pv_list, std::vector<PointToPlane> &ptpl_list)
{
  int max_layer = config_setting_.max_layer;
  double voxel_size = config_setting_.max_voxel_size;
  double sigma_num = config_setting_.sigma_num;
  std::mutex mylock;
  ptpl_list.clear();
  std::vector<PointToPlane> all_ptpl_list(pv_list.size());
  std::vector<bool> useful_ptpl(pv_list.size());
  std::vector<size_t> index(pv_list.size());
  for (size_t i = 0; i < index.size(); ++i)
  {
    index[i] = i;
    useful_ptpl[i] = false;
  }
  #ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
    #pragma omp parallel for
  #endif
  for (int i = 0; i < index.size(); i++)
  {
    CovariancePoint &pv = pv_list[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = pv.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VoxelIndex position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end())
    {
      VoxelOctoTree *current_octo = iter->second;
      PointToPlane single_ptpl;
      bool is_sucess = false;
      double prob = 0;
      buildSingleResidual(pv, current_octo, 0, is_sucess, prob, single_ptpl);
      // 本根体素没匹配上时，按点靠近哪一侧再试相邻根体素。
      if (!is_sucess)
      {
        VoxelIndex near_position = position;
        if (loc_xyz[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x_ = near_position.x_ + 1; }
        else if (loc_xyz[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x_ = near_position.x_ - 1; }
        if (loc_xyz[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y_ = near_position.y_ + 1; }
        else if (loc_xyz[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y_ = near_position.y_ - 1; }
        if (loc_xyz[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z_ = near_position.z_ + 1; }
        else if (loc_xyz[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z_ = near_position.z_ - 1; }
        auto iter_near = voxel_map_.find(near_position);
        if (iter_near != voxel_map_.end()) { buildSingleResidual(pv, iter_near->second, 0, is_sucess, prob, single_ptpl); }
      }
      if (is_sucess)
      {
        mylock.lock();
        useful_ptpl[i] = true;
        all_ptpl_list[i] = single_ptpl;
        mylock.unlock();
      }
      else
      {
        mylock.lock();
        useful_ptpl[i] = false;
        mylock.unlock();
      }
    }
  }
  for (size_t i = 0; i < useful_ptpl.size(); i++)
  {
    if (useful_ptpl[i]) { ptpl_list.push_back(all_ptpl_list[i]); }
  }
}

// 在当前节点找平面：点到面距离小于 sigma_num 倍标准差，且切向距离不超过 3 倍平面半径。
// 当前层是平面就返回；否则向 8 个子节点递归，保留概率最大的那张平面。
void VoxelMapManager::buildSingleResidual(CovariancePoint &pv, const VoxelOctoTree *current_octo, const int current_layer, bool &is_sucess,
                                            double &prob, PointToPlane &single_ptpl)
{
  int max_layer = config_setting_.max_layer;
  double sigma_num = config_setting_.sigma_num;

  double radius_k = 3;
  Eigen::Vector3d p_w = pv.point_w;
  if (current_octo->plane_ptr_->is_plane)
  {
    VoxelPlane &plane = *current_octo->plane_ptr_;
    Eigen::Vector3d p_world_to_center = p_w - plane.center;
    float dis_to_plane = fabs(plane.normal(0) * p_w(0) + plane.normal(1) * p_w(1) + plane.normal(2) * p_w(2) + plane.d);
    float dis_to_center = (plane.center(0) - p_w(0)) * (plane.center(0) - p_w(0)) + (plane.center(1) - p_w(1)) * (plane.center(1) - p_w(1)) +
                          (plane.center(2) - p_w(2)) * (plane.center(2) - p_w(2));
    float range_dis = sqrt(dis_to_center - dis_to_plane * dis_to_plane);

    if (range_dis <= radius_k * plane.radius)
    {
      Eigen::Matrix<double, 1, 6> j_nq;
      j_nq.block<1, 3>(0, 0) = p_w - plane.center;
      j_nq.block<1, 3>(0, 3) = -plane.normal;
      double sigma_l = j_nq * plane.plane_var * j_nq.transpose();
      sigma_l += plane.normal.transpose() * pv.var * plane.normal;
      if (dis_to_plane < sigma_num * sqrt(sigma_l))
      {
        is_sucess = true;
        double this_prob = 1.0 / (sqrt(sigma_l)) * exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
        if (this_prob > prob)
        {
          prob = this_prob;
          pv.normal = plane.normal;
          single_ptpl.body_cov = pv.body_var;
          single_ptpl.point_b = pv.point_b;
          single_ptpl.point_w = pv.point_w;
          single_ptpl.plane_var = plane.plane_var;
          single_ptpl.normal = plane.normal;
          single_ptpl.center = plane.center;
          single_ptpl.d = plane.d;
          single_ptpl.layer = current_layer;
          single_ptpl.dis_to_plane = plane.normal(0) * p_w(0) + plane.normal(1) * p_w(1) + plane.normal(2) * p_w(2) + plane.d;
        }
        return;
      }
      else
      {
        // is_sucess = false;
        return;
      }
    }
    else
    {
      // is_sucess = false;
      return;
    }
  }
  else
  {
    if (current_layer < max_layer)
    {
      for (size_t leafnum = 0; leafnum < 8; leafnum++)
      {
        if (current_octo->leaves_[leafnum] != nullptr)
        {

          VoxelOctoTree *leaf_octo = current_octo->leaves_[leafnum];
          buildSingleResidual(pv, leaf_octo, current_layer + 1, is_sucess, prob, single_ptpl);
        }
      }
      return;
    }
    else { return; }
  }
}

// 机体相对上次滑动位置超过 sliding_thresh 后，丢掉 half_map_size 以外的根体素。
void VoxelMapManager::mapSliding()
{
  if((position_last_ - last_slide_position_).norm() < config_setting_.sliding_thresh)
  {
    std::cout<<RED<<"[DEBUG]: Last sliding length "<<(position_last_ - last_slide_position_).norm()<<RESET<<"\n";
    return;
  }

  // 记下当前机体所在的根体素索引，作为局部地图中心。
  last_slide_position_ = position_last_;
  double t_sliding_start = omp_get_wtime();
  float loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = position_last_[j] / config_setting_.max_voxel_size;
    if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
  }
  // VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]); // 离散后的全局体素索引
  clearMemOutOfMap((int64_t)loc_xyz[0] + config_setting_.half_map_size, (int64_t)loc_xyz[0] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[1] + config_setting_.half_map_size, (int64_t)loc_xyz[1] - config_setting_.half_map_size,
                    (int64_t)loc_xyz[2] + config_setting_.half_map_size, (int64_t)loc_xyz[2] - config_setting_.half_map_size);
  double t_sliding_end = omp_get_wtime();
  std::cout<<RED<<"[DEBUG]: Map sliding using "<<t_sliding_end - t_sliding_start<<" secs"<<RESET<<"\n";
  return;
}

// 删除局部地图窗口以外的根体素及其八叉树。
void VoxelMapManager::clearMemOutOfMap(const int& x_max,const int& x_min,const int& y_max,const int& y_min,const int& z_max,const int& z_min )
{
  int delete_voxel_cout = 0;
  // double delete_time = 0;
  // double last_delete_time = 0;
  for (auto it = voxel_map_.begin(); it != voxel_map_.end(); )
  {
    const VoxelIndex& loc = it->first;
    bool should_remove = loc.x_ > x_max || loc.x_ < x_min || loc.y_ > y_max || loc.y_ < y_min || loc.z_ > z_max || loc.z_ < z_min;
    if (should_remove){
      // last_delete_time = omp_get_wtime();
      delete it->second;
      it = voxel_map_.erase(it);
      // delete_time += omp_get_wtime() - last_delete_time;
      delete_voxel_cout++;
    } else {
      ++it;
    }
  }
  std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" root voxels"<<RESET<<"\n";
  // std::cout<<RED<<"[DEBUG]: Delete "<<delete_voxel_cout<<" voxels using "<<delete_time<<" s"<<RESET<<"\n";
}

