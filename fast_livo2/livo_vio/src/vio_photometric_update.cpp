/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_vio/vio_manager.h>
// 光度迭代更新。正向组合在当前图像上算残差；反向组合缓存参考块雅可比。

// 由粗到细做光度迭代更新。默认走正向组合 updateState；inverse_composition_en 打开时走反向组合。
void VioManager::computeJacobianAndUpdateEkf(cv::Mat img)
{
  if (total_points_ == 0) return;
  
  compute_jacobian_time_ = update_ekf_time_ = 0.0;

  for (int level = patch_pyrimid_level_ - 1; level >= 0; level--)
  {
    if (inverse_composition_en_)
    {
      has_ref_patch_cache_ = false;
      updateStateInverse(img, level);
    }
    else
      updateState(img, level);
  }
  state_->cov -= g_ * state_->cov; // 与 LIO 相同，P ← (I - G) P
  updateFrameState(*state_);
}

// 反向组合：在参考帧上预先算好每个像素对姿态、位置的雅可比，迭代时不再重算图像梯度。
void VioManager::precomputeReferencePatches(int level)
{
  double t1 = omp_get_wtime();
  if (total_points_ == 0) return;
  MD(1, 2) Jimg;
  MD(2, 3) Jdpi;
  MD(1, 3) Jdphi, Jdp, jd_r, jdt;

  const int H_DIM = total_points_ * patch_size_total_;

  h_sub_inv_.resize(H_DIM, 6);
  h_sub_inv_.setZero();
  M3D p_w_hat;

  for (int i = 0; i < total_points_; i++)
  {
    const int scale = (1 << level);

    VisualMapPoint *pt = visual_submap_->voxel_points[i];
    cv::Mat img = pt->ref_patch_->img;

    if (pt == nullptr) continue;

    double depth((pt->pos_ - pt->ref_patch_->pos()).norm());
    V3D pf = pt->ref_patch_->f * depth;
    V2D pc = pt->ref_patch_->px;
    M3D R_ref_w = pt->ref_patch_->T_f_w.rotationMatrix();

    computeProjectionJacobian(pf, Jdpi);
    p_w_hat << SKEW_SYM_MATRX(pt->pos_);

    const float u_ref = pc[0];
    const float v_ref = pc[1];
    const int u_ref_i = floorf(pc[0] / scale) * scale;
    const int v_ref_i = floorf(pc[1] / scale) * scale;
    const float subpix_u_ref = (u_ref - u_ref_i) / scale;
    const float subpix_v_ref = (v_ref - v_ref_i) / scale;
    const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
    const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
    const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
    const float w_ref_br = subpix_u_ref * subpix_v_ref;

    for (int x = 0; x < patch_size_; x++)
    {
      uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half_ * scale) * width_ + u_ref_i - patch_size_half_ * scale;
      for (int y = 0; y < patch_size_; ++y, img_ptr += scale)
      {
        float du =
            0.5f *
            ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] + w_ref_bl * img_ptr[scale * width_ + scale] +
              w_ref_br * img_ptr[scale * width_ + scale * 2]) -
             (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] + w_ref_bl * img_ptr[scale * width_ - scale] + w_ref_br * img_ptr[scale * width_]));
        float dv =
            0.5f *
            ((w_ref_tl * img_ptr[scale * width_] + w_ref_tr * img_ptr[scale + scale * width_] + w_ref_bl * img_ptr[width_ * scale * 2] +
              w_ref_br * img_ptr[width_ * scale * 2 + scale]) -
             (w_ref_tl * img_ptr[-scale * width_] + w_ref_tr * img_ptr[-scale * width_ + scale] + w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

        Jimg << du, dv;
        Jimg = Jimg * (1.0 / scale);

        jd_r = Jimg * Jdpi * R_ref_w * p_w_hat;
        jdt = -Jimg * Jdpi * R_ref_w;

        h_sub_inv_.block<1, 6>(i * patch_size_total_ + x * patch_size_ + y, 0) << jd_r, jdt;
      }
    }
  }
  has_ref_patch_cache_ = true;
}

// 反向组合：参考块的雅可比只算一次并缓存，迭代时把当前位姿的扰动折回到参考帧。
void VioManager::updateStateInverse(cv::Mat img, int level)
{
  if (total_points_ == 0) return;
  FilterState old_state = (*state_);
  V2D pc;
  MD(1, 2) Jimg;
  MD(2, 3) Jdpi;
  MD(1, 3) Jdphi, Jdp, jd_r, jdt;
  VectorXd z;
  MatrixXd h_sub;
  bool ekf_end = false;
  float last_error = std::numeric_limits<float>::max();
  compute_jacobian_time_ = update_ekf_time_ = 0.0;
  M3D P_wi_hat;
  bool z_init = true;
  const int H_DIM = total_points_ * patch_size_total_;

  z.resize(H_DIM);
  z.setZero();

  h_sub.resize(H_DIM, 6);
  h_sub.setZero();

  for (int iteration = 0; iteration < max_iterations_; iteration++)
  {
    double t1 = omp_get_wtime();
    double count_outlier = 0;
    if (has_ref_patch_cache_ == false) precomputeReferencePatches(level);
    int n_meas = 0;
    float error = 0.0;
    M3D Rwi(state_->rot_end);
    V3D Pwi(state_->pos_end);
    P_wi_hat << SKEW_SYM_MATRX(Pwi);
    r_cw_ = r_ci_ * Rwi.transpose();
    p_cw_ = -r_ci_ * Rwi.transpose() * Pwi + p_ci_;

    M3D p_hat;

    for (int i = 0; i < total_points_; i++)
    {
      float patch_error = 0.0;

      const int scale = (1 << level);

      VisualMapPoint *pt = visual_submap_->voxel_points[i];

      if (pt == nullptr) continue;

      V3D pf = r_cw_ * pt->pos_ + p_cw_;
      pc = cam_->world2cam(pf);

      const float u_ref = pc[0];
      const float v_ref = pc[1];
      const int u_ref_i = floorf(pc[0] / scale) * scale;
      const int v_ref_i = floorf(pc[1] / scale) * scale;
      const float subpix_u_ref = (u_ref - u_ref_i) / scale;
      const float subpix_v_ref = (v_ref - v_ref_i) / scale;
      const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      const float w_ref_br = subpix_u_ref * subpix_v_ref;

      vector<float> P = visual_submap_->warp_patch[i];
      for (int x = 0; x < patch_size_; x++)
      {
        uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half_ * scale) * width_ + u_ref_i - patch_size_half_ * scale;
        for (int y = 0; y < patch_size_; ++y, img_ptr += scale)
        {
          double res = w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] + w_ref_bl * img_ptr[scale * width_] +
                       w_ref_br * img_ptr[scale * width_ + scale] - P[patch_size_total_ * level + x * patch_size_ + y];
          z(i * patch_size_total_ + x * patch_size_ + y) = res;
          patch_error += res * res;
          MD(1, 3) j_d_r = h_sub_inv_.block<1, 3>(i * patch_size_total_ + x * patch_size_ + y, 0);
          MD(1, 3) J_dt = h_sub_inv_.block<1, 3>(i * patch_size_total_ + x * patch_size_ + y, 3);
          jd_r = j_d_r * Rwi + J_dt * P_wi_hat * Rwi;
          jdt = J_dt * Rwi;
          h_sub.block<1, 6>(i * patch_size_total_ + x * patch_size_ + y, 0) << jd_r, jdt;
          n_meas++;
        }
      }
      visual_submap_->errors[i] = patch_error;
      error += patch_error;
    }

    error = error / n_meas;

    compute_jacobian_time_ += omp_get_wtime() - t1;

    double t3 = omp_get_wtime();

    if (error <= last_error)
    {
      old_state = (*state_);
      last_error = error;

      auto &&h_sub_t = h_sub.transpose();
      h_t_h_.setZero();
      g_.setZero();
      h_t_h_.block<6, 6>(0, 0) = h_sub_t * h_sub;
      MD(DIM_STATE, DIM_STATE) &&k_1 = (h_t_h_ + (state_->cov / img_point_cov_).inverse()).inverse();
      auto &&htz = h_sub_t * z;
      auto vec = (* state_propagat_) - (*state_);
      g_.block<DIM_STATE, 6>(0, 0) = k_1.block<DIM_STATE, 6>(0, 0) * h_t_h_.block<6, 6>(0, 0);
      auto solution = -k_1.block<DIM_STATE, 6>(0, 0) * htz + vec - g_.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
      (*state_) += solution;
      auto &&rot_add = solution.block<3, 1>(0, 0);
      auto &&t_add = solution.block<3, 1>(3, 0);

      if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f)) { ekf_end = true; }
    }
    else
    {
      (*state_) = old_state;
      ekf_end = true;
    }

    update_ekf_time_ += omp_get_wtime() - t3;

    if (iteration == max_iterations_ || ekf_end) break; 
  }
}

// 正向组合：在当前图像上取块，和 warp 后的参考块比光度。
// 残差 z = τ_cur I_cur - τ_ref I_ref。打开曝光估计时雅可比多一列，对应 inv_expo_time。
void VioManager::updateState(cv::Mat img, int level)
{
  if (total_points_ == 0) return;
  FilterState old_state = (*state_);

  VectorXd z;
  MatrixXd h_sub;
  bool ekf_end = false;
  float last_error = std::numeric_limits<float>::max();

  const int H_DIM = total_points_ * patch_size_total_;
  z.resize(H_DIM);
  z.setZero();
  h_sub.resize(H_DIM, 7);
  h_sub.setZero();

  for (int iteration = 0; iteration < max_iterations_; iteration++)
  {
    double t1 = omp_get_wtime();

    M3D Rwi(state_->rot_end);
    V3D Pwi(state_->pos_end);
    r_cw_ = r_ci_ * Rwi.transpose();
    p_cw_ = -r_ci_ * Rwi.transpose() * Pwi + p_ci_;
    jdp_dt_ = r_ci_ * Rwi.transpose();
    
    float error = 0.0;
    int n_meas = 0;
    // int max_threads = omp_get_max_threads();
    // int desired_threads = std::min(max_threads, total_points);
    // omp_set_num_threads(desired_threads);
  
    #ifdef MP_EN
      omp_set_num_threads(MP_PROC_NUM);
      #pragma omp parallel for reduction(+:error, n_meas)
    #endif
    for (int i = 0; i < total_points_; i++)
    {
      // printf("thread is %d, i=%d, i address is %p\n", omp_get_thread_num(), i, &i);
      MD(1, 2) Jimg;
      MD(2, 3) Jdpi;
      MD(1, 3) Jdphi, Jdp, jd_r, jdt;

      float patch_error = 0.0;
      int search_level_ = visual_submap_->search_levels[i];
      int pyramid_level = level + search_level_;
      int scale = (1 << pyramid_level);
      float inv_scale = 1.0f / scale;

      VisualMapPoint *pt = visual_submap_->voxel_points[i];

      if (pt == nullptr) continue;

      V3D pf = r_cw_ * pt->pos_ + p_cw_;
      V2D pc = cam_->world2cam(pf);

      computeProjectionJacobian(pf, Jdpi);
      M3D p_hat;
      p_hat << SKEW_SYM_MATRX(pf);

      float u_ref = pc[0];
      float v_ref = pc[1];
      int u_ref_i = floorf(pc[0] / scale) * scale;
      int v_ref_i = floorf(pc[1] / scale) * scale;
      float subpix_u_ref = (u_ref - u_ref_i) / scale;
      float subpix_v_ref = (v_ref - v_ref_i) / scale;
      float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      float w_ref_br = subpix_u_ref * subpix_v_ref;

      vector<float> P = visual_submap_->warp_patch[i];
      double inv_ref_expo = visual_submap_->inv_expo_list[i];
      // ROS_ERROR("inv_ref_expo: %.3lf, state_->inv_expo_time: %.3lf\n", inv_ref_expo, state_->inv_expo_time);

      for (int x = 0; x < patch_size_; x++)
      {
        uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half_ * scale) * width_ + u_ref_i - patch_size_half_ * scale;
        for (int y = 0; y < patch_size_; ++y, img_ptr += scale)
        {
          float du =
              0.5f *
              ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] + w_ref_bl * img_ptr[scale * width_ + scale] +
                w_ref_br * img_ptr[scale * width_ + scale * 2]) -
               (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] + w_ref_bl * img_ptr[scale * width_ - scale] + w_ref_br * img_ptr[scale * width_]));
          float dv =
              0.5f *
              ((w_ref_tl * img_ptr[scale * width_] + w_ref_tr * img_ptr[scale + scale * width_] + w_ref_bl * img_ptr[width_ * scale * 2] +
                w_ref_br * img_ptr[width_ * scale * 2 + scale]) -
               (w_ref_tl * img_ptr[-scale * width_] + w_ref_tr * img_ptr[-scale * width_ + scale] + w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

          Jimg << du, dv;
          Jimg = Jimg * state_->inv_expo_time;
          Jimg = Jimg * inv_scale;
          Jdphi = Jimg * Jdpi * p_hat;
          Jdp = -Jimg * Jdpi;
          jd_r = Jdphi * jdphi_d_r_ + Jdp * jdp_d_r_;
          jdt = Jdp * jdp_dt_;

          double cur_value =
              w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] + w_ref_bl * img_ptr[scale * width_] + w_ref_br * img_ptr[scale * width_ + scale];
          // 当前灰度乘当前曝光倒数，参考灰度乘参考帧曝光倒数。
          double res = state_->inv_expo_time * cur_value - inv_ref_expo * P[patch_size_total_ * level + x * patch_size_ + y];

          z(i * patch_size_total_ + x * patch_size_ + y) = res;

          patch_error += res * res;
          n_meas += 1;
          
          // 前 6 列是姿态和位置；第 7 列是 ∂z/∂τ = I_cur。
          if (exposure_estimate_en_) { h_sub.block<1, 7>(i * patch_size_total_ + x * patch_size_ + y, 0) << jd_r, jdt, cur_value; }
          else { h_sub.block<1, 6>(i * patch_size_total_ + x * patch_size_ + y, 0) << jd_r, jdt; }
        }
      }
      visual_submap_->errors[i] = patch_error;
      error += patch_error;
    }

    error = error / n_meas;
    
    compute_jacobian_time_ += omp_get_wtime() - t1;

    // printf("\nPYRAMID LEVEL %i\n---------------\n", level);
    // std::cout << "It. " << iteration
    //           << "\t last_error = " << last_error
    //           << "\t new_error = " << error
    //           << std::endl;

    double t3 = omp_get_wtime();

    if (error <= last_error)
    {
      old_state = (*state_);
      last_error = error;

      // K_ = (H.transpose() / img_point_cov * H + state_->cov_.inverse()).inverse() * H.transpose() / img_point_cov; auto
      // vec = (* state_propagat_) - (*state_); g_ = K_*H;
      // (*state_) += (-K_*z + vec - g_*vec);

      auto &&h_sub_t = h_sub.transpose();
      h_t_h_.setZero();
      g_.setZero();
      h_t_h_.block<7, 7>(0, 0) = h_sub_t * h_sub;
      MD(DIM_STATE, DIM_STATE) &&k_1 = (h_t_h_ + (state_->cov / img_point_cov_).inverse()).inverse();
      auto &&htz = h_sub_t * z;
      // K_ = k_1.block<DIM_STATE,6>(0,0) * h_sub_t;
      auto vec = (* state_propagat_) - (*state_);
      g_.block<DIM_STATE, 7>(0, 0) = k_1.block<DIM_STATE, 7>(0, 0) * h_t_h_.block<7, 7>(0, 0);
      MD(DIM_STATE, 1)
      solution = -k_1.block<DIM_STATE, 7>(0, 0) * htz + vec - g_.block<DIM_STATE, 7>(0, 0) * vec.block<7, 1>(0, 0);

      (*state_) += solution;
      auto &&rot_add = solution.block<3, 1>(0, 0);
      auto &&t_add = solution.block<3, 1>(3, 0);

      auto &&expo_add = solution.block<1, 1>(6, 0);
      // if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f) && (expo_add.norm() < 0.001f)) ekf_end = true;
      if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f))  ekf_end = true;
    }
    else
    {
      (*state_) = old_state;
      ekf_end = true;
    }

    update_ekf_time_ += omp_get_wtime() - t3;

    if (iteration == max_iterations_ || ekf_end) break;
  }
  // if (state_->inv_expo_time < 0.0)  {ROS_ERROR("reset expo time!!!!!!!!!!\n"); state_->inv_expo_time = 0.0;}
}

// 用当前 IMU 位姿和外参刷新相机位姿 T_f_w_。
void VioManager::updateFrameState(FilterState state)
{
  M3D Rwi(state.rot_end);
  V3D Pwi(state.pos_end);
  r_cw_ = r_ci_ * Rwi.transpose();
  p_cw_ = -r_ci_ * Rwi.transpose() * Pwi + p_ci_;
  new_frame_->T_f_w_ = Sophus::SE3d(r_cw_, p_cw_);
}

