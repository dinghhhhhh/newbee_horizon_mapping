/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_vio/vio_manager.h>

// 直接法视觉前端。激光给地图点深度和法向，图像块光度误差约束位姿和曝光倒数。

VioManager::VioManager()
{
  // downSizeFilter.setLeafSize(0.2, 0.2, 0.2);
}

VioManager::~VioManager()
{
  delete visual_submap_;
  for (auto& pair : warp_map_) delete pair.second;
  warp_map_.clear();
  for (auto& pair : feat_map_) delete pair.second;
  feat_map_.clear();
}

// 输入是雷达到 IMU（yaml 的 extrinsic_R/T）。这里存 IMU 到雷达，后面再合成 IMU 到相机。
void VioManager::setImuToLidarExtrinsic(const V3D &transl, const M3D &rot)
{
  p_li_ = -rot.transpose() * transl;
  r_li_ = rot.transpose();
}

// Rcl / Pcl：相机系下雷达的旋转和平移，即 p_c = Rcl p_l + Pcl。
void VioManager::setLidarToCameraExtrinsic(vector<double> &R, vector<double> &P)
{
  r_cl_ << MAT_FROM_ARRAY(R);
  p_cl_ << VEC_FROM_ARRAY(P);
}

// 读相机内参，合成 IMU→相机外参，并预先算好投影对姿态、位置的部分雅可比。
void VioManager::initializeVio()
{
  visual_submap_ = new TrackedPatchSet;

  fx_ = cam_->fx();
  fy_ = cam_->fy();
  cx_ = cam_->cx();
  cy_ = cam_->cy();
  image_resize_factor_ = cam_->scale();

  printf("intrinsic: %.6lf, %.6lf, %.6lf, %.6lf\n", fx_, fy_, cx_, cy_);

  width_ = cam_->width();
  height_ = cam_->height();

  printf("width: %d, height: %d, scale: %f\n", width_, height_, image_resize_factor_);
  // IMU → 相机：R_ci = R_cl R_li，p_ci = R_cl p_li + p_cl。
  r_ci_ = r_cl_ * r_li_;
  p_ci_ = r_cl_ * p_li_ + p_cl_;

  V3D Pic;
  M3D tmp;
  jdphi_d_r_ = r_ci_;
  Pic = -r_ci_.transpose() * p_ci_;
  tmp << SKEW_SYM_MATRX(Pic);
  jdp_d_r_ = -r_ci_ * tmp;

  if (grid_size_ > 10)
  {
    grid_n_width_ = ceil(static_cast<double>(width_ / grid_size_));
    grid_n_height_ = ceil(static_cast<double>(height_ / grid_size_));
  }
  else
  {
    grid_size_ = static_cast<int>(height_ / grid_n_height_);
    grid_n_height_ = ceil(static_cast<double>(height_ / grid_size_));
    grid_n_width_ = ceil(static_cast<double>(width_ / grid_size_));
  }
  length_ = grid_n_width_ * grid_n_height_;

  if(raycast_en_)
  {
    // cv::Mat img_test = cv::Mat::zeros(height, width, CV_8UC1);
    // uchar* it = (uchar*)img_test.data;

    border_flag_.resize(length_, 0);

    std::vector<std::vector<V3D>>().swap(rays_with_sample_points_);
    rays_with_sample_points_.reserve(length_);
    printf("grid_size: %d, grid_n_height: %d, grid_n_width: %d, length: %d\n", grid_size_, grid_n_height_, grid_n_width_, length_);

    float d_min = 0.1;
    float d_max = 3.0;
    float step = 0.2;
    for (int grid_row = 1; grid_row <= grid_n_height_; grid_row++)
    {
      for (int grid_col = 1; grid_col <= grid_n_width_; grid_col++)
      {
        std::vector<V3D> sample_points_each_grid;
        int index = (grid_row - 1) * grid_n_width_ + grid_col - 1;

        if (grid_row == 1 || grid_col == 1 || grid_row == grid_n_height_ || grid_col == grid_n_width_) border_flag_[index] = 1;

        int u = grid_size_ / 2 + (grid_col - 1) * grid_size_;
        int v = grid_size_ / 2 + (grid_row - 1) * grid_size_;
        // it[ u + v * width ] = 255;
        for (float d_temp = d_min; d_temp <= d_max; d_temp += step)
        {
          V3D xyz;
          xyz = cam_->cam2world(u, v);
          xyz *= d_temp / xyz[2];
          // xyz[0] = (u - cx_) / fx_ * d_temp;
          // xyz[1] = (v - cy_) / fy_ * d_temp;
          // xyz[2] = d_temp;
          sample_points_each_grid.push_back(xyz);
        }
        rays_with_sample_points_.push_back(sample_points_each_grid);
      }
    }
    // printf("rays_with_sample_points: %d, RaysWithSamplePointsCapacity: %d,
    // rays_with_sample_points[0].capacity(): %d, rays_with_sample_points[0]: %d\n",
    // rays_with_sample_points.size(), rays_with_sample_points.capacity(),
    // rays_with_sample_points[0].capacity(), rays_with_sample_points[0].size()); for
    // (const auto & it : rays_with_sample_points[0]) cout << it.transpose() << endl;
    // cv::imshow("img_test", img_test);
    // cv::waitKey(1);
  }

  if(colmap_output_en_)
  {
    pinhole_cam_ = dynamic_cast<vk::PinholeCamera*>(cam_);
    fout_colmap_.open(DEBUG_FILE_DIR("Colmap/sparse/0/images.txt"), ios::out);
    fout_colmap_ << "# Image list with two lines of data per image:\n";
    fout_colmap_ << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n";
    fout_colmap_ << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
    fout_camera_.open(DEBUG_FILE_DIR("Colmap/sparse/0/cameras.txt"), ios::out);
    fout_camera_ << "# Camera list with one line of data per camera:\n";
    fout_camera_ << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
    fout_camera_ << "1 PINHOLE " << width_ << " " << height_ << " "
        << std::fixed << std::setprecision(6)  // 控制浮点数精度为10位
        << fx_ << " " << fy_ << " "
        << cx_ << " " << cy_ << std::endl;
    fout_camera_.close();
  }
  grid_num_.resize(length_);
  map_index_.resize(length_);
  map_dist_.resize(length_);
  update_flag_.resize(length_);
  scan_value_.resize(length_);

  patch_size_total_ = patch_size_ * patch_size_;
  patch_size_half_ = static_cast<int>(patch_size_ / 2);
  patch_buffer_.resize(patch_size_total_);
  warp_len_ = patch_size_total_ * patch_pyrimid_level_;
  border_ = (patch_size_half_ + 1) * (1 << patch_pyrimid_level_);

  retrieve_voxel_points_.reserve(length_);
  append_voxel_points_.reserve(length_);

  sub_feat_map_.clear();
}

void VioManager::resetGrid()
{
  fill(grid_num_.begin(), grid_num_.end(), TYPE_UNKNOWN);
  fill(map_index_.begin(), map_index_.end(), 0);
  fill(map_dist_.begin(), map_dist_.end(), 10000.0f);
  fill(update_flag_.begin(), update_flag_.end(), 0);
  fill(scan_value_.begin(), scan_value_.end(), 0.0f);

  retrieve_voxel_points_.clear();
  retrieve_voxel_points_.resize(length_);

  append_voxel_points_.clear();
  append_voxel_points_.resize(length_);

  total_points_ = 0;
}

// void VIOManager::resetRvizDisplay()
// {
  // sub_map_ray.clear();
  // sub_map_ray_fov.clear();
  // visual_sub_map_cur.clear();
  // visual_converged_point.clear();
  // map_cur_frame.clear();
  // sample_points.clear();
// }

// 视觉地图点按 0.5 m 体素挂到 feat_map_。
void VioManager::insertPointIntoVoxelMap(VisualMapPoint *pt_new)
{
  V3D pt_w(pt_new->pos_[0], pt_new->pos_[1], pt_new->pos_[2]);
  double voxel_size = 0.5;
  float loc_xyz[3];
  for (int j = 0; j < 3; j++)
  {
    loc_xyz[j] = pt_w[j] / voxel_size;
    if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
  }
  VoxelIndex position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
  auto iter = feat_map_.find(position);
  if (iter != feat_map_.end())
  {
    iter->second->voxel_points_.push_back(pt_new);
    iter->second->count_++;
  }
  else
  {
    VisualVoxel *ot = new VisualVoxel(0);
    ot->voxel_points_.push_back(pt_new);
    feat_map_[position] = ot;
  }
}

// 用当前激光点投影出深度图，再从视觉地图取落在视野内的点。
// 每个图像格子只留最近的一个点。深度不连续、光度误差过大的点丢掉。
void VioManager::retrieveFromVisualSparseMap(cv::Mat img, vector<CovariancePoint> &pg, const unordered_map<VoxelIndex, VoxelOctoTree *> &plane_map)
{
  if (feat_map_.size() <= 0) return;
  double ts0 = omp_get_wtime();

  // pg_down->reserve(feat_map.size());
  // downSizeFilter.setInputCloud(pg);
  // downSizeFilter.filter(*pg_down);

  // resetRvizDisplay();
  visual_submap_->reset();

  // 本帧激光点覆盖到的视觉体素，后面只从这些体素取点。
  sub_feat_map_.clear();

  float voxel_size = 0.5;

  if (!normal_en_) warp_map_.clear();

  cv::Mat depth_img = cv::Mat::zeros(height_, width_, CV_32FC1);
  float *it = (float *)depth_img.data;

  // float it[height * width] = {0.0};

  // double t_insert, t_depth, t_position;
  // t_insert=t_depth=t_position=0;

  int loc_xyz[3];

  // printf("A0. initial depthmap: %.6lf \n", omp_get_wtime() - ts0);
  // double ts1 = omp_get_wtime();

  // printf("pg size: %zu \n", pg.size());

  for (int i = 0; i < pg.size(); i++)
  {
    // double t0 = omp_get_wtime();

    V3D pt_w = pg[i].point_w;

    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = floor(pt_w[j] / voxel_size);
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VoxelIndex position(loc_xyz[0], loc_xyz[1], loc_xyz[2]);

    // t_position += omp_get_wtime()-t0;
    // double t1 = omp_get_wtime();

    auto iter = sub_feat_map_.find(position);
    if (iter == sub_feat_map_.end()) { sub_feat_map_[position] = 0; }
    else { iter->second = 0; }

    // t_insert += omp_get_wtime()-t1;
    // double t2 = omp_get_wtime();

    V3D pt_c(new_frame_->w2f(pt_w));

    if (pt_c[2] > 0)
    {
      V2D px;
      // px[0] = fx_ * pt_c[0]/pt_c[2] + cx_;
      // px[1] = fy_ * pt_c[1]/pt_c[2]+ cy_;
      px = new_frame_->cam_->world2cam(pt_c);

      if (new_frame_->cam_->isInFrame(px.cast<int>(), border_))
      {
        // cv::circle(img_cp, cv::Point2f(px[0], px[1]), 3, cv::Scalar(0, 0, 255), -1, 8);
        float depth = pt_c[2];
        int col = int(px[0]);
        int row = int(px[1]);
        it[width_ * row + col] = depth;
      }
    }
    // t_depth += omp_get_wtime()-t2;
  }

  // imshow("depth_img", depth_img);
  // printf("A1: %.6lf \n", omp_get_wtime() - ts1);
  // printf("A11. calculate pt position: %.6lf \n", t_position);
  // printf("A12. sub_postion.insert(position): %.6lf \n", t_insert);
  // printf("A13. generate depth map: %.6lf \n", t_depth);
  // printf("A. projection: %.6lf \n", omp_get_wtime() - ts0);

  // double t1 = omp_get_wtime();
  vector<VoxelIndex> delete_key_list;

  for (auto &iter : sub_feat_map_)
  {
    VoxelIndex position = iter.first;

    // double t4 = omp_get_wtime();
    auto corre_voxel = feat_map_.find(position);
    // double t5 = omp_get_wtime();

    if (corre_voxel != feat_map_.end())
    {
      bool voxel_in_fov = false;
      std::vector<VisualMapPoint *> &voxel_points_ = corre_voxel->second->voxel_points_;
      int voxel_num = voxel_points_.size();

      for (int i = 0; i < voxel_num; i++)
      {
        VisualMapPoint *pt = voxel_points_[i];
        if (pt == nullptr) continue;
        if (pt->obs_.size() == 0) continue;

        V3D norm_vec(new_frame_->T_f_w_.rotationMatrix() * pt->normal_);
        V3D dir(new_frame_->T_f_w_ * pt->pos_);
        if (dir[2] < 0) continue;
        // dir.normalize();
        // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 约 70°，0.17 约 80°，0.08 约 85°

        V2D pc(new_frame_->w2c(pt->pos_));
        if (new_frame_->cam_->isInFrame(pc.cast<int>(), border_))
        {
          // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 255, 255), -1, 8);
          voxel_in_fov = true;
          int index = static_cast<int>(pc[1] / grid_size_) * grid_n_width_ + static_cast<int>(pc[0] / grid_size_);
          grid_num_[index] = TYPE_MAP;
          Vector3d obs_vec(new_frame_->pos() - pt->pos_);
          float cur_dist = obs_vec.norm();
          if (cur_dist <= map_dist_[index])
          {
            map_dist_[index] = cur_dist;
            retrieve_voxel_points_[index] = pt;
          }
        }
      }
      if (!voxel_in_fov) { delete_key_list.push_back(position); }
    }
  }

  // 空格子沿视线在激光平面地图上取样，补视觉候选点。
  if (raycast_en_)
  {
    for (int i = 0; i < length_; i++)
    {
      if (grid_num_[i] == TYPE_MAP || border_flag_[i] == 1) continue;

      // int row = static_cast<int>(i / grid_n_width) * grid_size + grid_size /
      // 2; int col = (i - static_cast<int>(i / grid_n_width) * grid_n_width) *
      // grid_size + grid_size / 2;

      // cv::circle(img_cp, cv::Point2f(col, row), 3, cv::Scalar(255, 255, 0),
      // -1, 8);

      // vector<V3D> sample_points_temp;
      // bool add_sample = false;

      for (const auto &it : rays_with_sample_points_[i])
      {
        V3D sample_point_w = new_frame_->f2w(it);
        // sample_points_temp.push_back(sample_point_w);

        for (int j = 0; j < 3; j++)
        {
          loc_xyz[j] = floor(sample_point_w[j] / voxel_size);
          if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
        }

        VoxelIndex sample_pos(loc_xyz[0], loc_xyz[1], loc_xyz[2]);

        auto corre_sub_feat_map = sub_feat_map_.find(sample_pos);
        if (corre_sub_feat_map != sub_feat_map_.end()) break;

        auto corre_feat_map = feat_map_.find(sample_pos);
        if (corre_feat_map != feat_map_.end())
        {
          bool voxel_in_fov = false;

          std::vector<VisualMapPoint *> &voxel_points_ = corre_feat_map->second->voxel_points_;
          int voxel_num = voxel_points_.size();
          if (voxel_num == 0) continue;

          for (int j = 0; j < voxel_num; j++)
          {
            VisualMapPoint *pt = voxel_points_[j];

            if (pt == nullptr) continue;
            if (pt->obs_.size() == 0) continue;

            // sub_map_ray.push_back(pt); // cloud_visual_sub_map
            // add_sample = true;

            V3D norm_vec(new_frame_->T_f_w_.rotationMatrix() * pt->normal_);
            V3D dir(new_frame_->T_f_w_ * pt->pos_);
            if (dir[2] < 0) continue;
            dir.normalize();
            // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 约 70°，0.17 约 80°，0.08 约 85°

            V2D pc(new_frame_->w2c(pt->pos_));

            if (new_frame_->cam_->isInFrame(pc.cast<int>(), border_))
            {
              // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(255, 255, 0), -1, 8); 
              // sub_map_ray_fov.push_back(pt);

              voxel_in_fov = true;
              int index = static_cast<int>(pc[1] / grid_size_) * grid_n_width_ + static_cast<int>(pc[0] / grid_size_);
              grid_num_[index] = TYPE_MAP;
              Vector3d obs_vec(new_frame_->pos() - pt->pos_);

              float cur_dist = obs_vec.norm();

              if (cur_dist <= map_dist_[index])
              {
                map_dist_[index] = cur_dist;
                retrieve_voxel_points_[index] = pt;
              }
            }
          }

          if (voxel_in_fov) sub_feat_map_[sample_pos] = 0;
          break;
        }
        else
        {
          VoxelIndex sample_pos(loc_xyz[0], loc_xyz[1], loc_xyz[2]);
          auto iter = plane_map.find(sample_pos);
          if (iter != plane_map.end())
          {
            VoxelOctoTree *current_octo;
            current_octo = iter->second->findCorrespond(sample_point_w);
            if (current_octo->plane_ptr_->is_plane)
            {
              CovariancePoint plane_center;
              VoxelPlane &plane = *current_octo->plane_ptr_;
              plane_center.point_w = plane.center;
              plane_center.normal = plane.normal;
              visual_submap_->add_from_voxel_map.push_back(plane_center);
              break;
            }
          }
        }
      }
      // if(add_sample) sample_points.push_back(sample_points_temp);
    }
  }

  for (auto &key : delete_key_list)
  {
    sub_feat_map_.erase(key);
  }

  // double t2 = omp_get_wtime();

  // cout<<"B. feat_map.find: "<<t2-t1<<endl;

  // double t_2, t_3, t_4, t_5;
  // t_2=t_3=t_4=t_5=0;

  for (int i = 0; i < length_; i++)
  {
    if (grid_num_[i] == TYPE_MAP)
    {
      // double t_1 = omp_get_wtime();

      VisualMapPoint *pt = retrieve_voxel_points_[i];
      // visual_sub_map_cur.push_back(pt); // before

      V2D pc(new_frame_->w2c(pt->pos_));

      // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 0, 255), -1, 8); // 稀疏对齐跟踪点

      V3D pt_cam(new_frame_->w2f(pt->pos_));
      bool depth_continous = false;
      for (int u = -patch_size_half_; u <= patch_size_half_; u++)
      {
        for (int v = -patch_size_half_; v <= patch_size_half_; v++)
        {
          if (u == 0 && v == 0) continue;

          float depth = it[width_ * (v + int(pc[1])) + u + int(pc[0])];

          if (depth == 0.) continue;

          double delta_dist = abs(pt_cam[2] - depth);

          if (delta_dist > 0.5)
          {
            depth_continous = true;
            break;
          }
        }
        if (depth_continous) break;
      }
      if (depth_continous) continue; // patch 邻域深度跳变超过 0.5 m，当作遮挡边缘

      // t_2 += omp_get_wtime() - t_1;

      // t_1 = omp_get_wtime();
      PatchObservation *ref_ftr;
      std::vector<float> patch_wrap(warp_len_);

      int search_level_;
      Matrix2d A_cur_ref_zero;

      if (!pt->is_normal_initialized_) continue;

      if (normal_en_)
      {
        float phtometric_errors_min = std::numeric_limits<float>::max();

        if (pt->obs_.size() == 1)
        {
          ref_ftr = *pt->obs_.begin();
          pt->ref_patch_ = ref_ftr;
          pt->has_ref_patch_ = true;
        }
        else if (!pt->has_ref_patch_)
        {
          for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite; ++it)
          {
            PatchObservation *ref_patch_temp = *it;
            float *patch_temp = ref_patch_temp->patch;
            float phtometric_errors = 0.0;
            int count = 0;
            for (auto itm = pt->obs_.begin(), itme = pt->obs_.end(); itm != itme; ++itm)
            {
              if ((*itm)->id == ref_patch_temp->id) continue;
              float *patch_cache = (*itm)->patch;

              for (int ind = 0; ind < patch_size_total_; ind++)
              {
                phtometric_errors += (patch_temp[ind] - patch_cache[ind]) * (patch_temp[ind] - patch_cache[ind]);
              }
              count++;
            }
            phtometric_errors = phtometric_errors / count;
            if (phtometric_errors < phtometric_errors_min)
            {
              phtometric_errors_min = phtometric_errors;
              ref_ftr = ref_patch_temp;
            }
          }
          pt->ref_patch_ = ref_ftr;
          pt->has_ref_patch_ = true;
        }
        else { ref_ftr = pt->ref_patch_; }
      }
      else
      {
        if (!pt->getCloseViewObs(new_frame_->pos(), ref_ftr, pc)) continue;
      }

      if (normal_en_)
      {
        V3D norm_vec = (ref_ftr->T_f_w.rotationMatrix() * pt->normal_).normalized();
        
        V3D pf(ref_ftr->T_f_w * pt->pos_);
        // V3D pf_norm = pf.normalized();
        
        // double cos_theta = norm_vec.dot(pf_norm);
        // if(cos_theta < 0) norm_vec = -norm_vec;
        // if (abs(cos_theta) < 0.08) continue; // 0.5 约 60°，0.34 约 70°，0.17 约 80°，0.08 约 85°

        Sophus::SE3d T_cur_ref = new_frame_->T_f_w_ * ref_ftr->T_f_w.inverse();

        getWarpMatrixAffineHomography(*cam_, ref_ftr->px, pf, norm_vec, T_cur_ref, 0, A_cur_ref_zero);

        search_level_ = getBestSearchLevel(A_cur_ref_zero, 2);
      }
      else
      {
        auto iter_warp = warp_map_.find(ref_ftr->id);
        if (iter_warp != warp_map_.end())
        {
          search_level_ = iter_warp->second->search_level_;
          A_cur_ref_zero = iter_warp->second->a_cur_ref_;
        }
        else
        {
          getWarpMatrixAffine(*cam_, ref_ftr->px, ref_ftr->f, (ref_ftr->pos() - pt->pos_).norm(), new_frame_->T_f_w_ * ref_ftr->T_f_w.inverse(),
                              ref_ftr->level, 0, patch_size_half_, A_cur_ref_zero);

          search_level_ = getBestSearchLevel(A_cur_ref_zero, 2);

          PatchWarp *ot = new PatchWarp(search_level_, A_cur_ref_zero);
          warp_map_[ref_ftr->id] = ot;
        }
      }
      // t_4 += omp_get_wtime() - t_1;

      // t_1 = omp_get_wtime();

      for (int pyramid_level = 0; pyramid_level <= patch_pyrimid_level_ - 1; pyramid_level++)
      {
        warpAffine(A_cur_ref_zero, ref_ftr->img, ref_ftr->px, ref_ftr->level, search_level_, pyramid_level, patch_size_half_, patch_wrap.data());
      }

      getImagePatch(img, pc, patch_buffer_.data(), 0);

      // 光度误差：参考块和当前块各自乘曝光倒数后再比。
      float error = 0.0;
      for (int ind = 0; ind < patch_size_total_; ind++)
      {
        error += (ref_ftr->inv_expo_time * patch_wrap[ind] - state_->inv_expo_time * patch_buffer_[ind]) *
                 (ref_ftr->inv_expo_time * patch_wrap[ind] - state_->inv_expo_time * patch_buffer_[ind]);
      }

      if (ncc_en_)
      {
        double ncc = calculateNcc(patch_wrap.data(), patch_buffer_.data(), patch_size_total_);
        if (ncc < ncc_thre_)
        {
          // grid_num[i] = TYPE_UNKNOWN;
          continue;
        }
      }

      if (error > outlier_threshold_ * patch_size_total_) continue;

      visual_submap_->voxel_points.push_back(pt);
      visual_submap_->propa_errors.push_back(error);
      visual_submap_->search_levels.push_back(search_level_);
      visual_submap_->errors.push_back(error);
      visual_submap_->warp_patch.push_back(patch_wrap);
      visual_submap_->inv_expo_list.push_back(ref_ftr->inv_expo_time);

      // t_5 += omp_get_wtime() - t_1;
    }
  }
  total_points_ = visual_submap_->voxel_points.size();

  // double t3 = omp_get_wtime();
  // cout<<"C. addTrackedPatchSet: "<<t3-t2<<endl;
  // cout<<"depthcontinuous: C1 "<<t_2<<" C2 "<<t_3<<" C3 "<<t_4<<" C4
  // "<<t_5<<endl;
  printf("[ VIO ] Retrieve %d points from visual sparse map\n", total_points_);
}

// 在还没有地图点的格子里，从当前激光点（及光线投射补点）选 Shi-Tomasi 响应最大的，建成视觉地图点。
void VioManager::generateVisualMapPoints(cv::Mat img, vector<CovariancePoint> &pg)
{
  if (pg.size() <= 10) return;

  // double t0 = omp_get_wtime();
  for (int i = 0; i < pg.size(); i++)
  {
    if (pg[i].normal == V3D(0, 0, 0)) continue;

    V3D pt = pg[i].point_w;
    V2D pc(new_frame_->w2c(pt));

    if (new_frame_->cam_->isInFrame(pc.cast<int>(), border_)) // 边界留出图像块半宽
    {
      int index = static_cast<int>(pc[1] / grid_size_) * grid_n_width_ + static_cast<int>(pc[0] / grid_size_);

      if (grid_num_[index] != TYPE_MAP)
      {
        float cur_value = vk::shiTomasiScore(img, pc[0], pc[1]);
        // if (cur_value < 5) continue;
        if (cur_value > scan_value_[index])
        {
          scan_value_[index] = cur_value;
          append_voxel_points_[index] = pg[i];
          grid_num_[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  for (int j = 0; j < visual_submap_->add_from_voxel_map.size(); j++)
  {
    V3D pt = visual_submap_->add_from_voxel_map[j].point_w;
    V2D pc(new_frame_->w2c(pt));

    if (new_frame_->cam_->isInFrame(pc.cast<int>(), border_)) // 边界留出图像块半宽
    {
      int index = static_cast<int>(pc[1] / grid_size_) * grid_n_width_ + static_cast<int>(pc[0] / grid_size_);

      if (grid_num_[index] != TYPE_MAP)
      {
        float cur_value = vk::shiTomasiScore(img, pc[0], pc[1]);
        if (cur_value > scan_value_[index])
        {
          scan_value_[index] = cur_value;
          append_voxel_points_[index] = visual_submap_->add_from_voxel_map[j];
          grid_num_[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  // double t_b1 = omp_get_wtime() - t0;
  // t0 = omp_get_wtime();

  int add = 0;
  for (int i = 0; i < length_; i++)
  {
    if (grid_num_[i] == TYPE_POINTCLOUD) // && (scan_value[i]>=50))
    {
      CovariancePoint pt_var = append_voxel_points_[i];
      V3D pt = pt_var.point_w;

      V3D norm_vec(new_frame_->T_f_w_.rotationMatrix() * pt_var.normal);
      V3D dir(new_frame_->T_f_w_ * pt);
      dir.normalize();
      double cos_theta = dir.dot(norm_vec);
      // if(std::fabs(cos_theta)<0.34) continue; // 约 70°
      V2D pc(new_frame_->w2c(pt));

      float *patch = new float[patch_size_total_];
      getImagePatch(img, pc, patch, 0);

      VisualMapPoint *pt_new = new VisualMapPoint(pt);

      Vector3d f = cam_->cam2world(pc);
      PatchObservation *ftr_new = new PatchObservation(pt_new, patch, pc, f, new_frame_->T_f_w_, 0);
      ftr_new->img = img;
      ftr_new->id = new_frame_->id_;
      ftr_new->inv_expo_time = state_->inv_expo_time;

      pt_new->addFrameRef(ftr_new);
      pt_new->covariance_ = pt_var.var;
      pt_new->is_normal_initialized_ = true;

      if (cos_theta < 0) { pt_new->normal_ = -pt_var.normal; }
      else { pt_new->normal_ = pt_var.normal; }
      
      pt_new->previous_normal_ = pt_new->normal_;

      insertPointIntoVoxelMap(pt_new);
      add += 1;
      // map_cur_frame.push_back(pt_new);
    }
  }

  // double t_b2 = omp_get_wtime() - t0;

  printf("[ VIO ] Append %d new visual map points\n", add);
  // printf("pg.size: %d \n", pg.size());
  // printf("B1. : %.6lf \n", t_b1);
  // printf("B2. : %.6lf \n", t_b2);
}

// 位姿变化、像素位移足够大时，给已跟踪点追加新的参考块。观测过多则删掉得分最低的。
// 位姿或像素位移够大时，给未收敛点追加当前帧观测。观测超过 30 个则丢掉得分最低的。
void VioManager::updateVisualMapPoints(cv::Mat img)
{
  if (total_points_ == 0) return;

  int update_num = 0;
  Sophus::SE3d pose_cur = new_frame_->T_f_w_;
  for (int i = 0; i < total_points_; i++)
  {
    VisualMapPoint *pt = visual_submap_->voxel_points[i];
    if (pt == nullptr) continue;
    if (pt->is_converged_)
    { 
      pt->deleteNonRefPatchFeatures();
      continue;
    }

    V2D pc(new_frame_->w2c(pt->pos_));
    bool add_flag = false;
    
    float *patch_temp = new float[patch_size_total_];
    getImagePatch(img, pc, patch_temp, 0);
    // TODO: 还可以加上距离和视角条件。
    // 步骤 1：时间间隔。当前未启用。
    PatchObservation *last_feature = pt->obs_.back();
    // if(new_frame_->id_ >= last_feature->id + 10) add_flag = true; // 10

    // 步骤 2：相对上一观测的平移或转角够大。
    Sophus::SE3d pose_ref = last_feature->T_f_w;
    Sophus::SE3d delta_pose = pose_ref * pose_cur.inverse();
    double delta_p = delta_pose.translation().norm();
    double delta_theta = (delta_pose.rotationMatrix().trace() > 3.0 - 1e-6) ? 0.0 : std::acos(0.5 * (delta_pose.rotationMatrix().trace() - 1));
    if (delta_p > 0.5 || delta_theta > 0.3) add_flag = true; // 0.5 || 0.3

    // 步骤 3：像素位移超过 40。
    Vector2d last_px = last_feature->px;
    double pixel_dist = (pc - last_px).norm();
    if (pixel_dist > 40) add_flag = true;

    // 每个点最多保留 30 个观测。
    if (pt->obs_.size() >= 30)
    {
      PatchObservation *ref_ftr;
      pt->findMinScoreFeature(new_frame_->pos(), ref_ftr);
      pt->deleteFeatureRef(ref_ftr);
      // cout<<"pt->obs_.size() exceed 20 !!!!!!"<<endl;
    }
    if (add_flag)
    {
      update_num += 1;
      update_flag_[i] = 1;
      Vector3d f = cam_->cam2world(pc);
      PatchObservation *ftr_new = new PatchObservation(pt, patch_temp, pc, f, new_frame_->T_f_w_, visual_submap_->search_levels[i]);
      ftr_new->img = img;
      ftr_new->id = new_frame_->id_;
      ftr_new->inv_expo_time = state_->inv_expo_time;
      pt->addFrameRef(ftr_new);
    }
  }
  printf("[ VIO ] Update %d points in visual submap\n", update_num);
}

// 用法向对应的激光平面刷新视觉点法向；观测足够且法向稳定则标为收敛。
// 参考块选 NCC 与视角余弦之和最大的那一块。
void VioManager::updateReferencePatch(const unordered_map<VoxelIndex, VoxelOctoTree *> &plane_map)
{
  if (total_points_ == 0) return;

  for (int i = 0; i < visual_submap_->voxel_points.size(); i++)
  {
    VisualMapPoint *pt = visual_submap_->voxel_points[i];

    if (!pt->is_normal_initialized_) continue;
    if (pt->is_converged_) continue;
    if (pt->obs_.size() <= 5) continue;
    if (update_flag_[i] == 0) continue;

    const V3D &p_w = pt->pos_;
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_w[j] / 0.5;
      if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0; }
    }
    VoxelIndex position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = plane_map.find(position);
    if (iter != plane_map.end())
    {
      VoxelOctoTree *current_octo;
      current_octo = iter->second->findCorrespond(p_w);
      if (current_octo->plane_ptr_->is_plane)
      {
        VoxelPlane &plane = *current_octo->plane_ptr_;
        float dis_to_plane = plane.normal(0) * p_w(0) + plane.normal(1) * p_w(1) + plane.normal(2) * p_w(2) + plane.d;
        float dis_to_plane_abs = fabs(dis_to_plane);
        float dis_to_center = (plane.center(0) - p_w(0)) * (plane.center(0) - p_w(0)) +
                              (plane.center(1) - p_w(1)) * (plane.center(1) - p_w(1)) + (plane.center(2) - p_w(2)) * (plane.center(2) - p_w(2));
        float range_dis = sqrt(dis_to_center - dis_to_plane * dis_to_plane);
        if (range_dis <= 3 * plane.radius)
        {
          Eigen::Matrix<double, 1, 6> j_nq;
          j_nq.block<1, 3>(0, 0) = p_w - plane.center;
          j_nq.block<1, 3>(0, 3) = -plane.normal;
          double sigma_l = j_nq * plane.plane_var * j_nq.transpose();
          sigma_l += plane.normal.transpose() * pt->covariance_ * plane.normal;

          if (dis_to_plane_abs < 3 * sqrt(sigma_l))
          {
            // V3D norm_vec(new_frame_->T_f_w_.rotationMatrix() * plane.normal);
            // V3D pf(new_frame_->T_f_w_ * pt->pos_);
            // V3D pf_ref(pt->ref_patch->T_f_w_ * pt->pos_);
            // V3D norm_vec_ref(pt->ref_patch->T_f_w_.rotationMatrix() *
            // plane.normal); double cos_ref = pf_ref.dot(norm_vec_ref);
            
            if (pt->previous_normal_.dot(plane.normal) < 0) { pt->normal_ = -plane.normal; }
            else { pt->normal_ = plane.normal; }

            double normal_update = (pt->normal_ - pt->previous_normal_).norm();

            pt->previous_normal_ = pt->normal_;

            if (normal_update < 0.0001 && pt->obs_.size() > 10)
            {
              pt->is_converged_ = true;
              // visual_converged_point.push_back(pt);
            }
          }
        }
      }
    }

    float score_max = -1000.;
    for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite; ++it)
    {
      PatchObservation *ref_patch_temp = *it;
      float *patch_temp = ref_patch_temp->patch;
      float NCC_up = 0.0;
      float NCC_down1 = 0.0;
      float NCC_down2 = 0.0;
      float ncc = 0.0;
      float score = 0.0;
      int count = 0;

      V3D pf = ref_patch_temp->T_f_w * pt->pos_;
      V3D norm_vec = ref_patch_temp->T_f_w.rotationMatrix() * pt->normal_;
      pf.normalize();
      double cos_angle = pf.dot(norm_vec);
      // if(fabs(cos_angle) < 0.86) continue; // 约 20°

      float ref_mean;
      if (abs(ref_patch_temp->mean) < 1e-6)
      {
        float ref_sum = std::accumulate(patch_temp, patch_temp + patch_size_total_, 0.0);
        ref_mean = ref_sum / patch_size_total_;
        ref_patch_temp->mean = ref_mean;
      }

      for (auto itm = pt->obs_.begin(), itme = pt->obs_.end(); itm != itme; ++itm)
      {
        if ((*itm)->id == ref_patch_temp->id) continue;
        float *patch_cache = (*itm)->patch;

        float other_mean;
        if (abs((*itm)->mean) < 1e-6)
        {
          float other_sum = std::accumulate(patch_cache, patch_cache + patch_size_total_, 0.0);
          other_mean = other_sum / patch_size_total_;
          (*itm)->mean = other_mean;
        }

        for (int ind = 0; ind < patch_size_total_; ind++)
        {
          NCC_up += (patch_temp[ind] - ref_mean) * (patch_cache[ind] - other_mean);
          NCC_down1 += (patch_temp[ind] - ref_mean) * (patch_temp[ind] - ref_mean);
          NCC_down2 += (patch_cache[ind] - other_mean) * (patch_cache[ind] - other_mean);
        }
        ncc += fabs(NCC_up / sqrt(NCC_down1 * NCC_down2));
        count++;
      }

      ncc = ncc / count;

      score = ncc + cos_angle;

      ref_patch_temp->score = score;

      if (score > score_max)
      {
        score_max = score;
        pt->ref_patch_ = ref_patch_temp;
        pt->has_ref_patch_ = true;
      }
    }

  }
}

// 一帧视觉更新：缩放并转灰 → 从视觉地图取点 → 光度迭代 → 建新点 → 更新观测和参考块。
void VioManager::processFrame(cv::Mat &img, vector<CovariancePoint> &pg, const unordered_map<VoxelIndex, VoxelOctoTree *> & feat_map_, double img_time)
{
  if (width_ != img.cols || height_ != img.rows)
  {
    if (img.empty()) printf("[ VIO ] Empty Image!\n");
    cv::resize(img, img, cv::Size(img.cols * image_resize_factor_, img.rows * image_resize_factor_), 0, 0, CV_INTER_LINEAR);
  }
  img_rgb_ = img.clone();
  img_cp_ = img.clone();
  // img_test = img.clone();

  if (img.channels() == 3) cv::cvtColor(img, img, CV_BGR2GRAY);

  new_frame_.reset(new CameraFrame(cam_, img));
  updateFrameState(*state_);
  
  resetGrid();

  double t1 = omp_get_wtime();

  retrieveFromVisualSparseMap(img, pg, feat_map_);

  double t2 = omp_get_wtime();

  computeJacobianAndUpdateEkf(img);

  double t3 = omp_get_wtime();

  generateVisualMapPoints(img, pg);

  double t4 = omp_get_wtime();
  
  plotTrackedPoints();

  if (plot_flag_) projectPatchFromRefToCur(feat_map_);

  double t5 = omp_get_wtime();

  updateVisualMapPoints(img);

  double t6 = omp_get_wtime();

  updateReferencePatch(feat_map_);

  double t7 = omp_get_wtime();
  
  if(colmap_output_en_)  dumpDataForColmap();

  frame_count_++;
  ave_total_ = ave_total_ * (frame_count_ - 1) / frame_count_ + (t7 - t1 - (t5 - t4)) / frame_count_;

  // printf("[ VIO ] feat_map.size(): %zu\n", feat_map.size());
  // printf("\033[1;32m[ VIO time ]: current frame: retrieveFromVisualSparseMap time: %.6lf secs.\033[0m\n", t2 - t1);
  // printf("\033[1;32m[ VIO time ]: current frame: computeJacobianAndUpdateEKF time: %.6lf secs, comp H: %.6lf secs, ekf: %.6lf secs.\033[0m\n", t3 - t2, computeH, ekf_time);
  // printf("\033[1;32m[ VIO time ]: current frame: generateVisualMapPoints time: %.6lf secs.\033[0m\n", t4 - t3);
  // printf("\033[1;32m[ VIO time ]: current frame: updateVisualMapPoints time: %.6lf secs.\033[0m\n", t6 - t5);
  // printf("\033[1;32m[ VIO time ]: current frame: updateReferencePatch time: %.6lf secs.\033[0m\n", t7 - t6);
  // printf("\033[1;32m[ VIO time ]: current total time: %.6lf, average total time: %.6lf secs.\033[0m\n", t7 - t1 - (t5 - t4), ave_total);

  // ave_build_residual_time = ave_build_residual_time * (frame_count - 1) / frame_count + (t2 - t1) / frame_count;
  // ave_ekf_time = ave_ekf_time * (frame_count - 1) / frame_count + (t3 - t2) / frame_count;
 
  // cout << BLUE << "ave_build_residual_time: " << ave_build_residual_time << RESET << endl;
  // cout << BLUE << "ave_ekf_time: " << ave_ekf_time << RESET << endl;
  
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                         VIO Time                            |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27zu |\033[0m\n", "Sparse Map Size", feat_map_.size());
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "retrieveFromVisualSparseMap", t2 - t1);
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "computeJacobianAndUpdateEKF", t3 - t2);
  printf("\033[1;32m| %-27s   | %-27lf |\033[0m\n", "-> computeJacobian", compute_jacobian_time_);
  printf("\033[1;32m| %-27s   | %-27lf |\033[0m\n", "-> updateEKF", update_ekf_time_);
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "generateVisualMapPoints", t4 - t3);
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "updateVisualMapPoints", t6 - t5);
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "updateReferencePatch", t7 - t6);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Current Total Time", t7 - t1 - (t5 - t4));
  printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Average Total Time", ave_total_);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  // std::string text = std::to_string(int(1 / (t7 - t1 - (t5 - t4)))) + " HZ";
  // cv::Point2f origin;
  // origin.x = 20;
  // origin.y = 20;
  // cv::putText(img_cp, text, origin, cv::FONT_HERSHEY_COMPLEX, 0.6, cv::Scalar(255, 255, 255), 1, 8, 0);
  // cv::imwrite("/home/chunran/Desktop/raycasting/" + std::to_string(new_frame_->id_) + ".png", img_cp);
}

