#include "mapping/octree.hpp"

using namespace std;

void OctoTree::push(int ord,
                    const PointVar & pv,
                    const Eigen::Vector3d & pw,
                    vector<SlideWindow *> & sws)
{
  voxel_mutex_.lock();
  // 优先从对象池取 SlideWindow，避免频繁 new
  if (sw == nullptr)
  {
    if (sws.size() != 0)
    {
      sw = sws.back();
      sws.pop_back();
      sw->resize(wdsize_);
    }
    else
      sw = new SlideWindow(wdsize_);
  }
  if (!isexist_)
    isexist_ = true;

  int mord = mp_[ord];
  if (layer < map_params_->max_layer)
    sw->points[mord].push_back(pv);
  sw->pcrs_local_[mord].push(pv.pnt);
  pcr_add_.push(pw);
  // 将点协方差传播到 9 维矩协方差并累加
  Eigen::Matrix<double, 9, 9> Bi;
  bfVar(pv, Bi, pw);
  cov_add_ += Bi;
  voxel_mutex_.unlock();
}

void OctoTree::pushFix(PointVar & pv)
{
  if (layer < map_params_->max_layer)
    point_fix_.push_back(pv);
  pcr_fix_.push(pv.pnt);
  pcr_add_.push(pv.pnt);
  Eigen::Matrix<double, 9, 9> Bi;
  bfVar(pv, Bi, pv.pnt);
  cov_add_ += Bi;
}

void OctoTree::pushFixNovar(PointVar & pv)
{
  if (layer < map_params_->max_layer)
    point_fix_.push_back(pv);
  pcr_fix_.push(pv.pnt);
  pcr_add_.push(pv.pnt);
}

bool OctoTree::planeJudge(Eigen::Vector3d & eig_values_)
{
  // return (eig_values_[0] < map_params_->min_eigen_value);
  return (eig_values_[0] < map_params_->min_eigen_value &&
          (eig_values_[0] / eig_values_[2]) < map_params_->plane_eigen_value_thre[layer]);
}

void OctoTree::allocate(int ord,
                        const PointVar & pv,
                        const Eigen::Vector3d & pw,
                        vector<SlideWindow *> & sws)
{
  if (octo_state_ == 0)
  {
    push(ord, pv, pw, sws);
  }
  else
  {
    int xyz[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++)
      if (pw[k] > voxel_center_[k])
        xyz[k] = 1;
    // 按相对体素中心的象限选择子节点索引 0..7
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    if (leaves[leafnum] == nullptr)
    {
      leaves[leafnum] = new OctoTree(layer + 1, wdsize_, map_params_, mp_);
      leaves[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves[leafnum]->quater_length_ = quater_length_ / 2;
    }

    leaves[leafnum]->allocate(ord, pv, pw, sws);
  }
}

void OctoTree::allocateFix(PointVar & pv)
{
  if (octo_state_ == 0)
  {
    pushFixNovar(pv);
  }
  else if (layer < map_params_->max_layer)
  {
    int xyz[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++)
      if (pv.pnt[k] > voxel_center_[k])
        xyz[k] = 1;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    if (leaves[leafnum] == nullptr)
    {
      leaves[leafnum] = new OctoTree(layer + 1, wdsize_, map_params_, mp_);
      leaves[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves[leafnum]->quater_length_ = quater_length_ / 2;
    }

    leaves[leafnum]->allocateFix(pv);
  }
}

void OctoTree::fixDivide(vector<SlideWindow *> & sws)
{
  for (PointVar & pv : point_fix_)
  {
    int xyz[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++)
      if (pv.pnt[k] > voxel_center_[k])
        xyz[k] = 1;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves[leafnum] == nullptr)
    {
      leaves[leafnum] = new OctoTree(layer + 1, wdsize_, map_params_, mp_);
      leaves[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves[leafnum]->quater_length_ = quater_length_ / 2;
    }

    leaves[leafnum]->pushFix(pv);
  }
}

void OctoTree::subdivide(int si, ImuState & xx, vector<SlideWindow *> & sws)
{
  for (PointVar & pv : sw->points[mp_[si]])
  {
    Eigen::Vector3d pw = xx.R * pv.pnt + xx.p;
    int xyz[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++)
      if (pw[k] > voxel_center_[k])
        xyz[k] = 1;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves[leafnum] == nullptr)
    {
      leaves[leafnum] = new OctoTree(layer + 1, wdsize_, map_params_, mp_);
      leaves[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves[leafnum]->quater_length_ = quater_length_ / 2;
    }

    leaves[leafnum]->push(si, pv, pw, sws);
  }
}

void OctoTree::planeUpdate()
{
  // 由点簇矩与 PCA 特征向量传播平面 (n, c) 的 6×6 协方差
  // 最小特征值方向 = 法向
  plane.center = pcr_add_.v / pcr_add_.N;
  int l = 0;
  Eigen::Vector3d u[3] = {eig_vector_.col(0), eig_vector_.col(1), eig_vector_.col(2)};
  double nv = 1.0 / pcr_add_.N;

  Eigen::Matrix<double, 3, 9> u_c;
  u_c.setZero();
  for (int k = 0; k < 3; k++)
    if (k != l)
    {
      Eigen::Matrix3d ukl = u[k] * u[l].transpose();
      Eigen::Matrix<double, 1, 9> fkl;
      fkl.head(6) << ukl(0, 0), ukl(1, 0) + ukl(0, 1), ukl(2, 0) + ukl(0, 2), ukl(1, 1),
        ukl(1, 2) + ukl(2, 1), ukl(2, 2);
      fkl.tail(3) = -(u[k].dot(plane.center) * u[l] + u[l].dot(plane.center) * u[k]);

      u_c += nv / (eig_value_[l] - eig_value_[k]) * u[k] * fkl;
    }

  Eigen::Matrix<double, 3, 9> Jc = u_c * cov_add_;
  plane.plane_var.block<3, 3>(0, 0) = Jc * u_c.transpose();
  Eigen::Matrix3d Jc_N = nv * Jc.block<3, 3>(0, 6);
  plane.plane_var.block<3, 3>(0, 3) = Jc_N;
  plane.plane_var.block<3, 3>(3, 0) = Jc_N.transpose();
  plane.plane_var.block<3, 3>(3, 3) = nv * nv * cov_add_.block<3, 3>(6, 6);
  plane.normal = u[0];
  plane.radius = eig_value_[2];
}

void OctoTree::recut(int win_count_, vector<ImuState> & x_buf_, vector<SlideWindow *> & sws)
{
  if (octo_state_ == 0)
  {
    if (layer >= 0)
    {
      opt_state_ = -1;
      if (pcr_add_.N <= map_params_->min_point[layer])
      {
        plane.is_plane = false;
        return;
      }
      if (!isexist_ || sw == nullptr)
        return;

      // PCA：平面则保留叶节点，否则继续八叉切分
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(pcr_add_.cov());
      eig_value_ = saes.eigenvalues();
      eig_vector_ = saes.eigenvectors();
      plane.is_plane = planeJudge(eig_value_);

      if (plane.is_plane)
      {
        return;
      }
      else if (layer >= map_params_->max_layer)
        return;
    }

    if (pcr_fix_.N != 0)
    {
      fixDivide(sws);
      // point_fix_.clear();
      PVec().swap(point_fix_);
    }

    for (int i = 0; i < win_count_; i++)
      subdivide(i, x_buf_[i], sws);

    // 切分完成：回收 SlideWindow，标记为非叶
    sw->clear();
    sws.push_back(sw);
    sw = nullptr;
    octo_state_ = 1;
  }

  for (int i = 0; i < 8; i++)
    if (leaves[i] != nullptr)
      leaves[i]->recut(win_count_, x_buf_, sws);
}

void OctoTree::margi(int win_count_,
                     int mgsize,
                     vector<ImuState> & x_buf_,
                     const LidarFactor & vox_opt)
{
  if (octo_state_ == 0 && layer >= 0)
  {
    if (!isexist_ || sw == nullptr)
      return;
    voxel_mutex_.lock();
    vector<PointCluster> pcrs_world(wdsize_);
    // pcr_add_ = pcr_fix_;
    // for(int i=0; i<win_count_; i++)
    // if(sw->pcrs_local_[mp_[i]].N != 0)
    // {
    //   pcrs_world[i].transform(sw->pcrs_local_[mp_[i]], x_buf_[i]);
    //   pcr_add_ += pcrs_world[i];
    // }

    if (opt_state_ >= int(vox_opt.pcr_adds_.size()))
    {
      printf("Error: opt_state_: %d %zu\n", opt_state_, vox_opt.pcr_adds_.size());
      voxel_mutex_.unlock();
      return;
    }

    if (opt_state_ >= 0)
    {
      pcr_add_ = vox_opt.pcr_adds_[opt_state_];
      eig_value_ = vox_opt.eig_values_[opt_state_];
      eig_vector_ = vox_opt.eig_vectors_[opt_state_];
      opt_state_ = -1;

      for (int i = 0; i < mgsize; i++)
        if (sw->pcrs_local_[mp_[i]].N != 0)
        {
          pcrs_world[i].transform(sw->pcrs_local_[mp_[i]], x_buf_[i]);
        }
    }
    else
    {
      pcr_add_ = pcr_fix_;
      for (int i = 0; i < win_count_; i++)
        if (sw->pcrs_local_[mp_[i]].N != 0)
        {
          pcrs_world[i].transform(sw->pcrs_local_[mp_[i]], x_buf_[i]);
          pcr_add_ += pcrs_world[i];
        }

      if (plane.is_plane)
      {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(pcr_add_.cov());
        eig_value_ = saes.eigenvalues();
        eig_vector_ = saes.eigenvectors();
      }
    }

    if (pcr_fix_.N < map_params_->max_points && plane.is_plane)
      if (pcr_add_.N - last_num_ >= 5 || last_num_ <= 10)
      {
        planeUpdate();
        last_num_ = pcr_add_.N;
      }

    if (pcr_fix_.N < map_params_->max_points)
    {
      for (int i = 0; i < mgsize; i++)
        if (pcrs_world[i].N != 0)
        {
          pcr_fix_ += pcrs_world[i];
          for (PointVar pv : sw->points[mp_[i]])
          {
            pv.pnt = x_buf_[i].R * pv.pnt + x_buf_[i].p;
            point_fix_.push_back(pv);
          }
        }
    }
    else
    {
      for (int i = 0; i < mgsize; i++)
        if (pcrs_world[i].N != 0)
          pcr_add_ -= pcrs_world[i];

      if (point_fix_.size() != 0)
        PVec().swap(point_fix_);
    }

    for (int i = 0; i < mgsize; i++)
      if (sw->pcrs_local_[mp_[i]].N != 0)
      {
        sw->pcrs_local_[mp_[i]].clear();
        sw->points[mp_[i]].clear();
      }

    if (pcr_fix_.N >= pcr_add_.N)
      isexist_ = false;
    else
      isexist_ = true;

    voxel_mutex_.unlock();
  }
  else
  {
    isexist_ = false;
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
      {
        leaves[i]->margi(win_count_, mgsize, x_buf_, vox_opt);
        isexist_ = isexist_ || leaves[i]->isexist_;
      }
  }
}

void OctoTree::trasOpt(LidarFactor & vox_opt)
{
  if (octo_state_ == 0)
  {
    if (layer >= 0 && isexist_ && plane.is_plane && sw != nullptr)
    {
      if (eig_value_[0] / eig_value_[1] > 0.12)
        return;

      double coe = 1;
      vector<PointCluster> pcrs(wdsize_);
      for (int i = 0; i < wdsize_; i++)
        pcrs[i] = sw->pcrs_local_[mp_[i]];
      opt_state_ = vox_opt.plvec_voxels_.size();
      vox_opt.pushVoxel(pcrs, pcr_fix_, coe, eig_value_, eig_vector_, pcr_add_);
    }
  }
  else
  {
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
        leaves[i]->trasOpt(vox_opt);
  }
}

int OctoTree::match(Eigen::Vector3d & wld,
                    Plane *& pla,
                    double & max_prob,
                    Eigen::Matrix3d & var_wld,
                    double & sigma_d,
                    OctoTree *& oc)
{
  int flag = 0;
  if (octo_state_ == 0)
  {
    if (plane.is_plane)
    {
      float dis_to_plane = fabs(plane.normal.dot(wld - plane.center));
      float dis_to_center = (plane.center - wld).squaredNorm();
      float range_dis = (dis_to_center - dis_to_plane * dis_to_plane);
      if (range_dis <= 3 * 3 * plane.radius)
      {
        Eigen::Matrix<double, 1, 6> J_nq;
        J_nq.block<1, 3>(0, 0) = wld - plane.center;
        J_nq.block<1, 3>(0, 3) = -plane.normal;
        double sigma_l = J_nq * plane.plane_var * J_nq.transpose();
        sigma_l += plane.normal.transpose() * var_wld * plane.normal;
        if (dis_to_plane < 3 * sqrt(sigma_l))
        {
          // float prob = 1 / (sqrt(sigma_l)) * exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
          // if(prob > max_prob)
          {
            oc = this;
            sigma_d = sigma_l;
            // max_prob = prob;
            pla = &plane;
          }

          flag = 1;
        }
      }
    }
  }
  else
  {
    int xyz[3] = {0, 0, 0};
    for (int k = 0; k < 3; k++)
      if (wld[k] > voxel_center_[k])
        xyz[k] = 1;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    // for(int i=0; i<8; i++)
    // if(leaves[i] != nullptr)
    // {
    //   int flg = leaves[i]->match(wld, pla, max_prob, var_wld);
    //   if(i == leafnum)
    //     flag = flg;
    // }

    if (leaves[leafnum] != nullptr)
      flag = leaves[leafnum]->match(wld, pla, max_prob, var_wld, sigma_d, oc);

    // for(int i=0; i<8; i++)
    //   if(leaves[i] != nullptr)
    //     leaves[i]->match(pv, pla, max_prob, var_wld);
  }

  return flag;
}

void OctoTree::trasPtr(vector<OctoTree *> & octos_release_)
{
  if (octo_state_ == 1)
  {
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
      {
        octos_release_.push_back(leaves[i]);
        leaves[i]->trasPtr(octos_release_);
      }
  }
}

void OctoTree::trasDisplay(int win_count_,
                           pcl::PointCloud<PointType> & pl_fixd,
                           pcl::PointCloud<PointType> & pl_wind,
                           vector<ImuState> & x_buf_)
{
  if (octo_state_ == 0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(pcr_add_.cov());
    Eigen::Matrix3d eig_vectors_ = saes.eigenvectors();
    Eigen::Vector3d eig_values_ = saes.eigenvalues();

    PointType ap;
    // ap.intensity = ins;

    if (plane.is_plane)
    {
      // if(pcr_add_.N-pcr_fix_.N < map_params_->min_ba_point) return;
      // if(eig_value_[0]/eig_value_[1] > 0.1)
      //   return;

      // for(PointVar &pv: point_fix_)
      // {
      //   Eigen::Vector3d pvec = pv.pnt;
      //   ap.x = pvec[0];
      //   ap.y = pvec[1];
      //   ap.z = pvec[2];
      //   ap.normal_x = sqrt(eig_values_[0]);
      //   ap.normal_y = sqrt(eig_values_[2] / eig_values_[0]);
      //   ap.normal_z = pcr_add_.N;
      //   ap.curvature = pcr_add_.N - pcr_fix_.N;
      //   pl_fixd.push_back(ap);
      // }

      for (int i = 0; i < win_count_; i++)
        for (PointVar & pv : sw->points[mp_[i]])
        {
          Eigen::Vector3d pvec = x_buf_[i].R * pv.pnt + x_buf_[i].p;
          ap.x = pvec[0];
          ap.y = pvec[1];
          ap.z = pvec[2];
          // ap.normal_x = sqrt(eig_values_[0]);
          // ap.normal_y = sqrt(eig_values_[2] / eig_values_[0]);
          // ap.normal_z = pcr_add_.N;
          // ap.curvature = pcr_add_.N - pcr_fix_.N;
          pl_wind.push_back(ap);
        }
    }
  }
  else
  {
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
        leaves[i]->trasDisplay(win_count_, pl_fixd, pl_wind, x_buf_);
  }
}

bool OctoTree::inside(Eigen::Vector3d & wld)
{
  double hl = quater_length_ * 2;
  return (wld[0] >= voxel_center_[0] - hl && wld[0] <= voxel_center_[0] + hl &&
          wld[1] >= voxel_center_[1] - hl && wld[1] <= voxel_center_[1] + hl &&
          wld[2] >= voxel_center_[2] - hl && wld[2] <= voxel_center_[2] + hl);
}

void OctoTree::clearSlwd(vector<SlideWindow *> & sws)
{
  if (octo_state_ != 0)
  {
    for (int i = 0; i < 8; i++)
      if (leaves[i] != nullptr)
      {
        leaves[i]->clearSlwd(sws);
      }
  }

  if (sw != nullptr)
  {
    sw->clear();
    sws.push_back(sw);
    sw = nullptr;
  }
}
