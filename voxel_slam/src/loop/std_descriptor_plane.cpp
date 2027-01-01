#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"

using namespace std;

/** @brief 按 voxel_size_ 哈希入体素，再逐体素拟合平面 */
void StdManager::initVoxelMap(const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                              std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & voxel_map)
{
  uint plsize = input_cloud->size();
  for (uint i = 0; i < plsize; i++)
  {
    Eigen::Vector3d p_c(input_cloud->points[i].x, input_cloud->points[i].y,
                        input_cloud->points[i].z);
    double loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_c[j] / config_setting_.voxel_size_;
      if (loc_xyz[j] < 0)
      {
        loc_xyz[j] -= 1.0;
      }
    }
    BtcVoxelLoc position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
    auto iter = voxel_map.find(position);
    if (iter != voxel_map.end())
    {
      voxel_map[position]->voxel_points_.push_back(p_c);
    }
    else
    {
      BTCOctoTree * octo_tree = new BTCOctoTree(config_setting_);
      voxel_map[position] = octo_tree;
      voxel_map[position]->voxel_points_.push_back(p_c);
    }
  }
  std::vector<std::unordered_map<BtcVoxelLoc, BTCOctoTree *>::iterator> iter_list;
  std::vector<size_t> index;
  size_t i = 0;
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); ++iter)
  {
    index.push_back(i);
    i++;
    iter_list.push_back(iter);
    // iter->second->initOctoTree();
  }
  // std::for_each(
  //     std::execution::par_unseq, index.begin(), index.end(),
  //     [&](const size_t &i) { iter_list[i]->second->initOctoTree(); });

  for (const size_t & i : index)
    iter_list[i]->second->initOctoTree();
}

/** @brief 收集已判定为平面的中心与法向 */
void StdManager::getPlane(const std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & voxel_map,
                          pcl::PointCloud<pcl::PointXYZINormal>::Ptr & plane_cloud)
{
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++)
  {
    if (iter->second->plane_ptr_->is_plane_)
    {
      pcl::PointXYZINormal pi;
      pi.x = iter->second->plane_ptr_->center_[0];
      pi.y = iter->second->plane_ptr_->center_[1];
      pi.z = iter->second->plane_ptr_->center_[2];
      pi.normal_x = iter->second->plane_ptr_->normal_[0];
      pi.normal_y = iter->second->plane_ptr_->normal_[1];
      pi.normal_z = iter->second->plane_ptr_->normal_[2];
      plane_cloud->push_back(pi);
    }
  }
}

/** @brief 按法向/距离聚类相近平面，合并后作为投影平面 */
void StdManager::getProjectPlane(std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & voxel_map,
                                 std::vector<BTCPlane *> & project_plane_list)
{
  std::vector<BTCPlane *> origin_list;
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++)
  {
    if (iter->second->plane_ptr_->is_plane_)
    {
      origin_list.push_back(iter->second->plane_ptr_);
    }
  }
  for (size_t i = 0; i < origin_list.size(); i++)
    origin_list[i]->id_ = 0;
  int current_id = 1;
  for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--)
  {
    for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++)
    {
      Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
      Eigen::Vector3d normal_add = (*iter)->normal_ + (*iter2)->normal_;
      double dis1 = fabs((*iter)->normal_(0) * (*iter2)->center_(0) +
                         (*iter)->normal_(1) * (*iter2)->center_(1) +
                         (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
      double dis2 = fabs((*iter2)->normal_(0) * (*iter)->center_(0) +
                         (*iter2)->normal_(1) * (*iter)->center_(1) +
                         (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
      if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
          normal_add.norm() < config_setting_.plane_merge_normal_thre_)
        if (dis1 < config_setting_.plane_merge_dis_thre_ &&
            dis2 < config_setting_.plane_merge_dis_thre_)
        {
          if ((*iter)->id_ == 0 && (*iter2)->id_ == 0)
          {
            (*iter)->id_ = current_id;
            (*iter2)->id_ = current_id;
            current_id++;
          }
          else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
            (*iter)->id_ = (*iter2)->id_;
          else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
            (*iter2)->id_ = (*iter)->id_;
        }
    }
  }
  std::vector<BTCPlane *> merge_list;
  std::vector<int> merge_flag;

  for (size_t i = 0; i < origin_list.size(); i++)
  {
    auto it = std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
    if (it != merge_flag.end())
      continue;
    if (origin_list[i]->id_ == 0)
    {
      continue;
    }
    BTCPlane * mergePlane = new BTCPlane;
    (*mergePlane) = (*origin_list[i]);
    bool is_merge = false;
    for (size_t j = 0; j < origin_list.size(); j++)
    {
      if (i == j)
        continue;
      if (origin_list[j]->id_ == origin_list[i]->id_)
      {
        is_merge = true;
        Eigen::Matrix3d P_PT1 =
          (mergePlane->covariance_ + mergePlane->center_ * mergePlane->center_.transpose()) *
          mergePlane->points_size_;
        Eigen::Matrix3d P_PT2 = (origin_list[j]->covariance_ +
                                 origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
                                origin_list[j]->points_size_;
        Eigen::Vector3d merge_center = (mergePlane->center_ * mergePlane->points_size_ +
                                        origin_list[j]->center_ * origin_list[j]->points_size_) /
                                       (mergePlane->points_size_ + origin_list[j]->points_size_);
        Eigen::Matrix3d merge_covariance =
          (P_PT1 + P_PT2) / (mergePlane->points_size_ + origin_list[j]->points_size_) -
          merge_center * merge_center.transpose();
        mergePlane->covariance_ = merge_covariance;
        mergePlane->center_ = merge_center;
        mergePlane->points_size_ = mergePlane->points_size_ + origin_list[j]->points_size_;
        mergePlane->sub_plane_num_++;
        // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
        //   mergePlane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
        // }
        Eigen::EigenSolver<Eigen::Matrix3d> es(mergePlane->covariance_);
        Eigen::Matrix3cd evecs = es.eigenvectors();
        Eigen::Vector3cd evals = es.eigenvalues();
        Eigen::Vector3d evalsReal;
        evalsReal = evals.real();
        Eigen::Matrix3f::Index evalsMin, evalsMax;
        evalsReal.rowwise().sum().minCoeff(&evalsMin);
        evalsReal.rowwise().sum().maxCoeff(&evalsMax);
        Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
        mergePlane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
          evecs.real()(2, evalsMin);
        mergePlane->radius_ = sqrt(evalsReal(evalsMax));
        mergePlane->d_ = -(mergePlane->normal_(0) * mergePlane->center_(0) +
                           mergePlane->normal_(1) * mergePlane->center_(1) +
                           mergePlane->normal_(2) * mergePlane->center_(2));
        mergePlane->p_center_.x = mergePlane->center_(0);
        mergePlane->p_center_.y = mergePlane->center_(1);
        mergePlane->p_center_.z = mergePlane->center_(2);
        mergePlane->p_center_.normal_x = mergePlane->normal_(0);
        mergePlane->p_center_.normal_y = mergePlane->normal_(1);
        mergePlane->p_center_.normal_z = mergePlane->normal_(2);
      }
    }
    if (is_merge)
    {
      merge_flag.push_back(mergePlane->id_);
      merge_list.push_back(mergePlane);
    }
  }
  project_plane_list = merge_list;
}

/** @brief 二次合并：同组平面加权协方差/中心后重估法向 */
void StdManager::mergePlane(std::vector<BTCPlane *> & origin_list,
                            std::vector<BTCPlane *> & merge_plane_list)
{
  if (origin_list.size() == 1)
  {
    merge_plane_list = origin_list;
    return;
  }
  for (size_t i = 0; i < origin_list.size(); i++)
    origin_list[i]->id_ = 0;
  int current_id = 1;
  for (auto iter = origin_list.end() - 1; iter != origin_list.begin(); iter--)
  {
    for (auto iter2 = origin_list.begin(); iter2 != iter; iter2++)
    {
      Eigen::Vector3d normal_diff = (*iter)->normal_ - (*iter2)->normal_;
      Eigen::Vector3d normal_add = (*iter)->normal_ + (*iter2)->normal_;
      double dis1 = fabs((*iter)->normal_(0) * (*iter2)->center_(0) +
                         (*iter)->normal_(1) * (*iter2)->center_(1) +
                         (*iter)->normal_(2) * (*iter2)->center_(2) + (*iter)->d_);
      double dis2 = fabs((*iter2)->normal_(0) * (*iter)->center_(0) +
                         (*iter2)->normal_(1) * (*iter)->center_(1) +
                         (*iter2)->normal_(2) * (*iter)->center_(2) + (*iter2)->d_);
      if (normal_diff.norm() < config_setting_.plane_merge_normal_thre_ ||
          normal_add.norm() < config_setting_.plane_merge_normal_thre_)
        if (dis1 < config_setting_.plane_merge_dis_thre_ &&
            dis2 < config_setting_.plane_merge_dis_thre_)
        {
          if ((*iter)->id_ == 0 && (*iter2)->id_ == 0)
          {
            (*iter)->id_ = current_id;
            (*iter2)->id_ = current_id;
            current_id++;
          }
          else if ((*iter)->id_ == 0 && (*iter2)->id_ != 0)
            (*iter)->id_ = (*iter2)->id_;
          else if ((*iter)->id_ != 0 && (*iter2)->id_ == 0)
            (*iter2)->id_ = (*iter)->id_;
        }
    }
  }
  std::vector<int> merge_flag;

  for (size_t i = 0; i < origin_list.size(); i++)
  {
    auto it = std::find(merge_flag.begin(), merge_flag.end(), origin_list[i]->id_);
    if (it != merge_flag.end())
      continue;
    if (origin_list[i]->id_ == 0)
    {
      merge_plane_list.push_back(origin_list[i]);
      continue;
    }
    BTCPlane * mergePlane = new BTCPlane;
    (*mergePlane) = (*origin_list[i]);
    bool is_merge = false;
    for (size_t j = 0; j < origin_list.size(); j++)
    {
      if (i == j)
        continue;
      if (origin_list[j]->id_ == origin_list[i]->id_)
      {
        is_merge = true;
        Eigen::Matrix3d P_PT1 =
          (mergePlane->covariance_ + mergePlane->center_ * mergePlane->center_.transpose()) *
          mergePlane->points_size_;
        Eigen::Matrix3d P_PT2 = (origin_list[j]->covariance_ +
                                 origin_list[j]->center_ * origin_list[j]->center_.transpose()) *
                                origin_list[j]->points_size_;
        Eigen::Vector3d merge_center = (mergePlane->center_ * mergePlane->points_size_ +
                                        origin_list[j]->center_ * origin_list[j]->points_size_) /
                                       (mergePlane->points_size_ + origin_list[j]->points_size_);
        Eigen::Matrix3d merge_covariance =
          (P_PT1 + P_PT2) / (mergePlane->points_size_ + origin_list[j]->points_size_) -
          merge_center * merge_center.transpose();
        mergePlane->covariance_ = merge_covariance;
        mergePlane->center_ = merge_center;
        mergePlane->points_size_ = mergePlane->points_size_ + origin_list[j]->points_size_;
        mergePlane->sub_plane_num_ += origin_list[j]->sub_plane_num_;
        // for (size_t k = 0; k < origin_list[j]->cloud.size(); k++) {
        //   mergePlane->cloud.points.push_back(origin_list[j]->cloud.points[k]);
        // }
        Eigen::EigenSolver<Eigen::Matrix3d> es(mergePlane->covariance_);
        Eigen::Matrix3cd evecs = es.eigenvectors();
        Eigen::Vector3cd evals = es.eigenvalues();
        Eigen::Vector3d evalsReal;
        evalsReal = evals.real();
        Eigen::Matrix3f::Index evalsMin, evalsMax;
        evalsReal.rowwise().sum().minCoeff(&evalsMin);
        evalsReal.rowwise().sum().maxCoeff(&evalsMax);
        Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
        mergePlane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
          evecs.real()(2, evalsMin);
        mergePlane->radius_ = sqrt(evalsReal(evalsMax));
        mergePlane->d_ = -(mergePlane->normal_(0) * mergePlane->center_(0) +
                           mergePlane->normal_(1) * mergePlane->center_(1) +
                           mergePlane->normal_(2) * mergePlane->center_(2));
        mergePlane->p_center_.x = mergePlane->center_(0);
        mergePlane->p_center_.y = mergePlane->center_(1);
        mergePlane->p_center_.z = mergePlane->center_(2);
        mergePlane->p_center_.normal_x = mergePlane->normal_(0);
        mergePlane->p_center_.normal_y = mergePlane->normal_(1);
        mergePlane->p_center_.normal_z = mergePlane->normal_(2);
      }
    }
    if (is_merge)
    {
      merge_flag.push_back(mergePlane->id_);
      merge_plane_list.push_back(mergePlane);
    }
  }
}
