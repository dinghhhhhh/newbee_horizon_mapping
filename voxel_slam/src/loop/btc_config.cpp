#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"

using namespace std;

void readParameters(ConfigSetting & config_setting)
{
  // Mid360(s) 地面/室内外回环使用原 Voxel-SLAM 非高飞参数。
  config_setting.useful_corner_num_ = 100;
  config_setting.plane_merge_normal_thre_ = 0.1;
  config_setting.plane_merge_dis_thre_ = 0.3;
  config_setting.plane_detection_thre_ = 0.01;
  config_setting.voxel_size_ = 1;
  config_setting.voxel_init_num_ = 10;
  config_setting.proj_plane_num_ = 2;
  config_setting.proj_image_resolution_ = 0.5;
  config_setting.proj_image_high_inc_ = 0.1;
  config_setting.proj_dis_min_ = 0;
  config_setting.proj_dis_max_ = 5;
  config_setting.summary_min_thre_ = 10;
  config_setting.line_filter_enable_ = 1;
  config_setting.touch_filter_enable_ = 0;

  config_setting.descriptor_near_num_ = 15;
  config_setting.descriptor_min_len_ = 2;
  config_setting.descriptor_max_len_ = 50;
  config_setting.non_max_suppression_radius_ = 2;
  config_setting.std_side_resolution_ = 0.2;

  config_setting.skip_near_num_ = 30;
  config_setting.candidate_num_ = 20;
  config_setting.rough_dis_threshold_ = 0.01;
  config_setting.similarity_threshold_ = 0.7;
  config_setting.icp_threshold_ = 0.15;
  config_setting.normal_threshold_ = 0.2;
  config_setting.dis_threshold_ = 0.5;
}

double binarySimilarity(const BinaryDescriptor & b1, const BinaryDescriptor & b2)
{
  double dis = 0;
  for (size_t i = 0; i < b1.occupy_array_.size(); i++)
  {
    // to be debug hanming distance
    // 重叠占据比特计数（类汉明交集）
    if (b1.occupy_array_[i] == true && b2.occupy_array_[i] == true)
    {
      dis += 1;
    }
  }
  return 2 * dis / (b1.summary_ + b2.summary_);
}

bool binaryGreaterSort(BinaryDescriptor a, BinaryDescriptor b)
{
  return (a.summary_ > b.summary_);
}

bool planeGreaterSort(BTCPlane * plane1, BTCPlane * plane2)
{
  return plane1->points_size_ > plane2->points_size_;
}

void BTCOctoTree::initOctoTree()
{
  if (voxel_points_.size() > config_setting_.voxel_init_num_)
  {
    initPlane();
  }
}

void BTCOctoTree::initPlane()
{
  plane_ptr_->covariance_ = Eigen::Matrix3d::Zero();
  plane_ptr_->center_ = Eigen::Vector3d::Zero();
  plane_ptr_->normal_ = Eigen::Vector3d::Zero();
  plane_ptr_->points_size_ = voxel_points_.size();
  plane_ptr_->radius_ = 0;
  for (auto & pi : voxel_points_)
  {
    plane_ptr_->covariance_ += pi * pi.transpose();
    plane_ptr_->center_ += pi;
  }
  plane_ptr_->center_ = plane_ptr_->center_ / plane_ptr_->points_size_;
  plane_ptr_->covariance_ = plane_ptr_->covariance_ / plane_ptr_->points_size_ -
                            plane_ptr_->center_ * plane_ptr_->center_.transpose();
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane_ptr_->covariance_);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evalsReal;
  evalsReal = evals.real();
  Eigen::Matrix3d::Index evalsMin, evalsMax;
  evalsReal.rowwise().sum().minCoeff(&evalsMin);
  evalsReal.rowwise().sum().maxCoeff(&evalsMax);
  int evalsMid = 3 - evalsMin - evalsMax;
  // 协方差特征值分解：最小特征值低于阈值则判为平面
  if (evalsReal(evalsMin) < config_setting_.plane_detection_thre_)
  {
    plane_ptr_->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
      evecs.real()(2, evalsMin);
    plane_ptr_->min_eigen_value_ = evalsReal(evalsMin);
    plane_ptr_->radius_ = sqrt(evalsReal(evalsMax));
    plane_ptr_->is_plane_ = true;

    plane_ptr_->d_ = -(plane_ptr_->normal_(0) * plane_ptr_->center_(0) +
                       plane_ptr_->normal_(1) * plane_ptr_->center_(1) +
                       plane_ptr_->normal_(2) * plane_ptr_->center_(2));
    plane_ptr_->p_center_.x = plane_ptr_->center_(0);
    plane_ptr_->p_center_.y = plane_ptr_->center_(1);
    plane_ptr_->p_center_.z = plane_ptr_->center_(2);
    plane_ptr_->p_center_.normal_x = plane_ptr_->normal_(0);
    plane_ptr_->p_center_.normal_y = plane_ptr_->normal_(1);
    plane_ptr_->p_center_.normal_z = plane_ptr_->normal_(2);
  }
  else
  {
    plane_ptr_->is_plane_ = false;
  }
}
