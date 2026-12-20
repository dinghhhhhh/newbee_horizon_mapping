/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_voxel_map/voxel_map.h>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

// 根体素下的八叉树：点协方差、配置读取、平面拟合、切分、插入和查找。
int voxel_plane_id_ = 0;

// 雷达系点协方差：距离噪声沿视线，光束角噪声在垂直于视线的平面上。
void calc_body_cov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov)
{
  if (pb[2] == 0) pb[2] = 0.0001;
  float range = sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);
  float range_var = range_inc * range_inc;
  Eigen::Matrix2d direction_var;
  direction_var << pow(sin(DEG2RAD(degree_inc)), 2), 0, 0, pow(sin(DEG2RAD(degree_inc)), 2);
  Eigen::Vector3d direction(pb);
  direction.normalize();
  Eigen::Matrix3d direction_hat;
  direction_hat << 0, -direction(2), direction(1), direction(2), 0, -direction(0), -direction(1), direction(0), 0;
  Eigen::Vector3d base_vector1(1, 1, -(direction(0) + direction(1)) / direction(2));
  base_vector1.normalize();
  Eigen::Vector3d base_vector2 = base_vector1.cross(direction);
  base_vector2.normalize();
  Eigen::Matrix<double, 3, 2> N;
  N << base_vector1(0), base_vector2(0), base_vector1(1), base_vector2(1), base_vector1(2), base_vector2(2);
  Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;
  cov = direction * range_var * direction.transpose() + A * direction_var * A.transpose();
}

namespace
{
template <typename T>
T declare_and_get(rclcpp::Node &node, const std::string &name, const T &default_value)
{
  if (!node.has_parameter(name)) { node.declare_parameter<T>(name, default_value); }
  return node.get_parameter(name).get_value<T>();
}

int declare_and_get_int(rclcpp::Node &node, const std::string &name, int default_value)
{
  if (!node.has_parameter(name)) { node.declare_parameter<int64_t>(name, static_cast<int64_t>(default_value)); }
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<int>(param.as_int()); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return static_cast<int>(param.as_double()); }
  return default_value;
}

double declare_and_get_double(rclcpp::Node &node, const std::string &name, double default_value)
{
  if (!node.has_parameter(name))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  }
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return param.as_double(); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<double>(param.as_int()); }
  return default_value;
}

std::vector<int> declare_and_get_int_vector(rclcpp::Node &node, const std::string &name, const std::vector<int> &default_value)
{
  std::vector<int64_t> default_i64(default_value.begin(), default_value.end());
  if (!node.has_parameter(name)) { node.declare_parameter<std::vector<int64_t>>(name, default_i64); }
  const auto values = node.get_parameter(name).as_integer_array();
  return std::vector<int>(values.begin(), values.end());
}
}  // namespace

void load_voxel_config(rclcpp::Node &node, VoxelMapConfig &voxel_config)
{
  voxel_config.is_pub_plane_map = declare_and_get<bool>(node, "publish.pub_plane_en", false);

  voxel_config.max_layer = declare_and_get_int(node, "lio.max_layer", 1);
  voxel_config.max_voxel_size = declare_and_get_double(node, "lio.voxel_size", 0.5);
  voxel_config.planner_threshold = declare_and_get_double(node, "lio.min_eigen_value", 0.01);
  voxel_config.sigma_num = declare_and_get_double(node, "lio.sigma_num", 3);
  voxel_config.beam_err = declare_and_get_double(node, "lio.beam_err", 0.02);
  voxel_config.dept_err = declare_and_get_double(node, "lio.dept_err", 0.05);
  voxel_config.layer_init_num = declare_and_get_int_vector(node, "lio.layer_init_num", vector<int>{5, 5, 5, 5, 5});
  voxel_config.max_points_num = declare_and_get_int(node, "lio.max_points_num", 50);
  voxel_config.max_iterations = declare_and_get_int(node, "lio.max_iterations", 5);

  voxel_config.map_sliding_en = declare_and_get<bool>(node, "local_map.map_sliding_en", false);
  voxel_config.half_map_size = declare_and_get_int(node, "local_map.half_map_size", 100);
  voxel_config.sliding_thresh = declare_and_get_double(node, "local_map.sliding_thresh", 8);
}

// 对体素内点做 PCA。最小特征值低于阈值则判为平面，并按点协方差传播平面参数协方差。
void VoxelOctoTree::initPlane(const std::vector<CovariancePoint> &points, VoxelPlane *plane)
{
  plane->plane_var = Eigen::Matrix<double, 6, 6>::Zero();
  plane->covariance = Eigen::Matrix3d::Zero();
  plane->center = Eigen::Vector3d::Zero();
  plane->normal = Eigen::Vector3d::Zero();
  plane->points_size = points.size();
  plane->radius = 0;
  for (auto pv : points)
  {
    plane->covariance += pv.point_w * pv.point_w.transpose();
    plane->center += pv.point_w;
  }
  plane->center = plane->center / plane->points_size;
  plane->covariance = plane->covariance / plane->points_size - plane->center * plane->center.transpose();
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane->covariance);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evals_real;
  evals_real = evals.real();
  Eigen::Matrix3f::Index evals_min, evals_max;
  evals_real.rowwise().sum().minCoeff(&evals_min);
  evals_real.rowwise().sum().maxCoeff(&evals_max);
  int evals_mid = 3 - evals_min - evals_max;
  Eigen::Vector3d evec_min = evecs.real().col(evals_min);
  Eigen::Vector3d evec_mid = evecs.real().col(evals_mid);
  Eigen::Vector3d evec_max = evecs.real().col(evals_max);
  Eigen::Matrix3d J_Q;
  J_Q << 1.0 / plane->points_size, 0, 0, 0, 1.0 / plane->points_size, 0, 0, 0, 1.0 / plane->points_size;
  // && evalsReal(evalsMid) > 0.05
  //&& evalsReal(evalsMid) > 0.01
  // 最小特征值足够小，点云近似落在一张平面上。
  if (evals_real(evals_min) < planer_threshold_)
  {
    for (int i = 0; i < points.size(); i++)
    {
      Eigen::Matrix<double, 6, 3> J;
      Eigen::Matrix3d F;
      for (int m = 0; m < 3; m++)
      {
        if (m != (int)evals_min)
        {
          Eigen::Matrix<double, 1, 3> F_m =
              (points[i].point_w - plane->center).transpose() / ((plane->points_size) * (evals_real[evals_min] - evals_real[m])) *
              (evecs.real().col(m) * evecs.real().col(evals_min).transpose() + evecs.real().col(evals_min) * evecs.real().col(m).transpose());
          F.row(m) = F_m;
        }
        else
        {
          Eigen::Matrix<double, 1, 3> F_m;
          F_m << 0, 0, 0;
          F.row(m) = F_m;
        }
      }
      J.block<3, 3>(0, 0) = evecs.real() * F;
      J.block<3, 3>(3, 0) = J_Q;
      plane->plane_var += J * points[i].var * J.transpose();
    }

    plane->normal << evecs.real()(0, evals_min), evecs.real()(1, evals_min), evecs.real()(2, evals_min);
    plane->y_normal << evecs.real()(0, evals_mid), evecs.real()(1, evals_mid), evecs.real()(2, evals_mid);
    plane->x_normal << evecs.real()(0, evals_max), evecs.real()(1, evals_max), evecs.real()(2, evals_max);
    plane->min_eigen_value = evals_real(evals_min);
    plane->mid_eigen_value = evals_real(evals_mid);
    plane->max_eigen_value = evals_real(evals_max);
    plane->radius = sqrt(evals_real(evals_max));
    plane->d = -(plane->normal(0) * plane->center(0) + plane->normal(1) * plane->center(1) + plane->normal(2) * plane->center(2));
    plane->is_plane = true;
    plane->is_update = true;
    if (!plane->is_init)
    {
      plane->id = voxel_plane_id_;
      voxel_plane_id_++;
      plane->is_init = true;
    }
  }
  else
  {
    plane->is_update = true;
    plane->is_plane = false;
  }
}

// 点数超过该层阈值后尝试拟合平面。拟合失败且未到最大层时继续八分。
void VoxelOctoTree::initOctoTree()
{
  if (temp_points_.size() > points_size_threshold_)
  {
    initPlane(temp_points_, plane_ptr_);
    if (plane_ptr_->is_plane == true)
    {
      octo_state_ = 0;
      // 平面点数超过上限后停止继续写入，释放临时点。
      if (temp_points_.size() > max_points_num_)
      {
        update_enable_ = false;
        std::vector<CovariancePoint>().swap(temp_points_);
        new_points_ = 0;
      }
    }
    else
    {
      octo_state_ = 1;
      cutOctoTree();
    }
    init_octo_ = true;
    new_points_ = 0;
  }
}

// 按体素中心把点分到 8 个子节点。子节点点数够则再拟合平面，否则继续切。
void VoxelOctoTree::cutOctoTree()
{
  if (layer_ >= max_layer_)
  {
    octo_state_ = 0;
    return;
  }
  for (size_t i = 0; i < temp_points_.size(); i++)
  {
    int xyz[3] = {0, 0, 0};
    if (temp_points_[i].point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
    if (temp_points_[i].point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
    if (temp_points_[i].point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] == nullptr)
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
    }
    leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
    leaves_[leafnum]->new_points_++;
  }
  for (uint i = 0; i < 8; i++)
  {
    if (leaves_[i] != nullptr)
    {
      if (leaves_[i]->temp_points_.size() > leaves_[i]->points_size_threshold_)
      {
        initPlane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);
        if (leaves_[i]->plane_ptr_->is_plane)
        {
          leaves_[i]->octo_state_ = 0;
          // 子节点同样在点数超限后停止更新。
          if (leaves_[i]->temp_points_.size() > leaves_[i]->max_points_num_)
          {
            leaves_[i]->update_enable_ = false;
            std::vector<CovariancePoint>().swap(leaves_[i]->temp_points_);
            new_points_ = 0;
          }
        }
        else
        {
          leaves_[i]->octo_state_ = 1;
          leaves_[i]->cutOctoTree();
        }
        leaves_[i]->init_octo_ = true;
        leaves_[i]->new_points_ = 0;
      }
    }
  }
}

// 插入一个新点。未初始化则攒点；已是平面则按间隔重拟合；否则下到对应子节点。
void VoxelOctoTree::updateOctoTree(const CovariancePoint &pv)
{
  if (!init_octo_)
  {
    new_points_++;
    temp_points_.push_back(pv);
    if (temp_points_.size() > points_size_threshold_) { initOctoTree(); }
  }
  else
  {
    if (plane_ptr_->is_plane)
    {
      if (update_enable_)
      {
        new_points_++;
        temp_points_.push_back(pv);
        if (new_points_ > update_size_threshold_)
        {
          initPlane(temp_points_, plane_ptr_);
          new_points_ = 0;
        }
        if (temp_points_.size() >= max_points_num_)
        {
          update_enable_ = false;
          std::vector<CovariancePoint>().swap(temp_points_);
          new_points_ = 0;
        }
      }
    }
    else
    {
      if (layer_ < max_layer_)
      {
        int xyz[3] = {0, 0, 0};
        if (pv.point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
        if (pv.point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
        if (pv.point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] != nullptr) { leaves_[leafnum]->updateOctoTree(pv); }
        else
        {
          leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
          leaves_[leafnum]->layer_init_num_ = layer_init_num_;
          leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
          leaves_[leafnum]->quater_length_ = quater_length_ / 2;
          leaves_[leafnum]->updateOctoTree(pv);
        }
      }
      else
      {
        if (update_enable_)
        {
          new_points_++;
          temp_points_.push_back(pv);
          if (new_points_ > update_size_threshold_)
          {
            initPlane(temp_points_, plane_ptr_);
            new_points_ = 0;
          }
          if (temp_points_.size() > max_points_num_)
          {
            update_enable_ = false;
            std::vector<CovariancePoint>().swap(temp_points_);
            new_points_ = 0;
          }
        }
      }
    }
  }
}

VoxelOctoTree *VoxelOctoTree::findCorrespond(Eigen::Vector3d pw)
{
  if (!init_octo_ || plane_ptr_->is_plane || (layer_ >= max_layer_)) return this;

  int xyz[3] = {0, 0, 0};
  xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
  xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
  xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
  int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

  // printf("leafnum: %d. \n", leafnum);

  return (leaves_[leafnum] != nullptr) ? leaves_[leafnum]->findCorrespond(pw) : this;
}

VoxelOctoTree *VoxelOctoTree::insert(const CovariancePoint &pv)
{
  if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane) || (init_octo_ && (!plane_ptr_->is_plane) && (layer_ >= max_layer_)))
  {
    new_points_++;
    temp_points_.push_back(pv);
    return this;
  }

  if (init_octo_ && (!plane_ptr_->is_plane) && (layer_ < max_layer_))
  {
    int xyz[3] = {0, 0, 0};
    xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] != nullptr) { return leaves_[leafnum]->insert(pv); }
    else
    {
      leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
      return leaves_[leafnum]->insert(pv);
    }
  }
  return nullptr;
}

