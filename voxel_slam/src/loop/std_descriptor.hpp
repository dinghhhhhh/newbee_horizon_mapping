/**
 * @file std_descriptor.hpp
 * @brief STD / BTC 描述子类型、体素键与八叉树节点
 */

#ifndef LOOP_STD_DESCRIPTOR_HPP
#define LOOP_STD_DESCRIPTOR_HPP

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/** @brief STD / BTC 描述子全流程参数 */
typedef struct ConfigSetting
{
  int useful_corner_num_ = 30;
  float plane_merge_normal_thre_;
  float plane_merge_dis_thre_;
  float plane_detection_thre_ = 0.01;
  float voxel_size_ = 1.0;
  int voxel_init_num_ = 10;
  int proj_plane_num_ = 3;
  float proj_image_resolution_ = 0.5;
  float proj_image_high_inc_ = 0.5;
  float proj_dis_min_ = 0;
  float proj_dis_max_ = 5;
  float summary_min_thre_ = 10;
  int line_filter_enable_ = 0;
  int touch_filter_enable_ = 0;
  float descriptor_near_num_ = 10;
  float descriptor_min_len_ = 1;
  float descriptor_max_len_ = 10;
  float non_max_suppression_radius_ = 3.0;
  float std_side_resolution_ = 0.2;
  int skip_near_num_ = 20;
  int candidate_num_ = 50;
  float rough_dis_threshold_ = 0.03;
  float similarity_threshold_ = 0.7;
  float icp_threshold_ = 0.5;
  float normal_threshold_ = 0.1;
  float dis_threshold_ = 0.3;
} ConfigSetting;

typedef struct BinaryDescriptor
{
  std::vector<bool> occupy_array_;
  unsigned char summary_;
  Eigen::Vector3d location_;
} BinaryDescriptor;

typedef struct BinaryDescriptorF
{
  unsigned char summary_;
  Eigen::Vector3f location_;
} BinaryDescriptorF;

typedef struct STD
{
  Eigen::Vector3d triangle_;
  Eigen::Vector3d angle_;
  Eigen::Vector3d center_;
  int frame_number_;
  BinaryDescriptor binary_A_;
  BinaryDescriptor binary_B_;
  BinaryDescriptor binary_C_;
} STD;

typedef struct BTCPlane
{
  pcl::PointXYZINormal p_center_;
  Eigen::Vector3d center_;
  Eigen::Vector3d normal_;
  Eigen::Matrix3d covariance_;
  float radius_ = 0;
  float min_eigen_value_ = 1;
  float d_ = 0;
  int id_ = 0;
  int sub_plane_num_ = 0;
  int points_size_ = 0;
  bool is_plane_ = false;
} BTCPlane;

typedef struct STDMatchList
{
  std::vector<std::pair<STD, STD>> match_list_;
  std::pair<int, int> match_id_;
  int match_frame_;
  double mean_dis_;
} STDMatchList;

class BtcVoxelLoc
{
public:
  std::int64_t x, y, z;

  BtcVoxelLoc(std::int64_t vx = 0, std::int64_t vy = 0, std::int64_t vz = 0)
  : x(vx),
    y(vy),
    z(vz)
  {
  }

  bool operator==(const BtcVoxelLoc & other) const
  {
    return (x == other.x && y == other.y && z == other.z);
  }
};

namespace std
{
template<>
struct hash<BtcVoxelLoc>
{
  std::int64_t operator()(const BtcVoxelLoc & s) const
  {
    return ((((s.z) * kHashP) % kMaxN + (s.y)) * kHashP) % kMaxN + (s.x);
  }
};
}  // namespace std

class StdLoc
{
public:
  std::int64_t x, y, z, a, b, c;

  StdLoc(std::int64_t vx = 0,
         std::int64_t vy = 0,
         std::int64_t vz = 0,
         std::int64_t va = 0,
         std::int64_t vb = 0,
         std::int64_t vc = 0)
  : x(vx),
    y(vy),
    z(vz),
    a(va),
    b(vb),
    c(vc)
  {
  }

  bool operator==(const StdLoc & other) const
  {
    return (x == other.x && y == other.y && z == other.z);
  }
};

namespace std
{
template<>
struct hash<StdLoc>
{
  std::int64_t operator()(const StdLoc & s) const
  {
    return ((((s.z) * kHashP) % kMaxN + (s.y)) * kHashP) % kMaxN + (s.x);
  }
};
}  // namespace std

/** @brief 描述子专用八叉树节点：点聚合、平面拟合与邻接关系 */
class BTCOctoTree
{
public:
  ConfigSetting config_setting_;
  std::vector<Eigen::Vector3d> voxel_points_;
  BTCPlane * plane_ptr_;
  int layer_;
  int octo_state_;
  int merge_num_ = 0;
  bool is_project_ = false;
  std::vector<Eigen::Vector3d> project_normal_;
  bool is_publish_ = false;
  BTCOctoTree * leaves_[8];
  double voxel_center_[3];
  float quater_length_;
  bool init_octo_;
  bool is_check_connect_[6];
  bool connect_[6];
  BTCOctoTree * connect_tree_[6];

  BTCOctoTree(const ConfigSetting & config_setting)
  : config_setting_(config_setting)
  {
    voxel_points_.clear();
    octo_state_ = 0;
    layer_ = 0;
    init_octo_ = false;
    for (int i = 0; i < 8; i++)
    {
      leaves_[i] = nullptr;
    }
    for (int i = 0; i < 6; i++)
    {
      is_check_connect_[i] = false;
      connect_[i] = false;
      connect_tree_[i] = nullptr;
    }
    plane_ptr_ = new BTCPlane;
  }

  void initPlane();
  void initOctoTree();

  ~BTCOctoTree()
  {
    for (int i = 0; i < 8; i++)
    {
      delete leaves_[i];
      leaves_[i] = nullptr;
    }
    delete plane_ptr_;
    plane_ptr_ = nullptr;
  }
};

void loadConfigSetting(std::string & config_file, ConfigSetting & config_setting);
double binarySimilarity(const BinaryDescriptor & b1, const BinaryDescriptor & b2);
bool binaryGreaterSort(BinaryDescriptor a, BinaryDescriptor b);
bool planeGreaterSort(BTCPlane * plane1, BTCPlane * plane2);
void readParameters(ConfigSetting & config_setting);
Eigen::Vector3d normal2Vec(const pcl::PointXYZINormal & pi);

template<typename T>
Eigen::Vector3d point2Vec(const T & pi)
{
  Eigen::Vector3d vec(pi.x, pi.y, pi.z);
  return vec;
}

double timeInc(std::chrono::_V2::system_clock::time_point & t_end,
               std::chrono::_V2::system_clock::time_point & t_begin);

#endif  // LOOP_STD_DESCRIPTOR_HPP
