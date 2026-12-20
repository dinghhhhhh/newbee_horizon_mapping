/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef VOXEL_MAP_H_
#define VOXEL_MAP_H_

#include <livo_common/filter_state.h>
#include <Eigen/Dense>
#include <fstream>
#include <math.h>
#include <mutex>
#include <omp.h>
#include <pcl/common/io.h>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#define VOXELMAP_HASH_P 116101
#define VOXELMAP_MAX_N 10000000000

extern int voxel_plane_id_;

// 体素地图参数，对应 yaml 的 lio.*、local_map.*、publish.pub_plane_en。
typedef struct VoxelMapConfig
{
  double max_voxel_size;          // 根体素边长（米）
  int max_layer;                  // 八叉树最大层数，根为 0
  int max_iterations;             // LIO 迭代卡尔曼次数
  std::vector<int> layer_init_num;// 各层开始拟合平面所需最少点数
  int max_points_num;             // 平面节点保留点数上限，超过后停止更新
  double planner_threshold;       // 最小特征值低于此值才判为平面
  double beam_err;                // 光束角噪声（度），进入点协方差
  double dept_err;                // 距离噪声（米）
  double sigma_num;               // 点到面距离门限的倍数
  bool is_pub_plane_map;

  // 局部地图滑动：机体走出 sliding_thresh 后，丢掉 half_map_size 以外的根体素
  double sliding_thresh;
  bool map_sliding_en;
  int half_map_size;
} VoxelMapConfig;

// 一次匹配得到的点到面约束。dis_to_plane 带符号，测量残差取其相反数。
typedef struct PointToPlane
{
  Eigen::Vector3d point_b;
  Eigen::Vector3d point_w;
  Eigen::Vector3d normal;
  Eigen::Vector3d center;
  Eigen::Matrix<double, 6, 6> plane_var; // 平面参数 [n, q] 的协方差
  M3D body_cov;
  int layer;
  double d;                              // 平面方程 n·x + d = 0
  double eigen_value;
  bool is_valid;
  float dis_to_plane;
} PointToPlane;

// 体素内拟合出的平面。法向取协方差最小特征向量。
typedef struct VoxelPlane
{
  Eigen::Vector3d center;     // 点云质心
  Eigen::Vector3d normal;     // 最小特征值对应方向
  Eigen::Vector3d y_normal;
  Eigen::Vector3d x_normal;
  Eigen::Matrix3d covariance;
  Eigen::Matrix<double, 6, 6> plane_var;
  float radius = 0;           // sqrt(最大特征值)，匹配时限制点到质心的切向距离
  float min_eigen_value = 1;
  float mid_eigen_value = 1;
  float max_eigen_value = 1;
  float d = 0;
  int points_size = 0;
  bool is_plane = false;
  bool is_init = false;
  int id = 0;
  bool is_update = false;
  VoxelPlane()
  {
    plane_var = Eigen::Matrix<double, 6, 6>::Zero();
    covariance = Eigen::Matrix3d::Zero();
    center = Eigen::Vector3d::Zero();
    normal = Eigen::Vector3d::Zero();
  }
} VoxelPlane;

class VoxelIndex
{
public:
  int64_t x_, y_, z_;

  VoxelIndex(int64_t vx = 0, int64_t vy = 0, int64_t vz = 0) : x_(vx), y_(vy), z_(vz) {}

  bool operator==(const VoxelIndex &other) const { return (x_ == other.x_ && y_ == other.y_ && z_ == other.z_); }
};

// VoxelIndex 的哈希，供 unordered_map 使用。
namespace std
{
template <> struct hash<VoxelIndex>
{
  int64_t operator()(const VoxelIndex &s) const
  {
    using std::hash;
    using std::size_t;
    return ((((s.z_) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.y_)) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.x_);
  }
};
} // namespace std

struct DsPoint
{
  float xyz[3];
  float intensity;
  int count = 0;
};

// 由距离噪声和光束角噪声构造雷达系点协方差。
void calc_body_cov(Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &cov);

// 根体素下的八叉树节点。点数够且最小特征值足够小则停在平面叶子，否则继续切分。
class VoxelOctoTree
{

public:
  VoxelOctoTree() = default;
  std::vector<CovariancePoint> temp_points_;
  VoxelPlane *plane_ptr_;
  int layer_;
  int octo_state_; // 0：叶子（平面或到达最大层）；1：还要往下切
  VoxelOctoTree *leaves_[8];
  double voxel_center_[3]; // 体素中心，世界系
  std::vector<int> layer_init_num_;
  float quater_length_;
  float planer_threshold_;
  int points_size_threshold_;
  int update_size_threshold_;
  int max_points_num_;
  int max_layer_;
  int new_points_;
  bool init_octo_;
  bool update_enable_;

  VoxelOctoTree(int max_layer, int layer, int points_size_threshold, int max_points_num, float planer_threshold)
      : max_layer_(max_layer), layer_(layer), points_size_threshold_(points_size_threshold), max_points_num_(max_points_num),
        planer_threshold_(planer_threshold)
  {
    temp_points_.clear();
    octo_state_ = 0;
    new_points_ = 0;
    update_size_threshold_ = 5;
    init_octo_ = false;
    update_enable_ = true;
    for (int i = 0; i < 8; i++)
    {
      leaves_[i] = nullptr;
    }
    plane_ptr_ = new VoxelPlane;
  }

  ~VoxelOctoTree()
  {
    for (int i = 0; i < 8; i++)
    {
      delete leaves_[i];
    }
    delete plane_ptr_;
  }
  void initPlane(const std::vector<CovariancePoint> &points, VoxelPlane *plane);
  void initOctoTree();
  void cutOctoTree();
  void updateOctoTree(const CovariancePoint &pv);

  VoxelOctoTree *findCorrespond(Eigen::Vector3d pw);
  VoxelOctoTree *insert(const CovariancePoint &pv);
};

// 从节点参数读取体素地图配置。
void load_voxel_config(rclcpp::Node &node, VoxelMapConfig &voxel_config);

// 体素地图与 LIO 迭代更新。每帧：算点协方差 → 匹配平面 → 迭代卡尔曼 → 把点写回地图。
class VoxelMapManager
{
public:
  VoxelMapManager() = default;
  VoxelMapConfig config_setting_;
  int current_frame_id_ = 0;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr voxel_map_pub_;
  std::unordered_map<VoxelIndex, VoxelOctoTree *> voxel_map_;

  PointCloudXYZI::Ptr feats_undistort_;
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;

  M3D ext_r_;
  V3D ext_t_;
  float build_residual_time_, ekf_time_;
  float ave_build_residual_time_ = 0.0;
  float ave_ekf_time_ = 0.0;
  int scan_count_ = 0;
  FilterState state_;
  V3D position_last_;

  V3D last_slide_position_ = {0,0,0};

  geometry_msgs::msg::Quaternion geo_quat_;

  int feats_down_size_;
  int effct_feat_num_;
  std::vector<M3D> cross_mat_list_;
  std::vector<M3D> body_cov_list_;
  std::vector<CovariancePoint> pv_list_;
  std::vector<PointToPlane> ptpl_list_;

  VoxelMapManager(VoxelMapConfig &config_setting, std::unordered_map<VoxelIndex, VoxelOctoTree *> &voxel_map_)
      : config_setting_(config_setting), voxel_map_(voxel_map_)
  {
    current_frame_id_ = 0;
    feats_undistort_.reset(new PointCloudXYZI());
    feats_down_body_.reset(new PointCloudXYZI());
    feats_down_world_.reset(new PointCloudXYZI());
  };

  void stateEstimation(FilterState & state_propagat_);
  void transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud,
                      pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud);

  void buildVoxelMap();
  V3F rgbFromVoxel(const V3D &input_point);

  void updateVoxelMap(const std::vector<CovariancePoint> &input_points);

  void buildResidualListOmp(std::vector<CovariancePoint> &pv_list, std::vector<PointToPlane> &ptpl_list);

  void buildSingleResidual(CovariancePoint &pv, const VoxelOctoTree *current_octo, const int current_layer, bool &is_sucess, double &prob,
                             PointToPlane &single_ptpl);

  void pubVoxelMap();

  void mapSliding();
  void clearMemOutOfMap(const int& x_max,const int& x_min,const int& y_max,const int& y_min,const int& z_max,const int& z_min );

private:
  void getUpdatePlane(const VoxelOctoTree *current_octo, const int pub_max_voxel_layer, std::vector<VoxelPlane> &plane_list);

  void pubSinglePlane(visualization_msgs::msg::MarkerArray & plane_pub_, const std::string plane_ns, const VoxelPlane &single_plane, const float alpha,
                      const Eigen::Vector3d rgb);
  void calcVectQuation(const Eigen::Vector3d &x_vec, const Eigen::Vector3d &y_vec, const Eigen::Vector3d &z_vec, geometry_msgs::msg::Quaternion &q);

  void mapJet(double v, double vmin, double vmax, uint8_t &r, uint8_t &g, uint8_t &b);
};
typedef std::shared_ptr<VoxelMapManager> VoxelMapManagerPtr;

#endif // VOXEL_MAP_H_