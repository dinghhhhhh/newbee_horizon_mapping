#ifndef LIVOX_PREPROCESSOR_H_
#define LIVOX_PREPROCESSOR_H_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <utils/types.h>

#include <memory>
#include <vector>

// Livox PointCloud2（xfer_format=0）的点布局。timestamp 是绝对时间，单位纳秒。
namespace livox_ros
{
struct EIGEN_ALIGN16 PointXyzrtlt
{
  float x;
  float y;
  float z;
  float intensity;
  uint8_t tag;
  uint8_t line;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace livox_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(livox_ros::PointXyzrtlt,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (uint8_t, tag, tag)
    (uint8_t, line, line)
    (double, timestamp, timestamp)
)

enum LidarFeature
{
  Nor,         // 未分类
  Poss_Plane,  // 平面段两端，可能是面点
  Real_Plane,  // 平面段内部
  Edge_Jump,   // 距离跳变边缘
  Edge_Plane,  // 两段平面交界处的边缘
  Wire,
  zero_point
};
enum Surround
{
  Prev,  // 扫描线上前一个点
  Next   // 扫描线上后一个点
};
enum JumpType
{
  Nr_nor,    // 邻点距离正常
  Nr_zero,   // 邻点几乎重合
  Nr_180,    // 邻点方向接近反向
  Nr_inf,    // 邻点超出有效距离
  Nr_blind   // 邻点落在盲区
};

// 同一扫描线上相邻点的几何量。FAST-LIO 存线性距离，FAST-LIVO 存平方距离。
struct ScanPointGeom
{
  double range;
  double dista;
  double angle[2];
  double intersect;
  JumpType edj[2];
  LidarFeature ftype;
  ScanPointGeom()
  {
    range = 0;
    edj[Prev] = Nr_nor;
    edj[Next] = Nr_nor;
    ftype = Nor;
    intersect = 2;
  }
};

// Mid-360 / Mid-360S 为 4 路激光、非重复扫描。UDP 点里没有 line，驱动把通道写成 0–3。
inline constexpr int kMid360ScanLines = 4;

// 两边预处理行为并不完全相同，用配置保住各自现有输出。
struct LivoxPreprocessConfig
{
  int n_scans = kMid360ScanLines;
  bool filter_tag = false;          // 默认路径是否按 tag 过滤
  bool accept_tag_zero = false;     // tag 过滤时是否接受 0x00
  uint8_t feature_tag_mask = 0x10;  // 特征路径接受的 tag
  bool require_timestamp = true;
  bool repair_time_jump = false;    // 相邻点时间跳变超过 1 ms 时修补
  bool skip_first_point = false;    // 默认路径是否从第 2 个点开始
  bool skip_duplicate_points = false;
  bool squared_feature_metrics = true;
  bool copy_feature_intensity = false;
  bool verbose = false;
};

inline LivoxPreprocessConfig livoxLioConfig()
{
  LivoxPreprocessConfig cfg;
  cfg.n_scans = kMid360ScanLines;
  cfg.filter_tag = true;
  cfg.accept_tag_zero = true;
  cfg.feature_tag_mask = 0x10;
  cfg.require_timestamp = false;
  cfg.repair_time_jump = false;
  cfg.skip_first_point = true;
  cfg.skip_duplicate_points = true;
  cfg.squared_feature_metrics = false;
  cfg.copy_feature_intensity = true;
  cfg.verbose = false;
  return cfg;
}

inline LivoxPreprocessConfig livoxLivoConfig()
{
  LivoxPreprocessConfig cfg;
  cfg.n_scans = kMid360ScanLines;
  cfg.filter_tag = false;
  cfg.accept_tag_zero = false;
  cfg.feature_tag_mask = 0x10;
  cfg.require_timestamp = true;
  cfg.repair_time_jump = true;
  cfg.skip_first_point = false;
  cfg.skip_duplicate_points = false;
  cfg.squared_feature_metrics = true;
  cfg.copy_feature_intensity = false;
  cfg.verbose = true;
  return cfg;
}

// 把 Livox Mid-360 / Mid-360S 的 PointCloud2 收成带时间的 PointCloudXYZI。
// timestamp 相对消息头换成毫秒后写入 curvature，后面去畸变用 curvature/1000 当秒。
// feature_enabled_ 默认关闭，此时按 point_filter_num 抽点并去掉盲区。
class LivoxPreprocessor
{
public:
  explicit LivoxPreprocessor(const LivoxPreprocessConfig &config = livoxLivoConfig());
  ~LivoxPreprocessor();

  void process(const sensor_msgs::msg::PointCloud2 &msg, PointCloudXYZI::Ptr &pcl_out);
  void set(bool feat_en, double bld, int pfilt_num);
  void setNScans(int n_scans);

  PointCloudXYZI pl_full_, pl_corn_, pl_surf_;
  PointCloudXYZI pl_buff_[128];
  std::vector<ScanPointGeom> typess_[128];
  int point_filter_num_, n_scans_;

  double blind_, blind_sqr_;
  bool feature_enabled_, given_offset_time_;

private:
  void handler(const sensor_msgs::msg::PointCloud2 &msg);
  bool hasTimestampField(const sensor_msgs::msg::PointCloud2 &msg) const;
  bool acceptTag(uint8_t tag, bool feature_path) const;
  float offsetMs(double point_timestamp, double head_time_ns) const;
  double rangeMetric(float x, float y) const;
  double distMetric(float dx, float dy, float dz) const;
  double blindThreshold() const;
  void giveFeature(PointCloudXYZI &pl, std::vector<ScanPointGeom> &types);
  int planeJudge(const PointCloudXYZI &pl, std::vector<ScanPointGeom> &types, uint i, uint &i_nex, Eigen::Vector3d &curr_direct);
  bool edgeJumpJudge(const PointCloudXYZI &pl, std::vector<ScanPointGeom> &types, uint i, Surround nor_dir);

  LivoxPreprocessConfig config_;
  int group_size_;
  double dis_a_, dis_b_, inf_bound_;
  double limit_maxmid_, limit_midmin_, limit_maxmin_;
  double p2l_ratio_;
  double jump_up_limit_, jump_down_limit_;
  double cos160_;
  double edge_a_, edge_b_;
  double smallp_intersect_, smallp_ratio_;
  double vx_, vy_, vz_;
};
typedef std::shared_ptr<LivoxPreprocessor> LivoxPreprocessorPtr;

#endif  // LIVOX_PREPROCESSOR_H_
