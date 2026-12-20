/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef MID360S_PREPROCESSOR_H_
#define MID360S_PREPROCESSOR_H_

#include <livo_common/measurement.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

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

using namespace std;

#define IS_VALID(a) ((abs(a) > 1e8) ? true : false)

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

// 同一扫描线上相邻点的几何量，特征提取时用来判平面和跳变。
struct ScanPointGeom
{
  double range;       // 到原点的水平距离平方
  double dista;       // 与下一点的间距平方
  double angle[2];    // 与前/后邻点的夹角余弦
  double intersect;   // 前后邻点方向的夹角余弦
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

// 只处理 Livox Mid-360S 的 PointCloud2。字段需要 x y z intensity tag line timestamp。
// timestamp 相对消息头换成毫秒后写入 curvature，后面去畸变用 curvature/1000 当秒。
// feature_extract_enabled 默认关闭，此时按 point_filter_num 抽点并去掉盲区。
class Mid360sPreprocessor
{
public:
  Mid360sPreprocessor();
  ~Mid360sPreprocessor();

  void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out);
  void set(bool feat_en, double bld, int pfilt_num);

  PointCloudXYZI pl_full_, pl_corn_, pl_surf_;
  PointCloudXYZI pl_buff_[128];
  vector<ScanPointGeom> typess_[128];
  int point_filter_num_, n_scans_;

  double blind_, blind_sqr_;
  bool feature_enabled_, given_offset_time_;

private:
  void mid360sHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  bool hasTimestampField(const sensor_msgs::msg::PointCloud2 &msg) const;
  float offsetMs(double point_timestamp, double head_time_ns) const;
  void giveFeature(PointCloudXYZI &pl, vector<ScanPointGeom> &types);
  void pubFunc(PointCloudXYZI &pl, const builtin_interfaces::msg::Time &ct);
  int planeJudge(const PointCloudXYZI &pl, vector<ScanPointGeom> &types, uint i, uint &i_nex, Eigen::Vector3d &curr_direct);
  bool smallPlane(const PointCloudXYZI &pl, vector<ScanPointGeom> &types, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct);
  bool edgeJumpJudge(const PointCloudXYZI &pl, vector<ScanPointGeom> &types, uint i, Surround nor_dir);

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
typedef std::shared_ptr<Mid360sPreprocessor> Mid360sPreprocessorPtr;

#endif // MID360S_PREPROCESSOR_H_
