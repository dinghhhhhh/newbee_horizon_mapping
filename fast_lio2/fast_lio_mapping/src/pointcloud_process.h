// 把 MID-360 的 PointCloud2 收成统一的点云。
// 输出点的 curvature 不是曲率，而是该点相对帧起点的时间，单位毫秒。
// 后面去畸变用 curvature / 1000 当成秒。
// feature_extract_enable 为真时才做 LOAM 式的面点和角点提取，FAST-LIO2 默认关掉，直接用原始点。

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using namespace std;

#define IS_VALID(a) ((abs(a) > 1e8) ? true : false)

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

// 只在 feature_enabled_ 时使用。Nor 是普通点，RealPlane 是面上的点，EdgeJump 是跳变边缘。
enum Feature
{
  Nor,
  PossPlane,
  RealPlane,
  EdgeJump,
  EdgePlane,
  Wire,
  ZeroPoint
};

enum Surround
{
  Prev,
  Next
};

enum EJump
{
  NrNor,
  NrZero,
  Nr180,
  NrInf,
  NrBlind
};

// 一条扫描线上相邻点的几何量，给 giveFeature 判断平面和边缘。
struct OrgType
{
  double range_;
  double dista_;
  double angle_[2];
  double intersect_;
  EJump edj_[2];
  Feature ftype_;
  OrgType()
  {
    range_ = 0;
    edj_[Prev] = NrNor;
    edj_[Next] = NrNor;
    ftype_ = Nor;
    intersect_ = 2;
  }
};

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
}
POINT_CLOUD_REGISTER_POINT_STRUCT(livox_ros::PointXyzrtlt,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (uint8_t, tag, tag)
    (uint8_t, line, line)
    (double, timestamp, timestamp)
)

// pl_surf_ 是最终交给里程计的点。盲区 blind_ 以内的点丢掉。
// point_filter_num_ 是抽点间隔，不是体素大小。
class PointcloudProcess
{
  public:
//   EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  PointcloudProcess();
  ~PointcloudProcess();
  
  void process(const sensor_msgs::msg::PointCloud2::UniquePtr &msg, PointCloudXYZI::Ptr &pcl_out);
  void set(bool feature_enable, double bld, int pfilt_num);

  PointCloudXYZI pl_full_, pl_corn_, pl_surf_;
  PointCloudXYZI pl_buff_[128]; //maximum 128 line lidar
  vector<OrgType> typess_[128]; //maximum 128 line lidar
  int point_filter_num_, n_scans_;
  double blind_;
  bool feature_enabled_;

private:
  void mid360Handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg);
  void giveFeature(PointCloudXYZI &pl, vector<OrgType> &types);
  int  planeJudge(const PointCloudXYZI &pl, vector<OrgType> &types, uint i, uint &i_nex, Eigen::Vector3d &curr_direct);
  bool edgeJumpJudge(const PointCloudXYZI &pl, vector<OrgType> &types, uint i, Surround nor_dir);
  
  int group_size_;
  double dis_a_, dis_b_, inf_bound_;
  double limit_maxmid_, limit_midmin_;
  double p2l_ratio_;
  double jump_up_limit_, jump_down_limit_;
  double cos160_;
  double edgea_, edgeb_;
  double smallp_intersect_, smallp_ratio_;
  double vx_, vy_, vz_;
};
