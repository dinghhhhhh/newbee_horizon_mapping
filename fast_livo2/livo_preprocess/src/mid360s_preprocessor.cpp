/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_preprocess/mid360s_preprocessor.h>

#define RETURN0 0x00
#define RETURN0AND1 0x10

Mid360sPreprocessor::Mid360sPreprocessor() : feature_enabled_(0), blind_(0.01), point_filter_num_(1)
{
  inf_bound_ = 10;
  n_scans_ = 4;
  group_size_ = 8;
  dis_a_ = 0.01;
  dis_a_ = 0.1; // 覆盖上一行，特征提取按距离放大邻域半径
  p2l_ratio_ = 225;
  limit_maxmid_ = 6.25;
  limit_midmin_ = 6.25;
  limit_maxmin_ = 3.24;
  jump_up_limit_ = 170.0;
  jump_down_limit_ = 8.0;
  cos160_ = 160.0;
  edge_a_ = 2;
  edge_b_ = 0.1;
  smallp_intersect_ = 172.5;
  smallp_ratio_ = 1.2;
  given_offset_time_ = false;

  jump_up_limit_ = cos(jump_up_limit_ / 180 * M_PI);
  jump_down_limit_ = cos(jump_down_limit_ / 180 * M_PI);
  cos160_ = cos(cos160_ / 180 * M_PI);
  smallp_intersect_ = cos(smallp_intersect_ / 180 * M_PI);
}

Mid360sPreprocessor::~Mid360sPreprocessor() {}

void Mid360sPreprocessor::set(bool feat_en, double bld, int pfilt_num)
{
  feature_enabled_ = feat_en;
  blind_ = bld;
  point_filter_num_ = pfilt_num;
}

void Mid360sPreprocessor::process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  mid360sHandler(msg);
  *pcl_out = pl_surf_;
}

bool Mid360sPreprocessor::hasTimestampField(const sensor_msgs::msg::PointCloud2 &msg) const
{
  for (const auto &field : msg.fields)
  {
    if (field.name == "timestamp") return true;
  }
  return false;
}

// PointCloud2 的 timestamp 是绝对纳秒。换成相对帧起点的毫秒；早于帧头的点记为 0。
float Mid360sPreprocessor::offsetMs(double point_timestamp, double head_time_ns) const
{
  const float offset_ms = static_cast<float>((point_timestamp - head_time_ns) / 1e6);
  return offset_ms > 0.f ? offset_ms : 0.f;
}

// 相邻点时间跳变超过 1 ms 时，用上一时刻加约 100/24000 秒，避免去畸变时间轴断开。
void Mid360sPreprocessor::mid360sHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  pl_surf_.clear();
  pl_corn_.clear();
  pl_full_.clear();
  if (!hasTimestampField(*msg))
  {
    printf("[ Mid360sPreprocessor ] PointCloud2 missing field timestamp\n");
    return;
  }

  pcl::PointCloud<livox_ros::PointXyzrtlt> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = static_cast<int>(pl_orig.points.size());
  printf("[ Mid360sPreprocessor ] Input point number: %d \n", plsize);
  if (plsize == 0) return;

  const double head_time_ns =
      static_cast<double>(msg->header.stamp.sec) * 1e9 + static_cast<double>(msg->header.stamp.nanosec);

  pl_corn_.reserve(plsize);
  pl_surf_.reserve(plsize);
  pl_full_.resize(plsize);

  for (int i = 0; i < n_scans_; i++)
  {
    pl_buff_[i].clear();
    pl_buff_[i].reserve(plsize);
  }
  uint valid_num = 0;

  if (feature_enabled_)
  {
    for (int i = 1; i < plsize; i++)
    {
      if ((pl_orig.points[i].line < n_scans_) && ((pl_orig.points[i].tag & 0x30) == 0x10))
      {
        pl_full_[i].x = pl_orig.points[i].x;
        pl_full_[i].y = pl_orig.points[i].y;
        pl_full_[i].z = pl_orig.points[i].z;
        pl_full_[i].intensity = pl_orig.points[i].intensity;
        pl_full_[i].curvature = offsetMs(pl_orig.points[i].timestamp, head_time_ns);

        if ((abs(pl_full_[i].x - pl_full_[i - 1].x) > 1e-7) || (abs(pl_full_[i].y - pl_full_[i - 1].y) > 1e-7) ||
            (abs(pl_full_[i].z - pl_full_[i - 1].z) > 1e-7))
        {
          pl_buff_[pl_orig.points[i].line].push_back(pl_full_[i]);
        }
      }
    }
    static int count = 0;
    static double time = 0.0;
    count++;
    double t0 = omp_get_wtime();
    for (int j = 0; j < n_scans_; j++)
    {
      if (pl_buff_[j].size() <= 5) continue;
      pcl::PointCloud<PointType> &pl = pl_buff_[j];
      plsize = pl.size();
      vector<ScanPointGeom> &types = typess_[j];
      types.clear();
      types.resize(plsize);
      plsize--;
      for (uint i = 0; i < plsize; i++)
      {
        types[i].range = pl[i].x * pl[i].x + pl[i].y * pl[i].y;
        vx_ = pl[i].x - pl[i + 1].x;
        vy_ = pl[i].y - pl[i + 1].y;
        vz_ = pl[i].z - pl[i + 1].z;
        types[i].dista = vx_ * vx_ + vy_ * vy_ + vz_ * vz_;
      }
      types[plsize].range = pl[plsize].x * pl[plsize].x + pl[plsize].y * pl[plsize].y;
      giveFeature(pl, types);
      // pl_surf += pl;
    }
    time += omp_get_wtime() - t0;
    printf("Feature extraction time: %lf \n", time / count);
  }
  else
  {
    for (int i = 0; i < plsize; i++)
    {
      if (pl_orig.points[i].line < n_scans_)
      {
        valid_num++;

        pl_full_[i].x = pl_orig.points[i].x;
        pl_full_[i].y = pl_orig.points[i].y;
        pl_full_[i].z = pl_orig.points[i].z;
        pl_full_[i].intensity = pl_orig.points[i].intensity;
        pl_full_[i].curvature = offsetMs(pl_orig.points[i].timestamp, head_time_ns);

        if (i == 0)
          pl_full_[i].curvature = fabs(pl_full_[i].curvature) < 1.0 ? pl_full_[i].curvature : 0.0;
        else
        {
          pl_full_[i].curvature = fabs(pl_full_[i].curvature - pl_full_[i - 1].curvature) < 1.0
                                     ? pl_full_[i].curvature
                                     : pl_full_[i - 1].curvature + 0.004166667f; // 约 100/24000 秒，单位毫秒
        }

        if (valid_num % point_filter_num_ == 0)
        {
          if (pl_full_[i].x * pl_full_[i].x + pl_full_[i].y * pl_full_[i].y + pl_full_[i].z * pl_full_[i].z >= blind_sqr_)
          {
            pl_surf_.push_back(pl_full_[i]);
            // if (i % 100 == 0 || i == 0) printf("pl_full[i].curvature: %f \n",
            // pl_full[i].curvature);
          }
        }
      }
    }
  }
  printf("[ Mid360sPreprocessor ] Output point number: %zu \n", pl_surf_.points.size());
}

void Mid360sPreprocessor::pubFunc(PointCloudXYZI &pl, const builtin_interfaces::msg::Time &ct)
{
  pl.height = 1;
  pl.width = pl.size();
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "livox";
  output.header.stamp = ct;
}

