#include <livox_preprocess/livox_preprocessor.h>

#include <cmath>
#include <cstdio>

LivoxPreprocessor::LivoxPreprocessor(const LivoxPreprocessConfig &config)
    : feature_enabled_(false), blind_(0.01), point_filter_num_(1), config_(config)
{
  inf_bound_ = 10;
  n_scans_ = kMid360ScanLines;
  if (config_.n_scans != kMid360ScanLines)
  {
    printf("[ LivoxPreprocessor ] n_scans %d is invalid for Mid-360(S), clamp to %d\n", config_.n_scans, kMid360ScanLines);
    config_.n_scans = kMid360ScanLines;
  }
  group_size_ = 8;
  dis_a_ = 0.1;
  dis_b_ = 0.0;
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
  blind_sqr_ = blind_ * blind_;

  jump_up_limit_ = cos(jump_up_limit_ / 180 * M_PI);
  jump_down_limit_ = cos(jump_down_limit_ / 180 * M_PI);
  cos160_ = cos(cos160_ / 180 * M_PI);
  smallp_intersect_ = cos(smallp_intersect_ / 180 * M_PI);
}

LivoxPreprocessor::~LivoxPreprocessor() {}

void LivoxPreprocessor::set(bool feat_en, double bld, int pfilt_num)
{
  feature_enabled_ = feat_en;
  blind_ = bld;
  blind_sqr_ = blind_ * blind_;
  point_filter_num_ = pfilt_num;
}

void LivoxPreprocessor::setNScans(int n_scans)
{
  if (n_scans != kMid360ScanLines)
  {
    printf("[ LivoxPreprocessor ] scan_line %d is invalid for Mid-360(S), clamp to %d\n", n_scans, kMid360ScanLines);
    n_scans = kMid360ScanLines;
  }
  n_scans_ = n_scans;
  config_.n_scans = n_scans;
}

void LivoxPreprocessor::process(const sensor_msgs::msg::PointCloud2 &msg, PointCloudXYZI::Ptr &pcl_out)
{
  handler(msg);
  *pcl_out = pl_surf_;
}

bool LivoxPreprocessor::hasTimestampField(const sensor_msgs::msg::PointCloud2 &msg) const
{
  for (const auto &field : msg.fields)
  {
    if (field.name == "timestamp") return true;
  }
  return false;
}

bool LivoxPreprocessor::acceptTag(uint8_t tag, bool feature_path) const
{
  const uint8_t tag_bits = tag & 0x30;
  if (feature_path)
  {
    if (tag_bits == config_.feature_tag_mask) return true;
    return config_.accept_tag_zero && tag_bits == 0x00;
  }
  if (!config_.filter_tag) return true;
  if (tag_bits == 0x10) return true;
  return config_.accept_tag_zero && tag_bits == 0x00;
}

// PointCloud2 的 timestamp 是绝对纳秒。换成相对帧起点的毫秒；早于帧头的点记为 0。
float LivoxPreprocessor::offsetMs(double point_timestamp, double head_time_ns) const
{
  const float offset_ms = static_cast<float>((point_timestamp - head_time_ns) / 1e6);
  return offset_ms > 0.f ? offset_ms : 0.f;
}

double LivoxPreprocessor::rangeMetric(float x, float y) const
{
  const double range_sqr = static_cast<double>(x) * x + static_cast<double>(y) * y;
  return config_.squared_feature_metrics ? range_sqr : std::sqrt(range_sqr);
}

double LivoxPreprocessor::distMetric(float dx, float dy, float dz) const
{
  const double dist_sqr = static_cast<double>(dx) * dx + static_cast<double>(dy) * dy + static_cast<double>(dz) * dz;
  return config_.squared_feature_metrics ? dist_sqr : std::sqrt(dist_sqr);
}

double LivoxPreprocessor::blindThreshold() const
{
  return config_.squared_feature_metrics ? blind_sqr_ : blind_;
}

void LivoxPreprocessor::handler(const sensor_msgs::msg::PointCloud2 &msg)
{
  pl_surf_.clear();
  pl_corn_.clear();
  pl_full_.clear();
  blind_sqr_ = blind_ * blind_;

  if (config_.require_timestamp && !hasTimestampField(msg))
  {
    printf("[ LivoxPreprocessor ] PointCloud2 missing field timestamp\n");
    return;
  }

  pcl::PointCloud<livox_ros::PointXyzrtlt> pl_orig;
  pcl::fromROSMsg(msg, pl_orig);
  int plsize = static_cast<int>(pl_orig.points.size());
  if (config_.verbose) printf("[ LivoxPreprocessor ] Input point number: %d \n", plsize);
  if (plsize == 0) return;

  const double head_time_ns =
      static_cast<double>(msg.header.stamp.sec) * 1e9 + static_cast<double>(msg.header.stamp.nanosec);

  pl_corn_.reserve(plsize);
  pl_surf_.reserve(plsize);
  pl_full_.resize(plsize);

  for (int i = 0; i < n_scans_ && i < 128; i++)
  {
    pl_buff_[i].clear();
    pl_buff_[i].reserve(plsize);
  }
  uint valid_num = 0;

  if (feature_enabled_)
  {
    for (int i = 1; i < plsize; i++)
    {
      if ((pl_orig.points[i].line < n_scans_) && acceptTag(pl_orig.points[i].tag, true))
      {
        pl_full_[i].x = pl_orig.points[i].x;
        pl_full_[i].y = pl_orig.points[i].y;
        pl_full_[i].z = pl_orig.points[i].z;
        pl_full_[i].intensity = pl_orig.points[i].intensity;
        pl_full_[i].curvature = offsetMs(pl_orig.points[i].timestamp, head_time_ns);

        if ((std::abs(pl_full_[i].x - pl_full_[i - 1].x) > 1e-7) || (std::abs(pl_full_[i].y - pl_full_[i - 1].y) > 1e-7) ||
            (std::abs(pl_full_[i].z - pl_full_[i - 1].z) > 1e-7))
        {
          pl_buff_[pl_orig.points[i].line].push_back(pl_full_[i]);
        }
      }
    }
    for (int j = 0; j < n_scans_; j++)
    {
      if (pl_buff_[j].size() <= 5) continue;
      PointCloudXYZI &pl = pl_buff_[j];
      plsize = static_cast<int>(pl.size());
      std::vector<ScanPointGeom> &types = typess_[j];
      types.clear();
      types.resize(plsize);
      plsize--;
      for (uint i = 0; i < static_cast<uint>(plsize); i++)
      {
        types[i].range = rangeMetric(pl[i].x, pl[i].y);
        vx_ = pl[i].x - pl[i + 1].x;
        vy_ = pl[i].y - pl[i + 1].y;
        vz_ = pl[i].z - pl[i + 1].z;
        types[i].dista = distMetric(vx_, vy_, vz_);
      }
      types[plsize].range = rangeMetric(pl[plsize].x, pl[plsize].y);
      giveFeature(pl, types);
    }
  }
  else if (config_.skip_first_point)
  {
    // FAST-LIO 默认路径：从第 2 个点起，按 tag 过滤，抽点后再去重和盲区。
    for (int i = 1; i < plsize; i++)
    {
      if ((pl_orig.points[i].line < n_scans_) && acceptTag(pl_orig.points[i].tag, false))
      {
        valid_num++;
        if (valid_num % point_filter_num_ == 0)
        {
          pl_full_[i].x = pl_orig.points[i].x;
          pl_full_[i].y = pl_orig.points[i].y;
          pl_full_[i].z = pl_orig.points[i].z;
          pl_full_[i].intensity = pl_orig.points[i].intensity;
          pl_full_[i].curvature = offsetMs(pl_orig.points[i].timestamp, head_time_ns);

          if (((std::abs(pl_full_[i].x - pl_full_[i - 1].x) > 1e-7) || (std::abs(pl_full_[i].y - pl_full_[i - 1].y) > 1e-7) ||
               (std::abs(pl_full_[i].z - pl_full_[i - 1].z) > 1e-7)) &&
              (pl_full_[i].x * pl_full_[i].x + pl_full_[i].y * pl_full_[i].y + pl_full_[i].z * pl_full_[i].z > blind_sqr_))
          {
            pl_surf_.push_back(pl_full_[i]);
          }
        }
      }
    }
  }
  else
  {
    // FAST-LIVO 默认路径：保留全部线内点，修补时间跳变，再抽点和去盲区。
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

        if (config_.repair_time_jump)
        {
          if (i == 0)
            pl_full_[i].curvature = std::fabs(pl_full_[i].curvature) < 1.0 ? pl_full_[i].curvature : 0.0;
          else
          {
            pl_full_[i].curvature = std::fabs(pl_full_[i].curvature - pl_full_[i - 1].curvature) < 1.0
                                       ? pl_full_[i].curvature
                                       : pl_full_[i - 1].curvature + 0.004166667f;  // 约 100/24000 秒，单位毫秒
          }
        }

        if (valid_num % point_filter_num_ == 0)
        {
          if (pl_full_[i].x * pl_full_[i].x + pl_full_[i].y * pl_full_[i].y + pl_full_[i].z * pl_full_[i].z >= blind_sqr_)
          {
            pl_surf_.push_back(pl_full_[i]);
          }
        }
      }
    }
  }
  if (config_.verbose) printf("[ LivoxPreprocessor ] Output point number: %zu \n", pl_surf_.points.size());
}
