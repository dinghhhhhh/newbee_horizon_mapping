#include <cmath>

#include <pcl/common/common.h>

#include "pointcloud_process.h"

#define RETURN0 0x00
#define RETURN0AND1 0x10

PointcloudProcess::PointcloudProcess() : feature_enabled_(0), blind_(0.01), point_filter_num_(1)
{
  inf_bound_ = 10;
  n_scans_ = 6;
  group_size_ = 8;
  dis_a_ = 0.01;
  dis_a_ = 0.1;  // B?
  p2l_ratio_ = 225;
  limit_maxmid_ = 6.25;
  limit_midmin_ = 6.25;
  jump_up_limit_ = 170.0;
  jump_down_limit_ = 8.0;
  cos160_ = 160.0;
  edgea_ = 2;
  edgeb_ = 0.1;
  smallp_intersect_ = 172.5;
  smallp_ratio_ = 1.2;

  jump_up_limit_ = cos(jump_up_limit_ / 180 * M_PI);
  jump_down_limit_ = cos(jump_down_limit_ / 180 * M_PI);
  cos160_ = cos(cos160_ / 180 * M_PI);
  smallp_intersect_ = cos(smallp_intersect_ / 180 * M_PI);
}

PointcloudProcess::~PointcloudProcess()
{
}

void PointcloudProcess::set(bool feature_enable, double bld, int pfilt_num)
{
  feature_enabled_ = feature_enable;
  blind_ = bld;
  point_filter_num_ = pfilt_num;
}

// MID-360 的 PointCloud2。timestamp 是绝对时间（纳秒），相对消息头换成毫秒后写入 curvature。
void PointcloudProcess::process(const sensor_msgs::msg::PointCloud2::UniquePtr &msg, PointCloudXYZI::Ptr& pcl_out)
{
  mid360Handler(msg);
  *pcl_out = pl_surf_;
}

// MID-360。tag 的高位用来丢掉噪点，只留 0x10 和 0x00。
// feature_enabled_ 时按 line 分线再提特征；否则每隔 point_filter_num_ 个点留一个，并丢掉盲区内的点。
void PointcloudProcess::mid360Handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
  pl_surf_.clear();
  pl_corn_.clear();
  pl_full_.clear();
  pcl::PointCloud<livox_ros::PointXyzrtlt> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0)
    return;

  pl_corn_.reserve(plsize);
  pl_surf_.reserve(plsize);
  pl_full_.resize(plsize);

  for (int i = 0; i < n_scans_; i++)
  {
    pl_buff_[i].clear();
    pl_buff_[i].reserve(plsize);
  }
  uint valid_num = 0;
  const double head_time_ns =
      static_cast<double>(msg->header.stamp.sec) * 1e9 + static_cast<double>(msg->header.stamp.nanosec);

  if (feature_enabled_)
  {
    for (int i = 1; i < plsize; i++)
    {
      if ((pl_orig.points[i].line < n_scans_) &&
          ((pl_orig.points[i].tag & 0x30) == 0x10 || (pl_orig.points[i].tag & 0x30) == 0x00))
      {
        pl_full_[i].x = pl_orig.points[i].x;
        pl_full_[i].y = pl_orig.points[i].y;
        pl_full_[i].z = pl_orig.points[i].z;
        pl_full_[i].intensity = pl_orig.points[i].intensity;
        float offset_ms = static_cast<float>((pl_orig.points[i].timestamp - head_time_ns) / 1e6);
        pl_full_[i].curvature = offset_ms > 0.f ? offset_ms : 0.f;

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
      if (pl_buff_[j].size() <= 5)
        continue;
      pcl::PointCloud<PointType>& pl = pl_buff_[j];
      plsize = pl.size();
      vector<OrgType>& types = typess_[j];
      types.clear();
      types.resize(plsize);
      plsize--;
      for (uint i = 0; i < plsize; i++)
      {
        types[i].range_ = sqrt(pl[i].x * pl[i].x + pl[i].y * pl[i].y);
        vx_ = pl[i].x - pl[i + 1].x;
        vy_ = pl[i].y - pl[i + 1].y;
        vz_ = pl[i].z - pl[i + 1].z;
        types[i].dista_ = sqrt(vx_ * vx_ + vy_ * vy_ + vz_ * vz_);
      }
      types[plsize].range_ = sqrt(pl[plsize].x * pl[plsize].x + pl[plsize].y * pl[plsize].y);
      giveFeature(pl, types);
      // pl_surf_ += pl;
    }
    time += omp_get_wtime() - t0;
    printf("Feature extraction time: %lf \n", time / count);
  }
  else
  {
    for (int i = 1; i < plsize; i++)
    {
      if ((pl_orig.points[i].line < n_scans_) &&
          ((pl_orig.points[i].tag & 0x30) == 0x10 || (pl_orig.points[i].tag & 0x30) == 0x00))
      {
        valid_num++;
        if (valid_num % point_filter_num_ == 0)
        {
          pl_full_[i].x = pl_orig.points[i].x;
          pl_full_[i].y = pl_orig.points[i].y;
          pl_full_[i].z = pl_orig.points[i].z;
          pl_full_[i].intensity = pl_orig.points[i].intensity;
          float offset_ms = static_cast<float>((pl_orig.points[i].timestamp - head_time_ns) / 1e6);
          pl_full_[i].curvature = offset_ms > 0.f ? offset_ms : 0.f;

          if (((abs(pl_full_[i].x - pl_full_[i - 1].x) > 1e-7)
              || (abs(pl_full_[i].y - pl_full_[i - 1].y) > 1e-7)
              || (abs(pl_full_[i].z - pl_full_[i - 1].z) > 1e-7))
              && (pl_full_[i].x * pl_full_[i].x + pl_full_[i].y * pl_full_[i].y + pl_full_[i].z * pl_full_[i].z > (blind_ * blind_)))
          {
            pl_surf_.push_back(pl_full_[i]);
          }
        }
      }
    }
  }
}

// 沿一条扫描线看局部几何：一组点共线就标成平面，距离突变标成边缘。
// 默认配置不调用这里。打开 feature_extract_enable 后，pl_surf_ 里只剩面点。
void PointcloudProcess::giveFeature(pcl::PointCloud<PointType>& pl, vector<OrgType>& types)
{
  int plsize = pl.size();
  int plsize2;
  if (plsize == 0)
  {
    printf("something wrong\n");
    return;
  }
  uint head = 0;

  while (types[head].range_ < blind_)
  {
    head++;
  }

  // Surf
  plsize2 = (plsize > group_size_) ? (plsize - group_size_) : 0;

  Eigen::Vector3d curr_direct(Eigen::Vector3d::Zero());
  Eigen::Vector3d last_direct(Eigen::Vector3d::Zero());

  uint i_nex = 0, i2;
  uint last_i = 0;
  uint last_i_nex = 0;
  int last_state = 0;
  int plane_type;

  for (uint i = head; i < plsize2; i++)
  {
    if (types[i].range_ < blind_)
    {
      continue;
    }

    i2 = i;

    plane_type = planeJudge(pl, types, i, i_nex, curr_direct);

    if (plane_type == 1)
    {
      for (uint j = i; j <= i_nex; j++)
      {
        if (j != i && j != i_nex)
        {
          types[j].ftype_ = RealPlane;
        }
        else
        {
          types[j].ftype_ = PossPlane;
        }
      }

      // if(last_state==1 && fabs(last_direct.sum())>0.5)
      if (last_state == 1 && last_direct.norm() > 0.1)
      {
        double mod = last_direct.transpose() * curr_direct;
        if (mod > -0.707 && mod < 0.707)
        {
          types[i].ftype_ = EdgePlane;
        }
        else
        {
          types[i].ftype_ = RealPlane;
        }
      }

      i = i_nex - 1;
      last_state = 1;
    }
    else  // if(plane_type == 2)
    {
      i = i_nex;
      last_state = 0;
    }
    // else if(plane_type == 0)
    // {
    //   if(last_state == 1)
    //   {
    //     uint i_nex_tem;
    //     uint j;
    //     for(j=last_i+1; j<=last_i_nex; j++)
    //     {
    //       uint i_nex_tem2 = i_nex_tem;
    //       Eigen::Vector3d curr_direct2;

    //       uint ttem = planeJudge(pl, types, j, i_nex_tem, curr_direct2);

    //       if(ttem != 1)
    //       {
    //         i_nex_tem = i_nex_tem2;
    //         break;
    //       }
    //       curr_direct = curr_direct2;
    //     }

    //     if(j == last_i+1)
    //     {
    //       last_state = 0;
    //     }
    //     else
    //     {
    //       for(uint k=last_i_nex; k<=i_nex_tem; k++)
    //       {
    //         if(k != i_nex_tem)
    //         {
    //           types[k].ftype_ = RealPlane;
    //         }
    //         else
    //         {
    //           types[k].ftype_ = PossPlane;
    //         }
    //       }
    //       i = i_nex_tem-1;
    //       i_nex = i_nex_tem;
    //       i2 = j-1;
    //       last_state = 1;
    //     }

    //   }
    // }

    last_i = i2;
    last_i_nex = i_nex;
    last_direct = curr_direct;
  }

  plsize2 = plsize > 3 ? plsize - 3 : 0;
  for (uint i = head + 3; i < plsize2; i++)
  {
    if (types[i].range_ < blind_ || types[i].ftype_ >= RealPlane)
    {
      continue;
    }

    if (types[i - 1].dista_ < 1e-16 || types[i].dista_ < 1e-16)
    {
      continue;
    }

    Eigen::Vector3d vec_a(pl[i].x, pl[i].y, pl[i].z);
    Eigen::Vector3d vecs[2];

    for (int j = 0; j < 2; j++)
    {
      int m = -1;
      if (j == 1)
      {
        m = 1;
      }

      if (types[i + m].range_ < blind_)
      {
        if (types[i].range_ > inf_bound_)
        {
          types[i].edj_[j] = NrInf;
        }
        else
        {
          types[i].edj_[j] = NrBlind;
        }
        continue;
      }

      vecs[j] = Eigen::Vector3d(pl[i + m].x, pl[i + m].y, pl[i + m].z);
      vecs[j] = vecs[j] - vec_a;

      types[i].angle_[j] = vec_a.dot(vecs[j]) / vec_a.norm() / vecs[j].norm();
      if (types[i].angle_[j] < jump_up_limit_)
      {
        types[i].edj_[j] = Nr180;
      }
      else if (types[i].angle_[j] > jump_down_limit_)
      {
        types[i].edj_[j] = NrZero;
      }
    }

    types[i].intersect_ = vecs[Prev].dot(vecs[Next]) / vecs[Prev].norm() / vecs[Next].norm();
    if (types[i].edj_[Prev] == NrNor && types[i].edj_[Next] == NrZero && types[i].dista_ > 0.0225 &&
        types[i].dista_ > 4 * types[i - 1].dista_)
    {
      if (types[i].intersect_ > cos160_)
      {
        if (edgeJumpJudge(pl, types, i, Prev))
        {
          types[i].ftype_ = EdgeJump;
        }
      }
    }
    else if (types[i].edj_[Prev] == NrZero && types[i].edj_[Next] == NrNor && types[i - 1].dista_ > 0.0225 &&
             types[i - 1].dista_ > 4 * types[i].dista_)
    {
      if (types[i].intersect_ > cos160_)
      {
        if (edgeJumpJudge(pl, types, i, Next))
        {
          types[i].ftype_ = EdgeJump;
        }
      }
    }
    else if (types[i].edj_[Prev] == NrNor && types[i].edj_[Next] == NrInf)
    {
      if (edgeJumpJudge(pl, types, i, Prev))
      {
        types[i].ftype_ = EdgeJump;
      }
    }
    else if (types[i].edj_[Prev] == NrInf && types[i].edj_[Next] == NrNor)
    {
      if (edgeJumpJudge(pl, types, i, Next))
      {
        types[i].ftype_ = EdgeJump;
      }
    }
    else if (types[i].edj_[Prev] > NrNor && types[i].edj_[Next] > NrNor)
    {
      if (types[i].ftype_ == Nor)
      {
        types[i].ftype_ = Wire;
      }
    }
  }

  plsize2 = plsize - 1;
  double ratio;
  for (uint i = head + 1; i < plsize2; i++)
  {
    if (types[i].range_ < blind_ || types[i - 1].range_ < blind_ || types[i + 1].range_ < blind_)
    {
      continue;
    }

    if (types[i - 1].dista_ < 1e-8 || types[i].dista_ < 1e-8)
    {
      continue;
    }

    if (types[i].ftype_ == Nor)
    {
      if (types[i - 1].dista_ > types[i].dista_)
      {
        ratio = types[i - 1].dista_ / types[i].dista_;
      }
      else
      {
        ratio = types[i].dista_ / types[i - 1].dista_;
      }

      if (types[i].intersect_ < smallp_intersect_ && ratio < smallp_ratio_)
      {
        if (types[i - 1].ftype_ == Nor)
        {
          types[i - 1].ftype_ = RealPlane;
        }
        if (types[i + 1].ftype_ == Nor)
        {
          types[i + 1].ftype_ = RealPlane;
        }
        types[i].ftype_ = RealPlane;
      }
    }
  }

  int last_surface = -1;
  for (uint j = head; j < plsize; j++)
  {
    if (types[j].ftype_ == PossPlane || types[j].ftype_ == RealPlane)
    {
      if (last_surface == -1)
      {
        last_surface = j;
      }

      if (j == uint(last_surface + point_filter_num_ - 1))
      {
        PointType ap;
        ap.x = pl[j].x;
        ap.y = pl[j].y;
        ap.z = pl[j].z;
        ap.intensity = pl[j].intensity;
        ap.curvature = pl[j].curvature;
        pl_surf_.push_back(ap);

        last_surface = -1;
      }
    }
    else
    {
      if (types[j].ftype_ == EdgeJump || types[j].ftype_ == EdgePlane)
      {
        pl_corn_.push_back(pl[j]);
      }
      if (last_surface != -1)
      {
        PointType ap;
        for (uint k = last_surface; k < j; k++)
        {
          ap.x += pl[k].x;
          ap.y += pl[k].y;
          ap.z += pl[k].z;
          ap.intensity += pl[k].intensity;
          ap.curvature += pl[k].curvature;
        }
        ap.x /= (j - last_surface);
        ap.y /= (j - last_surface);
        ap.z /= (j - last_surface);
        ap.intensity /= (j - last_surface);
        ap.curvature /= (j - last_surface);
        pl_surf_.push_back(ap);
      }
      last_surface = -1;
    }
  }
}

int PointcloudProcess::planeJudge(const PointCloudXYZI& pl, vector<OrgType>& types, uint i_cur, uint& i_nex,
                            Eigen::Vector3d& curr_direct)
{
  double group_dis = dis_a_ * types[i_cur].range_ + dis_b_;
  group_dis = group_dis * group_dis;
  // i_nex = i_cur;

  double two_dis;
  vector<double> disarr;
  disarr.reserve(20);

  for (i_nex = i_cur; i_nex < i_cur + group_size_; i_nex++)
  {
    if (types[i_nex].range_ < blind_)
    {
      curr_direct.setZero();
      return 2;
    }
    disarr.push_back(types[i_nex].dista_);
  }

  for (;;)
  {
    if ((i_cur >= pl.size()) || (i_nex >= pl.size()))
      break;

    if (types[i_nex].range_ < blind_)
    {
      curr_direct.setZero();
      return 2;
    }
    vx_ = pl[i_nex].x - pl[i_cur].x;
    vy_ = pl[i_nex].y - pl[i_cur].y;
    vz_ = pl[i_nex].z - pl[i_cur].z;
    two_dis = vx_ * vx_ + vy_ * vy_ + vz_ * vz_;
    if (two_dis >= group_dis)
    {
      break;
    }
    disarr.push_back(types[i_nex].dista_);
    i_nex++;
  }

  double leng_wid = 0;
  double v1[3], v2[3];
  for (uint j = i_cur + 1; j < i_nex; j++)
  {
    if ((j >= pl.size()) || (i_cur >= pl.size()))
      break;
    v1[0] = pl[j].x - pl[i_cur].x;
    v1[1] = pl[j].y - pl[i_cur].y;
    v1[2] = pl[j].z - pl[i_cur].z;

    v2[0] = v1[1] * vz_ - vy_ * v1[2];
    v2[1] = v1[2] * vx_ - v1[0] * vz_;
    v2[2] = v1[0] * vy_ - vx_ * v1[1];

    double lw = v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2];
    if (lw > leng_wid)
    {
      leng_wid = lw;
    }
  }

  if ((two_dis * two_dis / leng_wid) < p2l_ratio_)
  {
    curr_direct.setZero();
    return 0;
  }

  uint disarrsize = disarr.size();
  for (uint j = 0; j < disarrsize - 1; j++)
  {
    for (uint k = j + 1; k < disarrsize; k++)
    {
      if (disarr[j] < disarr[k])
      {
        leng_wid = disarr[j];
        disarr[j] = disarr[k];
        disarr[k] = leng_wid;
      }
    }
  }

  if (disarr[disarr.size() - 2] < 1e-16)
  {
    curr_direct.setZero();
    return 0;
  }

  double dismax_mid = disarr[0] / disarr[disarrsize / 2];
  double dismid_min = disarr[disarrsize / 2] / disarr[disarrsize - 2];

  if (dismax_mid >= limit_maxmid_ || dismid_min >= limit_midmin_)
  {
    curr_direct.setZero();
    return 0;
  }

  curr_direct << vx_, vy_, vz_;
  curr_direct.normalize();
  return 1;
}

bool PointcloudProcess::edgeJumpJudge(const PointCloudXYZI& pl, vector<OrgType>& types, uint i, Surround nor_dir)
{
  if (nor_dir == 0)
  {
    if (types[i - 1].range_ < blind_ || types[i - 2].range_ < blind_)
    {
      return false;
    }
  }
  else if (nor_dir == 1)
  {
    if (types[i + 1].range_ < blind_ || types[i + 2].range_ < blind_)
    {
      return false;
    }
  }
  double d1 = types[i + nor_dir - 1].dista_;
  double d2 = types[i + 3 * nor_dir - 2].dista_;
  double d;

  if (d1 < d2)
  {
    d = d1;
    d1 = d2;
    d2 = d;
  }

  d1 = sqrt(d1);
  d2 = sqrt(d2);

  if (d1 > edgea_ * d2 || (d1 - d2) > edgeb_)
  {
    return false;
  }

  return true;
}
