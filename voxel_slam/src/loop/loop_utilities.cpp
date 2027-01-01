#include <fstream>
#include <sstream>
#include <vector>

#include "loop/loop_utilities.hpp"
#include "engine/voxel_slam_engine.hpp"

using namespace std;

void readLidarstate(string filename, ScanPoseList & bl_tem)
{
  ifstream file(filename);
  if (!file.is_open())
  {
    printf("Error: %s not found\n", filename.c_str());
    return;
  }

  string lineStr, str;
  vector<double> nums;
  while (getline(file, lineStr))
  {
    nums.clear();
    stringstream ss(lineStr);
    while (getline(ss, str, ' '))
      nums.push_back(stod(str));

    ImuState xx;
    xx.t = nums[0];
    xx.p << nums[1], nums[2], nums[3];
    xx.R = Eigen::Quaterniond(nums[7], nums[4], nums[5], nums[6]).matrix();

    if (nums.size() >= 20)
    {
      xx.v << nums[8], nums[9], nums[10];
      xx.bg << nums[11], nums[12], nums[13];
      xx.ba << nums[14], nums[15], nums[16];
      xx.g << nums[17], nums[18], nums[19];
    }

    auto blp = std::make_unique<ScanPose>(xx, nullptr);
    ScanPose * blp_raw = blp.get();
    bl_tem.push_back(std::move(blp));

    if (nums.size() >= 26)
      for (int i = 0; i < 6; i++)
        blp_raw->v6[i] = nums[i + 20];
  }
}

double getMemory()
{
  ifstream infile("/proc/self/status");
  double mem = -1;
  string lineStr, str;
  while (getline(infile, lineStr))
  {
    stringstream ss(lineStr);
    bool is_find = false;
    while (ss >> str)
    {
      if (str == "VmRSS:")
      {
        is_find = true;
        continue;
      }

      if (is_find)
        mem = stod(str);
      break;
    }
    if (is_find)
      break;
  }
  return mem / (1048576);
}

void icpCheck(pcl::PointCloud<PointType> & pl_src,
              pcl::PointCloud<PointType> & pl_tar,
              CloudId pub_src,
              CloudId pub_tar,
              pair<Eigen::Vector3d, Eigen::Matrix3d> & loop_transform,
              ImuState & xx)
{
  pcl::PointCloud<PointType> pl1, pl2;
  for (PointType ap : pl_src.points)
  {
    Eigen::Vector3d v(ap.x, ap.y, ap.z);
    v = loop_transform.second * v + loop_transform.first;
    v = xx.R * v + xx.p;
    ap.x = v[0];
    ap.y = v[1];
    ap.z = v[2];
    pl1.push_back(ap);
  }
  for (PointType ap : pl_tar.points)
  {
    Eigen::Vector3d v(ap.x, ap.y, ap.z);
    v = xx.R * v + xx.p;
    ap.x = v[0];
    ap.y = v[1];
    ap.z = v[2];
    pl2.push_back(ap);
  }
  pubPlFunc(pl1, pub_src);
  pubPlFunc(pl2, pub_tar);
}

/** @brief 回环成功后切换地图、修正窗口状态并重建体素 */
void VoxelSlamEngine::loopUpdate()
{
  printf("loop update: %zu\n", sws_[0].size());
  double t1 = nowSec();
  // 释放旧 surf 地图，切换为回环优化后的 map_loop
  for (auto iter = surf_map_.begin(); iter != surf_map_.end(); iter++)
  {
    iter->second->clearSlwd(sws_[0]);
  }
  surf_map_.clear();
  surf_map_slide_.clear();
  surf_map_ = std::move(map_loop_);
  map_loop_.clear();

  printf("scan_poses_: %zu %zu %zu %d %d %zu\n", scan_poses_->size(), buf_lba2loop_.size(),
         x_buf_.size(), win_base_, win_count_, sws_[0].size());
  int blsize = scan_poses_->size();
  PointType ap = pcl_path_[0];
  pcl_path_.clear();

  // 用优化后位姿重建路径点
  for (int i = 0; i < blsize; i++)
  {
    ap.x = scan_poses_->at(i)->x.p[0];
    ap.y = scan_poses_->at(i)->x.p[1];
    ap.z = scan_poses_->at(i)->x.p[2];
    pcl_path_.push_back(ap);
  }

  // 对回环缓冲与滑动窗口状态施加全局增量 dx
  for (ScanPosePtr & bl : buf_lba2loop_)
  {
    bl->update(dx_);
    ap.x = bl->x.p[0];
    ap.y = bl->x.p[1];
    ap.z = bl->x.p[2];
    pcl_path_.push_back(ap);
  }

  for (int i = 0; i < win_count_; i++)
  {
    ImuState & x = x_buf_[i];
    x.v = dx_.R * x.v;
    x.p = dx_.R * x.p + dx_.p;
    x.R = dx_.R * x.R;
    if (g_update_.load() == 1)
      x.g = dx_.R * x.g;
    // PointType ap;
    ap.x = x.p[0];
    ap.y = x.p[1];
    ap.z = x.p[2];
    pcl_path_.push_back(ap);
  }

  pubPlFunc(pcl_path_, CloudId::CurrPath);

  std::vector<ImuState> path_states;
  path_states.reserve(scan_poses_->size() + buf_lba2loop_.size() + static_cast<size_t>(win_count_));
  for (const ScanPosePtr & bl : *scan_poses_)
  {
    path_states.push_back(bl->x);
  }
  for (const ScanPosePtr & bl : buf_lba2loop_)
  {
    path_states.push_back(bl->x);
  }
  for (int i = 0; i < win_count_; i++)
  {
    path_states.push_back(x_buf_[i]);
  }
  resetPath(path_states);

  x_curr_.R = x_buf_[win_count_ - 1].R;
  x_curr_.p = x_buf_[win_count_ - 1].p;
  x_curr_.v = dx_.R * x_curr_.v;
  x_curr_.g = x_buf_[win_count_ - 1].g;

  params_.mp.reset();

  // 将缓冲点云与窗口点云重新切体素入图
  for (ScanPosePtr & bl : buf_lba2loop_)
  {
    ImuState xx = bl->x;
    PVec pvec_tem = *(bl->pvec);
    for (PointVar & pv : pvec_tem)
      pv.pnt = xx.R * pv.pnt + xx.p;
    cutVoxel(surf_map_, pvec_tem, win_size_, 0, &params_.voxel_map, params_.mp.data());
  }

  PLV(3) pwld;
  for (int i = 0; i < win_count_; i++)
  {
    pwld.clear();
    for (PointVar & pv : *pvec_buf_[i])
      pwld.push_back(x_buf_[i].R * pv.pnt + x_buf_[i].p);
    cutVoxel(surf_map_, pvec_buf_[i], i, surf_map_slide_, win_size_, pwld, sws_[0],
             &params_.voxel_map, params_.mp.data());
  }

  for (auto iter = surf_map_.begin(); iter != surf_map_.end(); ++iter)
    iter->second->recut(win_count_, x_buf_, sws_[0]);

  if (g_update_.load() == 1)
    g_update_.store(2);
  loop_detect_.store(0);
  double t2 = nowSec();
  printf("loop head: %lf %zu\n", t2 - t1, sws_[0].size());
}

void VoxelSlamEngine::keyframeLoading(double jour)
{
  if (history_kfsize_ <= 0)
    return;
  double tt1 = nowSec();
  PointType ap_curr;
  ap_curr.x = x_curr_.p[0];
  ap_curr.y = x_curr_.p[1];
  ap_curr.z = x_curr_.p[2];
  vector<int> vec_idx;
  vector<float> vec_dis;
  // 半径搜索邻近历史关键帧，取一帧点云切体素补入当前地图
  kd_keyframes_.radiusSearch(ap_curr, 10, vec_idx, vec_dis);

  for (int id : vec_idx)
  {
    int ord_kf = pl_kdmap_->points[id].curvature;
    if (keyframes_->at(id)->exist)
    {
      Keyframe & kf = *(keyframes_->at(id));
      ImuState & xx = kf.x0;
      PVec pvec;
      pvec.reserve(kf.plptr->size());

      PointVar pv;
      pv.var.setZero();
      int plsize = kf.plptr->size();
      // for(int j=0; j<plsize; j+=2)
      for (int j = 0; j < plsize; j++)
      {
        PointType ap = kf.plptr->points[j];
        pv.pnt << ap.x, ap.y, ap.z;
        pv.pnt = xx.R * pv.pnt + xx.p;
        pvec.push_back(pv);
      }

      cutVoxel(surf_map_, pvec, win_size_, jour, &params_.voxel_map, params_.mp.data());
      kf.exist = 0;
      history_kfsize_--;
      break;
    }
  }
}
