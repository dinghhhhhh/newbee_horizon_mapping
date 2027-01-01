#include <thread>

#include "engine/voxel_slam_engine.hpp"

using namespace std;

/** @brief 多线程边缘化：把最老扫描点写入固定地图并更新平面 */
void VoxelSlamEngine::multiMargi(OctoTreeView & feat_map,
                                 double jour,
                                 int win_count_,
                                 vector<ImuState> & xs,
                                 LidarFactor & voxopt,
                                 vector<SlideWindow *> & sw)
{
  // for(auto iter=feat_map.begin(); iter!=feat_map.end();)
  // {
  //   iter->second->jour = jour;
  //   iter->second->margi(win_count_, 1, xs, voxopt);
  //   if(iter->second->isexist_)
  //     iter++;
  //   else
  //   {
  //     iter->second->clearSlwd(sw);
  //     feat_map.erase(iter++);
  //   }
  // }
  // return;

  int thd_num_ = thread_num_;
  int g_size = feat_map.size();
  if (g_size == 0)
  {
    return;
  }
  // 体素数少于线程数时退回单线程，避免边缘化被整段跳过
  if (g_size < thd_num_)
  {
    thd_num_ = 1;
  }
  vector<vector<OctoTree *>> octs(thd_num_);
  vector<thread> mthreads(thd_num_);
  double part = 1.0 * g_size / thd_num_;
  int cnt = 0;
  for (auto iter = feat_map.begin(); iter != feat_map.end(); iter++)
  {
    iter->second->jour = jour;
    octs[cnt].push_back(iter->second);
    if (octs[cnt].size() >= part && cnt < thd_num_ - 1)
    {
      cnt++;
    }
  }

  auto margi_func =
    [](int win_cnt, vector<OctoTree *> & oct, vector<ImuState> xxs, LidarFactor & voxhess)
  {
    for (OctoTree * oc : oct)
    {
      oc->margi(win_cnt, 1, xxs, voxhess);
    }
  };

  for (int i = 1; i < thd_num_; i++)
  {
    mthreads[i] = thread(margi_func, win_count_, ref(octs[i]), xs, ref(voxopt));
  }

  for (int i = 0; i < thd_num_; i++)
  {
    if (i == 0)
    {
      margi_func(win_count_, octs[i], xs, voxopt);
    }
    else
    {
      mthreads[i].join();
    }
  }

  for (auto iter = feat_map.begin(); iter != feat_map.end();)
  {
    if (iter->second->isexist_)
      iter++;
    else
    {
      iter->second->clearSlwd(sw);
      feat_map.erase(iter++);
    }
  }
}

/** @brief 多线程平面判定与八叉树再切分，并汇总 LidarFactor */
void VoxelSlamEngine::multiRecut(OctoTreeView & feat_map,
                                 int win_count_,
                                 vector<ImuState> & xs,
                                 LidarFactor & voxopt,
                                 vector<vector<SlideWindow *>> & sws)
{
  // for(auto iter=feat_map.begin(); iter!=feat_map.end(); iter++)
  // {
  //   iter->second->recut(win_count_, xs, sws[0]);
  //   iter->second->trasOpt(voxopt);
  // }

  int thd_num_ = thread_num_;
  int g_size = feat_map.size();
  if (g_size == 0)
  {
    return;
  }
  // 体素数少于线程数时退回单线程，避免再切分被整段跳过
  if (g_size < thd_num_)
  {
    thd_num_ = 1;
  }
  vector<vector<OctoTree *>> octss(thd_num_);
  vector<thread> mthreads(thd_num_);
  double part = 1.0 * g_size / thd_num_;
  int cnt = 0;
  for (auto iter = feat_map.begin(); iter != feat_map.end(); iter++)
  {
    octss[cnt].push_back(iter->second);
    if (octss[cnt].size() >= part && cnt < thd_num_ - 1)
      cnt++;
  }

  auto recut_func =
    [](int win_count_, vector<OctoTree *> & oct, vector<ImuState> xxs, vector<SlideWindow *> & sw)
  {
    for (OctoTree * oc : oct)
      oc->recut(win_count_, xxs, sw);
  };

  for (int i = 1; i < thd_num_; i++)
  {
    mthreads[i] = thread(recut_func, win_count_, ref(octss[i]), xs, ref(sws[i]));
  }

  for (int i = 0; i < thd_num_; i++)
  {
    if (i == 0)
    {
      recut_func(win_count_, octss[i], xs, sws[i]);
    }
    else
    {
      mthreads[i].join();
    }
  }

  for (int i = 1; i < sws.size(); i++)
  {
    sws[0].insert(sws[0].end(), sws[i].begin(), sws[i].end());
    sws[i].clear();
  }

  for (auto iter = feat_map.begin(); iter != feat_map.end(); iter++)
    iter->second->trasOpt(voxopt);
}
