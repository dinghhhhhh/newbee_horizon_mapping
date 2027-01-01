#include "mapping/voxel_operations.hpp"

using namespace std;

void cutVoxel(OctoTreeMap & feat_map,
              PVecPtr pvec,
              int win_count_,
              OctoTreeView & feat_tem_map,
              int wdsize_,
              PLV(3) & pwld,
              vector<SlideWindow *> & sws,
              VoxelMapParams * map_params,
              int * mp)
{
  int plsize = pvec->size();
  for (int i = 0; i < plsize; i++)
  {
    PointVar & pv = (*pvec)[i];
    Eigen::Vector3d & pw = pwld[i];
    float loc[3];
    for (int j = 0; j < 3; j++)
    {
      loc[j] = pw[j] / map_params->voxel_size;
      if (loc[j] < 0)
      {
        loc[j] -= 1;
      }
    }

    VoxelLoc position(loc[0], loc[1], loc[2]);
    auto iter = feat_map.find(position);
    if (iter != feat_map.end())
    {
      iter->second->allocate(win_count_, pv, pw, sws);
      iter->second->isexist_ = true;
      if (feat_tem_map.find(position) == feat_tem_map.end())
      {
        feat_tem_map[position] = iter->second.get();
      }
    }
    else
    {
      auto ot = std::make_unique<OctoTree>(0, wdsize_, map_params, mp);
      ot->allocate(win_count_, pv, pw, sws);
      ot->voxel_center_[0] = (0.5 + position.x) * map_params->voxel_size;
      ot->voxel_center_[1] = (0.5 + position.y) * map_params->voxel_size;
      ot->voxel_center_[2] = (0.5 + position.z) * map_params->voxel_size;
      ot->quater_length_ = map_params->voxel_size / 4.0;
      feat_tem_map[position] = ot.get();
      feat_map[position] = std::move(ot);
    }
  }
}

void cutVoxelMulti(OctoTreeMap & feat_map,
                   PVecPtr pvec,
                   int win_count_,
                   OctoTreeView & feat_tem_map,
                   int wdsize_,
                   PLV(3) & pwld,
                   vector<vector<SlideWindow *>> & sws,
                   VoxelMapParams * map_params,
                   int * mp)
{
  unordered_map<OctoTree *, vector<int>> map_pvec;
  int plsize = pvec->size();
  for (int i = 0; i < plsize; i++)
  {
    PointVar & pv = (*pvec)[i];
    Eigen::Vector3d & pw = pwld[i];
    float loc[3];
    for (int j = 0; j < 3; j++)
    {
      loc[j] = pw[j] / map_params->voxel_size;
      if (loc[j] < 0)
      {
        loc[j] -= 1;
      }
    }

    VoxelLoc position(loc[0], loc[1], loc[2]);
    auto iter = feat_map.find(position);
    OctoTree * ot = nullptr;
    if (iter != feat_map.end())
    {
      iter->second->isexist_ = true;
      if (feat_tem_map.find(position) == feat_tem_map.end())
      {
        feat_tem_map[position] = iter->second.get();
      }
      ot = iter->second.get();
    }
    else
    {
      auto created = std::make_unique<OctoTree>(0, wdsize_, map_params, mp);
      created->voxel_center_[0] = (0.5 + position.x) * map_params->voxel_size;
      created->voxel_center_[1] = (0.5 + position.y) * map_params->voxel_size;
      created->voxel_center_[2] = (0.5 + position.z) * map_params->voxel_size;
      created->quater_length_ = map_params->voxel_size / 4.0;
      ot = created.get();
      feat_tem_map[position] = ot;
      feat_map[position] = std::move(created);
    }

    map_pvec[ot].push_back(i);
  }

  vector<pair<OctoTree * const, vector<int>> *> octs;
  octs.reserve(map_pvec.size());
  for (auto iter = map_pvec.begin(); iter != map_pvec.end(); iter++)
  {
    octs.push_back(&(*iter));
  }

  auto allocateRange = [&](int head, int tail, vector<SlideWindow *> & sw)
  {
    for (int j = head; j < tail; j++)
    {
      for (int k : octs[j]->second)
      {
        octs[j]->first->allocate(win_count_, (*pvec)[k], pwld[k], sw);
      }
    }
  };

  int thd_num_ = static_cast<int>(sws.size());
  int g_size = static_cast<int>(octs.size());
  if (g_size == 0)
  {
    return;
  }
  // 体素数少于线程数时退回单线程，避免整帧点被丢掉
  if (thd_num_ <= 1 || g_size < thd_num_)
  {
    vector<SlideWindow *> local_sw;
    vector<SlideWindow *> & sw = thd_num_ > 0 ? sws[0] : local_sw;
    allocateRange(0, g_size, sw);
    return;
  }

  vector<thread> mthreads(thd_num_);
  double part = 1.0 * g_size / thd_num_;

  int swsize = sws[0].size() / thd_num_;
  for (int i = 1; i < thd_num_; i++)
  {
    sws[i].insert(sws[i].end(), sws[0].end() - swsize, sws[0].end());
    sws[0].erase(sws[0].end() - swsize, sws[0].end());
  }

  for (int i = 1; i < thd_num_; i++)
  {
    mthreads[i] = thread(
      [&](int head, int tail, vector<SlideWindow *> & sw)
      {
        allocateRange(head, tail, sw);
      },
      part * i, part * (i + 1), ref(sws[i]));
  }

  for (int i = 0; i < thd_num_; i++)
  {
    if (i == 0)
    {
      allocateRange(0, int(part), sws[0]);
    }
    else
    {
      mthreads[i].join();
    }
  }
}

void cutVoxel(OctoTreeMap & feat_map,
              PVec & pvec,
              int wdsize_,
              double jour,
              VoxelMapParams * map_params,
              int * mp)
{
  for (PointVar & pv : pvec)
  {
    float loc[3];
    for (int j = 0; j < 3; j++)
    {
      loc[j] = pv.pnt[j] / map_params->voxel_size;
      if (loc[j] < 0)
      {
        loc[j] -= 1;
      }
    }

    VoxelLoc position(loc[0], loc[1], loc[2]);
    auto iter = feat_map.find(position);
    if (iter != feat_map.end())
    {
      iter->second->allocateFix(pv);
    }
    else
    {
      auto ot = std::make_unique<OctoTree>(0, wdsize_, map_params, mp);
      ot->pushFixNovar(pv);
      ot->voxel_center_[0] = (0.5 + position.x) * map_params->voxel_size;
      ot->voxel_center_[1] = (0.5 + position.y) * map_params->voxel_size;
      ot->voxel_center_[2] = (0.5 + position.z) * map_params->voxel_size;
      ot->quater_length_ = map_params->voxel_size / 4.0;
      ot->jour = jour;
      feat_map[position] = std::move(ot);
    }
  }
}

int match(OctoTreeMap & feat_map,
          Eigen::Vector3d & wld,
          Plane *& pla,
          Eigen::Matrix3d & var_wld,
          double & sigma_d,
          OctoTree *& oc,
          const VoxelMapParams & map_params)
{
  int flag = 0;

  float loc[3];
  for (int j = 0; j < 3; j++)
  {
    loc[j] = wld[j] / map_params.voxel_size;
    if (loc[j] < 0)
    {
      loc[j] -= 1;
    }
  }
  VoxelLoc position(loc[0], loc[1], loc[2]);
  auto iter = feat_map.find(position);
  if (iter != feat_map.end())
  {
    double max_prob = 0;
    flag = iter->second->match(wld, pla, max_prob, var_wld, sigma_d, oc);
    if (flag && pla == nullptr)
    {
      printf("pla null max_prob: %lf %ld %ld %ld\n", max_prob, iter->first.x, iter->first.y,
             iter->first.z);
    }
  }

  return flag;
}
