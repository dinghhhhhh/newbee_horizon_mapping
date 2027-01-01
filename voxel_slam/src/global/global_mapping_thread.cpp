#include "common/idle_wait.hpp"
#include "global/octree_gba.hpp"
#include "io/visual_publisher.hpp"
#include "engine/voxel_slam_engine.hpp"

using namespace std;

/** @brief HBA 自上而下：等待底向上边，再把 GBA 边加入位姿图 */
void VoxelSlamEngine::topDownProcess(gtsam::Values & initial,
                                     gtsam::NonlinearFactorGraph & graph,
                                     vector<int> & ids,
                                     vector<int> & stepsizes)
{
  cnct_map_ = ids;
  gba_size_ = multimap_keyframes_.back()->size();
  gba_handshake_.request();

  pcl::PointCloud<PointType> pl0;
  pubPlFunc(pl0, CloudId::Pmap);
  pubPlFunc(pl0, CloudId::Cmap);
  pubPlFunc(pl0, CloudId::CurrPath);
  pubPlFunc(pl0, CloudId::PrevPath);
  pubPlFunc(pl0, CloudId::Scan);

  double t0 = nowSec();
  if (!gba_handshake_.wait(running_))
  {
    return;
  }

  for (PgoEdge & edge : gba_edges1_.edges)
  {
    vector<int> step(2);
    if (edge.isAdapt(ids, step))
    {
      int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
      for (int i = 0; i < edge.rots.size(); i++)
      {
        int id1 = mp[0] + edge.ids1[i];
        int id2 = mp[1] + edge.ids2[i];
        gtsam::noiseModel::Diagonal::shared_ptr v6_noise =
          gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(edge.covs[i]));
        addEdge(id1, id2, edge.rots[i], edge.tras[i], graph, v6_noise);
      }
    }
  }

  for (PgoEdge & edge : gba_edges2_.edges)
  {
    vector<int> step(2);
    if (edge.isAdapt(ids, step))
    {
      int mp[2] = {stepsizes[step[0]], stepsizes[step[1]]};
      for (int i = 0; i < edge.rots.size(); i++)
      {
        int id1 = mp[0] + edge.ids1[i];
        int id2 = mp[1] + edge.ids2[i];
        gtsam::noiseModel::Diagonal::shared_ptr v6_noise =
          gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(edge.covs[i]));
        addEdge(id1, id2, edge.rots[i], edge.tras[i], graph, v6_noise);
      }
    }
  }

  gtsam::ISAM2Params parameters;
  parameters.relinearizeThreshold = 0.01;
  parameters.relinearizeSkip = 1;
  gtsam::ISAM2 isam(parameters);
  isam.update(graph, initial);

  for (int i = 0; i < 5; i++)
    isam.update();
  gtsam::Values results = isam.calculateEstimate();
  int resultsize = results.size();

  int idsize = ids.size();
  for (int ii = 0; ii < idsize; ii++)
  {
    int tip = ids[ii];
    for (int j = stepsizes[ii]; j < stepsizes[ii + 1]; j++)
    {
      int ord = j - stepsizes[ii];
      multimap_scan_poses_[tip]->at(ord)->setState(results.at(j).cast<gtsam::Pose3>());
    }
  }

  Eigen::Quaterniond qq(multimap_scan_poses_[0]->at(0)->x.R);

  double t1 = nowSec();
  printf("GBA opt: %lfs\n", t1 - t0);

  for (int ii = 0; ii < idsize; ii++)
  {
    int tip = ids[ii];
    for (KeyframePtr & smp : *multimap_keyframes_[tip])
    {
      smp->x0 = multimap_scan_poses_[tip]->at(smp->id)->x;
    }
  }

  visual_->pubGlobalPath(multimap_scan_poses_, CloudId::PrevPath, ids);
  vector<int> ids2 = ids;
  ids2.pop_back();
  visual_->pubGlobalmap(multimap_keyframes_, ids2, CloudId::Pmap);
  ids2.clear();
  ids2.push_back(ids.back());
  visual_->pubGlobalmap(multimap_keyframes_, ids2, CloudId::Cmap);
}

/** @brief HBA 自下而上：在关键帧子图间添加相对边 */
void VoxelSlamEngine::hbaAddEdge(vector<ImuState> & p_xs,
                                 vector<Keyframe *> & p_smps,
                                 PgoEdges & gba_edges,
                                 vector<int> & maps,
                                 int max_iter,
                                 int thread_num_,
                                 pcl::PointCloud<PointType>::Ptr plptr)
{
  bool is_display = false;
  if (plptr == nullptr)
    is_display = true;

  double t0 = nowSec();
  vector<Keyframe *> smps;
  vector<ImuState> xs;
  int last_mp = -1, isCnct = 0;
  for (int i = 0; i < p_smps.size(); i++)
  {
    Keyframe * smp = p_smps[i];
    if (smp->mp != last_mp)
    {
      isCnct = 0;
      for (int & m : maps)
        if (smp->mp == m)
        {
          isCnct = 1;
          break;
        }
      last_mp = smp->mp;
    }

    if (isCnct)
    {
      smps.push_back(smp);
      xs.push_back(p_xs[i]);
    }
  }

  int wdsize_ = smps.size();
  Eigen::MatrixXd hess;
  vector<double> gba_eigen_value_array_orig = params_.gba.eigen_value_array;
  double gba_min_eigen_value_orig = params_.gba.min_eigen_value;
  double gba_voxel_size_orig = params_.gba.voxel_size;

  int up = 4;
  int converge_flag = 0;
  double converge_thre = 0.05;

  for (int iterCnt = 0; iterCnt < max_iter; iterCnt++)
  {
    if (converge_flag == 1 || iterCnt == max_iter - 1)
    {
      // if(plptr == nullptr)
      // {
      //   break;
      // }

      params_.gba.voxel_size = params_.voxel_map.voxel_size;
      params_.gba.eigen_value_array = params_.voxel_map.plane_eigen_value_thre;
      params_.gba.min_eigen_value = params_.voxel_map.min_eigen_value;
    }

    unordered_map<VoxelLoc, OctreeGBA *> oct_map;
    for (int i = 0; i < wdsize_; i++)
      OctreeGBA::cutVoxel(oct_map, xs[i], smps[i]->plptr, i, wdsize_, &params_.gba);

    LidarFactor voxhess(wdsize_);
    octreeGbaMultiRecut(oct_map, voxhess, thread_num_);

    LidarBaOptimizer opt_lsv;
    opt_lsv.thd_num_ = thread_num_;
    vector<double> resis;
    bool is_converge = opt_lsv.dampingIter(xs, voxhess, &hess, resis, up, is_display);
    if (is_display)
      printf("%lf\n", fabs(resis[0] - resis[1]) / resis[0]);
    if ((fabs(resis[0] - resis[1]) / resis[0] < converge_thre && is_converge) ||
        (iterCnt == max_iter - 2 && converge_flag == 0))
    {
      converge_thre = 0.01;
      if (converge_flag == 0)
      {
        converge_flag = 1;
      }
      else if (converge_flag == 1)
      {
        break;
      }
    }
  }

  params_.gba.eigen_value_array = gba_eigen_value_array_orig;
  params_.gba.min_eigen_value = gba_min_eigen_value_orig;
  params_.gba.voxel_size = gba_voxel_size_orig;

  for (int i = 0; i < wdsize_ - 1; i++)
    for (int j = i + 1; j < wdsize_; j++)
    {
      bool isAdd = true;
      Eigen::Matrix<double, 6, 1> v6;
      for (int k = 0; k < 6; k++)
      {
        double hc = fabs(hess(6 * i + k, 6 * j + k));
        if (hc < 1e-6)  // 1e-6
        {
          isAdd = false;
          break;
        }
        v6[k] = 1.0 / hc;
      }

      if (isAdd)
      {
        Keyframe & s1 = *smps[i];
        Keyframe & s2 = *smps[j];
        Eigen::Vector3d tra = xs[i].R.transpose() * (xs[j].p - xs[i].p);
        Eigen::Matrix3d rot = xs[i].R.transpose() * xs[j].R;
        gba_edges.push(s1.mp, s2.mp, s1.id, s2.id, rot, tra, v6);
      }
    }

  if (plptr != nullptr)
  {
    pcl::PointCloud<PointType> pl;
    ImuState xc = xs[0];
    for (int i = 0; i < wdsize_; i++)
    {
      Eigen::Vector3d dp = xc.R.transpose() * (xs[i].p - xc.p);
      Eigen::Matrix3d dR = xc.R.transpose() * xs[i].R;
      for (PointType ap : smps[i]->plptr->points)
      {
        Eigen::Vector3d v3(ap.x, ap.y, ap.z);
        v3 = dR * v3 + dp;
        ap.x = v3[0];
        ap.y = v3[1];
        ap.z = v3[2];
        ap.intensity = smps[i]->mp;
        pl.push_back(ap);
      }
    }

    downSamplingVoxel(pl, params_.voxel_map.voxel_size / 8);
    plptr->clear();
    plptr->reserve(pl.size());
    for (PointType & ap : pl.points)
      plptr->push_back(ap);
  }
  else
  {
    // pcl::PointCloud<PointType> pl, path;
    // pubPlFunc(pl, CloudId::Test);
    // for(int i=0; i<wdsize_; i++)
    // {
    //   PointType pt;
    //   pt.x = xs[i].p[0]; pt.y = xs[i].p[1]; pt.z = xs[i].p[2];
    //   path.push_back(pt);
    //   for(int j=1; j<smps[i]->plptr->size(); j+=2)
    //   {
    //     PointType ap = smps[i]->plptr->points[j];
    //     Eigen::Vector3d v3(ap.x, ap.y, ap.z);
    //     v3 = xs[i].R * v3 + xs[i].p;
    //     ap.x = v3[0]; ap.y = v3[1]; ap.z = v3[2];
    //     ap.intensity = smps[i]->mp;
    //     pl.push_back(ap);

    //     if(pl.size() > 1e7)
    //     {
    //       pubPlFunc(pl, CloudId::Test);
    //       pl.clear();
    //       sleep(0.05);
    //     }
    //   }
    // }
    // pubPlFunc(pl, CloudId::Test);
    // return;
  }
}

/** @brief 全局建图主线程：触发并执行 HBA/GBA 底向上优化 */
void VoxelSlamEngine::thdGlobalmapping()
{
  params_.gba.voxel_size = config_.gba_voxel_size;
  params_.gba.min_eigen_value = config_.gba_min_eigen_value;
  params_.gba.eigen_value_array = config_.gba_eigen_value_array;
  params_.gba.max_layer = params_.voxel_map.max_layer;
  for (double & iter : params_.gba.eigen_value_array)
  {
    iter = 1.0 / iter;
  }
  int total_max_iter = config_.gba_total_max_iter;

  vector<Keyframe *> gba_submaps;
  deque<int> localID;

  int smp_mp = 0;
  int buf_base = 0;
  int wdsize_ = 10;
  int mgsize = 5;
  int thread_num_ = 5;

  while (slamOk() && running_.load())
  {
    size_t map_count = 0;
    bool last_empty = true;
    {
      std::lock_guard<std::mutex> lock(mtx_keyframe_);
      map_count = multimap_keyframes_.size();
      if (map_count > 0)
      {
        last_empty = multimap_keyframes_.back()->empty();
      }
    }
    if (map_count == 0)
    {
      idleWaitMs(100);
      continue;
    }

    int smp_flag = 0;
    if (smp_mp + 1 < static_cast<int>(map_count) && !last_empty)
      smp_flag = 1;

    size_t smp_size = 0;
    {
      std::lock_guard<std::mutex> lock(mtx_keyframe_);
      smp_size = multimap_keyframes_[smp_mp]->size();
    }
    int total_ba = 0;
    if (gba_handshake_.pending() && smp_mp >= cnct_map_.back() && gba_size_ <= buf_base)
    {
      printf("gba handshake enter\n");
      total_ba = 1;
    }
    else if (smp_size <= static_cast<size_t>(buf_base))
    {
      if (smp_flag == 0)
      {
        idleWaitMs(100);
        continue;
      }
    }
    else
    {
      {
        std::lock_guard<std::mutex> lock(mtx_keyframe_);
        multimap_keyframes_[smp_mp]->at(buf_base)->mp = smp_mp;
      }
      localID.push_back(buf_base);

      buf_base++;
      if (localID.size() < wdsize_)
      {
        idleWaitMs(100);
        continue;
      }
    }

    vector<ImuState> xs;
    vector<Keyframe *> smp_local;
    mtx_keyframe_.lock();
    for (int i : localID)
    {
      xs.push_back(multimap_keyframes_[smp_mp]->at(i)->x0);
      smp_local.push_back(multimap_keyframes_[smp_mp]->at(i).get());
    }
    mtx_keyframe_.unlock();

    double tg1 = nowSec();

    Keyframe * gba_smp = new Keyframe(smp_local[0]->x0);
    vector<int> mps{smp_mp};
    hbaAddEdge(xs, smp_local, gba_edges1_, mps, 1, 2, gba_smp->plptr);
    gba_smp->id = smp_local[0]->id;
    gba_smp->mp = smp_mp;
    gba_submaps.push_back(gba_smp);

    if (total_ba == 1)
    {
      printf("GBAsize: %d\n", gba_size_);
      vector<ImuState> xs;
      mtx_keyframe_.lock();
      for (Keyframe * smp : gba_submaps)
      {
        xs.push_back(multimap_scan_poses_[smp->mp]->at(smp->id)->x);
      }
      mtx_keyframe_.unlock();
      gba_edges2_.edges.clear();
      gba_edges2_.mates.clear();
      hbaAddEdge(xs, gba_submaps, gba_edges2_, cnct_map_, total_max_iter, thread_num_);

      if (is_finish_.load())
      {
        for (int i = 0; i < gba_submaps.size(); i++)
          delete gba_submaps[i];
      }
      gba_submaps.clear();

      malloc_trim(0);
      gba_handshake_.complete();
    }
    else if (smp_flag == 1 && [&]() {
               std::lock_guard<std::mutex> lock(mtx_keyframe_);
               return multimap_keyframes_[smp_mp]->size() <= static_cast<size_t>(buf_base);
             }())
    {
      smp_mp++;
      buf_base = 0;
      localID.clear();
      // printf("switch: %d\n", smp_mp);
    }
    else
    {
      for (int i = 0; i < mgsize; i++)
        localID.pop_front();
    }
  }

  gba_handshake_.abort();
}
