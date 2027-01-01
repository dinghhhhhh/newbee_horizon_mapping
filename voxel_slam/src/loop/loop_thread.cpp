#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"
#include "common/idle_wait.hpp"
#include "io/map_archive.hpp"
#include "io/visual_publisher.hpp"
#include "io/session_directory.hpp"
#include "mapping/motion_initializer.hpp"
#include "engine/voxel_slam_engine.hpp"

using namespace std;

/** @brief 回环检测线程：STD 检索、ICP 校验、ISAM2 优化与结果落盘 */
void VoxelSlamEngine::thdLoopClosure()
{
  pl_kdmap_.reset(new pcl::PointCloud<PointType>);
  vector<unique_ptr<StdManager>> std_managers;
  PgoEdges lp_edges;

  double jud_default = config_.jud_default, icp_eigval = config_.icp_eigval;
  double ratio_drift = config_.ratio_drift;
  int curr_halt = config_.curr_halt, prev_halt = config_.prev_halt;
  ConfigSetting config_setting;
  readParameters(config_setting);

  vector<double> juds;
  archive_->previousMapNames(config_.previous_map, session_names_, juds);
  archive_->pgoEdgesIo(lp_edges, session_names_, 0, savepath_, bagname_);
  archive_->previousMapRead(std_managers, multimap_scan_poses_, multimap_keyframes_, config_setting,
                            lp_edges, config_.loop_acsize, config_.loop_mgsize, session_names_,
                            juds, savepath_, win_size_);

  auto std_manager = std::make_unique<StdManager>(config_setting);
  StdManager * std_manager_raw = std_manager.get();
  session_names_.push_back(bagname_);
  std_managers.push_back(std::move(std_manager));
  multimap_scan_poses_.push_back(scan_poses_);
  multimap_keyframes_.push_back(keyframes_);
  juds.push_back(jud_default);
  vector<double> jours(std_managers.size(), 0);

  vector<int> relc_counts(std_managers.size(), prev_halt);

  deque<ScanPose *> bl_local;
  Eigen::Matrix<double, 6, 1> v6_init, v6_fixd;
  v6_init << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;
  v6_fixd << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6;
  gtsam::noiseModel::Diagonal::shared_ptr odom_noise =
    gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_init));
  gtsam::noiseModel::Diagonal::shared_ptr fixd_noise =
    gtsam::noiseModel::Diagonal::Variances(gtsam::Vector(v6_fixd));
  gtsam::Values initial;
  gtsam::NonlinearFactorGraph graph;

  vector<int> ids(1, std_managers.size() - 1), stepsizes(2, 0);
  pcl::PointCloud<pcl::PointXYZI>::Ptr plbtc(new pcl::PointCloud<pcl::PointXYZI>);
  ImuState x_key;
  int buf_base = 0;

  // 主循环：消费 LBA→回环缓冲，生成关键帧与 STD，检索并优化
  while (slamOk() && running_.load())
  {
    // 会话重置：新建 STD 管理器与扫描/关键帧缓冲
    if (reset_flag_.load() == 1)
    {
      reset_flag_.store(0);
      for (ScanPosePtr & bl : buf_lba2loop_tem_)
      {
        bl->pvec = nullptr;
        scan_poses_->push_back(std::move(bl));
      }
      buf_lba2loop_tem_.clear();

      keyframes_ = new KeyframeList();
      multimap_keyframes_.push_back(keyframes_);
      scan_poses_ = new ScanPoseList();
      multimap_scan_poses_.push_back(scan_poses_);

      bl_local.clear();
      buf_base = 0;
      std_manager_raw->config_setting_.skip_near_num_ =
        -(std_manager_raw->plane_cloud_vec_.size() + 10);
      auto next_manager = std::make_unique<StdManager>(config_setting);
      std_manager_raw = next_manager.get();
      std_managers.push_back(std::move(next_manager));
      relc_counts.push_back(prev_halt);
      session_names_.push_back(bagname_ + to_string(session_names_.size()));
      juds.push_back(jud_default);
      jours.push_back(0);

      bagname_ = session_names_.back();
      prepareSessionDirectory(savepath_, bagname_);

      visual_->pubGlobalPath(multimap_scan_poses_, CloudId::PrevPath, ids);
      visual_->pubGlobalmap(multimap_keyframes_, ids, CloudId::Pmap);

      initial.clear();
      graph = gtsam::NonlinearFactorGraph();
      ids.clear();
      ids.push_back(std_managers.size() - 1);
      stepsizes.clear();
      stepsizes.push_back(0);
      stepsizes.push_back(0);
    }

    bool loop_buf_empty = false;
    {
      std::lock_guard<std::mutex> lock(mtx_loop_);
      loop_buf_empty = buf_lba2loop_.empty();
    }
    if (is_finish_.load() && loop_buf_empty)
    {
      break;
    }

    if (loop_buf_empty || loop_detect_.load() == 1)
    {
      idleWaitMs(10);
      continue;
    }
    // 取出一帧扫描，写入因子图初值与里程计边
    ScanPosePtr owned_head;
    mtx_loop_.lock();
    if (!buf_lba2loop_.empty())
    {
      owned_head = std::move(buf_lba2loop_.front());
      buf_lba2loop_.pop_front();
    }
    mtx_loop_.unlock();
    if (!owned_head)
    {
      continue;
    }
    ScanPose * bl_head = owned_head.get();

    int cur_id = std_managers.size() - 1;
    scan_poses_->push_back(std::move(owned_head));
    bl_local.push_back(bl_head);
    ImuState xc = bl_head->x;
    gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
    int g_pos = stepsizes.back();
    initial.insert(g_pos, pose3);

    if (g_pos > 0)
    {
      gtsam::Vector samv6(scan_poses_->at(buf_base - 1)->v6);
      gtsam::noiseModel::Diagonal::shared_ptr v6_noise =
        gtsam::noiseModel::Diagonal::Variances(samv6);
      addEdge(g_pos - 1, g_pos, scan_poses_->at(buf_base - 1)->x, xc, graph, v6_noise);
    }
    else
    {
      gtsam::Pose3 pose3(gtsam::Rot3(xc.R), gtsam::Point3(xc.p));
      graph.addPrior(0, pose3, fixd_noise);
    }

    if (buf_base == 0)
      x_key = xc;
    buf_base++;
    stepsizes.back() += 1;

    if (bl_local.size() < win_size_)
      continue;
    // 运动过小则跳过关键帧生成
    double ang = logMap(x_key.R.transpose() * xc.R).norm() * 57.3;
    double len = (xc.p - x_key.p).norm();
    if (ang < 5 && len < 0.1 && buf_base > win_size_)
    {
      bl_local.front()->pvec = nullptr;
      bl_local.pop_front();
      continue;
    }
    for (double & jour : jours)
      jour += len;
    x_key = xc;

    // 窗口内点云变换到当前关键帧坐标系并降采样
    PVecPtr pptr(new PVec);
    for (int i = 0; i < win_size_; i++)
    {
      ScanPose & bl = *bl_local[i];
      Eigen::Vector3d delta_p = xc.R.transpose() * (bl.x.p - xc.p);
      Eigen::Matrix3d delta_R = xc.R.transpose() * bl.x.R;
      for (PointVar pv : *(bl.pvec))
      {
        pv.pnt = delta_R * pv.pnt + delta_p;
        pptr->push_back(pv);
      }
    }
    for (int i = 0; i < win_size_; i++)
    {
      bl_local.front()->pvec = nullptr;
      bl_local.pop_front();
    }

    auto smp = std::make_unique<Keyframe>(xc);
    smp->id = buf_base - 1;
    smp->jour = jours[cur_id];
    downSamplingPvec(*pptr, params_.voxel_map.voxel_size / 10, *(smp->plptr));

    plbtc->clear();
    pcl::PointXYZI ap;
    for (PointVar & pv : *pptr)
    {
      Eigen::Vector3d & wld = pv.pnt;
      ap.x = wld[0];
      ap.y = wld[1];
      ap.z = wld[2];
      plbtc->push_back(ap);
    }
    mtx_keyframe_.lock();
    keyframes_->push_back(std::move(smp));
    mtx_keyframe_.unlock();

    // 生成 STD，并在各会话描述子库中检索回环
    vector<STD> stds_vec;
    std_manager_raw->generateStdescs(plbtc, stds_vec, buf_base - 1);
    pair<int, double> search_result(-1, 0);
    pair<Eigen::Vector3d, Eigen::Matrix3d> loop_transform;
    vector<pair<STD, STD>> loop_std_pair;

    bool isGraph = false, isOpt = false;
    int match_num = 0;
    for (int id = 0; id <= cur_id; id++)
    {
      std_managers[id]->searchLoop(stds_vec, search_result, loop_transform, loop_std_pair,
                                   std_manager_raw->plane_cloud_vec_.back());

      if (search_result.first >= 0)
      {
        printf("Find Loop in session%d: %d %d\n", id, buf_base, search_result.first);
        printf("score: %lf\n", search_result.second);
      }

      // 分数过阈后做点-面 ICP，并通过漂移比决定是否加边 / 触发优化
      if (search_result.first >= 0 && search_result.second > juds[id])
      {
        if (icpNormal(*(std_manager_raw->plane_cloud_vec_.back()),
                      *(std_managers[id]->plane_cloud_vec_[search_result.first]), loop_transform,
                      icp_eigval))
        {
          int ord_bl = std_managers[id]->plane_cloud_vec_[search_result.first]->header.seq;

          ImuState & xx = multimap_scan_poses_[id]->at(ord_bl)->x;
          double drift_p = (xx.R * loop_transform.first + xx.p - xc.p).norm();

          bool isPush = false;
          int step = -1;
          if (id == cur_id)
          {
            double span = smp->jour - keyframes_->at(search_result.first)->jour;
            printf("drift: %lf %lf\n", drift_p, span);

            if (drift_p / span < ratio_drift)
            {
              isPush = true;
              step = stepsizes.size() - 2;

              if (relc_counts[id] > curr_halt && drift_p > 0.10)
              {
                isOpt = true;
                for (int & cnt : relc_counts)
                  cnt = 0;
              }
            }
          }
          else
          {
            for (int i = 0; i < ids.size(); i++)
              if (id == ids[i])
                step = i;

            printf("drift: %lf %lf\n", drift_p, jours[id]);

            if (step == -1)
            {
              isGraph = true;
              isOpt = true;
              relc_counts[id] = 0;
              g_update_.store(1);
              isPush = true;
              jours[id] = 0;
            }
            else
            {
              if (drift_p / jours[id] < 0.05)
              {
                jours[id] = 1e-6;  // set to 0
                isPush = true;
                if (relc_counts[id] > prev_halt && drift_p > 0.25)
                {
                  isOpt = true;
                  for (int & cnt : relc_counts)
                    cnt = 0;
                }
              }
            }
          }

          if (isPush)
          {
            match_num++;
            lp_edges.push(id, cur_id, ord_bl, buf_base - 1, loop_transform.second,
                          loop_transform.first, v6_init);
            if (step > -1)
            {
              int id1 = stepsizes[step] + ord_bl;
              int id2 = stepsizes.back() - 1;
              addEdge(id1, id2, loop_transform.second, loop_transform.first, graph, odom_noise);
              printf("addedge: (%d %d) (%d %d)\n", id, cur_id, ord_bl, buf_base - 1);
            }
          }

          // if(isPush)
          // {
          //   icpCheck(*(smp->plptr), *(std_managers[id]->plane_cloud_vec_[search_result.first]), CloudId::Test, CloudId::Init, loop_transform, multimap_scan_poses_[id]->at(ord_bl)->x);
          // }
        }
      }
    }
    for (int & it : relc_counts)
      it++;
    std_manager_raw->addStdescs(stds_vec);

    // 跨会话连通后重建因子图
    if (isGraph)
    {
      buildGraph(initial, graph, cur_id, lp_edges, odom_noise, ids, stepsizes, 1);
    }

    // ISAM2 位姿图优化，回写扫描/关键帧，并重建历史关键帧 KD 树
    if (isOpt)
    {
      gtsam::ISAM2Params parameters;
      parameters.relinearizeThreshold = 0.01;
      parameters.relinearizeSkip = 1;
      gtsam::ISAM2 isam(parameters);
      isam.update(graph, initial);

      for (int i = 0; i < 5; i++)
        isam.update();
      gtsam::Values results = isam.calculateEstimate();
      int resultsize = results.size();

      ImuState x1 = scan_poses_->at(buf_base - 1)->x;
      int idsize = ids.size();

      history_kfsize_ = 0;
      for (int ii = 0; ii < idsize; ii++)
      {
        int tip = ids[ii];
        for (int j = stepsizes[ii]; j < stepsizes[ii + 1]; j++)
        {
          int ord = j - stepsizes[ii];
          multimap_scan_poses_[tip]->at(ord)->setState(results.at(j).cast<gtsam::Pose3>());
        }
      }
      mtx_keyframe_.lock();
      for (int ii = 0; ii < idsize; ii++)
      {
        int tip = ids[ii];
        for (KeyframePtr & kf : *multimap_keyframes_[tip])
        {
          kf->x0 = multimap_scan_poses_[tip]->at(kf->id)->x;
        }
      }
      mtx_keyframe_.unlock();

      initial.clear();
      for (int i = 0; i < resultsize; i++)
        initial.insert(i, results.at(i).cast<gtsam::Pose3>());

      ImuState x3 = scan_poses_->at(buf_base - 1)->x;
      dx_.p = x3.p - x3.R * x1.R.transpose() * x1.p;
      dx_.R = x3.R * x1.R.transpose();
      x_key = x3;

      PVec pvec_tem;
      int subsize = keyframes_->size();
      int init_num_ = 5;
      for (int i = subsize - init_num_; i < subsize; i++)
      {
        if (i < 0)
          continue;
        Keyframe & sp = *(keyframes_->at(i));
        sp.exist = 0;
        pvec_tem.reserve(sp.plptr->size());
        PointVar pv;
        pv.var.setZero();
        for (PointType & ap : sp.plptr->points)
        {
          pv.pnt << ap.x, ap.y, ap.z;
          pv.pnt = sp.x0.R * pv.pnt + sp.x0.p;
          for (int j = 0; j < 3; j++)
            pv.var(j, j) = ap.normal[j];
          pvec_tem.push_back(pv);
        }
        cutVoxel(map_loop_, pvec_tem, win_size_, 0, &params_.voxel_map, params_.mp.data());
      }

      if (subsize > init_num_)
      {
        pl_kdmap_->clear();
        for (int i = 0; i < subsize - init_num_; i++)
        {
          Keyframe & kf = *(keyframes_->at(i));
          kf.exist = 1;
          PointType pp;
          pp.x = kf.x0.p[0];
          pp.y = kf.x0.p[1];
          pp.z = kf.x0.p[2];
          pp.intensity = cur_id;
          pp.curvature = i;
          pl_kdmap_->push_back(pp);
        }

        kd_keyframes_.setInputCloud(pl_kdmap_);
        history_kfsize_ = pl_kdmap_->size();
      }
      loop_detect_.store(1);

      vector<int> ids2 = ids;
      ids2.pop_back();
      visual_->pubGlobalPath(multimap_scan_poses_, CloudId::PrevPath, ids2);
      visual_->pubGlobalmap(multimap_keyframes_, ids2, CloudId::Pmap);
      ids2.clear();
      ids2.push_back(ids.back());
      visual_->pubGlobalmap(multimap_keyframes_, ids2, CloudId::Cmap);
    }
  }

  malloc_trim(0);

  // 结束：最终构图、顶层优化与可选地图保存
  // 只有 finish 会话且引擎仍在运行时才做最终 GBA；stop() 只负责让线程退出。
  if (is_finish_.load() && running_.load())
  {
    if (keyframes_ != nullptr && keyframes_->empty() && !multimap_keyframes_.empty())
    {
      session_names_.pop_back();
      if (!std_managers.empty())
      {
        std_managers.pop_back();
      }
      multimap_scan_poses_.pop_back();
      multimap_keyframes_.pop_back();
      if (!juds.empty())
      {
        juds.pop_back();
      }
      if (!jours.empty())
      {
        jours.pop_back();
      }
      if (!relc_counts.empty())
      {
        relc_counts.pop_back();
      }
    }

    if (multimap_keyframes_.empty() || std_managers.empty())
    {
      printf("no data\n");
      std_managers.clear();
      return;
    }

    int cur_id = std_managers.size() - 1;
    buildGraph(initial, graph, cur_id, lp_edges, odom_noise, ids, stepsizes, 0);

    topDownProcess(initial, graph, ids, stepsizes);
  }

  if (is_save_map_)
  {
    for (int i = 0; i < ids.size(); i++)
      archive_->savePose(*(multimap_scan_poses_[ids[i]]), session_names_[ids[i]],
                         "/alidarState.txt", savepath_);

    archive_->pgoEdgesIo(lp_edges, session_names_, 1, savepath_, bagname_);
  }

  std_managers.clear();
  malloc_trim(0);
}
