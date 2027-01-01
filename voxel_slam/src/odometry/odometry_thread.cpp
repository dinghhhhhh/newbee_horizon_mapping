#include "io/map_archive.hpp"
#include "common/idle_wait.hpp"
#include "io/visual_publisher.hpp"
#include "mapping/motion_initializer.hpp"
#include "loop/loop_utilities.hpp"
#include "engine/voxel_slam_engine.hpp"

using namespace std;

/** @brief 里程计与局部建图主线程：同步传感器、LIO、LBA、边缘化 */
void VoxelSlamEngine::thdOdometryLocalmapping()
{
  PLV(3) pwld;
  double down_sizes[3] = {0.1, 0.2, 0.4};
  Eigen::Vector3d last_pos(0, 0, 0);
  double jour = 0;
  int counter = 0;

  pcl::PointCloud<PointType>::Ptr pcl_curr(new pcl::PointCloud<PointType>());
  int motion_init_flag = 1;
  pl_tree_.reset(new pcl::PointCloud<PointType>());
  vector<pcl::PointCloud<PointType>::Ptr> pl_origs;
  vector<double> beg_times;
  vector<deque<ImuSamplePtr>> vec_imus;
  bool release_flag = false;
  int degrade_cnt = 0;
  LidarFactor voxhess(win_size_);
  const int mgsize = 1;
  Eigen::MatrixXd hess;
  while (slamOk() && running_.load())
  {
    // 回环检测触发后刷新局部位姿参考
    if (loop_detect_.load() == 1)
    {
      loopUpdate();
      last_pos = x_curr_.p;
      jour = 0;
    }

    if (is_finish_.load())
    {
      publishStatus(SlamStatus::Finishing, "finish requested", nowSec());
      break;
    }

    deque<ImuSamplePtr> imus;
    if (sensors_.droppedLidar() > 0 || sensors_.droppedImu() > 0)
    {
      publishStatus(SlamStatus::Degraded, "sensor queue overflow", nowSec());
    }
    // 同步点云+IMU；失败时做地图/内存释放
    if (!sensors_.syncPackages(pcl_curr, imus, odom_ekf_))
    {
      if (octos_release_.size() != 0)
      {
        int msize = octos_release_.size();
        if (msize > 1000)
          msize = 1000;
        for (int i = 0; i < msize; i++)
        {
          delete octos_release_.back();
          octos_release_.pop_back();
        }
        malloc_trim(0);
      }
      else if (release_flag)
      {
        release_flag = false;
        for (auto iter = surf_map_.begin(); iter != surf_map_.end();)
        {
          int dis = jour - iter->second->jour;
          if (dis < 700)
          {
            iter++;
          }
          else
          {
            iter->second->clearSlwd(sws_[0]);
            iter = surf_map_.erase(iter);
          }
        }
        malloc_trim(0);
      }
      else if (sws_[0].size() > 10000)
      {
        for (int i = 0; i < 500; i++)
        {
          delete sws_[0].back();
          sws_[0].pop_back();
        }
        malloc_trim(0);
      }

      idleWaitMs(1);
      continue;
    }

    static int first_flag = 1;
    if (first_flag)
    {
      pcl::PointCloud<PointType> pl;
      pubPlFunc(pl, CloudId::Pmap);
      pubPlFunc(pl, CloudId::PrevPath);
      first_flag = 0;
    }

    double t0 = nowSec();
    double t1 = 0, t2 = 0, t3 = 0, t4 = 0, t5 = 0, t6 = 0, t7 = 0, t8 = 0;

    if (motion_init_flag)
    {
      publishStatus(SlamStatus::Init, "initializing", odom_ekf_.pcl_end_time_);
      // 运动初始化：攒够帧后完成初始位姿估计
      int init = initialization(imus, hess, voxhess, pwld, pcl_curr);

      if (init == 1)
      {
        motion_init_flag = 0;
      }
      else
      {
        if (init == -1)
          systemReset(imus);
        continue;
      }
    }
    else
    {
      // IMU 传播 + 点云去畸变；失败则跳过本帧
      if (odom_ekf_.process(x_curr_, *pcl_curr, imus) == 0)
        continue;

      pcl::PointCloud<PointType> pl_down = *pcl_curr;
      downSamplingVoxel(pl_down, down_size_);

      if (pl_down.size() < 500)
      {
        pl_down = *pcl_curr;
        downSamplingVoxel(pl_down, down_size_ / 2);
      }

      // 点方差初始化 → LIO 状态估计 → 世界系点更新
      PVecPtr pptr(new PVec);
      varInit(extrin_para_, pl_down, pptr, params_.lidar_noise.dept_err,
              params_.lidar_noise.beam_err);

      if (lioStateEstimation(pptr))
      {
        if (degrade_cnt > 0)
          degrade_cnt--;
      }
      else
        degrade_cnt++;

      pwld.clear();
      pvecUpdate(pptr, x_curr_, pwld);
      visual_->pubLocaltraj(pwld, jour, x_curr_, session_names_.size() - 1, pcl_path_);
      publishStatus(degrade_cnt > 0 ? SlamStatus::Degraded : SlamStatus::Tracking,
                    degrade_cnt > 0 ? "lio degrade" : "tracking", x_curr_.t);

      t1 = nowSec();

      // 压入滑动窗口，并累积 IMU 预积分
      win_count_++;
      x_buf_.push_back(x_curr_);
      pvec_buf_.push_back(pptr);
      if (win_count_ > 1)
      {
        imu_pre_buf_.push_back(std::make_unique<ImuPreintegration>(
          x_buf_[win_count_ - 2].bg, x_buf_[win_count_ - 2].ba, &params_.imu_pre));
        imu_pre_buf_[win_count_ - 2]->pushImu(imus);
      }

      keyframeLoading(jour);
      voxhess.clear();
      voxhess.win_size_ = win_size_;

      // cutVoxel(surf_map_, pvec_buf_[win_count_-1], win_count_-1, surf_map_slide_, win_size_, pwld, sws_[0]);
      // 切体素并重切平面因子
      cutVoxelMulti(surf_map_, pvec_buf_[win_count_ - 1], win_count_ - 1, surf_map_slide_,
                    win_size_, pwld, sws_, &params_.voxel_map, params_.mp.data());
      t2 = nowSec();

      multiRecut(surf_map_slide_, win_count_, x_buf_, voxhess, sws_);
      t3 = nowSec();

      // 退化严重：系统复位并重新初始化
      if (degrade_cnt > degrade_bound_)
      {
        degrade_cnt = 0;
        systemReset(imus);
        publishStatus(SlamStatus::Reset, "degrade reset", x_curr_.t);

        last_pos = x_curr_.p;
        jour = 0;

        mtx_loop_.lock();
        buf_lba2loop_tem_.swap(buf_lba2loop_);
        mtx_loop_.unlock();
        reset_flag_.store(1);

        motion_init_flag = 1;
        history_kfsize_ = 0;

        continue;
      }
    }

    if (win_count_ >= win_size_)
    {
      t4 = nowSec();

      // 窗口满：滑窗 BA（可选重力联合优化）
      if (g_update_.load() == 2)
      {
        LidarInertialGravityBaOptimizer opt_lsv;
        opt_lsv.imu_coef_ = params_.imu_coef;
        vector<double> resis;
        opt_lsv.dampingIter(x_buf_, voxhess, imu_pre_buf_, resis, &hess, 5);
        printf("g update: %lf %lf %lf: %lf\n", x_buf_[0].g[0], x_buf_[0].g[1], x_buf_[0].g[2],
               x_buf_[0].g.norm());
        g_update_.store(0);
        x_curr_.g = x_buf_[win_count_ - 1].g;
      }
      else
      {
        LidarInertialBaOptimizer opt_lsv;
        opt_lsv.imu_coef_ = params_.imu_coef;
        opt_lsv.dampingIter(x_buf_, voxhess, imu_pre_buf_, &hess);
      }

      // 将最旧关键帧送入回环缓冲
      auto bl = std::make_unique<ScanPose>(x_buf_[0], pvec_buf_[0]);
      bl->v6 = hess.block<6, 6>(0, kDim).diagonal();
      for (int i = 0; i < 6; i++)
      {
        bl->v6[i] = 1.0 / fabs(bl->v6[i]);
      }
      mtx_loop_.lock();
      buf_lba2loop_.push_back(std::move(bl));
      mtx_loop_.unlock();

      x_curr_.R = x_buf_[win_count_ - 1].R;
      x_curr_.p = x_buf_[win_count_ - 1].p;
      t5 = nowSec();

      visual_->pubLocalmap(mgsize, session_names_.size() - 1, pvec_buf_, x_buf_, pcl_path_,
                           win_base_, win_count_);

      // 边缘化最旧帧并更新滑窗地图
      multiMargi(surf_map_slide_, jour, win_count_, x_buf_, voxhess, sws_[0]);
      t6 = nowSec();

      if ((win_base_ + win_count_) % 10 == 0)
      {
        double spat = (x_curr_.p - last_pos).norm();
        if (spat > 0.5)
        {
          jour += spat;
          last_pos = x_curr_.p;
          release_flag = true;
        }
      }

      if (is_save_map_)
      {
        for (int i = 0; i < mgsize; i++)
          archive_->savePcd(pvec_buf_[i], x_buf_[i], win_base_ + i, savepath_ + bagname_);
      }

      for (int i = 0; i < win_size_; i++)
      {
        params_.mp[i] += mgsize;
        if (params_.mp[i] >= win_size_)
        {
          params_.mp[i] -= win_size_;
        }
      }

      for (int i = mgsize; i < win_count_; i++)
      {
        x_buf_[i - mgsize] = x_buf_[i];
        PVecPtr pvec_tem = pvec_buf_[i - mgsize];
        pvec_buf_[i - mgsize] = pvec_buf_[i];
        pvec_buf_[i] = pvec_tem;
      }

      for (int i = win_count_ - mgsize; i < win_count_; i++)
      {
        x_buf_.pop_back();
        pvec_buf_.pop_back();

        imu_pre_buf_.pop_front();
      }

      win_base_ += mgsize;
      win_count_ -= mgsize;
    }

    double t_end = nowSec();
    double mem = getMemory();
    // printf("%d: %.4lf: %.4lf %.4lf %.4lf %.4lf %.4lf %.2lfGb %.1lf\n", win_base_+win_count_, t_end-t0, t1-t0, t2-t1, t3-t2, t5-t4, t6-t5, mem, jour);

    // printf("%d: %lf %lf %lf\n", win_base_ + win_count_, x_curr_.p[0], x_curr_.p[1], x_curr_.p[2]);
  }

  malloc_trim(0);
}
