/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <fast_livo/liv_mapping_node.h>

#include <cv_bridge/cv_bridge.hpp>
// 雷达、IMU、图像回调，以及按模式组一包测量。

// 雷达回调：预处理后入队。时间回退则清空缓冲。输入是带 timestamp 的 PointCloud2。
void LivMappingNode::lidarPclCbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  if (!lidar_en_) return;
  mtx_buffer_.lock();
  // if ((abs(stampToSec(msg->header.stamp) - last_timestamp_lidar) > 0.2 && last_timestamp_lidar > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("lidar jumps %.3f\n", stampToSec(msg->header.stamp) - last_timestamp_lidar);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_lidar + 0.1);
  // }
  if (abs(last_timestamp_imu_ - stamp_to_sec(msg->header.stamp)) > 1.0 && !imu_buffer_.empty())
  {
    double timediff_imu_wrt_lidar = last_timestamp_imu_ - stamp_to_sec(msg->header.stamp);
    printf("\033[95mSelf sync IMU and LiDAR, HARD time lag is %.10lf \n\033[0m", timediff_imu_wrt_lidar - 0.100);
    // imu_time_offset = timediff_imu_wrt_lidar;
  }

  double cur_head_time = stamp_to_sec(msg->header.stamp);
  ROS_INFO("Get LiDAR, its header time: %.6f", cur_head_time);
  if (cur_head_time < last_timestamp_lidar_)
  {
    ROS_ERROR("lidar loop back, clear buffer");
    lid_raw_data_buffer_.clear();
  }
  // ROS_INFO("get point cloud at time: %.6f", stampToSec(msg->header.stamp));
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  pre_->process(*msg, ptr);

  if (!ptr || ptr->empty()) {
    ROS_ERROR("Received an empty point cloud");
    mtx_buffer_.unlock();
    return;
  }

  lid_raw_data_buffer_.push_back(ptr);
  lid_header_time_buffer_.push_back(cur_head_time);
  last_timestamp_lidar_ = cur_head_time;

  mtx_buffer_.unlock();
  sig_buffer_.notify_all();
}

void LivMappingNode::imuCbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in)
{
  if (!imu_en_) return;

  if (last_timestamp_lidar_ < 0.0) return;
  // ROS_INFO("get imu at time: %.6f", stampToSec(msg_in->header.stamp));
  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
  msg->header.stamp = sec_to_stamp(stamp_to_sec(msg->header.stamp) - imu_time_offset_);
  double timestamp = stamp_to_sec(msg->header.stamp);

  if (fabs(last_timestamp_lidar_ - timestamp) > 0.5 && (!ros_driver_fix_en_))
  {
    ROS_WARN("IMU and LiDAR not synced! delta time: %lf .\n", last_timestamp_lidar_ - timestamp);
  }

  // 旧驱动时间戳差一整秒时，把 IMU 时间圆整到雷达时间附近。
  if (ros_driver_fix_en_) timestamp += std::round(last_timestamp_lidar_ - timestamp);
  msg->header.stamp = sec_to_stamp(timestamp);

  mtx_buffer_.lock();

  if (last_timestamp_imu_ > 0.0 && timestamp < last_timestamp_imu_)
  {
    mtx_buffer_.unlock();
    sig_buffer_.notify_all();
    ROS_ERROR("imu loop back, offset: %lf \n", last_timestamp_imu_ - timestamp);
    return;
  }

  // if (last_timestamp_imu > 0.0 && timestamp > last_timestamp_imu + 0.2)
  // {

  //   ROS_WARN("imu time stamp Jumps %0.4lf seconds \n", timestamp - last_timestamp_imu);
  //   mtx_buffer.unlock();
  //   sig_buffer.notify_all();
  //   return;
  // }

  last_timestamp_imu_ = timestamp;

  imu_buffer_.push_back(msg);
  // cout<<"got imu: "<<timestamp<<" imu size "<<imu_buffer.size()<<endl;
  mtx_buffer_.unlock();
  if (imu_prop_enable_)
  {
    mtx_buffer_imu_prop_.lock();
    if (imu_prop_enable_ && !imu_->imu_need_init_) { prop_imu_buffer_.push_back(*msg); }
    newest_imu_ = *msg;
    new_imu_ = true;
    mtx_buffer_imu_prop_.unlock();
  }
  sig_buffer_.notify_all();
}

cv::Mat LivMappingNode::getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg)
{
  cv::Mat img;
  img = cv_bridge::toCvCopy(img_msg, "bgr8")->image;
  return img;
}

void LivMappingNode::imgCbk(const sensor_msgs::msg::Image::ConstSharedPtr &msg_in)
{
  if (!img_en_) return;
  sensor_msgs::msg::Image::SharedPtr msg(new sensor_msgs::msg::Image(*msg_in));
  // if ((abs(stampToSec(msg->header.stamp) - last_timestamp_img) > 0.2 && last_timestamp_img > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("img jumps %.3f\n", stampToSec(msg->header.stamp) - last_timestamp_img);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_img + 0.1);
  // }

  // double msg_header_time =  stampToSec(msg->header.stamp);
  // 图像时间加上固定偏移。曝光中心还要再加 exposure_time_init，在 syncPackages 里做。
  double msg_header_time = stamp_to_sec(msg->header.stamp) + img_time_offset_;
  if (abs(msg_header_time - last_timestamp_img_) < 0.001) return;
  ROS_INFO("Get image, its header time: %.6f", msg_header_time);
  if (last_timestamp_lidar_ < 0) return;

  if (msg_header_time < last_timestamp_img_)
  {
    ROS_ERROR("image loop back. \n");
    return;
  }

  mtx_buffer_.lock();

  double img_time_correct = msg_header_time; // last_timestamp_lidar + 0.105;

  if (img_time_correct - last_timestamp_img_ < 0.02)
  {
    ROS_WARN("Image need Jumps: %.6f", img_time_correct);
    mtx_buffer_.unlock();
    sig_buffer_.notify_all();
    return;
  }

  cv::Mat img_cur = getImageFromMsg(msg);
  img_buffer_.push_back(img_cur);
  img_time_buffer_.push_back(img_time_correct);

  // ROS_INFO("Correct Image time: %.6f", img_time_correct);

  last_timestamp_img_ = img_time_correct;
  // cv::imshow("img", img);
  // cv::waitKey(1);
  // cout<<"last_timestamp_img:::"<<last_timestamp_img<<endl;
  mtx_buffer_.unlock();
  sig_buffer_.notify_all();
}

// 按模式组包。ONLY_LIO 等一整帧雷达和覆盖到帧末的 IMU。
// LIVO 在图像时刻切开雷达：当前段 curvature 相对上次 LIO 时刻，下一段留给后续。
// 返回 false 表示数据还不够，主循环继续等。
bool LivMappingNode::syncPackages(ScanMeasurement &meas)
{
  if (lid_raw_data_buffer_.empty() && lidar_en_) return false;
  if (img_buffer_.empty() && img_en_) return false;
  if (imu_buffer_.empty() && imu_en_) return false;

  switch (slam_mode_)
  {
  case ONLY_LIO:
  {
    if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer_.front();
    if (!lidar_pushed_)
    {
      // 取出队首雷达，尚未弹出，等 IMU 覆盖到帧末。
      meas.lidar = lid_raw_data_buffer_.front();
      if (meas.lidar->points.size() <= 1) return false;

      meas.lidar_frame_beg_time = lid_header_time_buffer_.front();
      meas.lidar_frame_end_time = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // 帧末 = 帧头 + 最后一点的毫秒时间
      meas.pcl_proc_cur = meas.lidar;
      lidar_pushed_ = true;
    }

    if (imu_en_ && last_timestamp_imu_ < meas.lidar_frame_end_time)
    { // 最新 IMU 还没到帧末，继续等，保证能完整传播。
      // ROS_ERROR("out sync");
      return false;
    }

    struct UpdateMeasurement m; // 本段 LIO 用到的 IMU 队列

    m.imu.clear();
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer_.lock();
    while (!imu_buffer_.empty())
    {
      if (stamp_to_sec(imu_buffer_.front()->header.stamp) > meas.lidar_frame_end_time) break;
      m.imu.push_back(imu_buffer_.front());
      imu_buffer_.pop_front();
    }
    lid_raw_data_buffer_.pop_front();
    lid_header_time_buffer_.pop_front();
    mtx_buffer_.unlock();
    sig_buffer_.notify_all();

    meas.lio_vio_flg = LIO; // 整帧雷达处理完，时间戳取扫描结束
    meas.measures.push_back(m);
    // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
    lidar_pushed_ = false; // 这一帧雷达已同步完
    return true;

    break;
  }

  case LIVO:
  {
    // LIVO：LIO 更新时刻与图像时刻对齐，先做 LIO，紧接着做 VIO。
    EkfState last_lio_vio_flg = meas.lio_vio_flg;
    // double t0 = omp_get_wtime();
    switch (last_lio_vio_flg)
    {
    // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
    case WAIT:
    case VIO:
    {
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      double img_capture_time = img_time_buffer_.front() + exposure_time_init_;
      // 图像时刻作为本次 LIO 的结束时间。点按该时刻切开，早于它的进 pcl_proc_cur。
      if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer_.front();
      // printf("[ Data Cut ] wait \n");
      // printf("[ Data Cut ] last_lio_update_time: %lf \n",
      // meas.last_lio_update_time);

      double lid_newest_time = lid_header_time_buffer_.back() + lid_raw_data_buffer_.back()->points.back().curvature / double(1000);
      double imu_newest_time = stamp_to_sec(imu_buffer_.back()->header.stamp);

      if (img_capture_time < meas.last_lio_update_time + 0.00001)
      {
        img_buffer_.pop_front();
        img_time_buffer_.pop_front();
        ROS_ERROR("[ Data Cut ] Throw one image frame! \n");
        return false;
      }

      if (img_capture_time > lid_newest_time || img_capture_time > imu_newest_time)
      {
        // ROS_ERROR("lost first camera frame");
        // printf("img_capture_time, lid_newest_time, imu_newest_time: %lf , %lf
        // , %lf \n", img_capture_time, lid_newest_time, imu_newest_time);
        return false;
      }

      struct UpdateMeasurement m;

      // printf("[ Data Cut ] LIO \n");
      // printf("[ Data Cut ] img_capture_time: %lf \n", img_capture_time);
      m.imu.clear();
      m.lio_time = img_capture_time;
      mtx_buffer_.lock();
      while (!imu_buffer_.empty())
      {
        if (stamp_to_sec(imu_buffer_.front()->header.stamp) > m.lio_time) break;

        if (stamp_to_sec(imu_buffer_.front()->header.stamp) > meas.last_lio_update_time) m.imu.push_back(imu_buffer_.front());

        imu_buffer_.pop_front();
        // printf("[ Data Cut ] imu time: %lf \n",
        // stampToSec(imu_buffer.front()->header.stamp));
      }
      mtx_buffer_.unlock();
      sig_buffer_.notify_all();

      *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
      PointCloudXYZI().swap(*meas.pcl_proc_next);

      int lid_frame_num = lid_raw_data_buffer_.size();
      int max_size = meas.pcl_proc_cur->size() + 24000 * lid_frame_num;
      meas.pcl_proc_cur->reserve(max_size);
      meas.pcl_proc_next->reserve(max_size);
      // deque<PointCloudXYZI::Ptr> lidar_buffer_tmp;

      while (!lid_raw_data_buffer_.empty())
      {
        if (lid_header_time_buffer_.front() > img_capture_time) break;
        auto pcl(lid_raw_data_buffer_.front()->points);
        double frame_header_time(lid_header_time_buffer_.front());
        float max_offs_time_ms = (m.lio_time - frame_header_time) * 1000.0f;

        for (int i = 0; i < pcl.size(); i++)
        {
          auto pt = pcl[i];
          if (pcl[i].curvature < max_offs_time_ms)
          {
            // 当前段：时间原点改到上次 LIO 更新时刻，与 IMU 传播的 offset_time 对齐。
            pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
            meas.pcl_proc_cur->points.push_back(pt);
          }
          else
          {
            pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
            meas.pcl_proc_next->points.push_back(pt);
          }
        }
        lid_raw_data_buffer_.pop_front();
        lid_header_time_buffer_.pop_front();
      }

      meas.measures.push_back(m);
      meas.lio_vio_flg = LIO;
      // meas.last_lio_update_time = m.lio_time;
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      // printf("[ Data Cut ] pcl_proc_cur number: %d \n", meas.pcl_proc_cur
      // ->points.size()); printf("[ Data Cut ] LIO process time: %lf \n",
      // omp_get_wtime() - t0);
      return true;
    }

    case LIO:
    {
      // 上一拍刚做完 LIO，这一拍做 VIO。图像弹出，IMU 不再重复打包。
      double img_capture_time = img_time_buffer_.front() + exposure_time_init_;
      meas.lio_vio_flg = VIO;
      // printf("[ Data Cut ] VIO \n");
      meas.measures.clear();
      double imu_time = stamp_to_sec(imu_buffer_.front()->header.stamp);

      struct UpdateMeasurement m;
      m.vio_time = img_capture_time;
      m.lio_time = meas.last_lio_update_time;
      m.img = img_buffer_.front();
      mtx_buffer_.lock();
      // while ((!imu_buffer.empty() && (imu_time < img_capture_time)))
      // {
      //   imu_time = stampToSec(imu_buffer.front()->header.stamp);
      //   if (imu_time > img_capture_time) break;
      //   m.imu.push_back(imu_buffer.front());
      //   imu_buffer.pop_front();
      //   printf("[ Data Cut ] imu time: %lf \n",
      //   stampToSec(imu_buffer.front()->header.stamp));
      // }
      img_buffer_.pop_front();
      img_time_buffer_.pop_front();
      mtx_buffer_.unlock();
      sig_buffer_.notify_all();
      meas.measures.push_back(m);
      lidar_pushed_ = false; // VIO 之后下一拍重新切雷达
      // printf("[ Data Cut ] VIO process time: %lf \n", omp_get_wtime() - t0);
      return true;
    }

    default:
    {
      // printf("!! WRONG EKF STATE !!");
      return false;
    }
      // return false;
    }
    break;
  }

  case ONLY_LO:
  {
    if (!lidar_pushed_) 
    { 
      // 取出队首雷达。
      if (lid_raw_data_buffer_.empty())  return false;
      meas.lidar = lid_raw_data_buffer_.front();
      meas.lidar_frame_beg_time = lid_header_time_buffer_.front();
      meas.lidar_frame_end_time  = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // 帧末时间
      lidar_pushed_ = true;             
    }
    struct UpdateMeasurement m; // ONLY_LO 不带 IMU
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer_.lock();
    lid_raw_data_buffer_.pop_front();
    lid_header_time_buffer_.pop_front();
    mtx_buffer_.unlock();
    sig_buffer_.notify_all();
    lidar_pushed_ = false; // 这一帧雷达已同步完
    meas.lio_vio_flg = LO; // 无 IMU，时间戳仍取扫描结束
    meas.measures.push_back(m);
    return true;
    break;
  }

  default:
  {
    printf("!! WRONG SLAM TYPE !!");
    return false;
  }
  }
  ROS_ERROR("out sync");
}

