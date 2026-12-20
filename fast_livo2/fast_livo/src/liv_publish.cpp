/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <fast_livo/liv_mapping_node.h>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
// 发布图像、彩色点云、里程计和路径，并在退出或按间隔保存地图。

void LivMappingNode::savePcd() 
{
  if (pcd_save_en_ && (pcl_wait_save_->points.size() > 0 || pcl_wait_save_intensity_->points.size() > 0) && pcd_save_interval_ < 0) 
  {
    std::string raw_points_dir = std::string(ROOT_DIR) + "runtime_log/pcd/all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "runtime_log/pcd/all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en_)
    {
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
      pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
      voxel_filter.setInputCloud(pcl_wait_save_);
      voxel_filter.setLeafSize(filter_size_pcd_, filter_size_pcd_, filter_size_pcd_);
      voxel_filter.filter(*downsampled_cloud);
  
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_); // 保存原始彩色点云
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save_->points.size() << RESET << std::endl;
      
      pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud); // 保存降采样后的彩色点云
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir 
                << " with point count after filtering: " << downsampled_cloud->points.size() << RESET << std::endl;

      if(colmap_output_en_)
      {
        fout_points_ << "# 3D point list with one line of data per point\n";
        fout_points_ << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i) 
        {
            const auto& point = downsampled_cloud->points[i];
            fout_points_ << i << " "
                        << std::fixed << std::setprecision(6)
                        << point.x << " " << point.y << " " << point.z << " "
                        << static_cast<int>(point.r) << " "
                        << static_cast<int>(point.g) << " "
                        << static_cast<int>(point.b) << " "
                        << 0 << std::endl;
        }
      }
    }
    else
    {      
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity_);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save_intensity_->points.size() << RESET << std::endl;
    }
  }
}

void LivMappingNode::publishImgRgb(const image_transport::Publisher & pub_image_, VioManagerPtr vio_manager_)
{
  cv::Mat img_rgb_ = vio_manager_->img_cp_;
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = now_stamp(*node_);
  // out_msg.header.frame_id = "camera_init";
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb_;
  pub_image_.publish(out_msg.toImageMsg());
}

// 发布世界系点云。LIVO 在 VIO 之后着色；ONLY_LIO / ONLY_LO 发强度点云。同时按开关写 PCD。
void LivMappingNode::publishFrameWorld(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_laser_cloud_full_res_, VioManagerPtr vio_manager_)
{
  if (pcl_w_wait_pub_->empty()) return;
  PointCloudXYZRGB::Ptr laser_cloud_world_rgb(new PointCloudXYZRGB());
  static int pub_num = 1;
  pub_num++;

  if (lidar_measures_.lio_vio_flg == VIO)
  {
    *pcl_wait_pub_ += *pcl_w_wait_pub_;
    if(pub_num >= pub_scan_num_)
    {
      pub_num = 1;
      size_t size = pcl_wait_pub_->points.size();
      laser_cloud_world_rgb->reserve(size);
      // double inv_expo = _state.inv_expo_time;
      cv::Mat img_rgb_ = vio_manager_->img_rgb_;
      for (size_t i = 0; i < size; i++)
      {
        PointTypeRGB point_rgb;
        point_rgb.x = pcl_wait_pub_->points[i].x;
        point_rgb.y = pcl_wait_pub_->points[i].y;
        point_rgb.z = pcl_wait_pub_->points[i].z;

        V3D p_w(pcl_wait_pub_->points[i].x, pcl_wait_pub_->points[i].y, pcl_wait_pub_->points[i].z);
        V3D pf(vio_manager_->new_frame_->w2f(p_w)); if (pf[2] < 0) continue;
        V2D pc(vio_manager_->new_frame_->w2c(p_w));

        if (vio_manager_->new_frame_->cam_->isInFrame(pc.cast<int>(), 3)) // 100
        {
          V3F pixel = vio_manager_->getInterpolatedPixel(img_rgb_, pc);
          point_rgb.r = pixel[2];
          point_rgb.g = pixel[1];
          point_rgb.b = pixel[0];
          // pointRGB.r = pixel[2] * inv_expo; pointRGB.g = pixel[1] * inv_expo; pointRGB.b = pixel[0] * inv_expo;
          // if (pointRGB.r > 255) pointRGB.r = 255; else if (pointRGB.r < 0) pointRGB.r = 0;
          // if (pointRGB.g > 255) pointRGB.g = 255; else if (pointRGB.g < 0) pointRGB.g = 0;
          // if (pointRGB.b > 255) pointRGB.b = 255; else if (pointRGB.b < 0) pointRGB.b = 0;
          if (pf.norm() > blind_rgb_points_) laser_cloud_world_rgb->push_back(point_rgb);
        }
      }
    }
  }

  // 发布当前帧点云。
  sensor_msgs::msg::PointCloud2 laser_cloud_msg;
  if (slam_mode_ == LIVO && lidar_measures_.lio_vio_flg == VIO)
  {
    pcl::toROSMsg(*laser_cloud_world_rgb, laser_cloud_msg);
  }
  if (slam_mode_ == ONLY_LIO || slam_mode_ == ONLY_LO)
  { 
    pcl::toROSMsg(*pcl_w_wait_pub_, laser_cloud_msg); 
  }
  laser_cloud_msg.header.stamp = now_stamp(*node_); //.fromSec(last_timestamp_lidar);
  laser_cloud_msg.header.frame_id = "camera_init";
  pub_laser_cloud_full_res_->publish(laser_cloud_msg);

  // 保存地图。点云会占内存，写盘也会拖慢实时性。
  double update_time = 0.0;
  if (lidar_measures_.lio_vio_flg == VIO) {
    update_time = lidar_measures_.measures.back().vio_time;
  } else { // LIO / LO
    update_time = lidar_measures_.measures.back().lio_time;
  }
  std::stringstream ss_time;
  ss_time << std::fixed << std::setprecision(6) << update_time;

  if (pcd_save_en_)
  {
    static int scan_wait_num = 0;

    switch (pcd_save_type_)
    {
      case 0: // 世界系
        if (slam_mode_ == LIVO)
        {
          *pcl_wait_save_ += *laser_cloud_world_rgb;
        }
        else
        {
          *pcl_wait_save_intensity_ += *pcl_w_wait_pub_;
        }
        if(lidar_measures_.lio_vio_flg == LIO || lidar_measures_.lio_vio_flg == LO) scan_wait_num++;
        break;

      case 1: // IMU 机体系
        if (lidar_measures_.lio_vio_flg == LIO || lidar_measures_.lio_vio_flg == LO)
        {
          int size = feats_undistort_->points.size();
          PointCloudXYZI::Ptr laser_cloud_body(new PointCloudXYZI(size, 1));
          for (int i = 0; i < size; i++)
          {
            rgbPointBodyLidarToImu(&feats_undistort_->points[i], &laser_cloud_body->points[i]);
          }
          *pcl_wait_save_intensity_ += *laser_cloud_body;
          scan_wait_num++;
          cout << "save body frame points: " << pcl_wait_save_intensity_->points.size() << endl;
        }
        pcd_save_interval_ = 1;
        
        break;

      default:
        pcd_save_interval_ = 1;
        scan_wait_num++;
        break;
    }
    if ((pcl_wait_save_->size() > 0 || pcl_wait_save_intensity_->size() > 0) && pcd_save_interval_ > 0 && scan_wait_num >= pcd_save_interval_)
    {
      string all_points_dir(string(string(ROOT_DIR) + "runtime_log/pcd/") + ss_time.str() + string(".pcd"));

      pcl::PCDWriter pcd_writer;

      cout << "current scan saved to " << all_points_dir << endl;
      if (pcl_wait_save_->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_); // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
        PointCloudXYZRGB().swap(*pcl_wait_save_);
      }
      if(pcl_wait_save_intensity_->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity_);
        PointCloudXYZI().swap(*pcl_wait_save_intensity_);
      }
      scan_wait_num = 0;
    }
    
    if(lidar_measures_.lio_vio_flg == LIO || lidar_measures_.lio_vio_flg == LO)
    {
      Eigen::Quaterniond q(state_.rot_end);
      fout_lidar_pos_ << std::fixed << std::setprecision(6);
      fout_lidar_pos_ <<  lidar_measures_.measures.back().lio_time << " " << state_.pos_end[0] << " " << state_.pos_end[1] << " " << state_.pos_end[2] << " " << q.x() << " " << q.y() << " " << q.z()
          << " " << q.w() << " " << endl;
    }
  }
  if (img_save_en_ && lidar_measures_.lio_vio_flg == VIO)
  {
    static int img_wait_num = 0;
    img_wait_num++;

    if (img_save_interval_ > 0 && img_wait_num >= img_save_interval_)
    {
      imwrite(string(string(ROOT_DIR) + "runtime_log/image/") + ss_time.str() + string(".png"), vio_manager_->img_rgb_);
      
      Eigen::Quaterniond q(state_.rot_end);
      fout_visual_pos_ << std::fixed << std::setprecision(6);
      fout_visual_pos_ << lidar_measures_.measures.back().vio_time << " " << state_.pos_end[0] << " " << state_.pos_end[1] << " " << state_.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
      img_wait_num = 0;
    }
  }

  if(laser_cloud_world_rgb->size() > 0)  PointCloudXYZI().swap(*pcl_wait_pub_); 
  if(lidar_measures_.lio_vio_flg == VIO)  PointCloudXYZI().swap(*pcl_w_wait_pub_);
}

// 发布当前视觉子地图点。
void LivMappingNode::publishVisualSubMap(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_sub_visual_map_)
{
  PointCloudXYZI::Ptr laser_cloud_full_res(visual_sub_map_);
  int size = laser_cloud_full_res->points.size(); if (size == 0) return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laser_cloud_full_res;
  if (1)
  {
    sensor_msgs::msg::PointCloud2 laser_cloud_msg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laser_cloud_msg);
    laser_cloud_msg.header.stamp = now_stamp(*node_);
    laser_cloud_msg.header.frame_id = "camera_init";
    pub_sub_visual_map_->publish(laser_cloud_msg);
  }
}

// 发布本帧参与点到面匹配的点。
void LivMappingNode::publishEffectWorld(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_laser_cloud_effect_, const std::vector<PointToPlane> &ptpl_list)
{
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laser_cloud_world(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++)
  {
    laser_cloud_world->points[i].x = ptpl_list[i].point_w[0];
    laser_cloud_world->points[i].y = ptpl_list[i].point_w[1];
    laser_cloud_world->points[i].z = ptpl_list[i].point_w[2];
  }
  sensor_msgs::msg::PointCloud2 laser_cloud_full_res3;
  pcl::toROSMsg(*laser_cloud_world, laser_cloud_full_res3);
  laser_cloud_full_res3.header.stamp = now_stamp(*node_);
  laser_cloud_full_res3.header.frame_id = "camera_init";
  pub_laser_cloud_effect_->publish(laser_cloud_full_res3);
}

template <typename T> void LivMappingNode::setPoseStamp(T &out)
{
  out.position.x = state_.pos_end(0);
  out.position.y = state_.pos_end(1);
  out.position.z = state_.pos_end(2);
  out.orientation.x = geo_quat_.x;
  out.orientation.y = geo_quat_.y;
  out.orientation.z = geo_quat_.z;
  out.orientation.w = geo_quat_.w;
}

// 发布 LIO 里程计，并广播 camera_init → aft_mapped。
void LivMappingNode::publishOdometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pub_odom_aft_mapped_)
{
  odom_aft_mapped_.header.frame_id = "camera_init";
  odom_aft_mapped_.child_frame_id = "aft_mapped";
  odom_aft_mapped_.header.stamp = now_stamp(*node_);
  setPoseStamp(odom_aft_mapped_.pose.pose);

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = odom_aft_mapped_.header.stamp;
  transform.header.frame_id = "camera_init";
  transform.child_frame_id = "aft_mapped";
  transform.transform.translation.x = state_.pos_end(0);
  transform.transform.translation.y = state_.pos_end(1);
  transform.transform.translation.z = state_.pos_end(2);
  transform.transform.rotation = geo_quat_;
  tf_broadcaster_->sendTransform(transform);
  pub_odom_aft_mapped_->publish(odom_aft_mapped_);
}

// 给 MAVROS 发当前机体位姿。
void LivMappingNode::publishMavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & mavros_pose_publisher_)
{
  msg_body_pose_.header.stamp = now_stamp(*node_);
  msg_body_pose_.header.frame_id = "camera_init";
  setPoseStamp(msg_body_pose_.pose);
  mavros_pose_publisher_->publish(msg_body_pose_);
}

// 把当前位姿追加到 /path。
void LivMappingNode::publishPath(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & pub_path_)
{
  setPoseStamp(msg_body_pose_.pose);
  msg_body_pose_.header.stamp = now_stamp(*node_);
  msg_body_pose_.header.frame_id = "camera_init";
  path_.poses.push_back(msg_body_pose_);
  pub_path_->publish(path_);
}

