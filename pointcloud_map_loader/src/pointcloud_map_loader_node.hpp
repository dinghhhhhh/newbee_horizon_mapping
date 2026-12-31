// Copyright 2023 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// PointCloudMapLoaderNode：加载 PCD 地图并对外提供。
// 构造时读盘。按开关发布整图、降采样整图，始终发布 metadata。
// partial / selected 服务按开关创建；differential 服务始终创建。

#ifndef POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_NODE_HPP
#define POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_NODE_HPP

#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>

#include <newbee/agnocast_wrapper/node.hpp>
#include <newbee_map_msgs/msg/point_cloud_map_meta_data.hpp>
#include <pcl/common/common.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "differential_map_loader.hpp"
#include "partial_map_loader.hpp"
#include "pointcloud_map_loader.hpp"
#include "selected_map_loader.hpp"

namespace newbee::map_loader
{
class PointCloudMapLoaderNode : public newbee::agnocast_wrapper::Node
{
  using GetPartialPointCloudMap = newbee_map_msgs::srv::GetPartialPointCloudMap;
  using GetDifferentialPointCloudMap = newbee_map_msgs::srv::GetDifferentialPointCloudMap;
  using GetSelectedPointCloudMap = newbee_map_msgs::srv::GetSelectedPointCloudMap;

public:
  explicit PointCloudMapLoaderNode(const rclcpp::NodeOptions & options);

private:
  std::unique_ptr<PointcloudMapLoaderModule> pcd_map_loader_;
  NEWBEE_PUBLISHER_PTR(sensor_msgs::msg::PointCloud2) pub_pointcloud_map_;
  std::unique_ptr<PointcloudMapLoaderModule> downsampled_pcd_map_loader_;
  NEWBEE_PUBLISHER_PTR(sensor_msgs::msg::PointCloud2) pub_downsampled_pointcloud_map_;
  std::unique_ptr<PartialMapLoaderModule> partial_map_loader_;
  NEWBEE_SERVICE_PTR(GetPartialPointCloudMap) get_partial_pcd_maps_service_;
  std::unique_ptr<DifferentialMapLoaderModule> differential_map_loader_;
  NEWBEE_SERVICE_PTR(GetDifferentialPointCloudMap) get_differential_pcd_maps_service_;
  std::unique_ptr<SelectedMapLoaderModule> selected_map_loader_;
  NEWBEE_SERVICE_PTR(GetSelectedPointCloudMap) get_selected_pcd_maps_service_;
  NEWBEE_PUBLISHER_PTR(newbee_map_msgs::msg::PointCloudMapMetaData) pub_metadata_;
};
}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_NODE_HPP
