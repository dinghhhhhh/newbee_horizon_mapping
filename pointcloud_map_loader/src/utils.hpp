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

// 分块索引与区域查询的公共工具。
// YAML 解析、文件名到绝对路径、圆柱与包围盒重叠、按 ID 读取一块 PCD。

#ifndef POINTCLOUD_MAP_LOADER_UTILS_HPP
#define POINTCLOUD_MAP_LOADER_UTILS_HPP

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <newbee_map_msgs/msg/area_info.hpp>
#include <newbee_map_msgs/msg/point_cloud_map_cell_with_id.hpp>
#include <pcl/common/common.h>
#include <yaml-cpp/yaml.h>

namespace newbee::map_loader
{
// 一块 PCD 的轴对齐包围盒。YAML 只填 xy；单文件无 YAML 时 xyz 都来自点云。
struct PCDFileMetadata
{
  pcl::PointXYZ min;
  pcl::PointXYZ max;

  bool operator==(const PCDFileMetadata & other) const
  {
    return min.x == other.min.x && min.y == other.min.y && min.z == other.min.z &&
           max.x == other.max.x && max.y == other.max.y && max.z == other.max.z;
  }
};

std::map<std::string, PCDFileMetadata> loadPcdMetadata(const std::string & pcd_metadata_path);
std::map<std::string, PCDFileMetadata> replaceWithAbsolutePath(
  const std::map<std::string, PCDFileMetadata> & pcd_metadata_path,
  const std::vector<std::string> & pcd_paths,
  std::set<std::string> & missing_pcd_names);

bool cylinderAndBoxOverlapExists(const double center_x,
                                 const double center_y,
                                 const double radius,
                                 const pcl::PointXYZ box_min_point,
                                 const pcl::PointXYZ box_max_point);
bool isGridWithinQueriedArea(const newbee_map_msgs::msg::AreaInfo area,
                             const PCDFileMetadata metadata);

using PointcloudLoaderLogFunction = std::function<void(const std::string &)>;

// 读取一块 PCD，填好 PointCloudMapCellWithID 的 cell_id、pointcloud 和 xy 包围盒。
// partial / differential / selected 三套服务共用。
newbee_map_msgs::msg::PointCloudMapCellWithID loadPointCloudMapCellWithId(
  const std::string & path,
  const std::string & map_id,
  const PCDFileMetadata & metadata,
  const PointcloudLoaderLogFunction & on_error = PointcloudLoaderLogFunction{});

}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_UTILS_HPP
