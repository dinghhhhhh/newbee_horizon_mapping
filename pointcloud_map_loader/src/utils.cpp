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

#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "utils.hpp"

namespace newbee::map_loader
{
std::map<std::string, PCDFileMetadata> loadPcdMetadata(const std::string & pcd_metadata_path)
{
  YAML::Node config = YAML::LoadFile(pcd_metadata_path);

  std::map<std::string, PCDFileMetadata> metadata;

  for (const auto & node : config)
  {
    if (node.first.as<std::string>() == "x_resolution" ||
        node.first.as<std::string>() == "y_resolution")
    {
      continue;
    }

    auto key = node.first.as<std::string>();
    auto values = node.second.as<std::vector<int>>();

    // YAML 给出 [min_x, min_y]。max 由 resolution 推出。z 保持 0。
    PCDFileMetadata file_metadata;
    file_metadata.min.x = static_cast<float>(values[0]);
    file_metadata.min.y = static_cast<float>(values[1]);
    file_metadata.max.x = static_cast<float>(values[0]) + config["x_resolution"].as<float>();
    file_metadata.max.y = static_cast<float>(values[1]) + config["y_resolution"].as<float>();

    metadata[key] = file_metadata;
  }

  return metadata;
}

std::map<std::string, PCDFileMetadata> replaceWithAbsolutePath(
  const std::map<std::string, PCDFileMetadata> & pcd_metadata_path,
  const std::vector<std::string> & pcd_paths,
  std::set<std::string> & missing_pcd_names)
{
  // 先假定 YAML 中的分块全部缺失，匹配到输入路径后再剔除。
  for (auto & it : pcd_metadata_path)
  {
    missing_pcd_names.insert(it.first);
  }

  std::map<std::string, PCDFileMetadata> absolute_path_map;
  for (const auto & path : pcd_paths)
  {
    std::string filename = path.substr(path.find_last_of("/\\") + 1);
    auto it = pcd_metadata_path.find(filename);
    if (it != pcd_metadata_path.end())
    {
      absolute_path_map[path] = it->second;
      missing_pcd_names.erase(filename);
    }
  }

  // missing_pcd_names 里剩下的文件名没有出现在输入 PCD 中。
  return absolute_path_map;
}

bool cylinderAndBoxOverlapExists(const double center_x,
                                 const double center_y,
                                 const double radius,
                                 const pcl::PointXYZ box_min_point,
                                 const pcl::PointXYZ box_max_point)
{
  // 圆柱在 xy 平面上的投影是圆。先用按半径膨胀后的轴对齐盒子做快速判断。
  if (box_min_point.x - radius <= center_x && center_x <= box_max_point.x + radius &&
      box_min_point.y - radius <= center_y && center_y <= box_max_point.y + radius)
  {
    return true;
  }

  // 圆心落在膨胀盒外时，再检查圆是否碰到原盒子的四个角。
  const double dx0 = center_x - box_min_point.x;
  const double dx1 = center_x - box_max_point.x;
  const double dy0 = center_y - box_min_point.y;
  const double dy1 = center_y - box_max_point.y;

  return std::hypot(dx0, dy0) <= radius || std::hypot(dx1, dy0) <= radius ||
         std::hypot(dx0, dy1) <= radius || std::hypot(dx1, dy1) <= radius;
}

bool isGridWithinQueriedArea(const newbee_map_msgs::msg::AreaInfo area,
                             const PCDFileMetadata metadata)
{
  // AreaInfo 当前只支持圆柱：center_x、center_y、radius。z 不参与判断。
  double center_x = area.center_x;
  double center_y = area.center_y;
  double radius = area.radius;
  bool res = cylinderAndBoxOverlapExists(center_x, center_y, radius, metadata.min, metadata.max);
  return res;
}

newbee_map_msgs::msg::PointCloudMapCellWithID loadPointCloudMapCellWithId(
  const std::string & path,
  const std::string & map_id,
  const PCDFileMetadata & metadata,
  const PointcloudLoaderLogFunction & on_error)
{
  sensor_msgs::msg::PointCloud2 pcd;
  if (pcl::io::loadPCDFile(path, pcd) == -1 && on_error)
  {
    on_error("PCD load failed: " + path);
  }
  newbee_map_msgs::msg::PointCloudMapCellWithID pointcloud_map_cell_with_id;
  pointcloud_map_cell_with_id.pointcloud = pcd;
  pointcloud_map_cell_with_id.cell_id = map_id;
  pointcloud_map_cell_with_id.metadata.min_x = metadata.min.x;
  pointcloud_map_cell_with_id.metadata.min_y = metadata.min.y;
  pointcloud_map_cell_with_id.metadata.max_x = metadata.max.x;
  pointcloud_map_cell_with_id.metadata.max_y = metadata.max.y;
  return pointcloud_map_cell_with_id;
}
}  // namespace newbee::map_loader
