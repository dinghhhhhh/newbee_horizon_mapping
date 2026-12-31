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

// 点云地图读写：解析路径、合并 PCD、VoxelGrid 降采样、建立 metadata 索引。
// 不依赖 ROS 节点，PointCloudMapLoaderNode 和测试都可以直接调用。

#ifndef POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_HPP
#define POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_HPP

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <boost/optional.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "utils.hpp"

namespace newbee::map_loader
{
/// @brief 加载多块 PCD 时周期性回调，报告进度。
using PointcloudLoaderProgressFunction = std::function<
  void(size_t processed_pcd_file_num, size_t pcd_path_size, const std::string & path)>;

/// @brief 用 VoxelGrid 对 PointCloud2 降采样。
/// @param msg_input 输入点云。
/// @param leaf_size 体素边长，单位 m。
/// @return 降采样后的点云。只保留 xyz，header 沿用输入。
sensor_msgs::msg::PointCloud2 downsamplePointcloud(const sensor_msgs::msg::PointCloud2 & msg_input,
                                                   float leaf_size);

/// @brief 读取多块 PCD 并合并成一张 PointCloud2。
/// @param pcd_paths PCD 绝对路径。
/// @param leaf_size 可选降采样边长。未设置则跳过降采样。
/// @param on_progress 加载进度回调。
/// @param on_error 单块 PCD 读取失败时回调。
/// @return 合并后的点云。失败文件经 on_error 报告后仍继续拼接。
sensor_msgs::msg::PointCloud2 loadPointcloudMap(
  const std::vector<std::string> & pcd_paths,
  boost::optional<float> leaf_size,
  const PointcloudLoaderProgressFunction & on_progress = PointcloudLoaderProgressFunction{},
  const PointcloudLoaderLogFunction & on_error = PointcloudLoaderLogFunction{});

/// @brief 把文件或目录解析成具体 PCD 路径。
/// @param pcd_paths_or_directory 每一项可以是 PCD 文件或目录。目录只扫一层。
/// @param error_log 路径无效时的日志回调。
/// @return 解析后的 PCD 路径。
std::vector<std::string> resolvePcdPaths(const std::vector<std::string> & pcd_paths_or_directory,
                                         const PointcloudLoaderLogFunction & error_log);

/// @brief 建立以 PCD 绝对路径为 key 的 metadata 字典。
/// @param pcd_metadata_path metadata YAML 路径。
/// @param pcd_paths 已解析的 PCD 路径。
/// @return 供分块加载模块使用的 metadata 字典。
/// @throws std::runtime_error YAML 缺块、YAML 不存在且 PCD 超过一块、或单文件 PCD 读取失败。
std::map<std::string, PCDFileMetadata> buildPcdMetadataDict(
  const std::string & pcd_metadata_path,
  const std::vector<std::string> & pcd_paths);

// 整图加载模块。createMapMessage 转调 loadPointcloudMap。
class PointcloudMapLoaderModule
{
public:
  PointcloudMapLoaderModule() = default;

  static sensor_msgs::msg::PointCloud2 createMapMessage(
    const std::vector<std::string> & pcd_paths,
    boost::optional<float> leaf_size,
    const PointcloudLoaderProgressFunction & on_progress = PointcloudLoaderProgressFunction{},
    const PointcloudLoaderLogFunction & on_error = PointcloudLoaderLogFunction{});
};
}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_POINTCLOUD_MAP_LOADER_HPP
