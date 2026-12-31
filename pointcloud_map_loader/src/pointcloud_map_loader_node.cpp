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
#include <memory>
#include <string>
#include <vector>

#include <boost/optional.hpp>

#include "pointcloud_map_loader.hpp"
#include "pointcloud_map_loader_node.hpp"

namespace newbee::map_loader
{
PointCloudMapLoaderNode::PointCloudMapLoaderNode(const rclcpp::NodeOptions & options)
: Node("pointcloud_map_loader", options)
{
  // 参数没有代码内默认值，必须由 YAML 或命令行给齐。
  const auto pcd_paths =
    resolvePcdPaths(declare_parameter<std::vector<std::string>>("pcd_paths_or_directory"),
                    [this](const std::string & msg)
                    {
                      RCLCPP_ERROR_STREAM(get_logger(), msg);
                    });
  std::string pcd_metadata_path = declare_parameter<std::string>("pcd_metadata_path");
  bool enable_whole_load = declare_parameter<bool>("enable_whole_load");
  bool enable_downsample_whole_load = declare_parameter<bool>("enable_downsampled_whole_load");
  bool enable_partial_load = declare_parameter<bool>("enable_partial_load");
  bool enable_selected_load = declare_parameter<bool>("enable_selected_load");

  const auto on_progress = [this](size_t processed, size_t total, const std::string & path)
  {
    RCLCPP_DEBUG_STREAM(get_logger(),
                        "Load " << path << " (" << processed << " out of " << total << ")");
  };
  const auto on_whole_load_error = [this](const std::string & msg)
  {
    RCLCPP_ERROR_STREAM(get_logger(), msg);
  };

  // 整图：合并全部 PCD 后 latched 发布。leaf_size 为空表示不降采样。
  if (enable_whole_load)
  {
    pcd_map_loader_ = std::make_unique<PointcloudMapLoaderModule>();

    rclcpp::QoS durable_qos{1};
    durable_qos.transient_local();
    pub_pointcloud_map_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("output/pointcloud_map", durable_qos);

    const auto loaded_pcd =
      pcd_map_loader_->createMapMessage(pcd_paths, boost::none, on_progress, on_whole_load_error);
    if (loaded_pcd.width == 0)
    {
      RCLCPP_ERROR(get_logger(), "No PCD was loaded: pcd_paths.size() = %zu", pcd_paths.size());
    }
    else
    {
      pub_pointcloud_map_->publish(loaded_pcd);
    }
  }

  // 降采样整图只给 debug 用。leaf_size 仅在该开关打开时读取。
  if (enable_downsample_whole_load)
  {
    downsampled_pcd_map_loader_ = std::make_unique<PointcloudMapLoaderModule>();

    rclcpp::QoS durable_qos{1};
    durable_qos.transient_local();
    pub_downsampled_pointcloud_map_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "output/debug/downsampled_pointcloud_map", durable_qos);

    const auto leaf_size =
      boost::make_optional(static_cast<float>(declare_parameter<float>("leaf_size")));
    const auto loaded_pcd = downsampled_pcd_map_loader_->createMapMessage(
      pcd_paths, leaf_size, on_progress, on_whole_load_error);
    if (loaded_pcd.width == 0)
    {
      RCLCPP_ERROR(get_logger(), "No PCD was loaded: pcd_paths.size() = %zu", pcd_paths.size());
    }
    else
    {
      pub_downsampled_pointcloud_map_->publish(loaded_pcd);
    }
  }

  // 建立索引：key 为 PCD 绝对路径，value 为该块的包围盒。
  auto pcd_metadata_dict = buildPcdMetadataDict(pcd_metadata_path, pcd_paths);
  const auto on_cell_load_error = [this](const std::string & msg)
  {
    RCLCPP_WARN_STREAM(get_logger(), msg);
  };

  // metadata 不依赖整图开关。关掉 enable_whole_load、只走 differential / partial 时，
  // 仍用这条 latched 话题证明地图已加载、可以服务。
  {
    rclcpp::QoS durable_qos{1};
    durable_qos.transient_local();
    pub_metadata_ = create_publisher<newbee_map_msgs::msg::PointCloudMapMetaData>(
      "output/pointcloud_map_metadata", durable_qos);
    pub_metadata_->publish(createMetadata(pcd_metadata_dict));
  }

  if (enable_partial_load)
  {
    partial_map_loader_ =
      std::make_unique<PartialMapLoaderModule>(pcd_metadata_dict, on_cell_load_error);
    get_partial_pcd_maps_service_ = create_service<GetPartialPointCloudMap>(
      "service/get_partial_pcd_map",
      [this](GetPartialPointCloudMap::Request::SharedPtr req,
             GetPartialPointCloudMap::Response::SharedPtr res)
      {
        return partial_map_loader_->createResponse(req, res);
      });
  }

  // differential 没有开关，启动后始终提供。定位侧按缓存做增减时走这条服务。
  differential_map_loader_ =
    std::make_unique<DifferentialMapLoaderModule>(pcd_metadata_dict, on_cell_load_error);
  get_differential_pcd_maps_service_ = create_service<GetDifferentialPointCloudMap>(
    "service/get_differential_pcd_map",
    [this](GetDifferentialPointCloudMap::Request::SharedPtr req,
           GetDifferentialPointCloudMap::Response::SharedPtr res)
    {
      return differential_map_loader_->createResponse(req, res);
    });

  if (enable_selected_load)
  {
    selected_map_loader_ =
      std::make_unique<SelectedMapLoaderModule>(pcd_metadata_dict, on_cell_load_error);
    get_selected_pcd_maps_service_ = create_service<GetSelectedPointCloudMap>(
      "service/get_selected_pcd_map",
      [this](GetSelectedPointCloudMap::Request::SharedPtr req,
             GetSelectedPointCloudMap::Response::SharedPtr res)
      {
        return selected_map_loader_->createResponse(req, res);
      });
  }
}
}  // namespace newbee::map_loader

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(newbee::map_loader::PointCloudMapLoaderNode)
