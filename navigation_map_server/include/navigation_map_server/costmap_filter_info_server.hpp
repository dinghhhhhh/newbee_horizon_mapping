// Copyright (c) 2020 Samsung Research Russia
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

// CostmapFilterInfoServer：给 costmap filter 发布元数据。
// 本身不加载地图。filter mask 仍由 MapServer 以 OccupancyGrid 形式发布。
// type：0 keepout/lanes，1 速度百分比，2 速度 m/s。由 Nav2 costmap 解释。

#ifndef NAVIGATION_MAP_SERVER__COSTMAP_FILTER_INFO_SERVER_HPP_
#define NAVIGATION_MAP_SERVER__COSTMAP_FILTER_INFO_SERVER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_msgs/msg/costmap_filter_info.hpp"

namespace navigation_map_server
{

// 给 costmap filter 发布元数据。本身不加载地图。
// filter mask 仍由 MapServer 以 OccupancyGrid 形式发布。
class CostmapFilterInfoServer : public nav2_util::LifecycleNode
{
public:
  /**
   * @brief navigation_map_server::CostmapFilterInfoServer 的构造函数
   * @param options 控制 node 创建的额外选项
   */
  explicit CostmapFilterInfoServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief navigation_map_server::CostmapFilterInfoServer 的析构函数
   */
  ~CostmapFilterInfoServer();

protected:
  /**
   * @brief 创建 CostmapFilterInfo publisher，并用 ROS 参数组装待发布消息
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 发布一条 CostmapFilterInfo 消息
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 停用 publisher
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 重置 publisher
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 进入 Shutdown 状态时调用
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  rclcpp_lifecycle::LifecyclePublisher<nav2_msgs::msg::CostmapFilterInfo>::SharedPtr publisher_;

  nav2_msgs::msg::CostmapFilterInfo msg_;
};  // CostmapFilterInfoServer

}  // namespace navigation_map_server

#endif  // NAVIGATION_MAP_SERVER__COSTMAP_FILTER_INFO_SERVER_HPP_
