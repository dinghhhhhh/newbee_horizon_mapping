// Copyright (c) 2020 Samsung Research Russia
// Copyright (c) 2018 Intel Corporation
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

// MapSaver：从一张 OccupancyGrid 话题取图并写盘。
// 不持有地图，只在存图请求到来时临时订阅。CLI 与 save_map 服务共用这条路径。

#ifndef NAVIGATION_MAP_SERVER__MAP_SAVER_HPP_
#define NAVIGATION_MAP_SERVER__MAP_SAVER_HPP_

#include <string>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_msgs/srv/save_map.hpp"

#include "map_io.hpp"

namespace navigation_map_server
{

/**
 * @class navigation_map_server::MapSaver
 * @brief 提供地图保存方法和 service 的类
 */
class MapSaver : public nav2_util::LifecycleNode
{
public:
  /**
   * @brief navigation_map_server::MapSaver 的构造函数
   * @param options 控制 node 创建的额外选项
   */
  explicit MapSaver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief navigation_map_server::MapSaver 的析构函数
   */
  ~MapSaver();

  /**
   * @brief 从输入 map topic 读取一帧消息并保存到文件
   * @param map_topic 输入 map topic 名
   * @param save_parameters 存图参数
   * @return true 或 false
   */
  bool saveMapTopicToFile(
    const std::string & map_topic,
    const SaveParameters & save_parameters);

  /**
   * @brief 创建存图 service
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief node 切到 active 状态时调用
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief node 切到 inactive 状态时调用
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 需要 node cleanup 时调用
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

protected:
  /**
   * @brief SaveMap service callback
   * @param request_header Service 请求 header
   * @param request Service 请求
   * @param response Service 响应
   */
  void saveMapCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav2_msgs::srv::SaveMap::Request> request,
    std::shared_ptr<nav2_msgs::srv::SaveMap::Response> response);

  std::shared_ptr<rclcpp::Duration> save_map_timeout_;  // 等地图话题的超时
  double free_thresh_default_;
  double occupied_thresh_default_;
  bool map_subscribe_transient_local_;  // true 时用 latched QoS 订 /map

  const std::string save_map_service_name_{"save_map"};
  rclcpp::Service<nav2_msgs::srv::SaveMap>::SharedPtr save_map_service_;
};

}  // namespace navigation_map_server

#endif  // NAVIGATION_MAP_SERVER__MAP_SAVER_HPP_
