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

// MapServer：加载占用栅格并对外提供。
// 职责是发布 /map、GetMap、LoadMap。不负责存图。
// 必须先 configure 再 activate，activate 之后才真正发图。

#ifndef NAVIGATION_MAP_SERVER__MAP_SERVER_HPP_
#define NAVIGATION_MAP_SERVER__MAP_SERVER_HPP_

#include <string>
#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/srv/get_map.hpp"
#include "nav2_msgs/srv/load_map.hpp"

namespace navigation_map_server
{

/**
 * @class navigation_map_server::MapServer
 * @brief 解析地图 YAML，并创建提供 occupancy grid 的 service 和 publisher
 */
class MapServer : public nav2_util::LifecycleNode
{
public:
  /**
   * @brief navigation_map_server::MapServer 的构造函数
   * @param options 控制 node 创建的额外选项
   */
  explicit MapServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief navigation_map_server::MapServer 的析构函数
   */
  ~MapServer();

protected:
  /**
   * @brief 设置所需参数和 service，并从文件加载地图及其参数
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 通过 latched topic 开始发布地图
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 停止发布 latched topic
   * @param state Lifecycle Node 的状态
   * @return Success 或 Failure
   */
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief 重置成员变量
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

  /**
   * @brief 加载地图 YAML 和图像，生成含 OccupancyGrid 的 response。
   * 同时更新成员 msg_。
   * @param yaml_file 输入 YAML 文件名
   * @param response 带已加载 OccupancyGrid 的输出 response
   * @return true 或 false
   */
  bool loadMapResponseFromYaml(
    const std::string & yaml_file,
    std::shared_ptr<nav2_msgs::srv::LoadMap::Response> response);

  /**
   * @brief 按当前 node 修正 msg_ 的 header
   */
  void updateMsgHeader();

  /**
   * @brief GetMap service callback
   * @param request_header Service 请求 header
   * @param request Service 请求
   * @param response Service 响应
   */
  void getMapCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav_msgs::srv::GetMap::Request> request,
    std::shared_ptr<nav_msgs::srv::GetMap::Response> response);

  /**
   * @brief LoadMap service callback
   * @param request_header Service 请求 header
   * @param request Service 请求
   * @param response Service 响应
   */
  void loadMapCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav2_msgs::srv::LoadMap::Request> request,
    std::shared_ptr<nav2_msgs::srv::LoadMap::Response> response);

  const std::string service_name_{"map"};            // GetMap，完整名是 <node>/map
  const std::string load_map_service_name_{"load_map"};  // LoadMap，完整名是 <node>/load_map

  rclcpp::Service<nav_msgs::srv::GetMap>::SharedPtr occ_service_;
  rclcpp::Service<nav2_msgs::srv::LoadMap>::SharedPtr load_map_service_;
  // LifecyclePublisher：只有 activate 之后 publish 才真正发出去
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occ_pub_;

  std::string frame_id_;
  nav_msgs::msg::OccupancyGrid msg_;  // 当前已加载的地图
  bool map_available_;
};

}  // namespace navigation_map_server

#endif  // NAVIGATION_MAP_SERVER__MAP_SERVER_HPP_
