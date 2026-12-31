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

// TODO(AlexeyMerzlyakov): Semantic Map Server 具备同样功能后，应删除这个临时 info publisher。

#include "navigation_map_server/costmap_filter_info_server.hpp"

#include <string>
#include <memory>
#include <utility>

namespace navigation_map_server
{

CostmapFilterInfoServer::CostmapFilterInfoServer(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("costmap_filter_info_server", "", options)
{
  declare_parameter("filter_info_topic", "costmap_filter_info");
  declare_parameter("type", 0);                 // 过滤器类型，交给 costmap 解释
  declare_parameter("mask_topic", "filter_mask");  // 对应的 OccupancyGrid mask 话题
  declare_parameter("base", 0.0);               // 线性变换：base + multiplier * mask
  declare_parameter("multiplier", 1.0);
}

CostmapFilterInfoServer::~CostmapFilterInfoServer()
{
}

nav2_util::CallbackReturn
CostmapFilterInfoServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring");

  std::string filter_info_topic = get_parameter("filter_info_topic").as_string();

  // 与 /map 相同的 latched QoS，costmap 晚启动也能拿到 filter 说明
  publisher_ = this->create_publisher<nav2_msgs::msg::CostmapFilterInfo>(
    filter_info_topic, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

  msg_ = nav2_msgs::msg::CostmapFilterInfo();
  msg_.header.frame_id = "";
  msg_.header.stamp = now();
  msg_.type = get_parameter("type").as_int();
  msg_.filter_mask_topic = get_parameter("mask_topic").as_string();
  msg_.base = static_cast<float>(get_parameter("base").as_double());
  msg_.multiplier = static_cast<float>(get_parameter("multiplier").as_double());

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
CostmapFilterInfoServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating");

  publisher_->on_activate();
  auto costmap_filter_info = std::make_unique<nav2_msgs::msg::CostmapFilterInfo>(msg_);
  publisher_->publish(std::move(costmap_filter_info));

  // 创建 bond 连接
  createBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
CostmapFilterInfoServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating");

  publisher_->on_deactivate();

  // 断开 bond 连接
  destroyBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
CostmapFilterInfoServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");

  publisher_.reset();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
CostmapFilterInfoServer::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down");

  return nav2_util::CallbackReturn::SUCCESS;
}

}  // namespace navigation_map_server

#include "rclcpp_components/register_node_macro.hpp"

// 向 class_loader 注册 component。
// 这相当于入口，库被加载进运行中的进程后，component 才能被发现。
RCLCPP_COMPONENTS_REGISTER_NODE(navigation_map_server::CostmapFilterInfoServer)
