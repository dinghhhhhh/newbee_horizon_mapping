#pragma once

#include <memory>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vikit/abstract_camera.h>
#include <vikit/atan_camera.h>
#include <vikit/equidistant_camera.h>
#include <vikit/omni_camera.h>
#include <vikit/pinhole_camera.h>
#include <vikit/polynomial_camera.h>

namespace camera_loader
{
// 参数未声明时先 declare，再取值。
template <typename T>
T get_param(rclcpp::Node &node, const std::string &name, const T &default_value)
{
  if (!node.has_parameter(name)) { node.declare_parameter<T>(name, default_value); }
  return node.get_parameter(name).get_value<T>();
}

inline int get_int_param(rclcpp::Node &node, const std::string &name, int default_value)
{
  if (!node.has_parameter(name)) { node.declare_parameter<int64_t>(name, static_cast<int64_t>(default_value)); }
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<int>(param.as_int()); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return static_cast<int>(param.as_double()); }
  return default_value;
}

inline double get_double_param(rclcpp::Node &node, const std::string &name, double default_value)
{
  if (!node.has_parameter(name))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  }
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return param.as_double(); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<double>(param.as_int()); }
  return default_value;
}

// 从节点参数构造 vikit 相机。当前配置用 Pinhole，内参见 camera_pinhole.yaml。
inline bool load_from_node(rclcpp::Node &node, vk::AbstractCamera *&cam)
{
  const std::string cam_model = get_param<std::string>(node, "cam_model", "");
  if (cam_model == "Ocam")
  {
    cam = new vk::OmniCamera(get_param<std::string>(node, "cam_calib_file", ""));
  }
  else if (cam_model == "Pinhole")
  {
    cam = new vk::PinholeCamera(get_int_param(node, "cam_width", 0), get_int_param(node, "cam_height", 0), get_double_param(node, "scale", 1.0),
                                get_double_param(node, "cam_fx", 0.0), get_double_param(node, "cam_fy", 0.0), get_double_param(node, "cam_cx", 0.0),
                                get_double_param(node, "cam_cy", 0.0), get_double_param(node, "cam_d0", 0.0), get_double_param(node, "cam_d1", 0.0),
                                get_double_param(node, "cam_d2", 0.0), get_double_param(node, "cam_d3", 0.0));
  }
  else if (cam_model == "EquidistantCamera")
  {
    cam = new vk::EquidistantCamera(get_int_param(node, "cam_width", 0), get_int_param(node, "cam_height", 0), get_double_param(node, "scale", 1.0),
                                    get_double_param(node, "cam_fx", 0.0), get_double_param(node, "cam_fy", 0.0), get_double_param(node, "cam_cx", 0.0),
                                    get_double_param(node, "cam_cy", 0.0), get_double_param(node, "k1", 0.0), get_double_param(node, "k2", 0.0),
                                    get_double_param(node, "k3", 0.0), get_double_param(node, "k4", 0.0));
  }
  else if (cam_model == "PolynomialCamera")
  {
    cam = new vk::PolynomialCamera(get_int_param(node, "cam_width", 0), get_int_param(node, "cam_height", 0), get_double_param(node, "cam_fx", 0.0),
                                   get_double_param(node, "cam_fy", 0.0), get_double_param(node, "cam_cx", 0.0), get_double_param(node, "cam_cy", 0.0),
                                   get_double_param(node, "cam_skew", 0.0), get_double_param(node, "k2", 0.0), get_double_param(node, "k3", 0.0),
                                   get_double_param(node, "k4", 0.0), get_double_param(node, "k5", 0.0), get_double_param(node, "k6", 0.0),
                                   get_double_param(node, "k7", 0.0));
  }
  else if (cam_model == "ATAN")
  {
    cam = new vk::ATANCamera(get_int_param(node, "cam_width", 0), get_int_param(node, "cam_height", 0), get_double_param(node, "cam_fx", 0.0),
                             get_double_param(node, "cam_fy", 0.0), get_double_param(node, "cam_cx", 0.0), get_double_param(node, "cam_cy", 0.0),
                             get_double_param(node, "cam_d0", 0.0));
  }
  else
  {
    cam = nullptr;
    return false;
  }
  return cam != nullptr;
}
}  // namespace camera_loader
