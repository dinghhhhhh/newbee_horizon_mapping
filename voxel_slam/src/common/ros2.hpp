/**
 * @file ros2.hpp
 * @brief ROS 2 参数声明与读取，仅供 VoxelSlamNode 使用
 */

#ifndef COMMON_ROS2_HPP
#define COMMON_ROS2_HPP

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

// YAML 覆盖值可能是 integer / integer_array，声明时必须沿用覆盖类型，再在读取时转换。
inline void declareParam(rclcpp::Node & node,
                         const std::string & name,
                         const rclcpp::ParameterValue & fallback)
{
  if (node.has_parameter(name))
  {
    return;
  }
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const auto iter = overrides.find(name);
  if (iter != overrides.end())
  {
    node.declare_parameter(name, iter->second);
    return;
  }
  node.declare_parameter(name, fallback);
}

// 读取 ROS 2 参数；缺省时用 fallback 声明。
template<typename T>
T getParam(rclcpp::Node & node, const std::string & name, const T & fallback)
{
  declareParam(node, name, rclcpp::ParameterValue(fallback));
  return node.get_parameter(name).get_value<T>();
}

template<>
inline double getParam<double>(rclcpp::Node & node,
                               const std::string & name,
                               const double & fallback)
{
  declareParam(node, name, rclcpp::ParameterValue(fallback));
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
  {
    return static_cast<double>(param.as_int());
  }
  return param.as_double();
}

template<>
inline std::vector<double> getParam<std::vector<double>>(rclcpp::Node & node,
                                                         const std::string & name,
                                                         const std::vector<double> & fallback)
{
  declareParam(node, name, rclcpp::ParameterValue(fallback));
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
  {
    const auto ints = param.as_integer_array();
    return std::vector<double>(ints.begin(), ints.end());
  }
  return param.as_double_array();
}

#endif  // COMMON_ROS2_HPP
