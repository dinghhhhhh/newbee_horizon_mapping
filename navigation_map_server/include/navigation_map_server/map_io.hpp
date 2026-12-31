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

/* OccupancyGrid 地图读写库 */
// 占用栅格地图读写库。不依赖 ROS 节点，外部代码可直接调用。
// YAML 存元数据，图像存栅格；加载结果是 nav_msgs/OccupancyGrid。

#ifndef NAVIGATION_MAP_SERVER__MAP_IO_HPP_
#define NAVIGATION_MAP_SERVER__MAP_IO_HPP_

#include <string>
#include <vector>

#include "navigation_map_server/map_mode.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

/* 地图加载 */

namespace navigation_map_server
{

// 从地图 YAML 解析出的加载参数。
struct LoadParameters
{
  std::string image_file_name;     // 栅格图像路径，相对路径会拼到 YAML 所在目录
  double resolution{0};            // 米/格
  std::vector<double> origin{0, 0, 0};  // 地图原点 [x, y, yaw]
  double free_thresh;              // 占用概率低于此值视为自由
  double occupied_thresh;          // 占用概率高于此值视为占据
  MapMode mode;                    // trinary / scale / raw
  bool negate;                     // 是否翻转黑白约定
};

// loadMapFromYaml 的结果码，MapServer 会映射到 LoadMap 服务响应。
typedef enum
{
  LOAD_MAP_SUCCESS,
  MAP_DOES_NOT_EXIST,
  INVALID_MAP_METADATA,  // YAML 缺字段或格式不对
  INVALID_MAP_DATA       // 图像读失败或无法解码
} LOAD_MAP_STATUS;

/**
 * @brief 加载并解析给定的 YAML 文件
 * @param yaml_filename 通过参数传入的地图文件名
 * @return 从 YAML 得到的加载参数
 * @throw YAML::Exception
 */
LoadParameters loadMapYaml(const std::string & yaml_filename);

/**
 * @brief 从地图图像加载并生成 OccupancyGrid
 * @param load_parameters 加载参数
 * @param map 输出的地图
 * @throw std::exception
 */
void loadMapFromFile(
  const LoadParameters & load_parameters,
  nav_msgs::msg::OccupancyGrid & map);

/**
 * @brief 加载地图 YAML 和图像，生成 OccupancyGrid
 * @param yaml_file 输入 YAML 文件名
 * @param map 输出的地图
 * @return 加载状态
 */
LOAD_MAP_STATUS loadMapFromYaml(
  const std::string & yaml_file,
  nav_msgs::msg::OccupancyGrid & map);


/* 地图保存 */

// 存图参数。空字符串或 0 会在 checkSaveParameters 里填默认值。
struct SaveParameters
{
  std::string map_file_name{""};  // 不含扩展名的输出前缀，最终写出 .yaml 和图像
  std::string image_format{""};   // pgm / png / bmp；空则 trinary 用 pgm，scale 用 png
  double free_thresh{0.0};
  double occupied_thresh{0.0};
  MapMode mode{MapMode::Trinary};
};

/**
 * @brief 把 OccupancyGrid 写到文件
 * @param map OccupancyGrid 地图数据
 * @param save_parameters 存图参数
 * @return true 或 false
 */
bool saveMapToFile(
  const nav_msgs::msg::OccupancyGrid & map,
  const SaveParameters & save_parameters);

/**
 * @brief 按指定精度把数值转成字符串
 * @param value 数值
 * @param precision 小数位数
 * @return 字符串
 */
std::string to_string_with_precision(double value, int precision);

/**
 * @brief 把 ~/ 展开成用户 home 目录
 * @param yaml_filename 输入 YAML 文件名
 * @param home_dir 展开后的 home 目录；HOME 未设置时为空字符串
 *
 * @return 展开后的字符串；未能展开 `~/` 时返回原字符串
 */
std::string expand_user_home_dir_if_needed(
  std::string yaml_filename,
  std::string home_dir);

}  // namespace navigation_map_server

#endif  // NAVIGATION_MAP_SERVER__MAP_IO_HPP_
