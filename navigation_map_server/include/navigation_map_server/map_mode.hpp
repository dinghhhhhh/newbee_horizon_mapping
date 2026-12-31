// Copyright (c) 2019 Rover Robotics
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

// 地图模式：图像亮度如何映射到 OccupancyGrid 的 0–100 / -1。
// 导航默认用 trinary。scale 需要带透明通道的图像。raw 把像素值直接当 occupancy。

#ifndef NAVIGATION_MAP_SERVER__MAP_MODE_HPP_
#define NAVIGATION_MAP_SERVER__MAP_MODE_HPP_

#include <string>
#include <vector>
namespace navigation_map_server
{
/**
 * @enum navigation_map_server::MapMode
 * @brief 描述图像像素值与地图 occupancy 状态（0-100；-1）的对应关系。
 * Lightness 指像素 RGB 通道均值，范围 0 到 255。
 */
enum class MapMode
{
  /**
   * 配合 occupied / free 阈值：
   *   lightness >= occupied threshold - Occupied (100)
   *             ...（介于两者之间）- Unknown (-1)
   *   lightness <= free threshold - Free (0)
   */
  Trinary,
  /**
   * 配合 occupied / free 阈值：
   *   alpha < 1.0 - Unknown (-1)
   *   lightness >= occ_th - Occupied (100)
   *             ...（线性插值到）
   *   lightness <= free_th - Free (0)
   */
  Scale,
  /**
   * Lightness = 0 - Free (0)
   *          ...（线性对应到）
   * Lightness = 100 - Occupied (100)
   * Lightness >= 101 - Unknown
   */
  Raw,
};

/**
 * @brief 把 MapMode 枚举转成 mode 名称
 * @param map_mode 地图 mode
 * @return 该 map mode 的字符串标识
 * @throw std::invalid_argument 给定值不是已定义的 map mode
 */
const char * map_mode_to_string(MapMode map_mode);

/**
 * @brief 把 map mode 名称转成 MapMode 枚举
 * @param map_mode_name map mode 名称
 * @throw std::invalid_argument 名称不是已定义的 map mode
 * @return 与字符串对应的 map mode
 */
MapMode map_mode_from_string(std::string map_mode_name);
}  // namespace navigation_map_server

#endif  // NAVIGATION_MAP_SERVER__MAP_MODE_HPP_
