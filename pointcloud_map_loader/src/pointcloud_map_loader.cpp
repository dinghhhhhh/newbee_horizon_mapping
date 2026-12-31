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

#include <filesystem>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include "pointcloud_map_loader.hpp"

namespace newbee::map_loader
{
namespace fs = std::filesystem;

namespace
{
constexpr size_t kProgressReportInterval = 50;
constexpr const char * kPcdExtensionLower = ".pcd";
constexpr const char * kPcdExtensionUpper = ".PCD";

bool isPcdFile(const std::string & p)
{
  if (fs::is_directory(p))
  {
    return false;
  }

  const std::string ext = fs::path(p).extension();
  return ext == kPcdExtensionLower || ext == kPcdExtensionUpper;
}
}  // namespace

sensor_msgs::msg::PointCloud2 downsamplePointcloud(const sensor_msgs::msg::PointCloud2 & msg_input,
                                                   const float leaf_size)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_input(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_output(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(msg_input, *pcl_input);
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(pcl_input);
  filter.setLeafSize(leaf_size, leaf_size, leaf_size);
  filter.filter(*pcl_output);

  sensor_msgs::msg::PointCloud2 msg_output;
  pcl::toROSMsg(*pcl_output, msg_output);
  msg_output.header = msg_input.header;
  return msg_output;
}

sensor_msgs::msg::PointCloud2 loadPointcloudMap(
  const std::vector<std::string> & pcd_paths,
  const boost::optional<float> leaf_size,
  const PointcloudLoaderProgressFunction & on_progress,
  const PointcloudLoaderLogFunction & on_error)
{
  sensor_msgs::msg::PointCloud2 whole_pcd;

  for (size_t i = 0; i < pcd_paths.size(); ++i)
  {
    const auto & path = pcd_paths[i];
    sensor_msgs::msg::PointCloud2 partial_pcd;
    // 每隔 kProgressReportInterval 块报告一次进度，避免日志过密。
    if (on_progress && i % kProgressReportInterval == 0)
    {
      on_progress(i + 1, pcd_paths.size(), path);
    }

    if (pcl::io::loadPCDFile(path, partial_pcd) == -1)
    {
      const std::string msg = "PCD load failed: " + path;
      if (on_error)
      {
        on_error(msg);
      }
    }

    if (leaf_size)
    {
      partial_pcd = downsamplePointcloud(partial_pcd, leaf_size.get());
    }

    // 第一块直接接管；后续块把 data 拼到整图后面。
    if (whole_pcd.width == 0)
    {
      whole_pcd = std::move(partial_pcd);
    }
    else
    {
      whole_pcd.width += partial_pcd.width;
      whole_pcd.row_step += partial_pcd.row_step;
      whole_pcd.data.insert(whole_pcd.data.end(), partial_pcd.data.begin(), partial_pcd.data.end());
    }
  }

  whole_pcd.header.frame_id = "map";
  return whole_pcd;
}

std::vector<std::string> resolvePcdPaths(const std::vector<std::string> & pcd_paths_or_directory,
                                         const PointcloudLoaderLogFunction & error_log)
{
  std::vector<std::string> pcd_paths;
  for (const auto & p : pcd_paths_or_directory)
  {
    if (!fs::exists(p))
    {
      error_log("invalid path: " + p);
      continue;
    }

    if (isPcdFile(p))
    {
      pcd_paths.push_back(p);
    }

    // 目录只收集该层 .pcd / .PCD，不递归子目录。
    if (fs::is_directory(p))
    {
      for (const auto & file : fs::directory_iterator(p))
      {
        const auto filename = file.path().string();
        if (isPcdFile(filename))
        {
          pcd_paths.push_back(filename);
        }
      }
    }
  }

  return pcd_paths;
}

std::map<std::string, PCDFileMetadata> buildPcdMetadataDict(
  const std::string & pcd_metadata_path,
  const std::vector<std::string> & pcd_paths)
{
  if (fs::exists(pcd_metadata_path))
  {
    std::set<std::string> missing_pcd_names;
    auto pcd_metadata_dict = loadPcdMetadata(pcd_metadata_path);

    pcd_metadata_dict = replaceWithAbsolutePath(pcd_metadata_dict, pcd_paths, missing_pcd_names);

    // YAML 里有、输入 PCD 里没有的分块直接失败，避免后续按残缺索引取图。
    if (!missing_pcd_names.empty())
    {
      std::ostringstream oss;
      oss << "The following segment(s) are missing from the input PCDs: ";
      for (const auto & fname : missing_pcd_names)
      {
        oss << std::endl << fname;
      }
      throw std::runtime_error(oss.str());
    }

    return pcd_metadata_dict;
  }

  if (pcd_paths.size() == 1)
  {
    // 单文件地图允许没有外部 YAML。包围盒从点云自身的 min/max 推断。
    pcl::PointCloud<pcl::PointXYZ> single_pcd;
    const auto & pcd_path = pcd_paths.front();
    if (pcl::io::loadPCDFile(pcd_path, single_pcd) == -1)
    {
      throw std::runtime_error("PCD load failed: " + pcd_path);
    }

    PCDFileMetadata metadata = {};
    pcl::getMinMax3D(single_pcd, metadata.min, metadata.max);
    return std::map<std::string, PCDFileMetadata>{{pcd_path, metadata}};
  }

  throw std::runtime_error("PCD metadata file not found: " + pcd_metadata_path);
}

sensor_msgs::msg::PointCloud2 PointcloudMapLoaderModule::createMapMessage(
  const std::vector<std::string> & pcd_paths,
  boost::optional<float> leaf_size,
  const PointcloudLoaderProgressFunction & on_progress,
  const PointcloudLoaderLogFunction & on_error)
{
  return loadPointcloudMap(pcd_paths, leaf_size, on_progress, on_error);
}
}  // namespace newbee::map_loader
