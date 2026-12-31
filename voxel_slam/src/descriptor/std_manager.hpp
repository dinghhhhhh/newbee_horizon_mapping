/**
 * @file std_manager.hpp
 * @brief STD 描述子管理器：生成、入库与回环检索
 */

#ifndef DESCRIPTOR_STD_MANAGER_HPP
#define DESCRIPTOR_STD_MANAGER_HPP

#include <unordered_map>
#include <utility>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "std_descriptor.hpp"

class StdManager
{
public:
  StdManager() = default;

  ConfigSetting config_setting_;
  unsigned int current_frame_id_;

  StdManager(ConfigSetting & config_setting)
  : config_setting_(config_setting)
  {
    current_frame_id_ = 0;
  }

  std::unordered_map<StdLoc, std::vector<STD>> data_base_;
  std::vector<pcl::PointCloud<pcl::PointXYZINormal>::Ptr> plane_cloud_vec_;

  void generateStdescs(pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                       std::vector<STD> & stds_vec,
                       int id);

  void searchLoop(std::vector<STD> & stds_vec,
                  std::pair<int, double> & loop_result,
                  std::pair<Eigen::Vector3d, Eigen::Matrix3d> & loop_transform,
                  std::vector<std::pair<STD, STD>> & loop_std_pair,
                  pcl::PointCloud<pcl::PointXYZINormal>::Ptr pl_cur);

  void addStdescs(const std::vector<STD> & stds_vec);

  void planeGeometricIcp(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & source_cloud,
                         const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & target_cloud,
                         std::pair<Eigen::Vector3d, Eigen::Matrix3d> & transform);

private:
  void initVoxelMap(const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                    std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & voxel_map);

  void getPlane(const std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & voxel_map,
                pcl::PointCloud<pcl::PointXYZINormal>::Ptr & plane_cloud);

  void getProjectPlane(std::unordered_map<BtcVoxelLoc, BTCOctoTree *> & feat_map,
                       std::vector<BTCPlane *> & project_plane_list);

  void mergePlane(std::vector<BTCPlane *> & origin_list,
                  std::vector<BTCPlane *> & merge_plane_list);

  void binaryExtractor(const std::vector<BTCPlane *> proj_plane_list,
                       const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                       std::vector<BinaryDescriptor> & binary_descriptor_list);

  void extractBinary(const Eigen::Vector3d & project_center,
                     const Eigen::Vector3d & project_normal_,
                     const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                     std::vector<BinaryDescriptor> & binary_list);

  void nonMaxiSuppression(std::vector<BinaryDescriptor> & binary_list);

  void generateStd(const std::vector<BinaryDescriptor> & binary_list,
                   const int & frame_id,
                   std::vector<STD> & std_list);

  void candidateSelector(std::vector<STD> & stds_vec,
                         std::vector<STDMatchList> & candidate_matcher_vec);

  void candidateVerify(STDMatchList & candidate_matcher,
                       double & verify_score,
                       std::pair<Eigen::Vector3d, Eigen::Matrix3d> & relative_pose,
                       std::vector<std::pair<STD, STD>> & sucess_match_vec,
                       pcl::PointCloud<pcl::PointXYZINormal>::Ptr pl_cur);

  void triangleSolver(std::pair<STD, STD> & std_pair, Eigen::Vector3d & t, Eigen::Matrix3d & rot);

  double planeGeometricVerify(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & source_cloud,
                              const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & target_cloud,
                              const std::pair<Eigen::Vector3d, Eigen::Matrix3d> & transform);
};

#endif  // DESCRIPTOR_STD_MANAGER_HPP
