#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"

using namespace std;

void StdManager::generateStdescs(pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                                 std::vector<STD> & stds_vec,
                                 int id)
{  // 步骤1：体素化与平面检测
  std::unordered_map<BtcVoxelLoc, BTCOctoTree *> voxel_map;
  initVoxelMap(input_cloud, voxel_map);
  pcl::PointCloud<pcl::PointXYZINormal>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
  getPlane(voxel_map, plane_cloud);
  // std::cout << "[Description] planes size:" << plane_cloud->size() << std::endl;
  plane_cloud->header.seq = id;
  plane_cloud_vec_.push_back(plane_cloud);

  // 步骤2：选取/合并投影平面并提取二进制角点
  // step3, extraction binary descriptors
  std::vector<BTCPlane *> proj_plane_list;
  std::vector<BTCPlane *> merge_plane_list;
  getProjectPlane(voxel_map, proj_plane_list);
  if (proj_plane_list.size() == 0)
  {
    BTCPlane * single_plane = new BTCPlane;
    single_plane->normal_ << 0, 0, 1;
    single_plane->center_ << input_cloud->points[0].x, input_cloud->points[0].y,
      input_cloud->points[0].z;
    merge_plane_list.push_back(single_plane);
  }
  else
  {
    sort(proj_plane_list.begin(), proj_plane_list.end(), planeGreaterSort);
    mergePlane(proj_plane_list, merge_plane_list);
    sort(merge_plane_list.begin(), merge_plane_list.end(), planeGreaterSort);
  }
  std::vector<BinaryDescriptor> binary_list;
  binaryExtractor(merge_plane_list, input_cloud, binary_list);
  // history_binary_list_.push_back(binary_list);
  // corner_cloud_vec_.push_back(corner_points);
  // std::cout << "[Description] corners size:" << binary_list.size() << std::endl;

  // vec_binary = binary_list;

  // 步骤3：由角点生成稳定三角描述子
  // step4, generate stable triangle descriptors
  stds_vec.clear();
  generateStd(binary_list, current_frame_id_, stds_vec);
  // std::cout << "[Description] stds size:" << stds_vec.size() << std::endl;

  // 步骤4：释放体素树
  // step5, clear memory
  for (auto iter = voxel_map.begin(); iter != voxel_map.end(); iter++)
  {
    delete (iter->second);
  }
  return;
}

void StdManager::searchLoop(std::vector<STD> & stds_vec,
                            std::pair<int, double> & loop_result,
                            std::pair<Eigen::Vector3d, Eigen::Matrix3d> & loop_transform,
                            std::vector<std::pair<STD, STD>> & loop_std_pair,
                            pcl::PointCloud<pcl::PointXYZINormal>::Ptr pl_cur)
{
  if (stds_vec.size() == 0)
  {
    loop_result = std::pair<int, double>(-1, 0);
    return;
  }
  // 步骤1：粗匹配选出候选帧（默认上限 candidate_num_）
  // step1, select candidates, default number 50
  std::vector<STDMatchList> candidate_matcher_vec;
  candidateSelector(stds_vec, candidate_matcher_vec);

  // 步骤2：几何验证，取最高分候选
  // step2, select best candidates from rough candidates
  double best_score = 0;
  int best_candidate_id = -1;
  int triggle_candidate = -1;
  std::pair<Eigen::Vector3d, Eigen::Matrix3d> best_transform;
  std::vector<std::pair<STD, STD>> best_sucess_match_vec;
  for (size_t i = 0; i < candidate_matcher_vec.size(); i++)
  {
    double verify_score = -1;
    std::pair<Eigen::Vector3d, Eigen::Matrix3d> relative_pose;
    std::vector<std::pair<STD, STD>> sucess_match_vec;
    candidateVerify(candidate_matcher_vec[i], verify_score, relative_pose, sucess_match_vec,
                    pl_cur);
    // std::cout << "[Retreival] try frame:"
    //           << candidate_matcher_vec[i].match_id_.second
    //           << ", rough size:" << candidate_matcher_vec[i].match_list_.size()
    //           << ", score:" << verify_score << std::endl;
    if (verify_score > best_score)
    {
      best_score = verify_score;
      best_candidate_id = candidate_matcher_vec[i].match_id_.second;
      best_transform = relative_pose;
      best_sucess_match_vec = sucess_match_vec;
      triggle_candidate = i;
      // std::cout << "[Retreival] best candidate:" << best_candidate_id
      //           << ", score:" << best_score << std::endl;
    }
  }

  if (best_score > config_setting_.icp_threshold_)
  {
    loop_result = std::pair<int, double>(best_candidate_id, best_score);
    loop_transform = best_transform;
    loop_std_pair = best_sucess_match_vec;
    return;
  }
  else
  {
    loop_result = std::pair<int, double>(-1, 0);
    return;
  }
}

void StdManager::addStdescs(const std::vector<STD> & stds_vec)
{
  // 递增帧号，按边长量化键写入哈希库
  // update frame id
  current_frame_id_++;
  for (auto & single_std : stds_vec)
  {
    // 量化三边长得到哈希位置
    // calculate the position of single std
    StdLoc position;
    position.x = (int)(single_std.triangle_[0] + 0.5);
    position.y = (int)(single_std.triangle_[1] + 0.5);
    position.z = (int)(single_std.triangle_[2] + 0.5);
    auto iter = data_base_.find(position);
    if (iter != data_base_.end())
    {
      iter->second.push_back(single_std);
    }
    else
    {
      std::vector<STD> descriptor_vec;
      descriptor_vec.push_back(single_std);
      data_base_[position] = descriptor_vec;
    }
  }
  return;
}
