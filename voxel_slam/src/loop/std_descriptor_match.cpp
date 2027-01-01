#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"

using namespace std;

/** @brief 近邻三点成三角：边长排序、去共线，写入 STD */
void StdManager::generateStd(const std::vector<BinaryDescriptor> & binary_list,
                             const int & frame_id,
                             std::vector<STD> & std_list)
{
  double scale = 1.0 / config_setting_.std_side_resolution_;
  std::unordered_map<BtcVoxelLoc, bool> feat_map;
  pcl::PointCloud<pcl::PointXYZ> key_cloud;
  for (auto & var : binary_list)
  {
    pcl::PointXYZ pi;
    pi.x = var.location_[0];
    pi.y = var.location_[1];
    pi.z = var.location_[2];
    key_cloud.push_back(pi);
  }
  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(new pcl::KdTreeFLANN<pcl::PointXYZ>);
  kd_tree->setInputCloud(key_cloud.makeShared());
  int K = config_setting_.descriptor_near_num_;
  std::vector<int> pointIdxNKNSearch(K);
  std::vector<float> pointNKNSquaredDistance(K);
  for (size_t i = 0; i < key_cloud.size(); i++)
  {
    pcl::PointXYZ searchPoint = key_cloud.points[i];
    if (kd_tree->nearestKSearch(searchPoint, K, pointIdxNKNSearch, pointNKNSquaredDistance) > 0)
    {
      for (int m = 1; m < K - 1; m++)
      {
        for (int n = m + 1; n < K; n++)
        {
          pcl::PointXYZ p1 = searchPoint;
          pcl::PointXYZ p2 = key_cloud.points[pointIdxNKNSearch[m]];
          pcl::PointXYZ p3 = key_cloud.points[pointIdxNKNSearch[n]];
          double a = sqrt(pow(p1.x - p2.x, 2) + pow(p1.y - p2.y, 2) + pow(p1.z - p2.z, 2));
          double b = sqrt(pow(p1.x - p3.x, 2) + pow(p1.y - p3.y, 2) + pow(p1.z - p3.z, 2));
          double c = sqrt(pow(p3.x - p2.x, 2) + pow(p3.y - p2.y, 2) + pow(p3.z - p2.z, 2));
          if (a > config_setting_.descriptor_max_len_ || b > config_setting_.descriptor_max_len_ ||
              c > config_setting_.descriptor_max_len_ || a < config_setting_.descriptor_min_len_ ||
              b < config_setting_.descriptor_min_len_ || c < config_setting_.descriptor_min_len_)
          {
            continue;
          }
          double temp;
          Eigen::Vector3d A, B, C;
          Eigen::Vector3i l1, l2, l3;
          Eigen::Vector3i l_temp;
          l1 << 1, 2, 0;
          l2 << 1, 0, 3;
          l3 << 0, 2, 3;
          if (a > b)
          {
            temp = a;
            a = b;
            b = temp;
            l_temp = l1;
            l1 = l2;
            l2 = l_temp;
          }
          if (b > c)
          {
            temp = b;
            b = c;
            c = temp;
            l_temp = l2;
            l2 = l3;
            l3 = l_temp;
          }
          if (a > b)
          {
            temp = a;
            a = b;
            b = temp;
            l_temp = l1;
            l1 = l2;
            l2 = l_temp;
          }
          if (fabs(c - (a + b)) < 0.2)
          {
            continue;
          }

          pcl::PointXYZ d_p;
          d_p.x = a * 1000;
          d_p.y = b * 1000;
          d_p.z = c * 1000;
          BtcVoxelLoc position((int64_t)d_p.x, (int64_t)d_p.y, (int64_t)d_p.z);
          auto iter = feat_map.find(position);
          Eigen::Vector3d normal_1, normal_2, normal_3;
          BinaryDescriptor binary_A;
          BinaryDescriptor binary_B;
          BinaryDescriptor binary_C;
          if (iter == feat_map.end())
          {
            if (l1[0] == l2[0])
            {
              A << p1.x, p1.y, p1.z;
              binary_A = binary_list[i];
            }
            else if (l1[1] == l2[1])
            {
              A << p2.x, p2.y, p2.z;
              binary_A = binary_list[pointIdxNKNSearch[m]];
            }
            else
            {
              A << p3.x, p3.y, p3.z;
              binary_A = binary_list[pointIdxNKNSearch[n]];
            }
            if (l1[0] == l3[0])
            {
              B << p1.x, p1.y, p1.z;
              binary_B = binary_list[i];
            }
            else if (l1[1] == l3[1])
            {
              B << p2.x, p2.y, p2.z;
              binary_B = binary_list[pointIdxNKNSearch[m]];
            }
            else
            {
              B << p3.x, p3.y, p3.z;
              binary_B = binary_list[pointIdxNKNSearch[n]];
            }
            if (l2[0] == l3[0])
            {
              C << p1.x, p1.y, p1.z;
              binary_C = binary_list[i];
            }
            else if (l2[1] == l3[1])
            {
              C << p2.x, p2.y, p2.z;
              binary_C = binary_list[pointIdxNKNSearch[m]];
            }
            else
            {
              C << p3.x, p3.y, p3.z;
              binary_C = binary_list[pointIdxNKNSearch[n]];
            }
            STD single_descriptor;
            single_descriptor.binary_A_ = binary_A;
            single_descriptor.binary_B_ = binary_B;
            single_descriptor.binary_C_ = binary_C;
            single_descriptor.center_ = (A + B + C) / 3;
            single_descriptor.triangle_ << scale * a, scale * b, scale * c;
            single_descriptor.angle_[0] = fabs(5 * normal_1.dot(normal_2));
            single_descriptor.angle_[1] = fabs(5 * normal_1.dot(normal_3));
            single_descriptor.angle_[2] = fabs(5 * normal_3.dot(normal_2));
            // single_descriptor.angle << 0, 0, 0;
            single_descriptor.frame_number_ = frame_id;
            // single_descriptor.score_frame_.push_back(frame_number);
            // Eigen::Matrix3d triangle_positon;
            // triangle_positon.block<3, 1>(0, 0) = A;
            // triangle_positon.block<3, 1>(0, 1) = B;
            // triangle_positon.block<3, 1>(0, 2) = C;
            // single_descriptor.position_list_.push_back(triangle_positon);
            // single_descriptor.triangle_scale_ = scale;
            feat_map[position] = true;
            std_list.push_back(single_descriptor);
          }
        }
      }
    }
  }
}

/** @brief 边长邻域哈希 + 二进制相似度粗匹配，按帧投票取 Top-K 候选 */
void StdManager::candidateSelector(std::vector<STD> & current_STD_list,
                                   std::vector<STDMatchList> & candidate_matcher_vec)
{
  std::vector<double> match_array(plane_cloud_vec_.size(), 0);
  std::vector<int> match_list_index;
  std::vector<Eigen::Vector3i> voxel_round;
  for (int x = -1; x <= 1; x++)
  {
    for (int y = -1; y <= 1; y++)
    {
      for (int z = -1; z <= 1; z++)
      {
        Eigen::Vector3i voxel_inc(x, y, z);
        voxel_round.push_back(voxel_inc);
      }
    }
  }
  std::vector<bool> useful_match(current_STD_list.size(), false);
  std::vector<std::vector<size_t>> useful_match_index(current_STD_list.size());
  std::vector<std::vector<StdLoc>> useful_match_position(current_STD_list.size());
  std::vector<size_t> index(current_STD_list.size());
  // for (size_t i = 0; i < index.size(); ++i) {
  //   index[i] = i;
  //   useful_match[i] = false;
  // }
  // std::mutex mylock;
  // auto t0 = std::chrono::high_resolution_clock::now();

  // std::for_each(
  //     std::execution::par_unseq, index.begin(), index.end(),
  //     [&](const size_t &i)
  // for(const size_t &i: index)
  for (size_t i = 0; i < current_STD_list.size(); ++i)
  {
    STD & descriptor = current_STD_list[i];
    StdLoc position;
    // int best_index = 0;
    // StdLoc best_position;
    double dis_threshold =
      descriptor.triangle_.norm() * config_setting_.rough_dis_threshold_;  // old 0.005
    for (auto & voxel_inc : voxel_round)
    {
      position.x = (int)(descriptor.triangle_[0] + voxel_inc[0]);
      position.y = (int)(descriptor.triangle_[1] + voxel_inc[1]);
      position.z = (int)(descriptor.triangle_[2] + voxel_inc[2]);
      Eigen::Vector3d voxel_center_((double)position.x + 0.5, (double)position.y + 0.5,
                                    (double)position.z + 0.5);
      if ((descriptor.triangle_ - voxel_center_).norm() < 1.5)
      {
        auto iter = data_base_.find(position);
        if (iter != data_base_.end())
        {
          bool is_push_position = false;
          for (size_t j = 0; j < iter->second.size(); j++)
          {
            if ((descriptor.frame_number_ - iter->second[j].frame_number_) >
                config_setting_.skip_near_num_)
            {
              double dis = (descriptor.triangle_ - iter->second[j].triangle_).norm();
              if (dis < dis_threshold)
              {
                double similarity =
                  (binarySimilarity(descriptor.binary_A_, iter->second[j].binary_A_) +
                   binarySimilarity(descriptor.binary_B_, iter->second[j].binary_B_) +
                   binarySimilarity(descriptor.binary_C_, iter->second[j].binary_C_)) /
                  3;
                if (similarity > config_setting_.similarity_threshold_)
                {
                  useful_match[i] = true;
                  useful_match_position[i].push_back(position);
                  useful_match_index[i].push_back(j);
                }
              }
            }
          }
        }
      }
    }
  }
  // );
  std::vector<Eigen::Vector2i, Eigen::aligned_allocator<Eigen::Vector2i>> index_recorder;

  for (size_t i = 0; i < useful_match.size(); i++)
  {
    if (useful_match[i])
    {
      for (size_t j = 0; j < useful_match_index[i].size(); j++)
      {
        match_array[data_base_[useful_match_position[i][j]][useful_match_index[i][j]]
                      .frame_number_] += 1;
        Eigen::Vector2i match_index(i, j);
        index_recorder.push_back(match_index);
        // match_list.push_back(single_match_pair);
        match_list_index.push_back(
          data_base_[useful_match_position[i][j]][useful_match_index[i][j]].frame_number_);
      }
    }
  }

  for (int cnt = 0; cnt < config_setting_.candidate_num_; cnt++)
  {
    // double max_vote = 1;
    // int max_vote_index = -1;
    // for (int i = 0; i < 20000; i++)
    // for(int i=0; i<match_array.size(); i++)
    // {
    //   if (match_array[i] > max_vote) {
    //     max_vote = match_array[i];
    //     max_vote_index = i;
    //   }
    // }

    double max_vote_index =
      std::max_element(match_array.begin(), match_array.end()) - match_array.begin();
    int max_vote = match_array[max_vote_index];

    STDMatchList match_triangle_list;
    if (max_vote_index >= 0 && max_vote >= 5)
    {
      match_array[max_vote_index] = 0;
      match_triangle_list.match_frame_ = max_vote_index;
      match_triangle_list.match_id_.first = current_frame_id_;
      match_triangle_list.match_id_.second = max_vote_index;
      double mean_dis = 0;
      for (size_t i = 0; i < index_recorder.size(); i++)
      {
        if (match_list_index[i] == max_vote_index)
        {
          std::pair<STD, STD> single_match_pair;
          single_match_pair.first = current_STD_list[index_recorder[i][0]];
          single_match_pair.second =
            data_base_[useful_match_position[index_recorder[i][0]][index_recorder[i][1]]]
                      [useful_match_index[index_recorder[i][0]][index_recorder[i][1]]];
          match_triangle_list.match_list_.push_back(single_match_pair);
        }
      }
      candidate_matcher_vec.push_back(match_triangle_list);
    }
    else
      break;
  }
}

/** @brief 对匹配 STD 求解相对位姿并平面几何打分 */
void StdManager::candidateVerify(STDMatchList & candidate_matcher,
                                 double & verify_score,
                                 std::pair<Eigen::Vector3d, Eigen::Matrix3d> & relative_pose,
                                 std::vector<std::pair<STD, STD>> & sucess_match_list,
                                 pcl::PointCloud<pcl::PointXYZINormal>::Ptr pl_cur)
{
  sucess_match_list.clear();
  double dis_threshold = 3;
  // std::time_t solve_time = 0;
  // std::time_t verify_time = 0;
  int skip_len = (int)(candidate_matcher.match_list_.size() / 50) + 1;
  int use_size = candidate_matcher.match_list_.size() / skip_len;
  // std::vector<size_t> index(use_size);
  // std::vector<int> vote_list(use_size);
  int max_vote_index = 0;
  int max_vote = 0;
  Eigen::Matrix3d best_rot;
  Eigen::Vector3d best_t;
  // for (size_t i = 0; i < index.size(); i++) {
  //   index[i] = i;
  // }
  // std::mutex mylock;
  // auto t0 = std::chrono::high_resolution_clock::now();
  // std::for_each(
  //     std::execution::par_unseq, index.begin(), index.end(),
  //     [&](const size_t &i)
  // for(const size_t &i: index)
  for (size_t i = 0; i < use_size; i++)
  {
    auto & single_pair = candidate_matcher.match_list_[i * skip_len];
    int vote = 0;
    Eigen::Matrix3d test_rot;
    Eigen::Vector3d test_t;
    triangleSolver(single_pair, test_t, test_rot);
    for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++)
    {
      auto & verify_pair = candidate_matcher.match_list_[j];
      // Eigen::Vector3d A = verify_pair.first.binary_A_.location_;
      Eigen::Vector3d A_transform = test_rot * verify_pair.first.binary_A_.location_ + test_t;
      if ((A_transform - verify_pair.second.binary_A_.location_).norm() >= dis_threshold)
        continue;
      // Eigen::Vector3d B = verify_pair.first.binary_B_.location_;
      Eigen::Vector3d B_transform = test_rot * verify_pair.first.binary_B_.location_ + test_t;
      if ((B_transform - verify_pair.second.binary_B_.location_).norm() >= dis_threshold)
        continue;
      // Eigen::Vector3d C = verify_pair.first.binary_C_.location_;
      Eigen::Vector3d C_transform = test_rot * verify_pair.first.binary_C_.location_ + test_t;
      if ((C_transform - verify_pair.second.binary_C_.location_).norm() < dis_threshold)
        vote++;
      // double dis_A =
      //     (A_transform - verify_pair.second.binary_A_.location_).norm();
      // double dis_B =
      //     (B_transform - verify_pair.second.binary_B_.location_).norm();
      // double dis_C =
      //     (C_transform - verify_pair.second.binary_C_.location_).norm();
      // if (dis_A < dis_threshold && dis_B < dis_threshold &&
      //     dis_C < dis_threshold) {
      //   vote++;
      // }
    }
    // mylock.lock();
    // vote_list[i] = vote;
    if (max_vote < vote)
    {
      max_vote_index = i;
      max_vote = vote;
      best_rot = test_rot;
      best_t = test_t;
    }
    // mylock.unlock();
  }
  // );

  // for (size_t i = 0; i < vote_list.size(); i++) {
  //   if (max_vote < vote_list[i]) {
  //     max_vote_index = i;
  //     max_vote = vote_list[i];
  //   }
  // }
  // printf("maxvote: %d %d\n", max_vote_index, max_vote);

  // old 4
  if (max_vote >= 4)
  {
    // auto best_pair = candidate_matcher.match_list_[max_vote_index * skip_len];
    // int vote = 0;
    // Eigen::Matrix3d best_rot;
    // Eigen::Vector3d best_t;
    // triangleSolver(best_pair, best_t, best_rot);
    relative_pose.first = best_t;
    relative_pose.second = best_rot;
    // for (size_t j = 0; j < candidate_matcher.match_list_.size(); j++) {
    //   auto verify_pair = candidate_matcher.match_list_[j];
    //   Eigen::Vector3d A = verify_pair.first.binary_A_.location_;
    //   Eigen::Vector3d A_transform = best_rot * A + best_t;
    //   Eigen::Vector3d B = verify_pair.first.binary_B_.location_;
    //   Eigen::Vector3d B_transform = best_rot * B + best_t;
    //   Eigen::Vector3d C = verify_pair.first.binary_C_.location_;
    //   Eigen::Vector3d C_transform = best_rot * C + best_t;
    //   double dis_A =
    //       (A_transform - verify_pair.second.binary_A_.location_).norm();
    //   double dis_B =
    //       (B_transform - verify_pair.second.binary_B_.location_).norm();
    //   double dis_C =
    //       (C_transform - verify_pair.second.binary_C_.location_).norm();
    //   if (dis_A < dis_threshold && dis_B < dis_threshold &&
    //       dis_C < dis_threshold) {
    //     sucess_match_list.push_back(verify_pair);
    //   }
    // }
    verify_score = planeGeometricVerify(
      pl_cur, plane_cloud_vec_[candidate_matcher.match_id_.second], relative_pose);
  }
  else
  {
    verify_score = -1;
  }
  return;
}

/** @brief SVD 求相对旋转，再由中心差得平移 */
void StdManager::triangleSolver(std::pair<STD, STD> & std_pair,
                                Eigen::Vector3d & t,
                                Eigen::Matrix3d & rot)
{
  Eigen::Matrix3d src = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d ref = Eigen::Matrix3d::Zero();
  src.col(0) = std_pair.first.binary_A_.location_ - std_pair.first.center_;
  src.col(1) = std_pair.first.binary_B_.location_ - std_pair.first.center_;
  src.col(2) = std_pair.first.binary_C_.location_ - std_pair.first.center_;
  ref.col(0) = std_pair.second.binary_A_.location_ - std_pair.second.center_;
  ref.col(1) = std_pair.second.binary_B_.location_ - std_pair.second.center_;
  ref.col(2) = std_pair.second.binary_C_.location_ - std_pair.second.center_;
  Eigen::Matrix3d covariance = src * ref.transpose();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeThinU | Eigen::ComputeThinV);
  Eigen::Matrix3d V = svd.matrixV();
  Eigen::Matrix3d U = svd.matrixU();
  rot = V * U.transpose();
  if (rot.determinant() < 0)
  {
    Eigen::Matrix3d K;
    K << 1, 0, 0, 0, 1, 0, 0, 0, -1;
    rot = V * K * U.transpose();
  }
  t = -rot * std_pair.first.center_ + std_pair.second.center_;
}

/** @brief 变换源平面点后与目标做法向/点到面一致性统计，返回匹配比例 */
double StdManager::planeGeometricVerify(
  const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & source_cloud,
  const pcl::PointCloud<pcl::PointXYZINormal>::Ptr & target_cloud,
  const std::pair<Eigen::Vector3d, Eigen::Matrix3d> & transform)
{
  Eigen::Vector3d t = transform.first;
  Eigen::Matrix3d rot = transform.second;
  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kd_tree(new pcl::KdTreeFLANN<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  for (size_t i = 0; i < target_cloud->size(); i++)
  {
    pcl::PointXYZ pi;
    pi.x = target_cloud->points[i].x;
    pi.y = target_cloud->points[i].y;
    pi.z = target_cloud->points[i].z;
    input_cloud->push_back(pi);
  }

  kd_tree->setInputCloud(input_cloud);
  // 近邻索引与平方距离缓冲
  // 创建两个向量，分别存放近邻的索引值、近邻的中心距
  std::vector<int> pointIdxNKNSearch(1);
  std::vector<float> pointNKNSquaredDistance(1);
  double useful_match = 0;
  double normal_threshold = config_setting_.normal_threshold_;
  double dis_threshold = config_setting_.dis_threshold_;
  for (size_t i = 0; i < source_cloud->size(); i++)
  {
    pcl::PointXYZINormal searchPoint = source_cloud->points[i];
    pcl::PointXYZ use_search_point;
    use_search_point.x = searchPoint.x;
    use_search_point.y = searchPoint.y;
    use_search_point.z = searchPoint.z;
    Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
    pi = rot * pi + t;
    use_search_point.x = pi[0];
    use_search_point.y = pi[1];
    use_search_point.z = pi[2];
    Eigen::Vector3d ni(searchPoint.normal_x, searchPoint.normal_y, searchPoint.normal_z);
    ni = rot * ni;
    if (kd_tree->nearestKSearch(use_search_point, 1, pointIdxNKNSearch, pointNKNSquaredDistance) >
        0)
    {
      pcl::PointXYZINormal nearstPoint = target_cloud->points[pointIdxNKNSearch[0]];
      Eigen::Vector3d tpi(nearstPoint.x, nearstPoint.y, nearstPoint.z);
      Eigen::Vector3d tni(nearstPoint.normal_x, nearstPoint.normal_y, nearstPoint.normal_z);
      Eigen::Vector3d normal_inc = ni - tni;
      Eigen::Vector3d normal_add = ni + tni;
      double point_to_plane = fabs(tni.transpose() * (pi - tpi));
      if ((normal_inc.norm() < normal_threshold || normal_add.norm() < normal_threshold) &&
          point_to_plane < dis_threshold)
      {
        useful_match++;
      }
    }
  }
  return useful_match / source_cloud->size();
}
