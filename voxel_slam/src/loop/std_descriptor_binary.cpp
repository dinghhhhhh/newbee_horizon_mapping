#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"

using namespace std;

/** @brief 在若干投影平面上提角点，NMS 后按 summary 截断数量 */
void StdManager::binaryExtractor(const std::vector<BTCPlane *> proj_plane_list,
                                 const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                                 std::vector<BinaryDescriptor> & binary_descriptor_list)
{
  binary_descriptor_list.clear();
  std::vector<BinaryDescriptor> temp_binary_list;
  Eigen::Vector3d last_normal(0, 0, 0);
  int useful_proj_num = 0;
  for (int i = 0; i < proj_plane_list.size(); i++)
  {
    std::vector<BinaryDescriptor> prepare_binary_list;
    Eigen::Vector3d proj_center = proj_plane_list[i]->center_;
    Eigen::Vector3d proj_normal = proj_plane_list[i]->normal_;
    if ((proj_normal - last_normal).norm() < 0.3 || (proj_normal + last_normal).norm() > 0.3)
    {
      last_normal = proj_normal;
      // std::cout << "proj normal:" << proj_normal.transpose() << std::endl;
      useful_proj_num++;
      extractBinary(proj_center, proj_normal, input_cloud, prepare_binary_list);
      for (auto & bi : prepare_binary_list)
      {
        temp_binary_list.push_back(bi);
      }
      if (useful_proj_num == config_setting_.proj_plane_num_)
      {
        break;
      }
    }
  }
  nonMaxiSuppression(temp_binary_list);
  if (config_setting_.useful_corner_num_ > temp_binary_list.size())
  {
    binary_descriptor_list = temp_binary_list;
  }
  else
  {
    std::sort(temp_binary_list.begin(), temp_binary_list.end(), binaryGreaterSort);
    for (size_t i = 0; i < config_setting_.useful_corner_num_; i++)
    {
      binary_descriptor_list.push_back(temp_binary_list[i]);
    }
  }
  return;
}

/** @brief 点云投影到平面局部坐标系，栅格化高度并生成占据比特 */
void StdManager::extractBinary(const Eigen::Vector3d & project_center,
                               const Eigen::Vector3d & project_normal_,
                               const pcl::PointCloud<pcl::PointXYZI>::Ptr & input_cloud,
                               std::vector<BinaryDescriptor> & binary_list)
{
  binary_list.clear();
  double binary_min_dis = config_setting_.summary_min_thre_;
  double resolution = config_setting_.proj_image_resolution_;
  double dis_threshold_min = config_setting_.proj_dis_min_;
  double dis_threshold_max = config_setting_.proj_dis_max_;
  double high_inc = config_setting_.proj_image_high_inc_;
  bool line_filter_enable = config_setting_.line_filter_enable_;
  double A = project_normal_[0];
  double B = project_normal_[1];
  double C = project_normal_[2];
  double D = -(A * project_center[0] + B * project_center[1] + C * project_center[2]);
  std::vector<Eigen::Vector3d> projection_points;
  Eigen::Vector3d x_axis(1, 1, 0);
  // Eigen::Vector3d x_axis(1, 0, 0);
  if (C != 0)
  {
    x_axis[2] = -(A + B) / C;
  }
  else if (B != 0)
  {
    x_axis[1] = -A / B;
  }
  else
  {
    x_axis[0] = 0;
    x_axis[1] = 1;
  }
  x_axis.normalize();
  Eigen::Vector3d y_axis = project_normal_.cross(x_axis);
  y_axis.normalize();
  double ax = x_axis[0];
  double bx = x_axis[1];
  double cx = x_axis[2];
  double dx = -(ax * project_center[0] + bx * project_center[1] + cx * project_center[2]);
  double ay = y_axis[0];
  double by = y_axis[1];
  double cy = y_axis[2];
  double dy = -(ay * project_center[0] + by * project_center[1] + cy * project_center[2]);
  std::vector<Eigen::Vector2d> point_list_2d;
  pcl::PointCloud<pcl::PointXYZ> point_list_3d;
  std::vector<double> dis_list_2d;
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    double x = input_cloud->points[i].x;
    double y = input_cloud->points[i].y;
    double z = input_cloud->points[i].z;
    double dis = fabs(x * A + y * B + z * C + D);
    pcl::PointXYZ pi;
    if (dis < dis_threshold_min || dis > dis_threshold_max)
    {
      continue;
    }
    else
    {
      if (dis > dis_threshold_min && dis <= dis_threshold_max)
      {
        pi.x = x;
        pi.y = y;
        pi.z = z;
      }
    }
    Eigen::Vector3d cur_project;

    cur_project[0] = (-A * (B * y + C * z + D) + x * (B * B + C * C)) / (A * A + B * B + C * C);
    cur_project[1] = (-B * (A * x + C * z + D) + y * (A * A + C * C)) / (A * A + B * B + C * C);
    cur_project[2] = (-C * (A * x + B * y + D) + z * (A * A + B * B)) / (A * A + B * B + C * C);
    pcl::PointXYZ p;
    p.x = cur_project[0];
    p.y = cur_project[1];
    p.z = cur_project[2];
    double project_x = cur_project[0] * ay + cur_project[1] * by + cur_project[2] * cy + dy;
    double project_y = cur_project[0] * ax + cur_project[1] * bx + cur_project[2] * cx + dx;
    Eigen::Vector2d p_2d(project_x, project_y);
    point_list_2d.push_back(p_2d);
    dis_list_2d.push_back(dis);
    point_list_3d.points.push_back(pi);
  }
  double min_x = 10;
  double max_x = -10;
  double min_y = 10;
  double max_y = -10;
  if (point_list_2d.size() <= 5)
  {
    return;
  }
  for (auto & pi : point_list_2d)
  {
    if (pi[0] < min_x)
    {
      min_x = pi[0];
    }
    if (pi[0] > max_x)
    {
      max_x = pi[0];
    }
    if (pi[1] < min_y)
    {
      min_y = pi[1];
    }
    if (pi[1] > max_y)
    {
      max_y = pi[1];
    }
  }
  // 投影点云分段栅格化
  // segment project cloud
  int segmen_base_num = 5;
  double segmen_len = segmen_base_num * resolution;
  int x_segment_num = (max_x - min_x) / segmen_len + 1;
  int y_segment_num = (max_y - min_y) / segmen_len + 1;
  int x_axis_len = (int)((max_x - min_x) / resolution + segmen_base_num);
  int y_axis_len = (int)((max_y - min_y) / resolution + segmen_base_num);

  std::vector<std::vector<std::vector<double>>> dis_container(
    x_axis_len, std::vector<std::vector<double>>(y_axis_len));
  std::vector<std::vector<BinaryDescriptor>> binary_container(
    x_axis_len, std::vector<BinaryDescriptor>(y_axis_len));
  std::vector<std::vector<double>> img_count(x_axis_len, std::vector<double>(y_axis_len, 0));
  std::vector<std::vector<double>> dis_array(x_axis_len, std::vector<double>(y_axis_len, 0));
  std::vector<std::vector<double>> mean_x_list(x_axis_len, std::vector<double>(y_axis_len, 0));
  std::vector<std::vector<double>> mean_y_list(x_axis_len, std::vector<double>(y_axis_len, 0));
  for (int x = 0; x < x_axis_len; x++)
  {
    for (int y = 0; y < y_axis_len; y++)
    {
      img_count[x][y] = 0;
      mean_x_list[x][y] = 0;
      mean_y_list[x][y] = 0;
      dis_array[x][y] = 0;
      std::vector<double> single_dis_container;
      dis_container[x][y] = single_dis_container;
    }
  }

  for (size_t i = 0; i < point_list_2d.size(); i++)
  {
    int x_index = (int)((point_list_2d[i][0] - min_x) / resolution);
    int y_index = (int)((point_list_2d[i][1] - min_y) / resolution);
    mean_x_list[x_index][y_index] += point_list_2d[i][0];
    mean_y_list[x_index][y_index] += point_list_2d[i][1];
    img_count[x_index][y_index]++;
    dis_container[x_index][y_index].push_back(dis_list_2d[i]);
  }

  for (int x = 0; x < x_axis_len; x++)
  {
    for (int y = 0; y < y_axis_len; y++)
    {
      // calc segment dis array
      if (img_count[x][y] > 0)
      {
        int cut_num = (dis_threshold_max - dis_threshold_min) / high_inc;
        std::vector<bool> occup_list;
        std::vector<double> cnt_list;
        BinaryDescriptor single_binary;
        for (size_t i = 0; i < cut_num; i++)
        {
          cnt_list.push_back(0);
          occup_list.push_back(false);
        }
        for (size_t j = 0; j < dis_container[x][y].size(); j++)
        {
          int cnt_index = (dis_container[x][y][j] - dis_threshold_min) / high_inc;
          cnt_list[cnt_index]++;
        }
        double segmnt_dis = 0;
        for (size_t i = 0; i < cut_num; i++)
        {
          if (cnt_list[i] >= 1)
          {
            segmnt_dis++;
            occup_list[i] = true;
          }
        }
        dis_array[x][y] = segmnt_dis;
        single_binary.occupy_array_ = occup_list;
        single_binary.summary_ = segmnt_dis;
        binary_container[x][y] = single_binary;
      }
    }
  }

  // filter by distance
  std::vector<double> max_dis_list;
  std::vector<int> max_dis_x_index_list;
  std::vector<int> max_dis_y_index_list;

  for (int x_segment_index = 0; x_segment_index < x_segment_num; x_segment_index++)
  {
    for (int y_segment_index = 0; y_segment_index < y_segment_num; y_segment_index++)
    {
      double max_dis = 0;
      int max_dis_x_index = -10;
      int max_dis_y_index = -10;
      for (int x_index = x_segment_index * segmen_base_num;
           x_index < (x_segment_index + 1) * segmen_base_num; x_index++)
      {
        for (int y_index = y_segment_index * segmen_base_num;
             y_index < (y_segment_index + 1) * segmen_base_num; y_index++)
        {
          if (dis_array[x_index][y_index] > max_dis)
          {
            max_dis = dis_array[x_index][y_index];
            max_dis_x_index = x_index;
            max_dis_y_index = y_index;
          }
        }
      }
      if (max_dis >= binary_min_dis)
      {
        bool is_touch = true;
        if (config_setting_.touch_filter_enable_)
        {
          is_touch = binary_container[max_dis_x_index][max_dis_y_index].occupy_array_[0] ||
                     binary_container[max_dis_x_index][max_dis_y_index].occupy_array_[1] ||
                     binary_container[max_dis_x_index][max_dis_y_index].occupy_array_[2] ||
                     binary_container[max_dis_x_index][max_dis_y_index].occupy_array_[3];
        }

        if (is_touch)
        {
          max_dis_list.push_back(max_dis);
          max_dis_x_index_list.push_back(max_dis_x_index);
          max_dis_y_index_list.push_back(max_dis_y_index);
        }
      }
    }
  }
  // calc line or not
  std::vector<Eigen::Vector2i> direction_list;
  Eigen::Vector2i d(0, 1);
  direction_list.push_back(d);
  d << 1, 0;
  direction_list.push_back(d);
  d << 1, 1;
  direction_list.push_back(d);
  d << 1, -1;
  direction_list.push_back(d);
  for (size_t i = 0; i < max_dis_list.size(); i++)
  {
    Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
    if (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 || p[1] >= y_axis_len - 1)
    {
      continue;
    }
    bool is_add = true;

    if (line_filter_enable)
    {
      for (int j = 0; j < 4; j++)
      {
        Eigen::Vector2i p(max_dis_x_index_list[i], max_dis_y_index_list[i]);
        if (p[0] <= 0 || p[0] >= x_axis_len - 1 || p[1] <= 0 || p[1] >= y_axis_len - 1)
        {
          continue;
        }
        Eigen::Vector2i p1 = p + direction_list[j];
        Eigen::Vector2i p2 = p - direction_list[j];
        double threshold = dis_array[p[0]][p[1]] - 3;
        if (dis_array[p1[0]][p1[1]] >= threshold)
        {
          if (dis_array[p2[0]][p2[1]] >= 0.5 * dis_array[p[0]][p[1]])
          {
            is_add = false;
          }
        }
        if (dis_array[p2[0]][p2[1]] >= threshold)
        {
          if (dis_array[p1[0]][p1[1]] >= 0.5 * dis_array[p[0]][p[1]])
          {
            is_add = false;
          }
        }
        if (dis_array[p1[0]][p1[1]] >= threshold)
        {
          if (dis_array[p2[0]][p2[1]] >= threshold)
          {
            is_add = false;
          }
        }
        if (dis_array[p2[0]][p2[1]] >= threshold)
        {
          if (dis_array[p1[0]][p1[1]] >= threshold)
          {
            is_add = false;
          }
        }
      }
    }
    if (is_add)
    {
      double px = mean_x_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
                  img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      double py = mean_y_list[max_dis_x_index_list[i]][max_dis_y_index_list[i]] /
                  img_count[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      Eigen::Vector3d coord = py * x_axis + px * y_axis + project_center;
      pcl::PointXYZ pi;
      pi.x = coord[0];
      pi.y = coord[1];
      pi.z = coord[2];
      BinaryDescriptor single_binary =
        binary_container[max_dis_x_index_list[i]][max_dis_y_index_list[i]];
      single_binary.location_ = coord;
      binary_list.push_back(single_binary);
    }
  }
}

/** @brief 按空间半径抑制邻近弱角点，保留 summary 较强者 */
void StdManager::nonMaxiSuppression(std::vector<BinaryDescriptor> & binary_list)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr prepare_key_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::KdTreeFLANN<pcl::PointXYZ> kd_tree;
  std::vector<int> pre_count_list;
  std::vector<bool> is_add_list;
  for (auto & var : binary_list)
  {
    pcl::PointXYZ pi;
    pi.x = var.location_[0];
    pi.y = var.location_[1];
    pi.z = var.location_[2];
    prepare_key_cloud->push_back(pi);
    pre_count_list.push_back(var.summary_);
    is_add_list.push_back(true);
  }
  if (prepare_key_cloud->size() == 0)
    return;
  kd_tree.setInputCloud(prepare_key_cloud);
  std::vector<int> pointIdxRadiusSearch;
  std::vector<float> pointRadiusSquaredDistance;
  double radius = config_setting_.non_max_suppression_radius_;
  for (size_t i = 0; i < prepare_key_cloud->size(); i++)
  {
    pcl::PointXYZ searchPoint = prepare_key_cloud->points[i];
    if (kd_tree.radiusSearch(searchPoint, radius, pointIdxRadiusSearch,
                             pointRadiusSquaredDistance) > 0)
    {
      Eigen::Vector3d pi(searchPoint.x, searchPoint.y, searchPoint.z);
      for (size_t j = 0; j < pointIdxRadiusSearch.size(); ++j)
      {
        // Eigen::Vector3d pj(
        //     prepare_key_cloud->points[pointIdxRadiusSearch[j]].x,
        //     prepare_key_cloud->points[pointIdxRadiusSearch[j]].y,
        //     prepare_key_cloud->points[pointIdxRadiusSearch[j]].z);
        if (pointIdxRadiusSearch[j] == i)
        {
          continue;
        }
        if (pre_count_list[i] <= pre_count_list[pointIdxRadiusSearch[j]])
        {
          is_add_list[i] = false;
        }
      }
    }
  }
  std::vector<BinaryDescriptor> pass_binary_list;
  for (size_t i = 0; i < is_add_list.size(); i++)
  {
    if (is_add_list[i])
    {
      pass_binary_list.push_back(binary_list[i]);
    }
  }
  binary_list.clear();
  for (auto & var : pass_binary_list)
  {
    binary_list.push_back(var);
  }
  return;
}
