/**
 * @file slam_params.hpp
 * @brief 算法运行参数：体素地图、GBA、IMU 预积分与窗口槽位
 */

#ifndef COMMON_SLAM_PARAMS_HPP
#define COMMON_SLAM_PARAMS_HPP

#include <vector>

#include <Eigen/Core>

/** @brief 在线体素地图与局部 BA 共用阈值 */
struct VoxelMapParams
{
  Eigen::Vector4d min_point = Eigen::Vector4d(5, 5, 5, 5);
  double min_eigen_value = 0.0025;
  int max_layer = 2;
  int max_points = 100;
  double voxel_size = 1.0;
  int min_ba_point = 20;
  std::vector<double> plane_eigen_value_thre{1, 1, 1, 1};
};

/** @brief 全局 BA 八叉树阈值；max_layer 与在线地图共用 */
struct GbaParams
{
  double voxel_size = 1.0;
  double min_eigen_value = 0.01;
  int max_layer = 2;
  std::vector<double> eigen_value_array{1, 1, 1, 1};
};

/** @brief IMU 预积分噪声与重力尺度 */
struct ImuPreintegrationParams
{
  double scale_gravity = 1.0;
  Eigen::Matrix<double, 6, 6> noise_meas = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 6> noise_walk = Eigen::Matrix<double, 6, 6>::Zero();
};

/** @brief 激光点测距 / 光束噪声 */
struct LidarNoiseParams
{
  double dept_err = 0.02;
  double beam_err = 0.05;
};

/** @brief 滑动窗口帧序到槽位的循环映射 */
class WindowSlotMap
{
public:
  std::vector<int> slots;

  void resize(int win_size)
  {
    slots.resize(win_size);
    reset();
  }

  void reset()
  {
    for (int i = 0; i < static_cast<int>(slots.size()); i++)
    {
      slots[i] = i;
    }
  }

  int * data()
  {
    return slots.data();
  }

  int operator[](int i) const
  {
    return slots[i];
  }

  int & operator[](int i)
  {
    return slots[i];
  }
};

/** @brief 引擎持有的全部可注入算法参数 */
struct SlamParams
{
  VoxelMapParams voxel_map;
  GbaParams gba;
  ImuPreintegrationParams imu_pre;
  LidarNoiseParams lidar_noise;
  double imu_coef = 1e-4;
  WindowSlotMap mp;
};

#endif  // COMMON_SLAM_PARAMS_HPP
