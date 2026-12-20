/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef COVARIANCE_POINT_H
#define COVARIANCE_POINT_H

#include <livo_common/ros_compat.h>
#include <utils/color.h>
#include <utils/geometry.h>
#include <utils/macros.h>
#include <utils/so3_math.h>
#include <utils/types.h>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <vikit/sophus_compat.h>

using namespace std;
using namespace Eigen;

#define print_line std::cout << __FILE__ << ", " << __LINE__ << std::endl;
#define SIZE_LARGE (500)
#define SIZE_SMALL (100)
#define DEBUG_FILE_DIR(name) (string(string(ROOT_DIR) + "runtime_log/" + name))

// 带协方差的地图点。LIO 匹配、体素平面拟合和视觉地图点都用它。
typedef struct CovariancePoint
{
  Eigen::Vector3d point_b;     // 雷达机体系
  Eigen::Vector3d point_i;     // IMU 机体系
  Eigen::Vector3d point_w;     // 世界系
  Eigen::Matrix3d var_nostate; // 去掉状态协方差后的点方差
  Eigen::Matrix3d body_var;    // 雷达系测量噪声（距离 + 光束角）
  Eigen::Matrix3d var;         // 世界系点协方差，含姿态和位置不确定度
  Eigen::Matrix3d point_crossmat;
  Eigen::Vector3d normal;      // 所在平面法向，视觉建点时写入 VisualMapPoint
  CovariancePoint()
  {
    var_nostate = Eigen::Matrix3d::Zero();
    var = Eigen::Matrix3d::Zero();
    body_var = Eigen::Matrix3d::Zero();
    point_crossmat = Eigen::Matrix3d::Zero();
    point_b = Eigen::Vector3d::Zero();
    point_i = Eigen::Vector3d::Zero();
    point_w = Eigen::Vector3d::Zero();
    normal = Eigen::Vector3d::Zero();
  };
} CovariancePoint;

#endif
