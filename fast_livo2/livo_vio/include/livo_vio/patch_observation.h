/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIVO_PATCH_OBSERVATION_H_
#define LIVO_PATCH_OBSERVATION_H_

#include <livo_vio/visual_map_point.h>

// 某个视觉地图点在一帧图像上的观测：像素坐标、图像块、拍摄时的位姿和曝光倒数。
struct PatchObservation
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  enum PatchType
  {
    CORNER,
    EDGELET
  };
  int id;
  PatchType type;     //!< 角点或边缘
  cv::Mat img;          //!< 拍摄该块时的图像
  Vector2d px;          //!< 金字塔第 0 层上的像素坐标
  Vector3d f;           //!< 该像素的单位视线方向
  int level;            //!< 提取该块时的金字塔层
  VisualMapPoint *point;   //!< 对应的视觉地图点
  Vector2d grad;        //!< 边缘的主梯度方向，已归一化
  Sophus::SE3d T_f_w;            //!< 拍摄该块时的世界系 → 相机系
  float *patch;         //!< 图像块灰度
  float score;          //!< 图像块得分
  float mean;           //!< 图像块平均灰度，归一化时用
  double inv_expo_time; //!< 拍摄该块时的曝光倒数
  
  PatchObservation(VisualMapPoint *_point, float *_patch, const Vector2d &_px, const Vector3d &_f, const Sophus::SE3d &_T_f_w, int _level)
      : type(CORNER), px(_px), f(_f), T_f_w(_T_f_w), mean(0), score(0), level(_level), patch(_patch), point(_point)
  {
  }

  inline Vector3d pos() const { return T_f_w.inverse().translation(); }
  
  ~PatchObservation()
  {
    // ROS_WARN("The feature %d has been destructed.", id_);
    delete[] patch;
  }
};

#endif // LIVO_PATCH_OBSERVATION_H_
