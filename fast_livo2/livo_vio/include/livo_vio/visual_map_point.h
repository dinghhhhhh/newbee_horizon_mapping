/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIVO_VISUAL_MAP_POINT_H_
#define LIVO_VISUAL_MAP_POINT_H_

#include <boost/noncopyable.hpp>
#include <livo_common/covariance_point.h>
#include <livo_vio/camera_frame.h>

class PatchObservation;

// 视觉地图点。三维坐标来自激光点或平面中心，法向来自体素平面，观测是若干参考图像块。
class VisualMapPoint : boost::noncopyable
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Vector3d pos_;                //!< 世界系三维坐标
  Vector3d normal_;             //!< 所在平面法向
  Matrix3d normal_information_; //!< 法向估计的信息矩阵
  Vector3d previous_normal_;    //!< 上一次更新的法向
  list<PatchObservation *> obs_;         //!< 观察到该点的参考图像块
  Eigen::Matrix3d covariance_;  //!< 点的协方差
  bool is_converged_;           //!< 观测足够、视为收敛
  bool is_normal_initialized_;  //!< 法向是否已初始化
  bool has_ref_patch_;          //!< 是否已有参考图像块
  PatchObservation *ref_patch_;           //!< 当前参考图像块

  VisualMapPoint(const Vector3d &pos);
  ~VisualMapPoint();
  void findMinScoreFeature(const Vector3d &framepos, PatchObservation *&ftr) const;
  void deleteNonRefPatchFeatures();
  void deleteFeatureRef(PatchObservation *ftr);
  void addFrameRef(PatchObservation *ftr);
  bool getCloseViewObs(const Vector3d &pos, PatchObservation *&obs, const Vector2d &cur_px) const;
};

#endif // LIVO_VISUAL_MAP_POINT_H_
