/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIVO_CAMERA_FRAME_H_
#define LIVO_CAMERA_FRAME_H_

#include <boost/noncopyable.hpp>
#include <vikit/abstract_camera.h>

class VisualMapPoint;
struct PatchObservation;

typedef list<PatchObservation *> PatchObservations;
typedef vector<cv::Mat> ImgPyr;

// 一帧图像及其相机位姿。T_f_w_ 把世界系点变到相机系。
class CameraFrame : boost::noncopyable
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static int frame_counter_; //!< 已创建帧数，用来分配唯一 id
  int id_;                   //!< 帧的唯一 id
  vk::AbstractCamera *cam_;  //!< 相机模型
  Sophus::SE3d T_f_w_;                //!< 世界系 → 相机系
  Sophus::SE3d T_f_w_prior_;          //!< IMU 预测给出的世界系 → 相机系
  cv::Mat img_;              //!< 本帧灰度图
  PatchObservations fts_;             //!< 本帧上的图像块观测

  CameraFrame(vk::AbstractCamera *cam, const cv::Mat &img);
  ~CameraFrame();

  /// 检查图像尺寸和灰度类型后保存。
  void initFrame(const cv::Mat &img);

  /// 本帧观测数量。
  inline size_t nObs() const { return fts_.size(); }

  /// 世界系点投影到像素。
  inline Vector2d w2c(const Vector3d &xyz_w) const { return cam_->world2cam(T_f_w_ * xyz_w); }

  /// 用 IMU 先验位姿把世界系点投影到像素。
  inline Vector2d w2cPrior(const Vector3d &xyz_w) const { return cam_->world2cam(T_f_w_prior_ * xyz_w); }
  
  /// 像素反投影到相机系单位方向。
  inline Vector3d c2f(const Vector2d &px) const { return cam_->cam2world(px[0], px[1]); }

  /// 像素反投影到相机系单位方向。
  inline Vector3d c2f(const double x, const double y) const { return cam_->cam2world(x, y); }

  /// 世界系点变到相机系。
  inline Vector3d w2f(const Vector3d &xyz_w) const { return T_f_w_ * xyz_w; }

  /// 相机系点变到世界系。
  inline Vector3d f2w(const Vector3d &f) const { return T_f_w_.inverse() * f; }

  /// 相机系方向投影到像素。
  inline Vector2d f2c(const Vector3d &f) const { return cam_->world2cam(f); }

  /// 相机光心在世界系下的位置。
  inline Vector3d pos() const { return T_f_w_.inverse().translation(); }
};

typedef std::unique_ptr<CameraFrame> CameraFramePtr;

/// CameraFrame 的辅助函数。
namespace camera_frame_utils
{

/// 按一半分辨率逐层下采样，得到图像金字塔。
void create_img_pyramid(const cv::Mat &img_level_0, int n_levels, ImgPyr &pyr);

} // namespace camera_frame_utils

#endif // LIVO_CAMERA_FRAME_H_
