/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <boost/bind.hpp>
#include <livo_vio/patch_observation.h>
#include <livo_vio/camera_frame.h>
#include <livo_vio/visual_map_point.h>
#include <stdexcept>
#include <vikit/math_utils.h>
#include <vikit/performance_monitor.h>
#include <vikit/vision.h>

int CameraFrame::frame_counter_ = 0;

CameraFrame::CameraFrame(vk::AbstractCamera *cam, const cv::Mat &img)
    : id_(frame_counter_++), 
      cam_(cam)
{
  initFrame(img);
}

CameraFrame::~CameraFrame()
{
  std::for_each(fts_.begin(), fts_.end(), [&](PatchObservation *i) { delete i; });
}

// 图像必须是与相机模型同尺寸的灰度图。彩色图在 processFrame 里先转灰。
void CameraFrame::initFrame(const cv::Mat &img)
{
  if (img.empty()) { throw std::runtime_error("CameraFrame: provided image is empty"); }

  if (img.cols != cam_->width() || img.rows != cam_->height())
  {
    throw std::runtime_error("CameraFrame: provided image has not the same size as the camera model");
  }

  if (img.type() != CV_8UC1) { throw std::runtime_error("CameraFrame: provided image is not grayscale"); }

  img_ = img;
}

// CameraFrame 的辅助函数。
namespace camera_frame_utils
{

void create_img_pyramid(const cv::Mat &img_level_0, int n_levels, ImgPyr &pyr)
{
  pyr.resize(n_levels);
  pyr[0] = img_level_0;
  for (int i = 1; i < n_levels; ++i)
  {
    pyr[i] = cv::Mat(pyr[i - 1].rows / 2, pyr[i - 1].cols / 2, CV_8U);
    vk::halfSample(pyr[i - 1], pyr[i]);
  }
}

} // namespace camera_frame_utils
