/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_vio/visual_map_point.h>
#include <livo_vio/patch_observation.h>
#include <stdexcept>
#include <vikit/math_utils.h>

VisualMapPoint::VisualMapPoint(const Vector3d &pos)
    : pos_(pos), previous_normal_(Vector3d::Zero()), normal_(Vector3d::Zero()),
      is_converged_(false), is_normal_initialized_(false), has_ref_patch_(false)
{
}

VisualMapPoint::~VisualMapPoint() 
{
  for (auto it = obs_.begin(), ite = obs_.end(); it != ite; ++it)
  {
    delete(*it);
  }
  obs_.clear();
  ref_patch_ = nullptr;
}

void VisualMapPoint::addFrameRef(PatchObservation *ftr)
{
  obs_.push_front(ftr);
}

void VisualMapPoint::deleteFeatureRef(PatchObservation *ftr)
{
  if (ref_patch_ == ftr)
  {
    ref_patch_ = nullptr;
    has_ref_patch_ = false;
  }
  for (auto it = obs_.begin(), ite = obs_.end(); it != ite; ++it)
  {
    if ((*it) == ftr)
    {
      delete((*it));
      obs_.erase(it);
      return;
    }
  }
}

// 选观察方向最接近当前视线的参考块。夹角大于 60°（余弦小于 0.5）则不用。
bool VisualMapPoint::getCloseViewObs(const Vector3d &framepos, PatchObservation *&ftr, const Vector2d &cur_px) const
{
  // TODO: 同时要求视角接近、金字塔层相同。
  if (obs_.size() <= 0) return false;

  Vector3d obs_dir(framepos - pos_);
  obs_dir.normalize();
  auto min_it = obs_.begin();
  double min_cos_angle = 0;
  for (auto it = obs_.begin(), ite = obs_.end(); it != ite; ++it)
  {
    Vector3d dir((*it)->T_f_w.inverse().translation() - pos_);
    dir.normalize();
    double cos_angle = obs_dir.dot(dir);
    if (cos_angle > min_cos_angle)
    {
      min_cos_angle = cos_angle;
      min_it = it;
    }
  }
  ftr = *min_it;

  // Vector2d ftr_px = ftr->px_;
  // double pixel_dist = (cur_px-ftr_px).norm();

  // if(pixel_dist > 200)
  // {
  //   ROS_ERROR("The pixel dist exceeds 200.");
  //   return false;
  // }

  if (min_cos_angle < 0.5) // 视角差超过 60° 的观测不用
  {
    // ROS_ERROR("The obseved angle is larger than 60°.");
    return false;
  }

  return true;
}

// 观测过多时丢掉得分最低的参考块。
void VisualMapPoint::findMinScoreFeature(const Vector3d &framepos, PatchObservation *&ftr) const
{
  auto min_it = obs_.begin();
  float min_score = std::numeric_limits<float>::max();

  for (auto it = obs_.begin(), ite = obs_.end(); it != ite; ++it)
  {
    if ((*it)->score < min_score)
    {
      min_score = (*it)->score;
      min_it = it;
    }
  }
  ftr = *min_it;
}

// 点收敛后只保留参考块，其余观测释放。
void VisualMapPoint::deleteNonRefPatchFeatures()
{
  for (auto it = obs_.begin(); it != obs_.end();)
  {
    if (*it != ref_patch_)
    {
      delete *it;
      it = obs_.erase(it);
    }
    else
    {
      ++it;
    }
  }
}