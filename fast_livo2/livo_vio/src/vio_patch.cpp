/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_vio/vio_manager.h>
// 图像块工具：投影雅可比、取 patch、仿射/单应 warp、NCC 和彩色插值。

// 针孔投影对相机系三维点的雅可比。
void VioManager::computeProjectionJacobian(V3D p, MD(2, 3) & J)
{
  const double x = p[0];
  const double y = p[1];
  const double z_inv = 1. / p[2];
  const double z_inv_2 = z_inv * z_inv;
  J(0, 0) = fx_ * z_inv;
  J(0, 1) = 0.0;
  J(0, 2) = -fx_ * x * z_inv_2;
  J(1, 0) = 0.0;
  J(1, 1) = fy_ * z_inv;
  J(1, 2) = -fy_ * y * z_inv_2;
}

// 在指定金字塔层上，以 pc 为中心双线性插值取出 patch_size_×patch_size_ 图像块。
void VioManager::getImagePatch(cv::Mat img, V2D pc, float *patch_tmp, int level)
{
  const float u_ref = pc[0];
  const float v_ref = pc[1];
  const int scale = (1 << level);
  const int u_ref_i = floorf(pc[0] / scale) * scale;
  const int v_ref_i = floorf(pc[1] / scale) * scale;
  const float subpix_u_ref = (u_ref - u_ref_i) / scale;
  const float subpix_v_ref = (v_ref - v_ref_i) / scale;
  const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
  const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
  const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
  const float w_ref_br = subpix_u_ref * subpix_v_ref;
  for (int x = 0; x < patch_size_; x++)
  {
    uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i - patch_size_half_ * scale + x * scale) * width_ + (u_ref_i - patch_size_half_ * scale);
    for (int y = 0; y < patch_size_; y++, img_ptr += scale)
    {
      patch_tmp[patch_size_total_ * level + x * patch_size_ + y] =
          w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] + w_ref_bl * img_ptr[scale * width_] + w_ref_br * img_ptr[scale * width_ + scale];
    }
  }
}

void VioManager::getWarpMatrixAffineHomography(const vk::AbstractCamera &cam, const V2D &px_ref, const V3D &xyz_ref, const V3D &normal_ref,
                                                  const Sophus::SE3d &T_cur_ref, const int level_ref, Matrix2d & a_cur_ref_)
{
  // 平面诱导 Homography：H = R (n·X I - t n^T)。
  const V3D t = T_cur_ref.inverse().translation();
  const Eigen::Matrix3d H_cur_ref =
      T_cur_ref.rotationMatrix() * (normal_ref.dot(xyz_ref) * Eigen::Matrix3d::Identity() - t * normal_ref.transpose());
  // 用 Homography 把参考块中心及 u、v 方向邻点投到当前帧，差分得到 2×2 仿射 Warp。
  const int k_half_patch_size = 4;
  V3D f_du_ref(cam.cam2world(px_ref + Eigen::Vector2d(k_half_patch_size, 0) * (1 << level_ref)));
  V3D f_dv_ref(cam.cam2world(px_ref + Eigen::Vector2d(0, k_half_patch_size) * (1 << level_ref)));
  //   f_du_ref = f_du_ref/f_du_ref[2];
  //   f_dv_ref = f_dv_ref/f_dv_ref[2];
  const V3D f_cur(H_cur_ref * xyz_ref);
  const V3D f_du_cur = H_cur_ref * f_du_ref;
  const V3D f_dv_cur = H_cur_ref * f_dv_ref;
  V2D px_cur(cam.world2cam(f_cur));
  V2D px_du_cur(cam.world2cam(f_du_cur));
  V2D px_dv_cur(cam.world2cam(f_dv_cur));
  a_cur_ref_.col(0) = (px_du_cur - px_cur) / k_half_patch_size;
  a_cur_ref_.col(1) = (px_dv_cur - px_cur) / k_half_patch_size;
}

void VioManager::getWarpMatrixAffine(const vk::AbstractCamera &cam, const Vector2d &px_ref, const Vector3d &f_ref, const double depth_ref,
                                        const Sophus::SE3d &T_cur_ref, const int level_ref, const int pyramid_level, const int halfpatch_size,
                                        Matrix2d & a_cur_ref_)
{
  // 无法向时，用深度把参考块邻点投到当前帧，得到仿射 Warp。
  const Vector3d xyz_ref(f_ref * depth_ref);
  Vector3d xyz_du_ref(cam.cam2world(px_ref + Vector2d(halfpatch_size, 0) * (1 << level_ref) * (1 << pyramid_level)));
  Vector3d xyz_dv_ref(cam.cam2world(px_ref + Vector2d(0, halfpatch_size) * (1 << level_ref) * (1 << pyramid_level)));
  xyz_du_ref *= xyz_ref[2] / xyz_du_ref[2];
  xyz_dv_ref *= xyz_ref[2] / xyz_dv_ref[2];
  const Vector2d px_cur(cam.world2cam(T_cur_ref * (xyz_ref)));
  const Vector2d px_du(cam.world2cam(T_cur_ref * (xyz_du_ref)));
  const Vector2d px_dv(cam.world2cam(T_cur_ref * (xyz_dv_ref)));
  a_cur_ref_.col(0) = (px_du - px_cur) / halfpatch_size;
  a_cur_ref_.col(1) = (px_dv - px_cur) / halfpatch_size;
}

// 用仿射 Warp 把参考图像块变到当前搜索层，越界像素填 0。
void VioManager::warpAffine(const Matrix2d & a_cur_ref_, const cv::Mat &img_ref, const Vector2d &px_ref, const int level_ref, const int search_level_,
                               const int pyramid_level, const int halfpatch_size, float *patch)
{
  const int patch_size_ = halfpatch_size * 2;
  const Matrix2f A_ref_cur = a_cur_ref_.inverse().cast<float>();
  if (isnan(A_ref_cur(0, 0)))
  {
    printf("Affine warp is NaN, probably camera has no translation\n"); // 仿射矩阵出现 NaN，常见于相机几乎没有平移
    return;
  }

  float *patch_ptr = patch;
  for (int y = 0; y < patch_size_; ++y)
  {
    for (int x = 0; x < patch_size_; ++x) //, ++patch_ptr)
    {
      Vector2f px_patch(x - halfpatch_size, y - halfpatch_size);
      px_patch *= (1 << search_level_);
      px_patch *= (1 << pyramid_level);
      const Vector2f px(A_ref_cur * px_patch + px_ref.cast<float>());
      if (px[0] < 0 || px[1] < 0 || px[0] >= img_ref.cols - 1 || px[1] >= img_ref.rows - 1)
        patch_ptr[patch_size_total_ * pyramid_level + y * patch_size_ + x] = 0;
      else
        patch_ptr[patch_size_total_ * pyramid_level + y * patch_size_ + x] = (float)vk::interpolateMat_8u(img_ref, px[0], px[1]);
    }
  }
}

int VioManager::getBestSearchLevel(const Matrix2d & a_cur_ref_, const int max_level)
{
  // Warp 面积放大超过 3 倍时升一层搜索，直到 max_level。
  int search_level_ = 0;
  double D = a_cur_ref_.determinant();
  while (D > 3.0 && search_level_ < max_level)
  {
    search_level_ += 1;
    D *= 0.25;
  }
  return search_level_;
}

// 参考块与当前块的 NCC。打开 ncc_en 时用来丢掉纹理对不上的点。
double VioManager::calculateNcc(float * ref_patch_, float *cur_patch, int patch_size_)
{
  double sum_ref = std::accumulate(ref_patch_, ref_patch_ + patch_size_, 0.0);
  double mean_ref = sum_ref / patch_size_;

  double sum_cur = std::accumulate(cur_patch, cur_patch + patch_size_, 0.0);
  double mean_curr = sum_cur / patch_size_;

  double numerator = 0, demoniator1 = 0, demoniator2 = 0;
  for (int i = 0; i < patch_size_; i++)
  {
    double n = (ref_patch_[i] - mean_ref) * (cur_patch[i] - mean_curr);
    numerator += n;
    demoniator1 += (ref_patch_[i] - mean_ref) * (ref_patch_[i] - mean_ref);
    demoniator2 += (cur_patch[i] - mean_curr) * (cur_patch[i] - mean_curr);
  }
  return numerator / sqrt(demoniator1 * demoniator2 + 1e-10);
}

// 彩色图上双线性插值，给点云着色用。返回 BGR。
V3F VioManager::getInterpolatedPixel(cv::Mat img, V2D pc)
{
  const float u_ref = pc[0];
  const float v_ref = pc[1];
  const int u_ref_i = floorf(pc[0]);
  const int v_ref_i = floorf(pc[1]);
  const float subpix_u_ref = (u_ref - u_ref_i);
  const float subpix_v_ref = (v_ref - v_ref_i);
  const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
  const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
  const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
  const float w_ref_br = subpix_u_ref * subpix_v_ref;
  uint8_t *img_ptr = (uint8_t *)img.data + ((v_ref_i)*width_ + (u_ref_i)) * 3;
  float B = w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[0 + 3] + w_ref_bl * img_ptr[width_ * 3] + w_ref_br * img_ptr[width_ * 3 + 0 + 3];
  float g = w_ref_tl * img_ptr[1] + w_ref_tr * img_ptr[1 + 3] + w_ref_bl * img_ptr[1 + width_ * 3] + w_ref_br * img_ptr[width_ * 3 + 1 + 3];
  float R = w_ref_tl * img_ptr[2] + w_ref_tr * img_ptr[2 + 3] + w_ref_bl * img_ptr[2 + width_ * 3] + w_ref_br * img_ptr[width_ * 3 + 2 + 3];
  V3F pixel(B, g, R);
  return pixel;
}

