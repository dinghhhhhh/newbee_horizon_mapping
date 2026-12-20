/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef VIO_MANAGER_H_
#define VIO_MANAGER_H_

#include <livo_voxel_map/voxel_map.h>
#include <livo_vio/patch_observation.h>
#include <opencv2/imgproc/imgproc_c.h>
#include <pcl/filters/voxel_grid.h>
#include <set>
#include <vikit/math_utils.h>
#include <vikit/robust_cost.h>
#include <vikit/vision.h>
#include <vikit/pinhole_camera.h>

// 当前帧从视觉地图里取回、并通过光度检验的点。warp_patch 是参考帧 patch 经仿射变换后的灰度。
struct TrackedPatchSet
{
  vector<float> propa_errors;          // 传播位姿下的光度误差，画图时和优化后误差比较
  vector<float> errors;
  vector<vector<float>> warp_patch;
  vector<int> search_levels;
  vector<VisualMapPoint *> voxel_points;
  vector<double> inv_expo_list;        // 参考 patch 拍摄时的曝光倒数
  vector<CovariancePoint> add_from_voxel_map; // 光线投射从激光平面地图补来的候选点

  TrackedPatchSet()
  {
    propa_errors.reserve(SIZE_LARGE);
    errors.reserve(SIZE_LARGE);
    warp_patch.reserve(SIZE_LARGE);
    search_levels.reserve(SIZE_LARGE);
    voxel_points.reserve(SIZE_LARGE);
    inv_expo_list.reserve(SIZE_LARGE);
    add_from_voxel_map.reserve(SIZE_SMALL);
  };

  void reset()
  {
    propa_errors.clear();
    errors.clear();
    warp_patch.clear();
    search_levels.clear();
    voxel_points.clear();
    inv_expo_list.clear();
    add_from_voxel_map.clear();
  }
};

// 缓存的仿射 Warp 和对应搜索层。normal_en 打开时按参考块复用。
class PatchWarp
{
public:
  Matrix2d a_cur_ref_;
  int search_level_;
  PatchWarp(int level, Matrix2d warp_matrix) : search_level_(level), a_cur_ref_(warp_matrix) {}
  ~PatchWarp() {}
};

// 一个 0.5 m 视觉体素里的地图点。
class VisualVoxel
{
public:
  std::vector<VisualMapPoint *> voxel_points_;
  int count_;
  VisualVoxel(int num) : count_(num) {}
  ~VisualVoxel() 
  { 
    for (VisualMapPoint* vp : voxel_points_) 
    {
      if (vp != nullptr) { delete vp; vp = nullptr; }
    }
  }
};

// 直接法视觉前端。不提取描述子，用图像块光度误差约束位姿和曝光倒数。
// 视觉地图点挂在 0.5 m 体素里，深度和法向来自激光平面地图。
class VioManager
{
public:
  int grid_size_;
  vk::AbstractCamera *cam_;
  vk::PinholeCamera *pinhole_cam_;
  FilterState *state_;
  FilterState *state_propagat_;
  M3D r_li_, r_ci_, r_cl_, r_cw_, jdphi_d_r_, jdp_dt_, jdp_d_r_;
  V3D p_li_, p_ci_, p_cl_, p_cw_; // r_cl / p_cl：雷达到相机；r_ci / p_ci：IMU 到相机
  vector<int> grid_num_;
  vector<int> map_index_;
  vector<int> border_flag_;
  vector<int> update_flag_;
  vector<float> map_dist_;
  vector<float> scan_value_;
  vector<float> patch_buffer_;
  bool normal_en_, inverse_composition_en_, exposure_estimate_en_, raycast_en_, has_ref_patch_cache_;
  bool ncc_en_ = false, colmap_output_en_ = false;

  int width_, height_, grid_n_width_, grid_n_height_, length_;
  double image_resize_factor_;
  double fx_, fy_, cx_, cy_;
  int patch_pyrimid_level_, patch_size_, patch_size_total_, patch_size_half_, border_, warp_len_;
  int max_iterations_, total_points_;

  double img_point_cov_, outlier_threshold_, ncc_thre_;
  
  TrackedPatchSet *visual_submap_;
  std::vector<std::vector<V3D>> rays_with_sample_points_;

  double compute_jacobian_time_, update_ekf_time_;
  double ave_total_ = 0;
  // double ave_build_residual_time = 0;
  // double ave_ekf_time = 0;

  int frame_count_ = 0;
  bool plot_flag_;

  Matrix<double, DIM_STATE, DIM_STATE> g_, h_t_h_;
  MatrixXd k_, h_sub_inv_;

  ofstream fout_camera_, fout_colmap_;
  unordered_map<VoxelIndex, VisualVoxel *> feat_map_;
  unordered_map<VoxelIndex, int> sub_feat_map_; 
  unordered_map<int, PatchWarp *> warp_map_;
  vector<VisualMapPoint *> retrieve_voxel_points_;
  vector<CovariancePoint> append_voxel_points_;
  CameraFramePtr new_frame_;
  cv::Mat img_cp_, img_rgb_, img_test_;

  enum CellType
  {
    TYPE_MAP = 1,
    TYPE_POINTCLOUD,
    TYPE_UNKNOWN
  };

  VioManager();
  ~VioManager();
  void updateStateInverse(cv::Mat img, int level);
  void updateState(cv::Mat img, int level);
  void processFrame(cv::Mat &img, vector<CovariancePoint> &pg, const unordered_map<VoxelIndex, VoxelOctoTree *> & feat_map_, double img_time);
  void retrieveFromVisualSparseMap(cv::Mat img, vector<CovariancePoint> &pg, const unordered_map<VoxelIndex, VoxelOctoTree *> &plane_map);
  void generateVisualMapPoints(cv::Mat img, vector<CovariancePoint> &pg);
  void setImuToLidarExtrinsic(const V3D &transl, const M3D &rot);
  void setLidarToCameraExtrinsic(vector<double> &R, vector<double> &P);
  void initializeVio();
  void getImagePatch(cv::Mat img, V2D pc, float *patch_tmp, int level);
  void computeProjectionJacobian(V3D p, MD(2, 3) & J);
  void computeJacobianAndUpdateEkf(cv::Mat img);
  void resetGrid();
  void updateVisualMapPoints(cv::Mat img);
  void getWarpMatrixAffine(const vk::AbstractCamera &cam, const Vector2d &px_ref, const Vector3d &f_ref, const double depth_ref, const Sophus::SE3d &T_cur_ref,
                           const int level_ref, 
                           const int pyramid_level, const int halfpatch_size, Matrix2d & a_cur_ref_);
  void getWarpMatrixAffineHomography(const vk::AbstractCamera &cam, const V2D &px_ref,
                                     const V3D &xyz_ref, const V3D &normal_ref, const Sophus::SE3d &T_cur_ref, const int level_ref, Matrix2d & a_cur_ref_);
  void warpAffine(const Matrix2d & a_cur_ref_, const cv::Mat &img_ref, const Vector2d &px_ref, const int level_ref, const int search_level_,
                  const int pyramid_level, const int halfpatch_size, float *patch);
  void insertPointIntoVoxelMap(VisualMapPoint *pt_new);
  void plotTrackedPoints();
  void updateFrameState(FilterState state);
  void projectPatchFromRefToCur(const unordered_map<VoxelIndex, VoxelOctoTree *> &plane_map);
  void updateReferencePatch(const unordered_map<VoxelIndex, VoxelOctoTree *> &plane_map);
  void precomputeReferencePatches(int level);
  void dumpDataForColmap();
  double calculateNcc(float * ref_patch_, float *cur_patch, int patch_size_);
  int getBestSearchLevel(const Matrix2d & a_cur_ref_, const int max_level);
  V3F getInterpolatedPixel(cv::Mat img, V2D pc);
  
  // void resetRvizDisplay();
  // deque<VisualMapPoint *> map_cur_frame;
  // deque<VisualMapPoint *> sub_map_ray;
  // deque<VisualMapPoint *> sub_map_ray_fov;
  // deque<VisualMapPoint *> visual_sub_map_cur;
  // deque<VisualMapPoint *> visual_converged_point;
  // std::vector<std::vector<V3D>> sample_points;

  // PointCloudXYZI::Ptr pg_down;
  // pcl::VoxelGrid<PointType> downSizeFilter;
};
typedef std::shared_ptr<VioManager> VioManagerPtr;

#endif // VIO_MANAGER_H_