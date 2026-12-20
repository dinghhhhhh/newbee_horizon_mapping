# livo_vio

稀疏直接法视觉前端。不提取描述子，用图像块光度误差约束位姿和曝光倒数。

工程总说明见 [../README.md](../README.md)。光度更新见 [../doc/algorithm.md](../doc/algorithm.md)。

## 职责

`LivMappingNode::handleVio` 在 LIO 之后调用 `VioManager::processFrame`。输入是当前图像、上一拍 LIO 留下的世界系点 `pv_list_`，以及体素平面地图。

激光提供深度和法向。视觉地图点挂在 0.5 m 体素里。`VioManager` 持有指向节点 `state_` 和 `state_propagat_` 的指针，更新直接改同一份 `FilterState`。

## 文件

| 文件 | 内容 |
| --- | --- |
| `include/livo_vio/vio_manager.h` | `VioManager`、`TrackedPatchSet`、`PatchWarp`、`VisualVoxel` |
| `include/livo_vio/camera_frame.h` | 一帧灰度图和 `T_f_w_`（世界 → 相机） |
| `include/livo_vio/visual_map_point.h` | 视觉地图点及其观测 |
| `include/livo_vio/patch_observation.h` | 某点在某帧上的图像块、像素和拍摄位姿 |
| `src/vio_manager.cpp` | 取点、建点、更新观测、参考块、`processFrame` |
| `src/vio_patch.cpp` | 投影雅可比、取 patch、仿射 / Homography Warp、NCC、彩色插值 |
| `src/vio_photometric_update.cpp` | 正向 / 反向组合光度迭代 |
| `src/vio_debug.cpp` | 跟踪点着色、参考块投影对比、COLMAP 文本 |
| `src/camera_frame.cpp` | 帧初始化、图像金字塔 |
| `src/visual_map_point.cpp` | 参考块选择与释放 |

## 一帧流程

`processFrame`：

1. 按相机 `scale` 缩放图像，彩色转灰，构造 `CameraFrame`
2. 用当前 IMU 位姿和外参刷新 `T_f_w_`
3. `retrieveFromVisualSparseMap`：激光点投影出深度图，从视觉地图取视野内的点。每个图像格子只留最近的一个。patch 邻域深度跳变超过 0.5 m 的点丢掉
4. `computeJacobianAndUpdateEkf`：由粗到细做光度迭代
5. `generateVisualMapPoints`：空格子里从当前激光点（及可选光线投射补点）选 Shi-Tomasi 响应最大的，建成视觉地图点
6. `updateVisualMapPoints`：位姿或像素位移够大时追加观测
7. `updateReferencePatch`：用法向刷新，选 NCC 与视角余弦之和最大的参考块

## 图像块与 Warp

默认 `patch_size = 8`，金字塔 `patch_pyrimid_level = 4`。

- `normal_en` 打开：用平面诱导 Homography 算 2×2 仿射 Warp
- 关闭：用深度把参考块邻点投到当前帧

`getBestSearchLevel`：Warp 面积放大超过 3 倍时升一层搜索。`warpAffine` 把参考块变到当前搜索层，越界填 0。

参考块选择要求观察方向夹角不超过 60°（余弦不小于 0.5）。

## 光度更新

残差：

```text
z = τ_cur I_cur - τ_ref I_ref
```

`τ` 是曝光倒数。打开 `vio.exposure_estimate_en` 时，雅可比多一列 `∂z/∂τ = I_cur`。

- 默认正向组合 `updateState`：每轮在当前图像上取块、算图像梯度
- `vio.inverse_composition_en` 打开：`updateStateInverse`，参考块雅可比只算一次并缓存

由粗到细遍历金字塔。误差不再下降则回退到上一状态。结束后协方差写成 `(I - G) P`，与 LIO 相同。

## 外参

- `setImuToLidarExtrinsic`：输入是雷达在 IMU 系下的位姿（yaml 的 `extrinsic_R` / `extrinsic_T`），内部存成 IMU → 雷达
- `setLidarToCameraExtrinsic`：`p_c = Rcl p_l + Pcl`
- 初始化时合成 IMU → 相机：`R_ci = R_cl R_li`，`p_ci = R_cl p_li + p_cl`

相机模型由 `fast_livo` 的 `camera_loader` 从节点参数构造，当前配置用 Pinhole。

## 相关参数

| 参数 | 含义 |
| --- | --- |
| `vio.patch_size` | 图像块边长 |
| `vio.patch_pyrimid_level` | 金字塔层数 |
| `vio.img_point_cov` | 光度测量方差 |
| `vio.normal_en` | 是否用法向做 Homography Warp |
| `vio.inverse_composition_en` | 是否反向组合 |
| `vio.exposure_estimate_en` | 是否估计曝光倒数 |
| `vio.raycast_en` | 是否沿视线从激光地图补点 |

完整表见 [../doc/parameters.md](../doc/parameters.md)。

## 依赖

`livo_common`、`livo_voxel_map`、`vikit_common`、PCL、OpenCV、Sophus、Boost。
