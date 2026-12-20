# livo_voxel_map

体素平面地图，以及 LIO 的点到面迭代卡尔曼更新。

工程总说明见 [../README.md](../README.md)。匹配和更新公式见 [../doc/algorithm.md](../doc/algorithm.md)。

## 职责

`LivMappingNode::handleLio` 调用本包：

1. 首帧 `buildVoxelMap`
2. 每帧 `stateEstimation`：匹配平面，迭代更新姿态和位置
3. 用更新后的位姿刷新点协方差，`updateVoxelMap` 写入地图
4. 可选 `mapSliding` 丢掉远处根体素
5. 可选 `pubVoxelMap` 把平面发到 `/planes`

视觉前端 `livo_vio` 也读取这里的 `VoxelOctoTree` 和 `VoxelIndex`，用激光平面给视觉点提供法向。

## 文件

| 文件 | 内容 |
| --- | --- |
| `include/livo_voxel_map/voxel_map.h` | `VoxelMapConfig`、`PointToPlane`、`VoxelPlane`、`VoxelOctoTree`、`VoxelMapManager` |
| `src/voxel_octree.cpp` | 点协方差、配置读取、平面拟合、切分、插入、查找 |
| `src/voxel_map.cpp` | 建图、残差、迭代更新、地图滑动 |
| `src/voxel_map_viz.cpp` | 平面可视化、按体素着色 |

`voxel_plane_id_` 在头文件里是 `extern`，定义在 `voxel_octree.cpp`，避免多个 `.cpp` 重复定义。

## 地图结构

根体素边长是 `lio.voxel_size`（默认 0.5 m），用世界坐标哈希进 `unordered_map<VoxelIndex, VoxelOctoTree*>`。

每个节点：

- 点数超过该层 `layer_init_num` 后，对点做 PCA
- 最小特征值低于 `lio.min_eigen_value` 则判为平面，停在叶子
- 否则且未到 `lio.max_layer` 时八分
- 平面点数超过 `lio.max_points_num` 后停止继续写入

平面法向取最小特征值对应方向。`plane_var` 是平面参数 `[n, q]` 的协方差，由各点协方差按特征分解的雅可比传播得到。`radius = sqrt(最大特征值)`，匹配时限制点到质心的切向距离。

## 点协方差

`calc_body_cov`：距离噪声沿视线，光束角噪声在垂直于视线的平面上。参数是 `lio.dept_err`（米）和 `lio.beam_err`（度）。

写入地图时，世界系点协方差还加上姿态和位置不确定度。匹配阶段测量方差用：平面不确定度 + 雷达系测量噪声转到世界系后在法向上的投影。

## LIO 更新

`stateEstimation` 只更新姿态和位置，雅可比是 N×6。

每一轮：

1. 用当前位姿把降采样点变到世界系，刷新 `pv_list_`
2. `buildResidualListOmp` 并行找平面。本根体素失败时，按点靠近哪一侧再试相邻根体素
3. 匹配条件：点到面距离小于 `sigma_num` 倍标准差，且切向距离不超过 3 倍平面半径
4. 残差取点到面距离的相反数
5. 迭代误差状态：`K z + (x_prop ⊖ x) - G (x_prop ⊖ x)`
6. 姿态增量小于 0.01° 且平移增量小于 0.015 cm 视为收敛
7. 收敛后或倒数第二轮再匹配一次；再匹配过一次或到最后一轮时，协方差写成 `(I - G) P`

## 地图滑动

`local_map.map_sliding_en` 打开后，机体相对上次滑动位置超过 `sliding_thresh`，就删除 `half_map_size` 以外的根体素。

## 相关参数

| 参数 | 含义 |
| --- | --- |
| `lio.voxel_size` | 根体素边长 |
| `lio.max_layer` | 八叉树层数 |
| `lio.min_eigen_value` | 平面判定阈值 |
| `lio.max_iterations` | 迭代次数 |
| `lio.sigma_num` | 点到面距离门限倍数 |
| `publish.pub_plane_en` | 是否发布平面 |

完整表见 [../doc/parameters.md](../doc/parameters.md)。

## 依赖

`livo_common`、`rclcpp`、`visualization_msgs`、PCL、OpenCV、Eigen。
