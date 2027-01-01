# 算法

本文按论文章节组织，但公式和阈值以当前源码为准。

## 1. 状态与符号

第 `i` 帧扫描结束时刻的状态：

```text
x_i = [ R_i, p_i, v_i, bg_i, ba_i ]
```

重力 `g` 在初始化阶段与状态一起优化；初始化完成后通常固定，跨会话首次回环后代码允许再优化一次。

世界点：

```text
p_w = R * (R_LI * p_L + t_LI) + p
```

`R_LI, t_LI` 来自 `General.extrinsic_rota` / `General.extrinsic_tran`。

## 2. 自适应体素地图

空间先被切成边长 `Odometry.voxel_size` 的根体素，用 `VoxelLoc` 哈希索引。每个根体素是一棵最多 `LocalBA.max_layer` 层的八叉树。叶节点保存：

- 窗口内各帧点与 `PointCluster`
- 已边缘化的固定点簇 `pcr_fix_`
- 平面参数：中心、法向、协方差

平面判定 `OctoTree::planeJudge`：

```text
λ_min < min_eigen_value
且
λ_min / λ_max < plane_eigen_value_thre[layer]
```

YAML 里的 `plane_eigen_value_thre` 会在启动时取倒数。Mid360 配置写成 `[4, 4, 4, 4]`，实际阈值是 `0.25`。点数不足 `min_point`（代码固定 5）时不会当成稳定平面。

非平面且未到最大层，就八叉分裂。这就是论文说的 adaptive：大平面留在粗层，细节落到细层。

`PointCluster` 保存点数、坐标和、二阶矩。BA 不再枚举原始点，这是 BALM2 能实时的关键。

## 3. 点不确定性

`calcBodyVar` 按测距相对误差 `Odometry.dept_err` 和光束角 `Odometry.beam_err` 给每个点一个 3×3 协方差，再经外参变到 IMU 系。里程计匹配时，还会把位姿协方差投影到世界系，得到点到平面距离的 `sigma_d`。

## 4. IMU 传播与去畸变

`ImuEkf` 做两件事：

1. 用相邻 IMU 中值积分，把状态从上一扫描末端推到当前扫描末端，并更新协方差。
2. 记录扫描时段内的 IMU 位姿，按点的相对时间把点补偿到帧尾。

初始化完成前，`ImuEkf::process` 只累计 IMU 均值。若平均加速度模长 `< 2` 且 IMU 话题是 `/livox/imu`，会把 `scale_gravity_` 设为 `9.8`，兼容以 g 为单位的加速度。

`Odometry.point_notime = 1` 时跳过去畸变，只做外参变换。Mid360 正常数据应保持 `0`。

## 5. 里程计：scan-to-map IEKF

`lioStateEstimation` 是迭代误差状态卡尔曼滤波，最多 4 次：

1. 把点变到世界系，在 `surf_map_` 里找最大概率平面。
2. 残差为点到平面距离 `n · (p_w - c)`。
3. 观测只直接约束 6 维位姿，但通过协方差更新整个 15 维状态。
4. 旋转增量 `< 0.01°` 且平移增量 `< 0.015 cm` 量级时认为收敛。

匹配成功后，用法向矩阵

```text
N = Σ n_i n_i^T
```

的最小特征值判断几何是否退化。代码阈值是 `evalue[0] < 14` 则本帧失败。连续失败次数超过 `Odometry.degrade_bound` 后，系统复位并开新会话。

初始化阶段地图还是点云 KD-tree，走 `lioStateEstimationKdtree`：每个点找 5 近邻拟合平面，再做同样的 IEKF。地图点数超过 100 后才开始真正匹配。

## 6. LiDAR-inertial BA

局部建图和初始化共用滑窗 BA。代价由两部分组成：

```text
min  1/2 Σ || r_{i,i+1}^{IMU} ||^2_{Σ^{-1}}  +  Σ λ_min(voxel_j)
```

- IMU 项：相邻窗口帧之间的预积分残差，形式跟随 Forster 预积分。
- LiDAR 项：每个平面体素合并点簇后，协方差最小特征值。平面参数被解析消去，优化变量只剩各帧状态；初始化时还包含重力。

求解器是阻尼迭代，接近 LM：

| 优化器 | 使用场景 |
| --- | --- |
| `LiBaOptimizerGravity` | 初始化；以及跨会话回环后的一次重力再估计 |
| `LiBaOptimizer` | 正常局部建图，重力固定 |
| 纯雷达 `LidarBaOptimizer` | 全局建图的 keyframe / submap BA，不含 IMU |

`LocalBA.imu_coef` 调节 IMU 因子相对 LiDAR 因子的权重。`LocalBA.thread_num` 控制体素残差的并行累加。

## 7. 初始化策略

初始化不是“静止 1 秒取平均重力”那么简单。当前实现分两段：

**粗估计**

- IMU 传播 + 去畸变
- KD-tree 点到平面 LIO，得到窗口内粗轨迹
- 保存原始点云和对应 IMU，供后面反复去畸变

**由粗到精的 BA**

```mermaid
flowchart TD
  coarse[粗轨迹与原始点云] --> iter[去畸变 切体素 组装平面因子]
  iter --> gbaOpt[LiBaOptimizerGravity]
  gbaOpt --> drop{残差下降小于 5% 且至少 2 轮?}
  drop -->|否| iter
  drop -->|是| align[alignGravity 并收紧平面阈值]
  align --> refine[继续优化]
  refine --> ok{特征值与重力模长合格?}
  ok -->|是| success[初始化成功]
  ok -->|否| fail[清空窗口继续攒下一窗]
```

最多 10 轮：

1. 前几轮放宽平面阈值：`min_eigen_value = 0.02`，特征值比阈值按 `1/4`。
2. 用当前状态重新去畸变、切体素、组装平面因子。
3. `LiBaOptimizerGravity` 联合优化状态和重力。
4. 相对残差下降小于 5% 且至少 2 轮后，做重力对齐，并把平面阈值收紧到正式值，再继续优化。
5. 收紧后再收敛，才进入成功判定。

成功条件：

- 平面法向矩阵最小特征值 `>= 15`，否则视为退化
- 优化后重力模长落在 `[9.6, 10.0]`

失败则清空窗口和地图，继续攒下一窗。论文同样用“收敛轮数、重力模长、三方向平面约束”三条标准。

重力对齐 `alignGravity` 把估计重力旋到世界 Z 轴，并同步旋转窗口内所有位姿、速度。若重力已经平行于 Z 轴，只把重力向量写到对应轴上，不再构造旋转。

## 8. 局部建图策略

窗口未满时只做 LIO。窗口满后：

1. 把当前帧切入体素地图。
2. `multiRecut` 对相关体素做平面判定和再分裂，生成 `LidarFactor`。
3. 滑窗 LiDAR-inertial BA 修正窗口内全部状态。
4. 用 BA Hessian 的对角块生成该帧 PGO 方差 `v6`。
5. 最老帧边缘化：窗口点并入固定点簇，扫描送入回环队列。
6. 窗口向前滑动 `mgsize = 1`。

局部地图只保留近期观测。里程计线程在空闲时删除“当前行程落后超过 700”的体素，对应论文局部地图半径 `L_m` 的工程近似。论文写 `L_m = 1000 m`，代码用行程差而不是欧氏半径。

为了长期关联，`keyframeLoading` 在当前位置 10 m 内找历史关键帧，每次最多加载一帧进局部地图，作为固定约束。已加载的关键帧 `exist` 置 0，避免重复加入。

## 9. 退化与复位

单帧退化不会立刻复位，因为短时间内 IMU 预测还可用。策略是：

- LIO 失败：`degrade_cnt++`
- LIO 成功：`degrade_cnt` 向 0 回退
- `degrade_cnt > degrade_bound`：保存当前会话扫描，清空局部地图，重置 IMU 初始化后重新冷启动

复位后回环线程看到 `reset_flag_`，会新建 STD 库和新会话名，旧会话留在 `multimap_*` 里，供后续跨会话回环。

## 10. 回环与全局优化

回环和 GBA 的算法细节见 [loop_global.md](loop_global.md)。这里只强调它们和前端的关系：

- 前端给回环的是边缘化后的扫描，不是每一帧原始点云。
- 回环修正的是位姿图；局部地图要等 `loopUpdate` 重建后，里程计才真正用上新地图。
- 全局 BA 不直接改在线局部地图；它在会话结束时通过 top-down PGO 回写扫描位姿。

## 11. 为什么这套组合有效

- 体素平面地图让 scan-to-map 不必每帧重建 KD-tree。
- PointCluster 让多帧 BA 的复杂度跟平面数走，不跟原始点数走。
- 滑窗 BA 用中期约束修正 LIO 漂移。
- STD / BTC 描述子提供跨视角地点识别。
- 分层 GBA 把全局问题拆成关键帧窗口和子图窗口，避免直接优化全部扫描。
