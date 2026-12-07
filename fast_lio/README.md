# fast_lio

激光-惯性里程计节点。订阅 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu`，输出位姿、路径和局部地图。可执行文件是 `fastlio_mapping`，启动文件是 `launch/mapping.launch.py`。

怎么编译、接 MID-360、播包、改参数，写在仓库根目录的 [README.md](../README.md)。

本包只在 ROS 2 Jazzy 上编译。

## 和另外三个包的关系

仓库根目录是一个 colcon 工作空间。本包是唯一会跑起来的节点，另外三个是它用到的库：

| 包 | 在本节点里干什么 | 说明 |
| --- | --- | --- |
| [ikd_tree](../ikd_tree/README.md) | 局部地图。插入、按盒子删除、k 近邻 | 点类型是 `PointXYZINormal` |
| [ikfom](../ikfom/README.md) | 流形上的迭代卡尔曼滤波，类是 `esekfom::Esekf` | 预测和更新的公式在那边 |
| [manifold_toolkit](../manifold_toolkit/README.md) | `vect`、`SO3`、`S2` 和复合状态 | 本包不直接依赖它，由 `ikfom` 引进来 |

状态和运动模型写在本包的 `src/use_ikfom.hpp`，滤波库只提供 `predict` 和 `update`。

## 一帧怎么走

`LidarMappingNode` 用 100 Hz 定时器取数据，另有 1 Hz 定时器在 `map_enable` 打开时累积地图。世界系是第一帧 IMU 的坐标系，名字是 `camera_init`。点的 `curvature` 是相对帧起点的毫秒，不是几何曲率。

节点只订阅、发布和读参数。估计在 `LidarInertialOdometry` 里：

1. `syncPackages`：IMU 时间盖过本帧雷达结束时刻，才把这一帧交给后面。对不上就返回 `Waiting`，这一拍不发布。
2. 第一次同步到的扫描只记下起始时间，返回 `Skip`。
3. `ImuProcess::process`：前 10 次（`MAX_INI_COUNT`）只做 `imuInit`，不去畸变，点云是空的，这一拍跳过。初始化完成后，对每个 IMU 间隔 `predict`，再把点补偿到帧末的雷达系。
4. 体素降采样。树还是空的、且降采样后多于 5 个点时，用这一帧 `build`，不做匹配。少于 5 个点也跳过。
5. `shareModel` 转到 `matchAndFill`，用 5 个近邻拟合平面，把点到面距离的相反数写入 `h_`。`updateIteratedDynShareModified` 更新状态。
6. `mapIncremental` 把点插进局部地图。雷达离地图盒子某一面小于 `1.5 * det_range` 时，盒子沿该方向平移，滑出去的部分用 `deletePointBoxes` 丢掉。

雷达时间相对第一帧超过 `kInitTime`（0.1 秒）后，`flg_ekf_inited_` 才为真。在那之前，插入时不做“体素里已有更近的点就丢掉”的判断，点会直接进树。`mapping.fov_degree` 会算成半角余弦，当前匹配和滑窗都不用它。

## 目录

```
fast_lio/
  src/lidar_inertial_odometry.hpp  算法接口，不含订阅和发布
  src/lidar_inertial_odometry.cpp  同步、去畸变、匹配、地图更新
  src/lidar_mapping_node.hpp       ROS 节点
  src/lidar_mapping_node.cpp       参数、话题、TF、服务和 main
  src/imu_processing.hpp   IMU 处理接口
  src/imu_processing.cpp   初始化、预测、运动去畸变
  src/pointcloud_preprocess.h    MID-360 点类型和点时间
  src/pointcloud_preprocess.cpp  MID-360 的 PointCloud2 解析
  src/use_ikfom.hpp        状态、输入、过程噪声和 getF、dfDx、dfDw
  src/common_define.h      一帧测量、平面拟合、Pose6D 打包
  src/so3_math.h           旋转矩阵的 exp / log，去畸变用
  msg/Pose6D.msg           一次 IMU 间隔末尾的位姿，去畸变时回放
  config/mid360.yaml       唯一配置，Livox MID-360
  launch/mapping.launch.py     正常启动，可选 RViz2
  launch/gdb_debug.launch.py   用 gdb 启动同一节点
  rviz/fastlio.rviz
```

旋转矩阵的 exp / log 在 `src/so3_math.h`。滤波状态是 `Esekf<StateIkfom, 12, InputIkfom>`。

## 状态

```cpp
esekfom::Esekf<StateIkfom, 12, InputIkfom> kf_;
```

`12` 是过程噪声维数：陀螺噪声、加计噪声、陀螺零偏随机游走、加计零偏随机游走，各 3 维。成员名带下划线，和 `MTK_BUILD_MANIFOLD` 生成的字段一致。

| 成员 | 类型 | 切空间维数 | 误差状态下标 | 含义 |
| --- | --- | --- | --- | --- |
| `pos_` | `vect3` | 3 | 0 | 位置 |
| `rot_` | `SO3` | 3 | 3 | 姿态 |
| `offset_r_l_i_` | `SO3` | 3 | 6 | 雷达相对 IMU 的旋转 |
| `offset_t_l_i_` | `vect3` | 3 | 9 | 雷达相对 IMU 的平移 |
| `vel_` | `vect3` | 3 | 12 | 速度 |
| `bg_` | `vect3` | 3 | 15 | 陀螺零偏 |
| `ba_` | `vect3` | 3 | 18 | 加计零偏 |
| `grav_` | `S2` | 2 | 21 | 重力，模长固定为 9.809 |

切空间一共 23 维。嵌入空间是 24 维，因为重力向量是 3 个数、切空间只有 2 维。所以 `getF` 是 `24×1`，`dfDx` 是 `24×23`，`dfDw` 是 `24×12`。`getF` 的排列：0:3 速度，3:6 去零偏角速度，12:15 是 `R(a - ba) + g`，其余为 0。

`matchAndFill` 用 5 个近邻拟合平面，平面阈值 0.1。第 5 个近邻的平方距离大于 5 时，这个点不用。残差是点到面的有符号距离，测量值取 0，所以写入滤波器的 `h_` 是距离的相反数。还要满足 `1 - 0.9 * |距离| / sqrt(点到雷达的距离) > 0.9`。`h_x_` 只有 12 列，对应位置、姿态、外参旋转、外参平移。关闭外参估计时，外参那 6 列写成 0。所有点共用标量方差 `kLaserPointCov`（0.001）。收敛阈值 23 维都是 0.001。

初始化在 `ImuProcess::imuInit`：重力方向取静止加计的反方向，赋给 `grav_` 时 `S2` 会归一化再乘上模长 9.809。`G_m_s2`（9.81）用来把加速度缩放到米每秒平方。陀螺零偏取均值，外参写入 `offset_r_l_i_`、`offset_t_l_i_`，再用 `changeX` / `changeP` 放进滤波器。初始协方差里外参两块是 `1e-5`，陀螺零偏 `1e-4`，加计零偏 `1e-3`，重力切空间 `1e-5`，位置、姿态、速度保持单位阵。

## 点云

只接受 Livox MID-360 的 `sensor_msgs/PointCloud2`。字段是 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间（纳秒），相对消息头换成毫秒后写入 `curvature`。话题、外参和实机步骤见 [README 第 5 节](../README.md#5-实机)。

## 输出和存图

话题、TF 和 `/map_save` 的行为见 [README 第 6 节](../README.md#6-输出) 和 [第 7 节](../README.md#7-保存点云地图)。参数表在 [第 8 节](../README.md#8-常用参数)。
