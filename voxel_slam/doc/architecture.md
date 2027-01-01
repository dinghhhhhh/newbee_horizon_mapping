# 架构

## 进程与组件

```mermaid
flowchart TD
  launch[launch / component_container_mt] --> node[VoxelSlamNode]
  node --> engine[VoxelSlamEngine]
  engine --> odom[thdOdometryLocalmapping]
  engine --> loop[thdLoopClosure]
  engine --> gba[thdGlobalmapping]
  engine --> sink[SlamSink]
  node --> sink
  odom --> voxelMap[OctoTree 局部地图]
  loop --> keyframes[scan_poses / keyframes]
  gba --> keyframes
```

`VoxelSlamNode` 在构造时读取参数、创建 `VoxelSlamEngine`，并调用 `start()` 启动三条算法线程。container 或生成的 `voxelslam` 进程负责 `MultiThreadedExecutor` spin。节点析构时调用 `stop()` 并 join 工作线程。

独立进程：

```bash
ros2 run voxel_slam voxelslam --ros-args --params-file <yaml>
```

组件加载：

```bash
ros2 run rclcpp_components component_container_mt
ros2 component load /ComponentManager voxel_slam VoxelSlamNode --node-name voxelslam
```

## 三线程

论文 Fig. 1 把模块分到三条并行线程。当前实现保持这一划分：

| 线程 | 入口 | 职责 |
| --- | --- | --- |
| 里程计 + 局部建图 | `VoxelSlamEngine::thdOdometryLocalmapping` | 同步传感器、初始化、LIO、滑窗 BA、边缘化 |
| 回环 | `VoxelSlamEngine::thdLoopClosure` | 消费边缘化扫描、STD 检索、PGO、地图交接 |
| 全局建图 | `VoxelSlamEngine::thdGlobalmapping` | 在线 keyframe BA；会话结束时做全局 BA |

线程间主要通道：

| 通道 | 生产者 | 消费者 | 保护 |
| --- | --- | --- | --- |
| `SensorSync` | `VoxelSlamNode` 回调 | 里程计线程 `syncPackages` | 内部互斥锁 |
| `buf_lba2loop_` | 局部 BA 边缘化 | 回环线程 | `mtx_loop_` |
| `keyframes_` | 回环线程 | 全局建图线程 | `mtx_keyframe_` |
| `loop_detect_` / `map_loop_` | 回环线程 | 里程计线程 `loopUpdate` | 标志位交接 |
| `gba_handshake_` | 回环结束流程 | 全局建图线程 | 条件变量握手 |

回环成功后，里程计线程看到 `loop_detect_ == 1`，调用 `loopUpdate()`：丢掉旧局部地图，换上 `map_loop_`，并把窗口状态乘上修正量 `dx_`。

## 数据金字塔

论文用三层结构组织点云：

```mermaid
flowchart TD
  scan[原始扫描 10 Hz] -->|连续 win_size 帧边缘化扫描| keyframe[关键帧 Keyframe]
  keyframe -->|窗口 10 步长 5| submap[子图 submap]
  keyframe --> loopDesc[回环描述子与关键帧 BA]
  submap --> globalBa[会话结束时的全局 BA]
```

当前代码对应关系：

- 扫描：`ScanPose`，含位姿、点云、PGO 用的 `v6` 方差。
- 关键帧：回环线程把最近 `win_size_` 帧变到当前关键帧坐标系后降采样，写入 `Keyframe::plptr`。
- 子图：`thdGlobalmapping` 每攒满 10 个关键帧做一次 BA，合成一个 `gba_submaps` 节点；窗口每次弹出 5 帧，因此相邻子图重叠 5 个关键帧。

论文写关键帧生成还要求相对上一关键帧位移 / 转角超过阈值。代码里的跳过条件是：转角 `< 5°` **且** 位移 `< 0.1 m` 时不生成关键帧。这比论文示例的 `0.5 m / 5°` 更松，静止时仍可能因窗口滑动继续产出扫描节点。

## 坐标系

| 名称 | 含义 |
| --- | --- |
| LiDAR 体系 | 原始点云坐标 |
| IMU 体系 | 状态 `R,p,v` 所在机体；外参 `extrinsic_rota` / `extrinsic_tran` 把雷达点变到 IMU |
| 世界系 `camera_init` | 初始化成功后，重力被旋到 Z 轴；发布点云和 TF 都用这个 frame |
| `aft_mapped` | 当前 IMU 位姿，TF 为 `camera_init` → `aft_mapped` |

状态定义与论文式 (1) 一致，代码里是 `ImuState`：

- `R`：IMU 在世界系的姿态
- `p`：位置
- `v`：速度
- `bg` / `ba`：陀螺 / 加计偏置
- `g`：重力向量
- `cov`：15 维协方差，顺序为旋转、位置、速度、`bg`、`ba`

退化复位时，代码把新会话原点放到 `(0, 0, 30)`，避免和新旧地图在空间上重叠。这是实现策略，论文只说“远离当前会话的新原点”。

## 地图种类

系统里同时存在多份体素地图，不要混用：

| 地图 | 变量 | 用途 |
| --- | --- | --- |
| 局部表面地图 | `surf_map_` | 里程计匹配、局部 BA |
| 滑窗工作地图 | `surf_map_slide_` | 当前窗口相关体素的快速索引 |
| 回环重建地图 | `map_loop_` | PGO 后用最近关键帧重建，再交给里程计 |
| STD 体素 | `StdManager` 内部 | 平面提取与描述子，不直接给 LIO 用 |
| GBA 八叉树 | `OctreeGBA` | 关键帧 / 子图 BA 的平面关联 |

论文强调“所有模块共用自适应体素地图”。实现上是 **同一种结构、多份实例**：局部实时地图、回环描述子地图、全局 BA 地图分开维护。

## ROS 接口

| 方向 | 名称 | 类型 / 说明 |
| --- | --- | --- |
| 订阅 | `General.lid_topic`，默认 `/livox/lidar` | `sensor_msgs/msg/PointCloud2` |
| 订阅 | `General.imu_topic`，默认 `/livox/imu` | `sensor_msgs/msg/Imu` |
| 发布 | `/map_scan` | 当前扫描世界系点云 |
| 发布 | `/map_cmap` | 当前局部地图 |
| 发布 | `/map_pmap` | 先前会话地图 |
| 发布 | `/map_init` | 初始化窗口地图 |
| 发布 | `/map_path` | 当前轨迹（PointCloud2） |
| 发布 | `/map_true` | 先前会话轨迹 |
| 发布 | `/map_test` | 调试通道，默认几乎不用 |
| 发布 | `/voxel_slam/odometry` | `nav_msgs/msg/Odometry` |
| 发布 | `/voxel_slam/path` | `nav_msgs/msg/Path` |
| 发布 | `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |
| TF | `camera_init` → `aft_mapped` | 当前估计位姿 |
| 参数 | `finish` | `true` 后结束会话并做最终全局优化 |

点云解析在 `VoxelSlamNode::parseLidar`：

- 必须有 `x/y/z/timestamp`
- `timestamp` 为 `uint32` 时，表示相对帧起点的纳秒
- `timestamp` 为 `float64` 时，表示绝对纳秒，再减去帧头时间
- 相对时间写入 PCL `curvature`，供去畸变使用
- `General.point_filter_num` 抽点，`General.blind` 按距离平方剔除近点

同步策略见 `SensorSync::syncPackages`：先取一帧点云，等 IMU 时间覆盖扫描结束时刻，再抽出该时间窗内的 IMU。IMU 短暂中断时本帧同步失败并继续等待，组件进程保持运行。缺字段、缓冲越界或整理后为空的点云会在节点侧丢弃。
