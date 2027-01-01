# 开发指南

## 源码地图

```text
src/node/                      ROS 2 component，实现 SlamSink；ros2.hpp 仅节点使用
src/engine/                    VoxelSlamEngine 声明、构造、生命周期与 GBA 握手
src/common/imu_sample.hpp      算法侧 IMU 样本
src/common/slam_params.hpp     体素 / IMU / GBA 运行参数
src/common/slam_runtime.hpp    把时钟、退出、发布转发到 SlamSink
src/mapping/motion_initializer.* MotionInitializer
src/loop/loop_utilities.*      回环后地图切换、关键帧回载
src/mapping/local_map_threads.cpp
src/odometry/                  SensorSync、EKF、预积分、LIO、里程计线程
src/mapping/                   八叉树、局部 BA、运动初始化
src/loop/                      STD 描述子、回环线程、PGO、ICP
src/global/                    GBA / HBA
src/io/                        SlamSink、点云解析、会话目录、VisualPublisher、MapArchive
```

算法文件不应再引入 `rclcpp`。新的 ROS 接口加到 `VoxelSlamNode`，通过 `VoxelSlamConfig`、`SlamParams` 或 `SlamSink` 交给算法。

## 关键类型

| 类型 | 文件 | 说明 |
| --- | --- | --- |
| `ImuSample` | `common/imu_sample.hpp` | `t, acc, gyr` |
| `ImuState` | `common/imu_state.hpp` | 15 维状态 + 重力 + 协方差 |
| `PointVar` | `odometry/point_with_variance.hpp` | 点坐标 + 协方差 |
| `PointCluster` | `common/point_cluster.hpp` | BALM2 点簇 |
| `OctoTree` | `mapping/octree.hpp` | 局部自适应体素 |
| `LidarFactor` | `odometry/lidar_factor.hpp` | 平面 BA 因子集合 |
| `ScanPose` | `loop/scan_pose.hpp` | 回环用扫描节点 |
| `Keyframe` | `mapping/octree.hpp` | 回环 / GBA 关键帧 |
| `StdManager` | `loop/std_manager.hpp` | 描述子库 |
| `VoxelSlamConfig` | `engine/voxel_slam_engine.hpp` | 节点填好的全部算法参数 |
| `SlamParams` | `common/slam_params.hpp` | 注入到地图 / BA / 预积分的运行参数 |

## 线程与锁

开发时默认这些函数跑在不同线程：

- `VoxelSlamEngine::thdOdometryLocalmapping`
- `VoxelSlamEngine::thdLoopClosure`
- `VoxelSlamEngine::thdGlobalmapping`
- ROS 回调：`onImu` / `onCloud` / `onFinishTimer`

必须遵守：

- 传感器缓冲只通过 `VoxelSlamEngine::pushImu` / `pushLidar` / `SensorSync::syncPackages` 访问
- `SensorSync` 内部队列上限约为 2 s：点云 20 帧，IMU 400 条；超限丢最旧数据
- `buf_lba2loop_` 的修改和判空都必须在 `mtx_loop_` 下
- `keyframes_` / `multimap_keyframes_` 的写入和全局线程读取必须在 `mtx_keyframe_` 下
- 不要在回环线程直接改 `surf_map_`；通过 `map_loop_` + `loop_detect_` 交接
- `is_finish_`、`loop_detect_`、`reset_flag_`、`g_update_` 是原子量
- 线程空闲等待使用 `idleWaitMs`，不要调用 POSIX `sleep` 传小数

`slamOk()` 在 SlamSink 仍可用且 ROS 仍运行时为真。组件卸载时 `VoxelSlamEngine::stop()` 会清 `running_` 并中止 GBA 握手，再 join 线程。`finish=true` 只置 `is_finish_`，由回环线程在队列排空后做最终优化。

## 新增参数

1. 在 `VoxelSlamConfig` 加字段
2. 在 `VoxelSlamNode::loadConfig` 读取
3. 在 `VoxelSlamEngine` 构造或对应线程使用
4. 写入 `config/mid360.yaml`
5. 更新 [parameters.md](parameters.md) 和包 README

不要在算法线程里重新 `getParam`。当前只有 `finish` 允许运行中刷新。

## 替换雷达或描述子

当前点云解析绑定 Mid360 `timestamp` 布局。换雷达时至少要改：

- `VoxelSlamNode::parseLidar`
- 盲区、外参、降采样
- STD 参数 `btc_config.cpp`
- 必要时 `scale_gravity_` 的 IMU 单位判断

回环描述子与局部地图是两套体素。改 `Odometry.voxel_size` 不会自动改 `config_setting.voxel_size_`。

## 调试入口

常用观察点：

| 现象 | 先看 |
| --- | --- |
| 没有轨迹 | 是否卡在 IMU 初始化或 `syncPackages` |
| `/map_init` 反复出现 | 初始化失败，查重力和退化特征值 |
| 轨迹跳变 | 回环 `dx_` 或外参 |
| CPU 占满 | `thread_num`、降采样、是否每帧都在 recut |
| 内存涨 | 局部地图回收、关键帧点云、历史会话是否重复加载 |

`VisualPublisher` 和 `/map_test` 可用于临时可视化。`icpCheck` 仍保留，但默认注释掉。

## 优化方向

按收益 / 风险排序：

1. **输入质量**：时间戳、外参、IMU 单位，通常比改优化器更有效。
2. **降采样与体素**：`down_size`、`voxel_size` 决定实时性。
3. **并行**：`LocalBA.thread_num` 和 GBA 内部线程；注意八叉树节点锁。
4. **回环频率**：关键帧过密会让 STD 和 ICP 抢占 CPU。
5. **全局 BA**：`total_max_iter` 只影响结束阶段，不影响在线跟踪。
6. **内存**：历史关键帧、多会话地图、`pcl_path_` 会随时间增长。

论文提到的后续方向仍然成立：视觉融合、全局建图 GPU 并行。体素结构本身适合并行，但当前实现的并行主要在 BA Hessian 累加和 recut。

## 修改算法时的回归检查

至少覆盖：

1. 静止启动能否初始化
2. 缓慢运动后 `/map_path` 是否连续
3. 窗口满后 `/map_cmap` 是否更新
4. `finish=true` 后进程是否还能响应，最终地图是否发布
5. 人为制造退化后是否复位而不是直接崩溃
6. 若改了保存格式，旧 `previous_map` 是否还能加载

## 代码风格

本包源码遵循仓库的拷贝代码规范：文件名 `snake_case`，类型 `PascalCase`，函数 `camelCase`，成员 `snake_case_`。新增注释用简体中文，保留 ROS / IMU / BA 等专业词。
