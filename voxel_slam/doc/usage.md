# 使用说明

## 环境

- Ubuntu 24.04
- ROS 2 Jazzy
- 依赖：`rclcpp`、`rclcpp_components`、`sensor_msgs`、`geometry_msgs`、`nav_msgs`、`diagnostic_msgs`、`tf2_ros`、`pcl_conversions`、PCL、Eigen、GTSAM（`libgtsam-dev`）

## 编译

```bash
cd <workspace>
colcon build --packages-select voxel_slam
source install/setup.bash
```

本仓库编译重模板较多。若机器内存紧张，限制并行：

```bash
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --packages-select voxel_slam --parallel-workers 1
```

## 启动

默认 launch 会拉起 `component_container_mt`，加载 `VoxelSlamNode`，节点名为 `voxelslam`：

```bash
ros2 launch voxel_slam vxlm_mid360.launch.py
```

关闭 RViz：

```bash
ros2 launch voxel_slam vxlm_mid360.launch.py rviz:=false
```

也可以自己加载组件：

```bash
ros2 run rclcpp_components component_container_mt
ros2 component load /ComponentManager voxel_slam VoxelSlamNode \
  --node-name voxelslam
```

组件加载后的参数需在 load 时传入，或直接用 launch / 独立进程并指定 `--params-file`。

独立进程：

```bash
ros2 run voxel_slam voxelslam --ros-args \
  --params-file $(ros2 pkg prefix voxel_slam)/share/voxel_slam/config/mid360.yaml
```

无论哪种方式，节点名都应为 `voxelslam`，否则 YAML 根键不匹配。

## 输入要求

### 点云

只接受 `sensor_msgs/msg/PointCloud2`，并且必须包含：

- `x`, `y`, `z`
- `timestamp`

`timestamp` 支持两种布局：

| 类型 | 含义 |
| --- | --- |
| `uint32` | 相对本帧起点的纳秒 |
| `float64` | 绝对纳秒 |

`intensity` 可选。没有 `timestamp`、缓冲长度不够或整理后没有有效点时，该帧会被丢弃，节点打警告日志。

### IMU

`sensor_msgs/msg/Imu`。系统用角速度和线加速度，不用姿态角。加速度若以 g 为单位，代码在话题为 `/livox/imu` 且均值模长小于 2 时会乘 9.8。

### 时间同步

LiDAR 与 IMU 时间基必须一致。扫描结束前必须已经收到覆盖该时刻的 IMU，否则该帧会一直等。IMU 短暂中断时同步失败并等待后续 IMU，不会退出进程。

## 输出

RViz 可直接看：

- `/map_scan`：当前帧
- `/map_cmap`：当前局部地图
- `/map_path`：当前轨迹（PointCloud2）
- `/voxel_slam/odometry`：`nav_msgs/Odometry`
- `/voxel_slam/path`：`nav_msgs/Path`
- `/diagnostics`：运行状态
- TF `camera_init` → `aft_mapped`

初始化阶段还会发 `/map_init`。加载历史地图或回环后，会发 `/map_pmap`、`/map_true`。

## 结束建图

```bash
ros2 param set /voxelslam finish true
```

等待终端出现全局优化日志后再停进程。若 `is_save_map = 1`，此时才会写完整位姿和回环边。直接卸载组件或结束进程时，`stop()` 只让算法线程退出，不会再启动最终 GBA。

## 保存与多会话

第一次建图：

```yaml
General:
  save_path: "/data/voxel_maps/"
  bagname: "site_a"
  previous_map: ""
  is_save_map: 1
```

第二次接着建：

```yaml
General:
  save_path: "/data/voxel_maps/"
  bagname: "site_b"
  previous_map: "site_a:0.45"
  is_save_map: 1
```

`previous_map` 里的分数会覆盖该历史会话的 STD 门限。加载成功时终端会打印 `Reading ...` 和 `All the maps are loaded`。

## 推荐操作顺序

```mermaid
flowchart TD
  checkTopic[确认点云与 IMU 有数据] --> editYaml[修改 save_path 与外参]
  editYaml --> launch[启动 launch]
  launch --> initMove[初始化阶段走有结构的路径]
  initMove --> mapping[正常扫图]
  mapping --> finish[finish = true]
  finish --> keep{需要复用会话?}
  keep -->|是| keepFiles[保留会话目录与 edge.txt]
  keep -->|否| stopNode[停止节点]
  keepFiles --> stopNode
```

1. 确认 Mid360 点云和 IMU 话题有数据
2. 修改 `mid360.yaml` 的 `save_path`、外参。默认 `save_path` 为空，打开 `is_save_map` 前必须写成可写目录
3. 启动 launch
4. 初始化阶段走一小段有结构的路径
5. 正常扫图
6. `finish=true`
7. 需要复用时保留会话目录和 `edge.txt`

## 坐标系使用

下游如果订阅 TF，应使用：

- 固定系：`camera_init`
- 机体：`aft_mapped`

不要假设世界系 Z 在 IMU 初始化刚结束时就已经对齐。重力对齐发生在运动初始化成功之后。
