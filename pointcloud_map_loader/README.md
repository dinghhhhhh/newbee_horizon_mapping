# pointcloud_map_loader

点云地图加载与按需分发。把磁盘上的 PCD 变成 `sensor_msgs/PointCloud2`，用 latched 话题发整图，并用 service 按区域或按 ID 取出分块。

本目录由 Autoware `autoware_map_loader` 改编。包名是 `pointcloud_map_loader`，业务 namespace 是 `newbee::map_loader`。版权与许可证保持上游原样。

本包只包含点云地图加载：`PointCloudMapLoaderNode`。

细节见 `docs/`：

| 文档 | 内容 |
| --- | --- |
| [docs/architecture.md](docs/architecture.md) | 整图发布与分块服务怎么拆 |
| [docs/pointcloud_map.md](docs/pointcloud_map.md) | PCD、metadata YAML、分块规则、三种按需加载 |
| [docs/nodes.md](docs/nodes.md) | 参数、话题、服务、launch remap |
| [docs/source.md](docs/source.md) | 目录、类和调用关系 |

## 它做什么

3D 定位需要一张点云地图。场地小时可以一次加载整图；场地大时按车附近区域取分块。`pointcloud_map_loader` 负责读 PCD、建分块索引、对外提供地图，不做 SLAM，也不写 PCD。

节点启动后做这些事：

1. 解析 `pcd_paths_or_directory`，收集 `.pcd` / `.PCD`
2. 按开关发布整图、降采样整图
3. 建立分块 metadata，latched 发布 `PointCloudMapMetaData`
4. 按开关打开 partial / selected 服务；differential 服务始终打开

```mermaid
flowchart LR
  disk["磁盘 PCD"] --> node["PointCloudMapLoaderNode"]
  node --> whole["整图 / 降采样整图"]
  node --> meta["metadata"]
  node --> svc["partial / differential / selected"]
  whole --> client["定位或可视化"]
  meta --> client
  svc --> client
```

`cell_id` 等于该分块 PCD 的绝对路径。启动细节和三种服务的流程图见 [docs/architecture.md](docs/architecture.md)、[docs/pointcloud_map.md](docs/pointcloud_map.md)。

## 依赖

- ROS 2、`rclcpp_components`
- `newbee_cmake`、`newbee_agnocast_wrapper`
- `newbee_map_msgs`（`AreaInfo`、三种 `Get*PointCloudMap`、`PointCloudMapMetaData`）
- PCL、yaml-cpp、fmt

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/newbee_meta
colcon build --packages-select pointcloud_map_loader
source install/setup.bash
```

## 地图文件

单文件地图：

```bash
map/
└── pointcloud_map.pcd
```

`pcd_metadata_path` 指向的文件不存在时，只要最终只解析到 1 个 PCD，节点会用点云自身的 min/max 生成一块 metadata。

多分块地图必须带 metadata：

```bash
map/
├── pointcloud_map/
│   ├── A.pcd
│   ├── B.pcd
│   └── ...
└── pointcloud_map_metadata.yaml
```

```yaml
x_resolution: 20.0
y_resolution: 20.0
A.pcd: [1200, 2500]   # 1200 ≤ x < 1220, 2500 ≤ y < 2520
B.pcd: [1220, 2500]
```

分块约定（原始 README）：

- 用平行于 x、y 轴的直线切开
- 每块边长相等，常用约 20 m × 20 m
- 块与块不重叠
- 坐标与定位使用的 `map` 系一致

YAML 只给出每块的 `[min_x, min_y]`。加载后 `max_x = min_x + x_resolution`，`max_y = min_y + y_resolution`。z 不写入 YAML。

## 启动

参数没有代码内默认值，必须通过 YAML 或命令行给齐。`config/pointcloud_map_loader.param.yaml` 里已经写了开关和 `leaf_size`。

```bash
ros2 run pointcloud_map_loader newbee_pointcloud_map_loader --ros-args \
  --params-file $(ros2 pkg prefix pointcloud_map_loader)/share/pointcloud_map_loader/config/pointcloud_map_loader.param.yaml \
  -p pcd_paths_or_directory:="['/path/to/pointcloud_map.pcd']" \
  -p pcd_metadata_path:=/path/to/pointcloud_map_metadata.yaml
```

插件：`newbee::map_loader::PointCloudMapLoaderNode`  
可执行文件：`newbee_pointcloud_map_loader`  
默认节点名：`pointcloud_map_loader`

`launch/pointcloud_map_loader.launch.xml` 会把整图话题和 partial / selected 服务 remap 到 `/map/...`。它声明的 launch 参数名是 `pointcloud_map_path`、`pointcloud_map_metadata_path`，而 param YAML 替换的是 `pcd_paths_or_directory`、`pcd_metadata_path`。直接 `ros2 run` 并传入这两个参数更稳妥。

## 话题与服务

默认节点名下，未 remap 时：

| 方向 | 名称 | 类型 | 何时出现 |
| --- | --- | --- | --- |
| pub | `output/pointcloud_map` | `sensor_msgs/PointCloud2` | `enable_whole_load` |
| pub | `output/debug/downsampled_pointcloud_map` | `sensor_msgs/PointCloud2` | `enable_downsampled_whole_load` |
| pub | `output/pointcloud_map_metadata` | `PointCloudMapMetaData` | 始终 |
| srv | `service/get_partial_pcd_map` | `GetPartialPointCloudMap` | `enable_partial_load` |
| srv | `service/get_differential_pcd_map` | `GetDifferentialPointCloudMap` | 始终 |
| srv | `service/get_selected_pcd_map` | `GetSelectedPointCloudMap` | `enable_selected_load` |

发布 QoS：`KeepLast(1)` + `transient_local`。晚订阅仍能拿到启动时那一帧。

`output/pointcloud_map_metadata` 不依赖整图开关。关掉 `enable_whole_load`、只走 differential / partial 时，仍可用这条 latched 话题判断地图是否已经可服务。

按区域查询用圆柱：`center_x`、`center_y`、`radius`，单位米，坐标系 `map`。differential 请求再带上客户端已缓存的 `cached_ids`，响应给出新分块和应删除的 ID。

## 参数

| 参数 | 配置文件默认 | 说明 |
| --- | --- | --- |
| `pcd_paths_or_directory` | 由 launch / 命令行提供 | PCD 文件或目录列表。目录只扫一层 |
| `pcd_metadata_path` | 由 launch / 命令行提供 | 分块 metadata YAML |
| `enable_whole_load` | `true` | 发布合并后的整图 |
| `enable_downsampled_whole_load` | `false` | 发布 VoxelGrid 降采样整图 |
| `enable_partial_load` | `true` | 打开按区域取图服务 |
| `enable_selected_load` | `false` | 打开按 ID 取图服务 |
| `leaf_size` | `3.0` | 降采样体素边长，单位 m。仅在降采样打开时读取 |

## 和本仓库其它地图包

| 包 | 地图 | 角色 |
| --- | --- | --- |
| `navigation_map_server` | 2D `OccupancyGrid` | 导航静态栅格的加载、发布、保存 |
| `newbee_map_server` | OccupancyGrid + 整图 PCD | 早期量产节点，发 `/map`、`/map_pcd` |
| `pointcloud_map_loader` | 3D PCD，可分块 | 整图 latched 发布，以及 partial / differential / selected 取图 |

导航栅格走 map server。3D 定位用的点云地图走本包。

## 当前限制

- 只加载、发布、按需取出，不保存 PCD
