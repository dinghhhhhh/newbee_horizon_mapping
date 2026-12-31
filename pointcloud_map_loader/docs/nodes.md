# 节点、参数、话题与服务

包内当前能对应到源码的节点只有点云加载器。插件 `newbee::map_loader::PointCloudMapLoaderNode`，可执行文件 `newbee_pointcloud_map_loader`，默认节点名 `pointcloud_map_loader`。

节点继承 `newbee::agnocast_wrapper::Node`。构造时加载地图并发布，spin 之后不再重新读盘。换地图需要重启节点。

## 参数

全部在构造函数里 `declare_parameter`，没有代码内默认值。`config/pointcloud_map_loader.param.yaml` 提供开关默认值；路径必须另外传入。

| 参数 | 类型 | YAML 默认 | 说明 |
| --- | --- | --- | --- |
| `pcd_paths_or_directory` | string 数组 | 需外部提供 | PCD 文件或目录 |
| `pcd_metadata_path` | string | 需外部提供 | metadata YAML。单文件地图可指向不存在的路径 |
| `enable_whole_load` | bool | `true` | 发布整图 |
| `enable_downsampled_whole_load` | bool | `false` | 发布降采样整图 |
| `enable_partial_load` | bool | `true` | 创建 partial 服务 |
| `enable_selected_load` | bool | `false` | 创建 selected 服务 |
| `leaf_size` | float | `3.0` | 仅降采样打开时读取 |

differential 服务没有对应开关，启动后始终存在。

## 话题

QoS 都是 reliable + `transient_local`，深度 1。

| 话题 | 类型 | 条件 |
| --- | --- | --- |
| `output/pointcloud_map` | `sensor_msgs/msg/PointCloud2` | `enable_whole_load` |
| `output/debug/downsampled_pointcloud_map` | `sensor_msgs/msg/PointCloud2` | `enable_downsampled_whole_load` |
| `output/pointcloud_map_metadata` | `newbee_map_msgs/msg/PointCloudMapMetaData` | 始终 |

整图 `frame_id` 为 `map`。metadata 的 `frame_id` 也是 `map`。

`enable_whole_load` 为 false 时，节点不创建整图 publisher。launch 测试用这一点确认：关掉整图后，`/output/pointcloud_map` 不应出现，但 metadata 仍应 latched 发出。

## 服务

| 服务 | 类型 | 条件 |
| --- | --- | --- |
| `service/get_partial_pcd_map` | `GetPartialPointCloudMap` | `enable_partial_load` |
| `service/get_differential_pcd_map` | `GetDifferentialPointCloudMap` | 始终 |
| `service/get_selected_pcd_map` | `GetSelectedPointCloudMap` | `enable_selected_load` |

服务在收到请求时才读对应 PCD，不把全部分块点云常驻内存。metadata 索引常驻。

示例（节点名未 remap）：

```bash
ros2 service call /pointcloud_map_loader/service/get_differential_pcd_map \
  newbee_map_msgs/srv/GetDifferentialPointCloudMap \
  "{area: {center_x: 0.0, center_y: 0.0, radius: 50.0}, cached_ids: []}"
```

## launch remap

`launch/pointcloud_map_loader.launch.xml`：

| 节点内名称 | remap 后 |
| --- | --- |
| `output/pointcloud_map` | `/map/pointcloud_map` |
| `service/get_partial_pcd_map` | `/map/get_partial_pointcloud_map` |
| `service/get_selected_pcd_map` | `/map/get_selected_pointcloud_map` |

下面这些保持节点内名字，launch 没有改：

- `output/pointcloud_map_metadata`
- `output/debug/downsampled_pointcloud_map`
- `service/get_differential_pcd_map`

原始 Autoware 的 core launch 会把 differential 服务 remap 到 `/map/get_differential_pointcloud_map`，并把 metadata remap 到 `/map/pointcloud_map_metadata`。当前这份 launch 没有做这两步。

launch 参数是 `pointcloud_map_path`、`pointcloud_map_metadata_path`。param YAML 里写的替换变量是 `pcd_paths_or_directory`、`pcd_metadata_path`。用 launch 时需要自己保证路径参数能传到节点。

## 命令行启动

```bash
ros2 run pointcloud_map_loader newbee_pointcloud_map_loader --ros-args \
  -p enable_whole_load:=true \
  -p enable_downsampled_whole_load:=false \
  -p enable_partial_load:=true \
  -p enable_selected_load:=false \
  -p leaf_size:=3.0 \
  -p pcd_paths_or_directory:="['/path/to/map']" \
  -p pcd_metadata_path:=/path/to/pointcloud_map_metadata.yaml
```

`pcd_paths_or_directory` 指向目录时，加载该目录下一层全部 PCD。
