# navigation_map_server

Nav2 的占用栅格地图服务。把磁盘上的 `yaml + 图像` 变成 `nav_msgs/OccupancyGrid`，用 latched 话题和 service 提供给导航栈；也可以把当前地图再写回文件。

本目录由 Navigation2 `nav2_map_server` 1.3.14 改编。包名、include 目录和 namespace 改为 `navigation_map_server`。版权与许可证保持上游原样。

算法和节点细节见 `doc/`：

| 文档 | 内容 |
| --- | --- |
| [doc/architecture.md](doc/architecture.md) | 为什么拆成 `map_io` / `map_server` / `map_saver` |
| [doc/map_io.md](doc/map_io.md) | YAML 字段、三种 map mode、加载与保存 |
| [doc/nodes.md](doc/nodes.md) | 四个节点、Lifecycle、话题与服务 |
| [doc/source.md](doc/source.md) | 目录、类和调用关系 |

## 它做什么

导航需要一张静态占用栅格：自由、占据、未知。`navigation_map_server` 负责这张图的读写和发布，不做 SLAM，也不做路径规划。

包内四块：

| 组件 | 角色 |
| --- | --- |
| `map_io` | 纯库。文件 ↔ `OccupancyGrid`，不依赖节点 |
| `map_server` | 加载地图，发布 `/map`，提供 `GetMap` / `LoadMap` |
| `map_saver` | 订阅一张地图话题，写成 `yaml + 图像` |
| `costmap_filter_info_server` | 给 keepout / 限速 mask 发元数据 |

加载和保存是两个节点。存图不读 `map_server` 内存，而是去订 `/map`（或指定话题）。这样任何发布占用栅格的节点都能被保存。

## 依赖

- ROS 2、`rclcpp_lifecycle`
- `nav2_util`、`nav2_msgs`、`nav2_common`
- yaml-cpp、tf2、GraphicsMagick

本仓库把它放在 `src/newbee_core_map/navigation_map_server`。编译前需要工作空间里已有上述 Nav2 包，或系统已安装对应 Debian 包。

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/newbee_meta
colcon build --packages-select navigation_map_server
source install/setup.bash
```

## 地图文件

一张地图是一对文件：

```yaml
image: testmap.pgm
resolution: 0.05
origin: [-10.0, -10.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
mode: trinary
```

`image` 可以是 `pgm` / `png` / `bmp`。相对路径相对 YAML 所在目录。`origin` 是地图左下角在 `map` 系中的 `[x, y, yaw]`。

`mode`：

| 值 | 含义 |
| --- | --- |
| `trinary` | 默认。按阈值分成自由 / 占据 / 未知 |
| `scale` | 灰度线性映射到 0–100；透明像素为未知，宜用 png |
| `raw` | 像素值直接当 occupancy，0–100 有效 |

## 启动

`map_server`、`map_saver_server`、`costmap_filter_info_server` 都是 Lifecycle 节点。进程拉起后停在 `unconfigured`，需要 lifecycle manager 或手动切换：

```bash
ros2 run navigation_map_server map_server --ros-args -p yaml_filename:=/path/to/map.yaml
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

`yaml_filename` 必须设置。空字符串表示启动时不加载，activate 之后再用 `load_map` 换图。

存图服务端：

```bash
ros2 launch navigation_map_server map_saver_server.launch.py
```

这个 launch 会同时起 `nav2_lifecycle_manager`，并 `autostart`。

命令行存图不走 manager：

```bash
ros2 run navigation_map_server map_saver_cli -t map -f /tmp/my_map --mode trinary
```

## 话题与服务

默认节点名 `map_server` / `map_saver`：

| 方向 | 名称 | 类型 |
| --- | --- | --- |
| pub | `/map`（可用 `topic_name` 改） | `nav_msgs/OccupancyGrid`，`TRANSIENT_LOCAL` |
| srv | `/map_server/map` | `nav_msgs/srv/GetMap` |
| srv | `/map_server/load_map` | `nav2_msgs/srv/LoadMap` |
| srv | `/map_saver/save_map` | `nav2_msgs/srv/SaveMap` |

```bash
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
  "{map_url: /path/to/map.yaml}"

ros2 service call /map_saver/save_map nav2_msgs/srv/SaveMap \
  "{map_topic: map, map_url: /tmp/my_map, image_format: pgm, map_mode: trinary, free_thresh: 0.25, occupied_thresh: 0.65}"
```

`GetMap` 和 `LoadMap` 只在 `active` 状态下处理。换图成功后会重新 latched 发布。

## 参数

`map_server`：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `yaml_filename` | 无，必须声明 | 启动地图 YAML；空则等 `load_map` |
| `topic_name` | `map` | 发布话题 |
| `frame_id` | `map` | OccupancyGrid 的 frame |

`map_saver`：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `save_map_timeout` | `2.0` | 等地图话题的秒数 |
| `free_thresh_default` | `0.25` | 请求里阈值为 0 时使用 |
| `occupied_thresh_default` | `0.65` | 同上 |
| `map_subscribe_transient_local` | `true` | 用 latched QoS 订地图 |

## 和本仓库其它地图包

`newbee_map_server` 是早期量产用的精简实现，把加载、保存、PCD 放在同一个普通节点里。`navigation_map_server` 只处理占用栅格，分层更清楚。PCD 点云地图不在本包范围内。
