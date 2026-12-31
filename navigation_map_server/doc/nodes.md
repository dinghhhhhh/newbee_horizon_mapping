# 节点、Lifecycle、话题与服务

四个可执行文件都在 `navigation_map_server` 包里。前三个业务节点是 Lifecycle 节点，组件插件也一并注册。

## Lifecycle

Nav2 节点继承 `nav2_util::LifecycleNode`。状态大致是：

```
unconfigured --configure--> inactive --activate--> active
                 ^                         |
                 +---------cleanup---------+
```

| 回调 | `map_server` | `map_saver` |
| --- | --- | --- |
| `on_configure` | 读参数，可选加载地图，创建 pub/service | 读参数，创建 `save_map` |
| `on_activate` | 打开发布器，若已有地图则 latched 发布，创建 bond | 创建 bond |
| `on_deactivate` | 停发，拆 bond | 拆 bond |
| `on_cleanup` | 释放 pub/service，清空地图 | 释放 service |

独立 `ros2 run` 只会 spin，不会自动 configure。需要：

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

或交给 `nav2_lifecycle_manager`。`map_saver_cli` 是例外：它手动调用 `on_configure`，因为存图路径不检查 ACTIVE。

`GetMap` / `LoadMap` 在非 active 时直接拒绝。

## map_server

源码：`src/map_server/map_server.cpp`  
可执行文件：`map_server`  
插件：`navigation_map_server::MapServer`

参数：`yaml_filename`、`topic_name`（默认 `map`）、`frame_id`（默认 `map`）。

`yaml_filename` 为空时 configure 不加载，activate 也不发布。之后靠 `load_map`。

发布 QoS：`KeepLast(1)` + `reliable` + `transient_local`。晚订阅的节点仍能收到最后一张图。

服务名带节点前缀：

- `/map_server/map`：`nav_msgs/srv/GetMap`，返回当前 `msg_`
- `/map_server/load_map`：`nav2_msgs/srv/LoadMap`，`map_url` 指向 YAML

`LoadMap` 成功后更新内存并重新发布。失败时 `result` 为：

| 值 | 含义 |
| --- | --- |
| 0 | 成功 |
| 1 | 地图不存在 |
| 2 | 图像数据无效 |
| 3 | YAML 元数据无效 |
| 255 | 未定义失败，例如节点未 active |

## map_saver

源码：`src/map_saver/map_saver.cpp`  
服务端可执行文件：`map_saver_server`  
CLI：`map_saver_cli`  
插件：`navigation_map_server::MapSaver`

参数：`save_map_timeout`、`free_thresh_default`、`occupied_thresh_default`、`map_subscribe_transient_local`。

`save_map` 服务默认名 `/map_saver/save_map`。请求字段：

| 字段 | 含义 |
| --- | --- |
| `map_topic` | 要订的地图话题，空则 `map` |
| `map_url` | 输出前缀，不含扩展名 |
| `image_format` | `pgm` / `png` / `bmp` |
| `map_mode` | `trinary` / `scale` / `raw` |
| `free_thresh` / `occupied_thresh` | 0 表示用节点默认值 |

存图步骤：临时订阅 → 等到第一帧或超时 → `saveMapToFile`。订阅放在独立 callback group 里，用单独的 executor spin，避免和节点主循环互相卡住。

CLI 参数：

```
map_saver_cli [-t map_topic] [-f mapname] [--occ 0.65] [--free 0.25]
              [--fmt pgm] [--mode trinary|scale|raw] [--ros-args ...]
```

`--ros-args` 必须放在最后。

服务端 launch：`launch/map_saver_server.launch.py`。它会起 `map_saver_server` 和 `nav2_lifecycle_manager`，`autostart: true`。

## costmap_filter_info_server

源码：`src/costmap_filter_info/costmap_filter_info_server.cpp`  
可执行文件：`costmap_filter_info_server`

它不读地图文件。configure 时把参数填进 `nav2_msgs/msg/CostmapFilterInfo`，activate 时 latched 发布。

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `filter_info_topic` | `costmap_filter_info` | 发布话题 |
| `type` | `0` | 0 keepout/lanes，1 速度百分比，2 速度 m/s |
| `mask_topic` | `filter_mask` | mask 占用栅格话题 |
| `base` / `multiplier` | `0.0` / `1.0` | `space = data * multiplier + base` |

mask 本身通常由另一个 `map_server` 实例发布。costmap 订 info，再订 mask，才能做禁行或限速。

上游注释写明：这是语义地图服务完成前的临时 info 发布器。

## 和 map_io 的边界

节点不解析图像。`MapServer` 只调 `loadMapFromYaml`，`MapSaver` 只调 `saveMapToFile`。改地图格式应改 `map_io`，不要在节点里再写一套读写。
