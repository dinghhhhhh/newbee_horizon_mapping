# 架构

点云地图有两种用法：启动时把整图 latched 发出去，以及运行中按区域或按 ID 取分块。`PointCloudMapLoaderNode` 把这两条路放在同一个节点里，用参数开关决定开哪几条。

```mermaid
flowchart TB
  pcd["PCD 文件 / 目录"] --> resolve["resolvePcdPaths"]
  resolve --> whole{"enable_whole_load"}
  resolve --> down{"enable_downsampled_whole_load"}
  resolve --> meta["buildPcdMetadataDict"]

  whole -->|是| merge["合并全部 PCD"]
  merge --> pubWhole["output/pointcloud_map"]
  down -->|是| voxel["每块 VoxelGrid 后再合并"]
  voxel --> pubDown["output/debug/downsampled_pointcloud_map"]

  meta --> pubMeta["output/pointcloud_map_metadata"]
  meta --> diff["differential：相对缓存做增减"]
  meta --> partial{"enable_partial_load"}
  meta --> selected{"enable_selected_load"}
  partial -->|是| partialSrv["partial：按圆柱区域取块"]
  selected -->|是| selectedSrv["selected：按 cell_id 取块"]
```

## 为什么同时保留整图和分块

整图适合小场地、可视化和只订一次话题的客户端。分块适合大地图：客户端不必把全部点云留在内存里。

differential 是定位侧的常用路径。客户端带着当前位置附近的圆柱区域和自己已有的 `cached_ids` 来请求；服务端只返回新进入区域的块，并告诉客户端哪些旧块可以丢掉。partial 每次返回区域内全部块，适合偶发查询。selected 按 ID 精确取块，前提是客户端已经拿到 metadata 里的 ID 列表。

关掉整图发布后，分块服务仍可用。此时 `output/pointcloud_map_metadata` 仍会 latched 发布，作为“地图已加载、可以服务”的信号。

## 启动时做什么

节点是普通 Component，构造函数里完成加载和发布，没有 Lifecycle。

```mermaid
flowchart TD
  start["构造 PointCloudMapLoaderNode"] --> params["声明并读取全部参数"]
  params --> resolve["resolvePcdPaths"]
  resolve --> whole{"enable_whole_load"}
  whole -->|是| loadWhole["合并 PCD 并发布整图"]
  whole -->|否| down
  loadWhole --> down{"enable_downsampled_whole_load"}
  down -->|是| loadDown["降采样后发布 debug 整图"]
  down -->|否| yaml
  loadDown --> yaml{"pcd_metadata_path 存在?"}
  yaml -->|是| fromYaml["读 YAML，文件名换成绝对路径"]
  yaml -->|否| one{"最终只有 1 块 PCD?"}
  one -->|是| bbox["用点云 min/max 生成一块 metadata"]
  one -->|否| fail["抛异常，节点起不来"]
  fromYaml --> missing{"YAML 中的分块都在输入 PCD 里?"}
  missing -->|否| fail
  missing -->|是| pubMeta["latched 发布 metadata"]
  bbox --> pubMeta
  pubMeta --> diff["创建 differential 服务"]
  diff --> partial{"enable_partial_load"}
  partial -->|是| partialSrv["创建 partial 服务"]
  partial -->|否| selected
  partialSrv --> selected{"enable_selected_load"}
  selected -->|是| selectedSrv["创建 selected 服务"]
  selected -->|否| spin["进入 spin，不再重新读盘"]
  selectedSrv --> spin
```

1. 声明并读取全部参数
2. `resolvePcdPaths`：文件直接收入；目录只收集该层 `.pcd` / `.PCD`；无效路径记错误并跳过
3. 若 `enable_whole_load`：合并全部 PCD，发布 `output/pointcloud_map`
4. 若 `enable_downsampled_whole_load`：每块先 VoxelGrid 降采样再合并，发布 debug 话题
5. `buildPcdMetadataDict`：有 YAML 用 YAML；没有 YAML 且只有一块 PCD 时用点云包围盒
6. 始终发布 metadata，始终创建 differential 服务
7. 按开关创建 partial、selected 服务

整图加载失败时打错误日志。某一块 PCD 读失败，合并结果里可能缺这块，节点仍继续。metadata 与输入 PCD 对不上，或超过一块却没有 YAML，构造函数抛异常，节点起不来。

## 分块索引

内存里的索引是 `map<绝对路径, PCDFileMetadata>`。服务和 metadata 话题都把这个绝对路径当作 `cell_id`。

按区域查询时，用圆柱在 xy 平面上和每块的轴对齐包围盒做重叠判断。YAML 不提供 z 范围；区域消息本身也只有 `center_x`、`center_y`、`radius`。

## 本包不管的事

- SLAM、扫图、写 PCD
- 2D `OccupancyGrid`
- 地图投影、GNSS、经纬度转换
- 定位算法本身。定位节点是 differential / partial 服务的客户端
