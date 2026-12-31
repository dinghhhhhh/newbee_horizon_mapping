# 点云地图、metadata 与按需加载

怎么启动见 [../README.md](../README.md)。节点接口见 [nodes.md](nodes.md)。

## 输入路径

参数 `pcd_paths_or_directory` 是字符串列表。每一项可以是：

- 一个 `.pcd` 或 `.PCD` 文件
- 一个目录。只收集该目录下一层的 PCD，不递归子目录
- 其它扩展名会被忽略

路径不存在时记错误并跳过，不会因此立刻退出。若最终一块都没读到，整图话题不会发出有效点云。

## metadata YAML

多分块地图必须提供 `pcd_metadata_path`。格式：

```yaml
x_resolution: 20.0
y_resolution: 20.0
A.pcd: [1200, 2500]
B.pcd: [1220, 2500]
C.pcd: [1200, 2520]
```

| 字段 | 含义 |
| --- | --- |
| `x_resolution` / `y_resolution` | 每块在 x、y 方向的边长，单位 m |
| `A.pcd: [min_x, min_y]` | 该文件名对应分块的左下角 |

加载后：

```
min = (min_x, min_y)
max = (min_x + x_resolution, min_y + y_resolution)
```

YAML 的 key 是文件名，不是完整路径。节点用输入 PCD 的文件名去匹配，再把索引改成绝对路径。YAML 里有、输入列表里没有的文件名会让节点抛异常。输入里多出来、YAML 没写的 PCD 不会进入分块索引，但仍可能被整图合并读进去。

单文件且 YAML 不存在时，节点读这块 PCD，用 `pcl::getMinMax3D` 填包围盒。超过一块又没有 YAML，直接失败。

原始 README 对分块的要求：

1. 点云坐标与定位使用的 `map` 系一致
2. 用平行于坐标轴的直线切开
3. 各块边长相等
4. 边长约 20 m。块过大时，按区域加载的收益下降
5. 块与块不重叠
6. 多分块必须带 metadata

## 整图合并

`loadPointcloudMap` 按路径顺序读 PCD，把 `data` 拼成一张 `PointCloud2`，`header.frame_id` 设为 `map`。

降采样打开时，每一块先转成 `pcl::PointXYZ`，做 VoxelGrid，再拼接。`leaf_size` 是体素边长，单位 m。降采样会丢掉原始点字段，只保留 xyz。

## 区域查询

```mermaid
flowchart TD
  area["AreaInfo: center_x, center_y, radius"] --> each["遍历每块 metadata"]
  each --> overlap{"圆柱与该块 xy 包围盒重叠?"}
  overlap -->|是| take["收入本次结果"]
  overlap -->|否| skip["跳过"]
  take --> more{"还有下一块?"}
  skip --> more
  more -->|是| each
  more -->|否| done["得到区域内的 cell_id 列表"]
```

`AreaInfo` 当前只支持圆柱：

| 字段 | 含义 |
| --- | --- |
| `center_x` / `center_y` | 圆心，`map` 系，单位 m |
| `radius` | 半径，单位 m |

一块地图被选中的条件是：该圆柱与分块的 xy 包围盒重叠。判断在 `cylinderAndBoxOverlapExists`：先看圆心是否落在按半径膨胀后的盒子里，再看圆是否碰到盒子的四个角。z 不参与。

## 三种服务

### partial

请求：`area`  
响应：与该区域重叠的全部分块，每块带 `cell_id`、`pointcloud`、`metadata`

每次都返回区域内的全部块，不看客户端缓存。收到请求时才读对应 PCD。

```mermaid
flowchart TD
  req["GetPartialPointCloudMap: area"] --> ids["收集与圆柱重叠的 cell_id"]
  ids --> load["逐块读 PCD"]
  load --> res["返回 new_pointcloud_with_ids"]
```

### differential

请求：`area` + `cached_ids`  
响应：

- `new_pointcloud_with_ids`：区域内有、缓存里没有的块
- `ids_to_remove`：缓存里有、当前区域不再需要的 ID。缓存里无法识别的 ID 也会列入删除

```mermaid
flowchart TD
  req["area + cached_ids"] --> mark["先把 cached_ids 全部标成待删除"]
  mark --> scan["遍历地图索引"]
  scan --> inArea{"该块与当前区域重叠?"}
  inArea -->|否| next{"还有下一块?"}
  inArea -->|是| cached{"cell_id 已在 cached_ids 中?"}
  cached -->|是| keep["取消该 ID 的删除标记"]
  cached -->|否| load["加入待加载列表，收到请求时读 PCD"]
  keep --> next
  load --> next
  next -->|是| scan
  next -->|否| remove["仍标记删除的 ID 写入 ids_to_remove"]
  remove --> res["返回新块和 ids_to_remove"]
```

客户端用响应更新本地缓存：加上新块，去掉 `ids_to_remove`。定位节点沿轨迹反复调用，就能只保留车附近的地图。

```mermaid
sequenceDiagram
  participant Loc as 定位客户端
  participant Meta as metadata 话题
  participant Diff as differential 服务
  Loc->>Meta: 订阅 latched PointCloudMapMetaData
  Meta-->>Loc: cell_id 与 xy 包围盒
  loop 沿轨迹更新
    Loc->>Diff: area + cached_ids
    Diff-->>Loc: new_pointcloud_with_ids, ids_to_remove
    Loc->>Loc: 加入新块，丢掉 ids_to_remove
  end
```

### selected

请求：`cell_ids`  
响应：这些 ID 对应的分块

找不到的 ID 记警告，其余 ID 仍返回。ID 必须与 metadata 话题里的 `cell_id` 一致，也就是 PCD 绝对路径。

```mermaid
flowchart TD
  req["GetSelectedPointCloudMap: cell_ids"] --> each["逐个查 metadata 索引"]
  each --> found{"ID 存在?"}
  found -->|是| load["读对应 PCD"]
  found -->|否| warn["记警告，继续处理其余 ID"]
  load --> more{"还有下一个 ID?"}
  warn --> more
  more -->|是| each
  more -->|否| res["返回找得到的分块"]
```

## metadata 话题

`PointCloudMapMetaData` 列出当前索引里每一块的 `cell_id` 和 xy 包围盒，不含点云本身。客户端可以先订这条 latched 话题，再决定向 selected 服务要哪些块。

## 消息字段

本包使用 `newbee_map_msgs`：

**`PointCloudMapCellMetaData`**  
`min_x`、`min_y`、`max_x`、`max_y`

**`PointCloudMapCellWithID`**  
`cell_id`、`pointcloud`、`metadata`

**`GetPartialPointCloudMap`**  
请求 `area`；响应 `header`、`new_pointcloud_with_ids`

**`GetDifferentialPointCloudMap`**  
请求 `area`、`cached_ids`；响应 `header`、`new_pointcloud_with_ids`、`ids_to_remove`

**`GetSelectedPointCloudMap`**  
请求 `cell_ids`；响应 `header`、`new_pointcloud_with_ids`
