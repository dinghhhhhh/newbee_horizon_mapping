# map_io：地图读写

头文件：`include/navigation_map_server/map_io.hpp`  
实现：`src/map_io.cpp`、`src/map_mode.cpp`

这是不依赖节点的库。输入输出都是文件和 `nav_msgs/msg/OccupancyGrid`。

## YAML

| 字段 | 必填 | 含义 |
| --- | --- | --- |
| `image` | 是 | 栅格图像。相对路径相对 YAML 目录 |
| `resolution` | 是 | 米/格 |
| `origin` | 是 | `[x, y, yaw]`，地图左下角位姿 |
| `negate` | 是 | `0`：黑占据白自由；`1`：反过来 |
| `occupied_thresh` | 是 | 占用概率 ≥ 此值视为占据 |
| `free_thresh` | 是 | 占用概率 ≤ 此值视为自由 |
| `mode` | 否 | `trinary`（默认）/ `scale` / `raw` |

路径若以 `~/` 开头，会换成 `$HOME`。

## 坐标系

图像第 0 行在顶部。`OccupancyGrid.data[0]` 对应地图左下角。加载时上下翻转，保存时再翻回去。

占用值约定：

| 值 | 含义 |
| --- | --- |
| `0` | 自由 |
| `100` | 占据 |
| `-1` | 未知 |
| `1–99` | 中间概率，主要出现在 `scale` |

## 三种 mode

加载时先把图像转成灰度，再算占用概率 `occ`。

**trinary**  
`occ >= occupied_thresh` → 100；`occ <= free_thresh` → 0；否则 -1。中间灰度全部变成未知。导航默认用这个。

**scale**  
阈值之外与 trinary 相同。阈值之间线性映射到 1–99。若图像有 alpha，透明像素强制为未知。所以 scale 地图宜存 png。

**raw**  
像素值直接当 occupancy。落在 `[0, 100]` 之外的值变成未知。不做 negate 和阈值。

`negate` 只作用于 trinary 和 scale：默认把亮度翻成占用概率，黑色表示占据。

## 加载 API

| 函数 | 作用 |
| --- | --- |
| `loadMapYaml` | 只解析 YAML，得到 `LoadParameters` |
| `loadMapFromFile` | 按参数读图像，填 `OccupancyGrid` |
| `loadMapFromYaml` | 上面两步合在一起，返回 `LOAD_MAP_STATUS` |

`loadMapFromYaml` 的状态码：

| 码 | 含义 |
| --- | --- |
| `LOAD_MAP_SUCCESS` | 成功 |
| `MAP_DOES_NOT_EXIST` | YAML 路径为空 |
| `INVALID_MAP_METADATA` | YAML 读失败或缺字段 |
| `INVALID_MAP_DATA` | 图像读失败 |

`map_io` 填的 `header.stamp` 是系统时间。`MapServer` 随后会改成节点时钟，并套上 `frame_id` 参数。

## 保存 API

`saveMapToFile(map, SaveParameters)`：

1. `checkSaveParameters` 补默认值：文件名为空则用时间戳；阈值为 0 则分别用 0.65 / 0.25；格式为空则 trinary 用 pgm、scale 用 png
2. 按 mode 把每个格子画成像素，写出 `前缀.格式`
3. 写出 `前缀.yaml`

trinary 存盘使用固定像素：自由 254、占据 0、未知 205。因此写出的 YAML 阈值固定为 `occupied_thresh: 0.65`、`free_thresh: 0.196`，这样才能把这三档重新分开。调用方传入的阈值只影响“哪些 occupancy 算自由/占据”，不影响最终 YAML 里的阈值。

scale 存盘时未知格写成全透明，灰度 = `(100 - occupancy) / 100`。

推荐格式是 `pgm`、`png`、`bmp`。其它 GraphicsMagick 可写格式也能用，但会打警告。

## 外部调用

不想起节点时可以直接：

```cpp
nav_msgs::msg::OccupancyGrid map;
navigation_map_server::loadMapFromYaml("/path/to/map.yaml", map);

navigation_map_server::SaveParameters p;
p.map_file_name = "/tmp/out";
p.image_format = "pgm";
p.mode = navigation_map_server::MapMode::Trinary;
navigation_map_server::saveMapToFile(map, p);
```

链接库名是 `map_io`。
