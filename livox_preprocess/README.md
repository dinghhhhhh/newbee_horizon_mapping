# livox_preprocess

Livox Mid-360 / Mid-360S 的 `PointCloud2` 预处理。FAST-LIO2 和 FAST-LIVO2 共用。

输入字段需要 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间（纳秒），相对消息头换成毫秒后写入 `curvature`。后面去畸变用 `curvature / 1000` 当秒。

Mid-360 / Mid-360S 是 4 路激光、非重复扫描。以太网点云包里没有 `line` 字段，驱动把激光通道写成 `0–3`。本包默认 `n_scans = 4`，只保留 `line < 4` 的点。`setNScans` 若收到不是 4 的值，会钳回 4。同一 `line` 上的相邻点是同一通道按时间排列，不是机械雷达那种固定俯仰扫描线。

## 配置

两边原实现并不完全相同，用 `LivoxPreprocessConfig` 保住各自输出：

| 配置 | FAST-LIO `livoxLioConfig()` | FAST-LIVO `livoxLivoConfig()` |
| --- | --- | --- |
| 默认线数 | 4 | 4 |
| 默认路径 tag | 接受 `0x10` 和 `0x00` | 不过滤 tag |
| 特征路径 tag | `0x10` 或 `0x00` | 只要 `0x10` |
| 缺 `timestamp` | 不检查 | 丢弃该帧 |
| 时间跳变修补 | 无 | 相邻点跳变超过 1 ms 时修补 |
| 默认路径起点 | 从第 2 个点开始 | 从第 1 个点开始 |
| 特征几何量 | 线性距离 | 平方距离 |

`feature_enabled_` 默认关闭。打开后按激光通道（`line`）提取面点。

## 接口

```cpp
LivoxPreprocessor pre(livoxLioConfig());  // 或 livoxLivoConfig()
pre.set(feature_enable, blind, point_filter_num);
pre.setNScans(scan_line);
pre.process(msg, cloud);
```

## 依赖

`utils`、`pcl_conversions`、`sensor_msgs`、PCL、Eigen。
