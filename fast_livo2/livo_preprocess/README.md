# livo_preprocess

Livox Mid-360S 点云预处理。输入是 `sensor_msgs/msg/PointCloud2`，输出是带时间的 `PointCloudXYZI`。

工程总说明见 [../README.md](../README.md)。点的时间字段见 [../doc/source.md](../doc/source.md)。

## 职责

节点回调里调用 `Mid360sPreprocessor::process`。本包只做解析、抽点和可选特征提取，不去畸变、不建图。

只支持 Mid-360S。驱动必须发 `PointCloud2`（`xfer_format:=0`），字段需要 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间，单位纳秒。

## 文件

| 文件 | 内容 |
| --- | --- |
| `include/livo_preprocess/mid360s_preprocessor.h` | 点布局 `PointXyzrtlt`、特征枚举、`Mid360sPreprocessor` |
| `src/mid360s_preprocessor.cpp` | 解析 `PointCloud2`，把 `timestamp` 换成相对帧起点的毫秒，写入 `curvature` |
| `src/mid360s_feature.cpp` | 按扫描线提取面点和边缘。默认关闭 |

## 处理流程

1. 检查消息里是否有 `timestamp`。没有则打印错误并返回空点云。
2. `pcl::fromROSMsg` 读成 `livox_ros::PointXyzrtlt`。
3. `offsetMs`：`(timestamp - 帧头纳秒) / 1e6`，得到相对帧起点的毫秒。早于帧头的点记为 0。
4. 默认路径（`feature_extract_enabled = false`）：
   - 只保留 `line < n_scans_`（Mid-360S 为 4）的点
   - 相邻点时间跳变超过 1 ms 时，用上一时刻加约 `100/24000` 秒，避免去畸变时间轴断开
   - 按 `point_filter_num` 抽点
   - 丢掉距离小于 `blind` 的点
5. 打开特征提取时：按 `tag` 过滤，按扫描线调用 `giveFeature`，`pl_surf_` 只保留面点。

后面去畸变用 `curvature / 1000` 当作秒。LIVO 切段后，`fast_livo` 会再改 `curvature` 的时间原点。

## 主要接口

```cpp
void set(bool feat_en, double bld, int pfilt_num);
void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out);
```

`set` 对应 yaml 的 `preprocess.feature_extract_enabled`、`preprocess.blind`、`preprocess.point_filter_num`。`n_scans_` 固定为 4。

## 相关参数

| 参数 | 含义 |
| --- | --- |
| `preprocess.blind` | 盲区半径（米） |
| `preprocess.point_filter_num` | 抽点间隔，1 表示不抽 |
| `preprocess.scan_line` | 线数，Mid-360S 为 4 |
| `preprocess.feature_extract_enabled` | 是否提特征，默认关闭 |

完整表见 [../doc/parameters.md](../doc/parameters.md)。

## 依赖

`livo_common`、`pcl_conversions`、`sensor_msgs`、PCL、OpenCV。
