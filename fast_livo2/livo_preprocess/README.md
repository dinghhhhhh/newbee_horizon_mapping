# livo_preprocess

FAST-LIVO2 的点云预处理入口。实现已经抽到工作空间里的 [`livox_preprocess`](../../livox_preprocess/README.md)，本包只保留 `Mid360sPreprocessor` 这个名字，并固定 Mid-360S 配置。

工程总说明见 [../README.md](../README.md)。

## 职责

节点回调里调用 `Mid360sPreprocessor::process`。只做解析、抽点和可选特征提取，不去畸变、不建图。

只支持 Mid-360S。驱动必须发 `PointCloud2`（`xfer_format:=0`），字段需要 `x y z intensity tag line timestamp`。

## 和公共包的关系

`Mid360sPreprocessor` 继承 `LivoxPreprocessor`，构造时使用 `livoxLivoConfig()`：

- 默认 4 路激光通道（`line` 为 0–3）
- 检查 `timestamp` 字段
- 相邻点时间跳变超过 1 ms 时修补
- 特征提取用平方距离

`fast_livo` 仍通过本包引用预处理，不必直接改节点类型名。

## 依赖

`livox_preprocess`。
