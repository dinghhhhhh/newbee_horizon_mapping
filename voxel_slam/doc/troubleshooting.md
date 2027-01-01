# 排障

按“先输入、再初始化、再跟踪、再回环”的顺序查。多数现场问题不在 BA 公式，而在时间、外参和几何约束。

```mermaid
flowchart TD
  start[现场异常] --> input{点云 IMU 时间戳正常?}
  input -->|否| fixInput[先修输入与 YAML 节点名]
  input -->|是| init{初始化成功?}
  init -->|否| fixInit[查重力 外参 平面约束]
  init -->|是| track{跟踪稳定?}
  track -->|否| fixTrack[查退化 Reset 与重影]
  track -->|是| loop{回环与 finish 正常?}
  loop -->|否| fixLoop[查 STD ICP 队列与 GBA]
  loop -->|是| perf[再查实时性与负载]
```

## 1. 节点起来了但完全没轨迹

检查：

1. `ros2 topic hz /livox/lidar` 与 IMU 话题是否有数据
2. 点云是否含 `timestamp`
3. YAML 是否挂到名为 `voxelslam` 的节点
4. 终端是否打印 `Time0` 和 `scale_gravity_`

若一直没有 `Time0`，IMU 回调没进来。若有 IMU 但没有后续输出，多半卡在 `syncPackages`，通常是点云时间与 IMU 时间对不齐。

## 2. 初始化反复失败

终端若反复出现重力和 `init time`，但 `/map_init` 对不齐：

| 观察 | 可能原因 |
| --- | --- |
| 重力模长不在 9.6–10.0 | IMU 单位、剧烈初始运动、外参错误 |
| `mn:` 最小特征值过小 | 环境缺三个方向的平面，或点太稀 |
| 地图明显扭曲 | 点时间单位错了，去畸变方向反了 |
| 初始化很慢 | `win_size` 过大，或 CPU 被其他进程占满 |

处理：

- 先让设备在有墙角的区域缓慢移动
- 核对 `extrinsic_rota` / `extrinsic_tran`
- 确认 `timestamp` 是相对纳秒还是绝对纳秒

## 3. 能初始化，但很快 Reset

`Reset` 表示连续 LIO 退化超过 `degrade_bound`。

常见场景：

- 电梯、长直走廊、空旷场地
- `blind` 太大，近处地面 / 墙被切掉
- 降采样过狠，匹配点不足
- 局部地图还没建稳就快速旋转

这不一定是程序崩溃。系统在主动放弃当前会话，并重新做 IMU 冷启动。等环境恢复后应重新初始化；若已加载旧地图，之后可靠回环重定位。

## 4. 轨迹平滑但地图重影

优先查外参和时间：

- 外参旋转错 90° 或轴反了，重影会非常整齐
- 点时间若被当成错误单位，运动时墙会拖影
- `point_notime = 1` 时快速运动必然拖影

其次才是局部 BA：`imu_coef` 过小、窗口内退化，也会让局部地图慢慢漂。

## 5. 回环从不触发

1. 是否真的回到旧地方，且视角变化可接受
2. `jud_default` 是否过高
3. `skip_near_num_` 是否把真正重访也跳过了
4. 关键帧是否根本没生成：长时间几乎不动
5. 历史会话是否加载成功

终端若打印 `Find Loop in session...` 但没有 `addedge`，说明分数过了，ICP 或漂移比没过。

## 6. 回环后地图被拉飞

这是误回环。立刻停图，不要继续扫。

检查：

- 是否在相似走廊里误匹配
- 第一次跨会话回环是否发生在退化区域
- `icp_eigval` 是否过低

误回环后的局部地图已经被 `loopUpdate` 重建，继续运行只会把错误世界系当成真值。

## 7. finish 之后没有最终地图

1. 确认参数真的设到 `/voxelslam`
2. 等待回环队列排空和 GBA 结束
3. 若初始化从未成功，`keyframes_` 可能为空，结束流程会直接返回
4. 全局线程若仍在做在线 keyframe BA，需要等到 `gba_handshake_` 完成

## 8. 多会话加载失败

1. `save_path` 是否指向已有历史会话的根目录；缺末尾 `/` 时程序会自动补上
2. 历史目录下是否同时有 PCD 和 `alidarState.txt`
3. `previous_map` 格式是否为 `name:score`
4. 会话名是否写错

只拷贝 PCD、不拷贝位姿文件，无法恢复历史轨迹和回环库。

## 9. 组件加载失败

1. `ros2 component types | grep VoxelSlamNode`
2. container 是否为 `component_container_mt`
3. 插件名必须是 `VoxelSlamNode`，不是 `voxelslam`
4. 工作空间是否已 `source`

独立可执行文件 `voxelslam` 与 component 是同一套节点代码。launch 默认走 container，不走这个可执行文件。

## 10. 性能不够实时

先降负载，再考虑改代码：

1. 增大 `down_size`
2. 增大 `voxel_size`
3. 减小 `thread_num` 到接近物理核数，避免过并行
4. 关闭 RViz 或降低点云发布频率需求
5. 确认没有同时开多个建图实例

论文在笔记本上的单帧总耗时不能直接套到当前机器。先看本机上初始化、LIO、局部 BA 哪一段变慢。
