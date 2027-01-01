# 回环与全局建图

前端保证实时位姿，回环和全局建图负责长期一致性和多会话拼接。

## 1. 回环输入

局部 BA 每边缘化一帧，就向 `buf_lba2loop_` 推一个 `ScanPose`。回环线程按扫描顺序消费，而不是按原始 LiDAR 帧直接消费。因此：

- 回环频率低于 10 Hz
- 关键帧几何来自已经过局部 BA 的窗口点云
- PGO 节点是扫描，不是关键帧

## 2. 关键帧生成

回环线程维护 `bl_local`，长度达到 `win_size_` 后：

1. 比较当前扫描与上一关键帧扫描的转角和位移
2. 若转角 `< 5°` 且位移 `< 0.1 m`，丢掉最老扫描，不生成关键帧
3. 否则把窗口内各帧变到当前扫描坐标系，合并、降采样
4. 生成 `Keyframe`，点云存在关键帧局部系
5. 用合并点云提取 STD 描述子

关键帧的 `id` 等于该关键帧对应扫描在会话中的序号，后续 PGO 靠这个 id 把关键帧位姿同步回扫描位姿。

## 3. STD / BTC 描述子

论文写的是 BTC（Binary Triangle Combined）。当前代码主体是同一脉络的 `StdManager`：先提平面，再提二进制特征和三角描述子。

Mid360 默认参数在 `btc_config.cpp`，不走 YAML。关键项：

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `voxel_size_` | 1.0 | 描述子地图根体素 |
| `skip_near_num_` | 30 | 忽略过近的历史关键帧，避免把相邻帧当回环 |
| `candidate_num_` | 20 | 候选数量 |
| `similarity_threshold_` | 0.7 | 描述子相似度 |
| `icp_threshold_` | 0.15 | 描述子阶段几何阈值 |

检索对每个会话各做一次，包括当前会话。命中后还要过 YAML 里的 `Loop.jud_default` 分数门限。

## 4. 几何校验

```mermaid
flowchart TD
  descHit[描述子命中] --> icp[icpNormal 点面 ICP]
  icp --> conv{收敛且法向特征值合格?}
  conv -->|否| drop[丢弃候选]
  conv -->|是| drift[计算 drift_p]
  drift --> session{当前会话还是跨会话?}
  session -->|当前会话| ratio{drift_p / span 小于 ratio_drift?}
  session -->|首次跨会话| reloc[直接接受并重定位]
  session -->|再次跨会话| prevRatio{drift_p / jours 小于 0.05?}
  ratio -->|否| drop
  ratio -->|是| addEdge[加回环边]
  prevRatio -->|否| drop
  prevRatio -->|是| addEdge
  reloc --> addEdge
```

描述子给出粗相对位姿后，`icpNormal` 做点-面 ICP：

- 目标云建 KD-tree
- 最多 20 次迭代
- 用法向一致性、点面距离筛选匹配
- 收敛后检查法向矩阵最小特征值是否大于 `Loop.icp_eigval`

ICP 失败则丢弃该候选。这一步对应论文“BTC 自带几何验证 + 三方向平面约束”。

## 5. 漂移比策略

ICP 成功后计算漂移距离 `drift_p`：把候选关键帧按回环相对位姿变到当前系，再和当前位姿比平移差。

### 当前会话回环

```text
span = 当前关键帧行程 - 候选关键帧行程
接受条件: drift_p / span < Loop.ratio_drift
```

Mid360 配置里 `ratio_drift = 0.01`，比论文举例的更严或同量级，取决于场景。只有同时满足：

- 距上次优化的关键帧计数 `> Loop.curr_halt`
- `drift_p > 0.10 m`

才会真正触发 ISAM2。小漂移只加边、不立刻重建地图。

### 跨会话：第一次连上某历史会话

这是重定位。代码不做漂移比，直接：

- 标记需要重建多会话图 `isGraph = true`
- 触发优化
- 置 `g_update_ = 1`，让后续局部 BA 再估一次重力

第一次跨会话回环如果错了，后面整条轨迹都会被拉歪，所以描述子分数和 ICP 必须可靠。

### 跨会话：再次回到同一历史会话

```text
接受条件: drift_p / jours[id] < 0.05
触发优化: 计数 > Loop.prev_halt 且 drift_p > 0.25 m
```

这里的行程是“距上次与该会话对齐后又走了多远”，优化后会被清零。

## 6. 位姿图

节点是各连通会话的扫描位姿，边有三类：

| 边 | 来源 | 噪声 |
| --- | --- | --- |
| Prior | 当前图第一帧 | 很小的固定方差 |
| 里程计边 | 相邻扫描相对位姿 | 由局部 BA Hessian 转成的 `v6` |
| 回环边 | ICP 相对位姿 | 固定对角方差 |

`buildGraph` 在首次跨会话连通时，把多个会话拼成一张图。ISAM2 更新 1 次后再额外迭代 5 次。

优化后：

1. 回写所有相关会话的扫描位姿
2. 关键帧位姿跟随对应扫描
3. 计算最后一帧优化前后的增量 `dx_`
4. 用最近 5 个关键帧重建 `map_loop_`
5. 更早的关键帧进入 KD-tree，供 `keyframeLoading` 使用

`dx_` 随后由里程计线程施加到：

- 已边缘化但尚未进图的扫描
- 当前滑动窗口
- 当前状态 `x_curr_`

这与论文 Fig. 5 一致：图内节点用 PGO 结果，图外节点用最后一帧的修正量外推。

## 7. 地图重建

`loopUpdate` 做的不是“把旧地图拧一下”，而是重建：

1. 释放旧 `surf_map_`
2. 接管 `map_loop_`
3. 用优化后位姿重写轨迹
4. 把待处理扫描和当前窗口重新切进体素
5. 再做一次 `recut`

重建期间里程计会短暂停在 `loopUpdate`。这是回环后局部地图能重新对齐的原因。

## 8. 在线全局建图

`thdGlobalmapping` 在会话进行中持续工作：

```mermaid
flowchart TD
  kfWin[关键帧窗口 size=10 stride=5] --> hba[hbaAddEdge 纯雷达 BA]
  hba --> submap[子图 Keyframe]
  hba --> edges[相对边 gba_edges1_]
```

窗口内第一帧位姿作为子图坐标原点。BA 使用 `OctreeGBA`，体素参数来自 `GBA.*`。在线阶段 `max_iter = 1`，优先保证跟得上关键帧产生速度。

相邻窗口重叠 5 帧，是为了让子图之间有足够共视。

## 9. 会话结束的分层优化

```mermaid
flowchart TD
  finish[finish 且回环队列空] --> rebuildGraph[用全部回环边重建位姿图]
  rebuildGraph --> handshake[发起 gba_handshake]
  handshake --> remain[剩余关键帧做成子图]
  remain --> submapBa[连通子图全局 BA]
  submapBa --> edges2[写入 gba_edges2]
  edges2 --> topDown[topDownProcess 加回扫描级位姿图]
  topDown --> isam[最终 ISAM2]
  isam --> publish[回写位姿并发布全局地图]
```

`finish=true` 且回环队列空后：

1. 用全部回环边重建最终位姿图
2. 发起 `gba_handshake_`，等待全局线程完成或在 `stop()` 时中止
3. 全局线程把剩余关键帧继续做成子图，再对所有连通子图做全局 BA，迭代次数为 `GBA.total_max_iter`
4. 子图 BA 同样走由粗到精：先用 GBA 自己的体素阈值，最后一轮切回局部地图阈值
5. 子图之间的相对边写入 `gba_edges2_`
6. `topDownProcess` 把 `gba_edges1_` 和 `gba_edges2_` 加回扫描级位姿图，再做一次 ISAM2
7. 回写扫描和关键帧，发布全局轨迹和地图

这就是论文的 bottom-up + top-down：

- bottom-up：扫描 → 关键帧 → 子图 → 全局，降低变量维度
- top-down：把高层优化得到的约束传回扫描位姿

全局 BA 不含 IMU 因子，因为此时要的是地图几何一致性，而不是再估速度和偏置。

## 10. 多会话

`General.previous_map` 格式：

```text
session_a:0.45,session_b:0.50
```

名字前加 `#` 可跳过。加载后，历史会话进入 `multimap_scan_poses_` / `multimap_keyframes_`，当前会话排在最后。回环检索会扫过所有已加载会话。

多会话成功的标志不是“当前轨迹自己闭合”，而是当前会话被第一次跨会话回环拉进旧地图世界系。之后局部建图的关键帧回载会持续提供跨会话长期约束。

## 11. 落盘内容

`General.is_save_map = 1` 时：

| 文件 | 内容 |
| --- | --- |
| `save_path/bagname/<id>.pcd` | 边缘化扫描，IMU 系 |
| `save_path/<session>/alidarState.txt` | 时间、位置、四元数、速度、偏置、重力、`v6` |
| `save_path/edge.txt` | 多会话回环边 |

历史会话加载依赖这些文件。只存 PCD、不存位姿，无法恢复多会话回环。
