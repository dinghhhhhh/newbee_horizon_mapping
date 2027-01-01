# 运行流程

本文按时间顺序说明一次建图从启动到结束发生了什么。算法含义见 [algorithm.md](algorithm.md)。

## 总流程

```mermaid
flowchart TD
  startNode[VoxelSlamNode 启动] --> loadParam[读取 YAML 参数]
  loadParam --> startThreads[启动三线程]
  startThreads --> sync[同步 LiDAR 与 IMU]
  sync --> imuInit{IMU 初始化完成?}
  imuInit -->|否| sync
  imuInit -->|是| motionInit{运动初始化完成?}
  motionInit -->|否| collectWin[攒窗口并做 KD-tree LIO]
  collectWin --> baInit[粗到精 LI-BA]
  baInit -->|失败| resetInit[清空窗口继续初始化]
  resetInit --> sync
  baInit -->|成功| lio[LIO 估计当前帧]
  motionInit -->|是| lio
  lio --> window{窗口已满?}
  window -->|否| sync
  window -->|是| localBa[滑窗 BA 与边缘化]
  localBa --> loopThread[回环线程生成关键帧并检索]
  loopThread --> gbaThread[全局线程做 keyframe BA]
  localBa --> degrade{连续退化超限?}
  degrade -->|是| newSession[复位并开新会话]
  newSession --> sync
  degrade -->|否| finish{finish 为 true?}
  finish -->|否| sync
  finish -->|是| finalOpt[最终 PGO 与 top-down GBA]
```

## 1. 启动

1. `VoxelSlamNode` 声明并读取全部 ROS 参数，填入 `VoxelSlamConfig`。
2. 创建发布器、TF、订阅和 `finish` 定时器。
3. 构造 `VoxelSlamEngine`：写外参、噪声、体素阈值，必要时用 filesystem 创建 `save_path/bagname` 目录。
4. 启动回环线程、全局建图线程、里程计线程。

回环线程启动时会：

- 解析 `General.previous_map`
- 读取历史 `edge.txt`
- 加载历史会话 PCD / 位姿，重建关键帧和 STD 库

## 2. 传感器同步

```mermaid
flowchart TD
  syncStart[syncPackages] --> hasScan{已有当前扫描?}
  hasScan -->|否| takeCloud[从 SensorSync 取一帧点云]
  takeCloud --> scanEnd[用最大 curvature 得到扫描结束时间]
  hasScan -->|是| scanEnd
  scanEnd --> imuCover{最新 IMU 已覆盖扫描结束?}
  imuCover -->|否| waitImu[等待后续 IMU]
  waitImu --> imuCover
  imuCover -->|是| takeImu[取出覆盖该扫描的 IMU]
  takeImu --> imuEnough{IMU 多于 4 条?}
  imuEnough -->|否| failFrame[本帧同步失败]
  imuEnough -->|是| okFrame[同步成功]
```

里程计线程循环调用 `syncPackages`：

1. 若还没有当前扫描，从 `SensorSync` 取一帧，用点的最大 `curvature` 得到扫描结束时间。
2. 等到最新 IMU 时间超过扫描结束时间。
3. 取出覆盖该扫描的 IMU。IMU 少于等于 4 条则本帧失败。

同步失败时线程不空转死等，而是顺便做内存回收：释放待删八叉树、丢掉过远体素、收缩 `SlideWindow` 池。

## 3. IMU 初始化

`ImuEkf` 在 `init_flag_` 为假时只做 `imuInit`：

- 累计加速度、角速度均值
- 用 `-mean_acc * scale_gravity` 作为初始重力
- 样本数超过 30 后才进入后续流程

这一步 **假设初始化窗口内运动不能太大**。真正的运动初始化发生在后面的 LI-BA，而不是这里。若启动瞬间已经在剧烈晃动，前面的重力初值会偏差，后面要靠 BA 拉回来。

## 4. 运动初始化

`motion_init_flag == 1` 时，每来一帧：

1. IMU 去畸变
2. 降采样后做 KD-tree LIO
3. 发布当前轨迹
4. 保存原始点云、起始时间和 IMU

窗口满后调用 `MotionInitializer::motionInit`。成功则 `motion_init_flag = 0`，局部体素地图留给后续里程计；失败则 `systemReset`，清掉 `ImuEkf::init_flag_` 后重新攒窗并做 IMU 冷启动。

初始化成功的直观现象：

- 终端打印重力、残差下降比例、`init time`
- `/map_init` 出现对齐后的窗口地图

## 5. 正常跟踪：一帧扫描

初始化完成后，每帧固定走：

1. **预测与去畸变**：`odom_ekf_.process`
2. **降采样**：`down_size_`；点数少于 500 则改用一半体素边长
3. **点方差**：`varInit`
4. **LIO 更新**：`lioStateEstimation`
5. **发布**：`/map_scan`、`/map_path`、TF
6. **入窗**：状态、点云、IMU 预积分
7. **关键帧回载**：`keyframeLoading`
8. **切体素 / 再切分**：`cutVoxelMulti` + `multiRecut`；体素数少于 `thread_num` 时退回单线程
9. **退化计数**：连续失败则复位

此时局部 BA 还没跑。LIO 结果会先发出去，保证短时延迟；窗口优化在窗口满后进行。

## 6. 窗口满后的局部建图

`win_count_ >= win_size_` 时：

1. 若 `g_update_ == 2`，本轮 BA 同时优化重力；否则重力固定。
2. 滑窗 BA 修正 `x_buf_`。
3. 最老帧打包成 `ScanPose`，写入 `buf_lba2loop_`。
4. 用当前窗口状态更新 `x_curr_`。
5. 发布局部地图 `/map_cmap`。
6. `multiMargi` 边缘化最老帧。
7. 若 `General.is_save_map = 1`，把边缘化帧存成 PCD。
8. 滑动窗口，更新 `mp[]` 槽位映射。

`mp[]` 是环形索引：边缘化后，窗口槽位整体循环左移，避免每个体素里的点缓冲整体搬移。

## 7. 回环线程如何跟上前端

```mermaid
flowchart TD
  waitBuf[等待 buf_lba2loop_] --> takeScan[取出边缘化扫描]
  takeScan --> addGraph[加入 scan_poses 与里程计边]
  addGraph --> winFull{攒满 win_size?}
  winFull -->|否| waitBuf
  winFull -->|是| makeKf{需要生成关键帧?}
  makeKf -->|否| waitBuf
  makeKf -->|是| stdSearch[提取 STD 并检索]
  stdSearch --> scoreOk{分数过阈?}
  scoreOk -->|否| waitBuf
  scoreOk -->|是| icp[点面 ICP]
  icp --> icpOk{ICP 与漂移比通过?}
  icpOk -->|否| waitBuf
  icpOk -->|是| addLoop[加回环边]
  addLoop --> needOpt{需要 ISAM2?}
  needOpt -->|否| waitBuf
  needOpt -->|是| pgo[PGO 回写位姿]
  pgo --> rebuild[重建 map_loop]
  rebuild --> flag[loop_detect = 1]
  flag --> waitBuf
```

回环线程大部分时间在等 `buf_lba2loop_`。每取出一帧：

1. 加入当前会话 `scan_poses_`
2. 向 GTSAM 图加入里程计边
3. 攒满 `win_size_` 帧后尝试生成关键帧
4. 提取 STD，在当前和历史会话中检索
5. 分数过阈后做点-面 ICP
6. 按漂移比决定是否加回环边、是否触发 ISAM2

一旦 `isOpt` 成立：

- 回写扫描和关键帧位姿
- 用最近 5 个关键帧重建 `map_loop_`
- 置 `loop_detect_ = 1`

里程计线程在下一轮循环开头处理这个标志，完成地图切换。在 `loop_detect_ == 1` 期间，回环线程暂停消费新扫描，避免和地图重建打架。

## 8. 全局建图线程

全局线程看到新关键帧后：

1. 当前会话关键帧进入长度 10 的窗口
2. 窗口满则 `hbaAddEdge`，生成子图
3. 窗口弹出 5 帧，继续滑

会话结束时，回环线程发起 `gba_handshake_`，全局线程对所有连通子图做全局 BA，然后完成握手。回环线程在 `topDownProcess` 里等待，再把 GBA 产生的相对边加回位姿图做最终 ISAM2。若此时调用 `stop()`，握手会被中止，线程退出。

## 9. 退化复位与新会话

连续 LIO 退化超限后：

1. 当前窗口和局部地图清空，`ImuEkf` 回到未初始化状态
2. 尚未送入回环的扫描暂存到 `buf_lba2loop_tem_`
3. `reset_flag_ = 1`，重新进入初始化
4. 回环线程把旧会话封存，新会话名变成 `bagname + 序号`

这就是论文里电梯、长廊等退化场景的处理方式：先承认当前会话已经不可靠，再在环境恢复后重定位回旧地图。

## 10. 结束建图

```mermaid
flowchart TD
  setFinish[finish = true] --> odomExit[里程计线程退出并释放局部地图]
  odomExit --> drain[回环线程排空队列]
  drain --> handshake[发起 gba_handshake]
  handshake --> globalBa[全局线程做全局 BA]
  globalBa --> topDown[topDownProcess 最终 ISAM2]
  topDown --> saveMap{is_save_map = 1?}
  saveMap -->|是| writeFiles[写 alidarState.txt 与 edge.txt]
  saveMap -->|否| done[会话结束]
  writeFiles --> done
```

```bash
ros2 param set /voxelslam finish true
```

节点定时器读到该参数后置 `is_finish_`。随后：

1. 里程计线程退出主循环并释放局部地图
2. 回环线程在队列排空后退出，执行最终构图和 `topDownProcess`
3. 若 `is_save_map = 1`，写各会话 `alidarState.txt` 和 `edge.txt`

`finish` 只结束算法会话，不会自动杀掉 ROS 进程。需要停节点时再结束 launch 或 container。析构时 `stop()` 只清 `running_` 并中止 GBA 握手，不会在卸载路径上再跑最终优化。

## 11. 一帧数据的所有权

| 阶段 | 点云在哪 | 位姿在哪 |
| --- | --- | --- |
| 回调 | `SensorSync` 点云队列 | 无 |
| LIO 后 | `pvec_buf_`，IMU 系 | `x_curr_` / `x_buf_` |
| 边缘化后 | `ScanPose::pvec` | `ScanPose::x` |
| 关键帧 | `Keyframe::plptr`，关键帧局部系 | `Keyframe::x0` |
| 回环后 | 地图被重建 | 扫描 / 关键帧被 PGO 回写 |

开发时不要在回环线程还握着 `pvec` 时提前释放；代码在关键帧生成后会把已用扫描的 `pvec` 置空，以节省内存。
