# ikfom

流形上的误差状态迭代卡尔曼滤波，头文件库。命名空间是 `esekfom`，类名是 `Esekf`。FAST-LIO 用它融合 IMU 和激光点到面残差：旋转、外参旋转和重力在切空间上更新，协方差也放在切空间上。

状态的流形运算来自 `manifold_toolkit`（命名空间 `mtk`）。本包依赖它。

算法来自香港大学 MaRS 实验室的 [IKFoM](https://github.com/hku-mars/IKFoM)（Dongjiao He）。论文：[Kalman Filters on Differentiable Manifolds](https://arxiv.org/abs/2102.03804)。

## 在 FAST-LIO 里怎么用

状态定义在 `fast_lio/src/use_ikfom.hpp`。滤波器是

```cpp
#include <ikfom/esekfom.hpp>

esekfom::Esekf<StateIkfom, 12, InputIkfom> kf;
```

模板参数依次是状态流形、过程噪声维数、输入流形。`12` 对应陀螺噪声、加计噪声、陀螺零偏随机游走、加计零偏随机游走各 3 维。成员名都带下划线。

`StateIkfom` 的成员、切空间维数（`DOF`）和在误差状态里的起始下标：

| 成员 | 类型 | DOF | 误差状态下标 | 含义 |
| --- | --- | --- | --- | --- |
| `pos_` | `vect3` | 3 | 0 | 位置 |
| `rot_` | `SO3` | 3 | 3 | 姿态 |
| `offset_r_l_i_` | `SO3` | 3 | 6 | 雷达相对 IMU 的旋转 |
| `offset_t_l_i_` | `vect3` | 3 | 9 | 雷达相对 IMU 的平移 |
| `vel_` | `vect3` | 3 | 12 | 速度 |
| `bg_` | `vect3` | 3 | 15 | 陀螺零偏 |
| `ba_` | `vect3` | 3 | 18 | 加计零偏 |
| `grav_` | `S2` | 2 | 21 | 重力，模长固定为 9.809 |

误差状态一共 23 维，协方差是 `23×23`。状态在嵌入空间里是 24 维：两个 `SO3` 的切空间仍是 3 维，重力向量是 3 个数、切空间只有 2 维。所以 `getF` 返回 `24×1`，`dfDx` 是 `24×23`，`dfDw` 是 `24×12`。`getF` 的排列：0:3 速度，3:6 去零偏角速度，12:15 是 `R(a - ba) + g`，其余为 0。

一次扫描里的调用顺序：

1. `ImuProcess` 对每个 IMU 间隔调用 `predict(dt, Q, in)`。`in` 的成员是 `acc_` 和 `gyro_`。`Q` 的四块对角依次是 `cov_gyr_`、`cov_acc_`、`cov_bias_gyr_`、`cov_bias_acc_`，来自 yaml 的 `gyr_cov`、`acc_cov`、`b_gyr_cov`、`b_acc_cov`。`processNoiseCov()` 只是 `Q` 的初值，每次 `predict` 前都会被这四块盖掉。
2. 点云去畸变读 `getX()`，用传播后的位姿把点投到扫描结束时刻。
3. `lidar_inertial_odometry.cpp` 调用 `updateIteratedDynShareModified(kLaserPointCov, solve_time)`。测量维数等于有效点数，每次迭代由 `LidarInertialOdometry::shareModel` 重算。它转到 `matchAndFill`。

`matchAndFill` 把每个点变到世界系，在 ikd-Tree 里找平面，残差是点到面的有符号距离。`h_x_` 只有 12 列，对应 `pos_`、`rot_`、`offset_r_l_i_`、`offset_t_l_i_`。速度、零偏和重力不直接进这帧的测量雅可比，靠过程模型和下一次传播带过去。关闭外参估计时，外参那 6 列写成 0。

初始化在 `ImuProcess::imuInit`：重力方向取静止加计的反方向，写入 `grav_` 时 `S2` 归一化到模长 9.809。陀螺零偏取均值，外参写入 `offset_r_l_i_`、`offset_t_l_i_`，再用 `changeX` / `changeP` 放进滤波器。

## 目录

```
ikfom/
  include/ikfom/esekfom.hpp   预测、迭代更新、状态和协方差读写
  include/ikfom/util.hpp      标量类型检查
  doc/algorithm.md            预测和迭代更新在算什么
  doc/usage.md                怎么定义状态并接上模型
  examples/euclidean_tracking.cpp
  examples/rotation_tracking.cpp
  test/test_ikfom.cpp
```

预测、更新和收敛条件见 [doc/algorithm.md](doc/algorithm.md)。接一个自己的模型见 [doc/usage.md](doc/usage.md)。

`esekfom.hpp` 包含 `manifold_toolkit` 的 `vect`、`SO3`、`S2`、`start_idx.hpp` 和 `build_manifold.hpp`。`predict` 和 `update` 只对 `vect`（`TYP` 0）、`S2`（`TYP` 1）、`SO3`（`TYP` 2）填切空间雅可比。

## 滤波器接口

模型是函数指针，签名必须一致，不能用带捕获的 lambda。

```cpp
// f:     DIM × 1，状态在嵌入空间中的导数
// f_x:   DIM × DOF
// f_w:   DIM × process_noise_dof
void initDynShare(f, f_x, f_w, h_dyn_share, maximum_iteration, limit[DOF]);
```

`limit[i]` 是第 `i` 个误差分量的收敛阈值。FAST-LIO 把 23 维都设成 `0.001`，迭代上限来自参数 `max_iteration`（代码缺省 4，`mid360.yaml` 是 3）。

`getX()`、`getP()` 只读。整体替换用 `changeX`、`changeP`。`changeX` 发现三个索引表都空时会重新 `build_*`。

### 预测

`predict(dt, Q, input)`：

1. `x.oplus(f(x, u), dt)` 推名义状态。
2. 把 `f_x`、`f_w` 从 `DIM` 行收成 `DOF` 行。欧氏块直接拷贝。`SO3` 块乘右雅可比 `A(-f dt)`。`S2` 块用更新前的 `S2_Mx` 和更新后的 `S2_Nx_yy`，把三维导数投到二维切空间。
3. `F = I + dt * f_x_final`，其中 `SO3`、`S2` 的对角块换成上面的流形雅可比。
4. `P ← F P Fᵀ + (dt f_w) Q (dt f_w)ᵀ`。

`Q` 是 `process_noise_dof × process_noise_dof`，调用方持有，滤波器不保存。

### 迭代更新

一次迭代做这些事：

1. `dx = x ⊟ x_propagated`，把当前估计和本帧传播值的差变到切空间。
2. 协方差从传播点搬到当前线性化点：`SO3` 乘 `A(dx)ᵀ`，`S2` 乘 `Nx Mx`。
3. 状态维数大于测量维数时，`K = P Hᵀ (H P Hᵀ + Hᵥ R Hᵥᵀ)⁻¹`。测量维数更大时走信息形式，避免对庞大的 `H P Hᵀ` 求逆。
4. `δx = K (z ⊟ h(x)) + (K H - I) dx`。第二项把“线性化点已经离开传播值”补回去，这是迭代误差状态滤波和单次更新的差别。
5. `x.boxplus(δx)`。每个 `|δxᵢ| ≤ limit[i]` 记一次收敛。

连续收敛两次，或到达最大迭代次数，才用最后一步的 `K`、`H` 和流形雅可比写回 `P`。测量回调把 `valid` 置假时，这一轮跳过。

测量形式和对应的 `init` / `update`：

| 测量 | 注册 | 更新 |
| --- | --- | --- |
| 维数固定的流形，`h`、`h_x`、`h_v` 分开给 | `init` | `updateIterated(z, R)` |
| 同上，一个回调同时填 `z`、`h`、`h_x`、`h_v`、`R` | `initShare` | `updateIteratedShare()` |
| 维数随帧变化的欧氏向量 | `initDyn` | `updateIteratedDyn(z, R)` |
| 同上，一个回调填 `DynShareDataStruct` | `initDynShare` | `updateIteratedDynShare()` |
| 运行时才确定的流形测量 | `initDynRuntime` / `initDynRuntimeShare` | `updateIteratedDynRuntime` / `updateIteratedDynRuntimeShare` |

`ShareDataStruct` 用于固定流形测量。`DynShareDataStruct` 用于变维欧氏测量，里面有 `z_`、`h_`、`h_x_`、`h_v_`、`r_`，以及 `valid_` 和 `converge_`。`h_dyn_share_` 的返回类型是 `void`，结果写进这个结构。

FAST-LIO 注册的是 `initDynShare(getF, dfDx, dfDw, shareModel, max_iteration, limit)`，更新却调用 `updateIteratedDynShareModified(R, solve_time)`。这个函数按本系统写死了两件事：`R` 是所有点共用的标量（`kLaserPointCov`，0.001），`h_x_` 只有前 12 列。残差已经放在 `h_` 里（点到面距离取负，等价于测量值 0 减去预测距离）。点很多时，它计算 `(P/R)⁻¹` 的左上 `12×12` 加上 `HᵀH`，再求一次 23 维逆。迭代进行到倒数第二轮仍未收敛时，会把 `converge_` 强制设为真，让最后一轮照常更新协方差。

`esekfom.hpp` 里 `USE_sparse` 默认关闭，矩阵都是稠密的。打开后部分增益计算走 `Eigen::Sparse`，修改版更新没有完整的稀疏分支。

## 编译

在仓库根目录：

```bash
colcon build --symlink-install --packages-select ikfom
./build/ikfom/euclidean_tracking
./build/ikfom/rotation_tracking
./build/ikfom/ikfom_tests
```

`colcon test --packages-select ikfom` 也会跑 `ikfom_tests`。示例不读外部数据，轨迹是程序里写死的。

依赖 `manifold_toolkit`、Eigen3、Boost 和 C++17。库目标是 `ikfom::ikfom`，`INTERFACE` 库。链接它会同时带上 `manifold_toolkit` 的头文件路径。
