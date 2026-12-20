# 算法原理

`ikfom` 是误差状态迭代卡尔曼滤波。名义状态放在流形上，协方差和更新量放在切空间里。预测用 `oplus` 沿嵌入空间的导数往前走，更新用 `boxplus` / `boxminus` 在切空间里修正。

状态怎么拼、`DOF` 和 `DIM` 的差别见 [usage.md](usage.md)。下面只讲 `Esekf::predict` 和 `Esekf::updateIterated*` 在做什么。实现在 `include/ikfom/esekfom.hpp`。

## 预测

连续模型由调用方提供：

- `f(x, u)`：`DIM × 1`，嵌入空间里的导数
- `f_x(x, u)`：`DIM × DOF`
- `f_w(x, u)`：`DIM ×` 过程噪声维数

`predict(dt, Q, u)` 先做

```text
x ← x ⊕ (f(x, u) · dt)
```

`⊕` 是 `oplus`。欧氏分量和 `SO3` 上它与 `boxplus` 相同。`S2` 接收的是三维旋转向量，把定长向量转过去，模长不变。

协方差仍在 `DOF` 维切空间上。`f_x`、`f_w` 先从 `DIM` 行收成 `DOF` 行：

- `vect`：对应行直接拷贝
- `SO3`：右乘右雅可比 `A(-f dt)`
- `S2`：用传播前的 `S2_Mx` 和传播后的 `S2_Nx_yy`，把三维导数投到二维切平面

状态转移在切空间里是 `F`。它从单位阵出发，`SO3` 的对角块换成 `Exp(-f dt)`，`S2` 的对角块换成 `Nx R Mx`，然后再加上 `dt` 乘收好的 `f_x`。过程噪声项是 `dt · f_w`。

```text
P ← F P Fᵀ + (dt f_w) Q (dt f_w)ᵀ
```

`Q` 由调用方保存，滤波器不拷贝一份。`dt` 和 `Q` 都是非 const 引用，必须传变量，不能传临时量。

`vect`、`SO3`、`S2` 在 `init*` 里记进索引表。没调用 `init*` 就 `predict`，这些行不会被填上。

## 迭代更新

一次更新从一个已经传播好的状态 `x_propagated` 和协方差 `P_propagated` 出发。每一轮都把 `P` 拨回 `P_propagated`，再在当前线性化点上重算。

1. `dx = x ⊟ x_propagated`。
2. 把协方差从传播点搬到当前点。`SO3` 左乘 `A(dx)ᵀ`，`S2` 左乘 `Nx Mx`。欧氏分量不动。
3. 算增益。状态维数大于测量维数时用
   `K = P Hᵀ (H P Hᵀ + Hᵥ R Hᵥᵀ)⁻¹`。
   测量维数不小于状态维数时用信息形式，避免对 `H P Hᵀ` 求逆：
   `K = (Hᵀ R⁻¹ H + P⁻¹)⁻¹ Hᵀ R⁻¹`，其中 `R⁻¹` 已经含 `Hᵥ`。
4. 误差状态增量是
   `δx = K (z ⊟ h(x)) + (K H - I) dx`。
   第一项是当前点上的新息。第二项把“线性化点已经离开传播值”补回去。迭代误差状态滤波和只更新一次的差别就在这里。
5. `x ← x ⊞ δx`。

`|δx|` 的每个分量都不大于 `limit[i]`，记一次收敛。连续收敛两次，或者循环走到 `maximum_iteration - 1`，才用最后一轮的 `K`、`H` 和流形雅可比写回 `P`。在这之前 `P` 每轮都从 `P_propagated` 重来，所以半截迭代不会把协方差改掉。

循环下标从 `-1` 开始，实际最多跑 `maximum_iteration + 1` 轮。测量函数把 `valid` 置假时，这一轮不做 `boxplus`。若每一轮都无效，状态和协方差保持进入 `update` 之前的值。

`z ⊟ h(x)` 对欧氏测量就是减法。对 `SO3`，`z.boxminus(h)` 是 `Log(h⁻¹ z)`，和右乘 `Exp(δ)` 的 `boxplus` 一致。

## 测量怎么送进来

滤波公式相同，差别只是 `H`、`h(x)`、`R` 从哪来。

| 注册 | 更新 | 测量 |
| --- | --- | --- |
| `init` | `updateIterated(z, R)` | 维数固定的流形，`h`、`h_x`、`h_v` 分开给 |
| `initShare` | `updateIteratedShare()` | 同一个回调里填 `z_`、`h_x_`、`h_v_`、`r_`，并返回 `h(x)` |
| `initDyn` | `updateIteratedDyn(z, R)` | 行数随帧变化的欧氏向量 |
| `initDynShare` | `updateIteratedDynShare()` | 回调填 `DynShareDataStruct` |
| `initDynRuntime` | `updateIteratedDynRuntime` | 调用更新时才给出测量流形 |
| `initDynRuntimeShare` | `updateIteratedDynRuntimeShare` | 同上，雅可比由回调填 |

`DynShareDataStruct` 的字段是 `z_`、`h_`、`h_x_`、`h_v_`、`r_`、`valid_`、`converge_`。`h_` 在这里是预测测量本身，新息是 `z_ - h_`。`updateIteratedDynShare` 结束时会向标准输出打印迭代次数。

FAST-LIO 注册的是 `initDynShare`，真正调用的是 `updateIteratedDynShareModified`。它把 `R` 收成所有点共用的一个标量，并且只使用 `h_x_` 的前 12 列（位置、姿态、外参旋转、外参平移）。点很多时走信息形式，在 `P/R` 的逆上加 `HᵀH`。这是按 FAST-LIO 的 23 维状态写死的，换一个状态布局不能直接用。

`USE_sparse` 默认关闭。打开后一部分增益用 `Eigen::Sparse`，修改版更新没有完整的稀疏分支。
