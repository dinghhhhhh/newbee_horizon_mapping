# 流形运算

每个量有两套维数。`DOF` 是切空间维数，`boxplus`、`boxminus` 和协方差用它。`DIM` 是嵌入空间维数，`oplus` 用它。`vect` 和 `SO3` 上两者相等。`S2` 是 `DOF = 2`、`DIM = 3`。`SO2` 是 `DOF = 1`、`DIM = 2`。

| 类型 | `TYP` | `boxplus(δ)` | `x.boxminus(y)` |
| --- | --- | --- | --- |
| `vect` | 0 | `x + δ` | `x - y` |
| `S2` | 1 | 用切平面基底把二维 `δ` 变成旋转，作用在向量上 | 在 `y` 的切平面里求从 `y` 到 `x` 的角 |
| `SO3` | 2 | 右乘 `Exp(δ)` | `Log(y⁻¹ x)` |
| `SO2` | 3 | 角度相加 | 角度差，结果落在 `[-π, π]` |

`oplus` 的增量长度是 `DIM`。欧氏向量和 `SO3` 上它与 `boxplus` 相同。`S2` 的 `oplus` 直接收一个三维旋转向量。

## SO3

`SO3` 内部是单位四元数，构造时会归一化。`Exp`、`Log` 在 `src/mtkmath.hpp`。

```text
Exp(ω) = (cos(θ/2), sinc(θ/2) · ω / 2 的向量部分对应的四元数)
Log(q) = 2 atan2(||v||, w) · v / ||v||
```

`θ = ||ω||`。零附近用泰勒展开，避免除以很小的角。

右乘的意思是：误差写在机体坐标系里。`x.boxplus(δ)` 得到 `x * Exp(δ)`，`x.boxminus(res, y)` 把结果写进 `res`，数值是 `Log(y⁻¹ x)`。`exp(log(q))` 回到 `q`。增量足够小、不跨过 `π` 时，`boxplus` 再 `boxminus` 回到原来的 `δ`。

`A_matrix(ω)` 是右雅可比。`ω = 0` 时它是单位阵，并且 `A(ω) ω = ω`。`hat(v)` 是 `v` 的反对称矩阵，`hat(v) v = 0`。

## S2

`S2<标量, den, num, S2_typ>` 的模长是 `den/num`。`S2_typ` 为 1、2、3 时，默认方向分别沿 x、y、z。FAST-LIO 的重力是 `S2<double, 98090, 10000, 1>`，模长 9.809，沿 x。

切平面基底 `Bx` 是 `3×2`。`boxplus` 先算 `Bu = Bx δ`，再把向量左乘 `Exp(Bu)`。旋转不改变模长。两点重合时 `boxminus` 是 0。两点反向时，实现里把结果写成 `(3.1415926, 0)`，这个常数不是 `M_PI`。

`S2_typ` 只决定默认方向和基底怎么取。向量一旦离开默认轴，基底跟着当前向量走。

## 复合状态下标

`MTK_BUILD_MANIFOLD` 按成员顺序累加两个起点：

- `IDX`：切空间起点，按每个成员的 `DOF` 累加
- 成员上的 `DIM`：嵌入空间起点，按每个成员的 `DIM` 累加

成员类型是 `SubManifold`。它自己的 `DIM` 是嵌入起点，会挡住子类型原来的 `DIM`。要拿子流形自己的维数，用 `getDof`、`getDim`。

`vect` 和 `SO3` 不把两套起点拉开。中间夹一个 `S2` 之后，后面的成员就会错开。例如位置（`vect<3>`）、方向（`S2`）、速度（`vect<3>`）：

| 成员 | `IDX` | 嵌入起点 | `getDof` | `getDim` |
| --- | --- | --- | --- | --- |
| 位置 | 0 | 0 | 3 | 3 |
| 方向 | 3 | 3 | 2 | 3 |
| 速度 | 5 | 6 | 3 | 3 |

整状态 `DOF = 8`，`DIM = 9`。`boxplus` 用 `subvector`，按下标 `IDX` 切 `DOF` 长的增量。`oplus` 用 `subvector_`，按下标嵌入起点切 `DIM` 长的增量。

`build_vect_state`、`build_SO3_state`、`build_S2_state` 把对应成员记成 `(IDX, 嵌入起点)`。`vect` 再多记一个 `DOF`。`ikfom` 靠这三张表决定每一块雅可比怎么收。
