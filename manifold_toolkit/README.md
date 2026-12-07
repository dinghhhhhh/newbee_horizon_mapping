# manifold_toolkit

流形工具，头文件库。命名空间是 `mtk`。它提供向量、旋转、定长方向这些基本流形，并用 `MTK_BUILD_MANIFOLD` 拼成复合状态。协方差放在切空间上，加减通过 `boxplus` / `boxminus` 完成。

代码沿用不来梅大学的 MTK（Christoph Hertzberg）。论文：[Integrating Generic Sensor Fusion Algorithms with Sound State Representations through Encapsulation of Manifolds](https://arxiv.org/abs/1107.1119)。

本包不做滤波。流形上的迭代卡尔曼滤波在 `ikfom`，它依赖本包。

## 目录

```
manifold_toolkit/
  include/manifold_toolkit/build_manifold.hpp   MTK_BUILD_MANIFOLD
  include/manifold_toolkit/start_idx.hpp        按成员指针取协方差子块、子向量
  include/manifold_toolkit/src/sub_manifold.hpp
  include/manifold_toolkit/src/mtkmath.hpp      SO(3) 的 exp、log、右雅可比
  include/manifold_toolkit/src/vectview.hpp
  include/manifold_toolkit/types/vect.hpp       vect、matrix、Scalar、PositiveScalar
  include/manifold_toolkit/types/son.hpp        SO2、SO3
  include/manifold_toolkit/types/s2.hpp         定长向量，重力用这个
  doc/manifold.md                               boxplus、S2 和复合下标
  doc/usage.md                                  怎么拼状态并取子块
  examples/pose_increment.cpp
  examples/direction_tilt.cpp
  test/test_manifold.cpp
```

`boxplus`、`S2` 的切平面，以及 `S2` 怎样把切空间下标和嵌入空间下标错开，见 [doc/manifold.md](doc/manifold.md)。拼状态和取子块见 [doc/usage.md](doc/usage.md)。

入口：

```cpp
#include <manifold_toolkit/build_manifold.hpp>
#include <manifold_toolkit/types/vect.hpp>
#include <manifold_toolkit/types/son.hpp>
#include <manifold_toolkit/types/s2.hpp>
```

## 切空间

每个子流形有两个维数。`DOF` 是切空间维数，协方差、`boxplus`、`boxminus` 用它。`DIM` 是嵌入空间维数，连续时间导数按它排。

| 类型 | `TYP` | DOF | DIM | `boxplus` |
| --- | --- | --- | --- | --- |
| `vect<D>` | 0 | D | D | 向量加 |
| `S2` | 1 | 2 | 3 | 切平面上的二维增量转成旋转，作用在向量上 |
| `SO3` | 2 | 3 | 3 | 右乘 `Exp(δ)` |
| `SO2` | 3 | 1 | 2 | 角度相加，`boxminus` 结果落在 `[-π, π]` |

`SO3` 内部是单位四元数。`x.boxplus(δ)` 等于 `x * Exp(δ)`，`x.boxminus(y)` 等于 `Log(y⁻¹ x)`。`Exp` / `Log` 在 `mtkmath.hpp`。

`S2<标量, den, num, S2_typ>` 表示模长为 `den/num` 的三维向量，自由度是 2。`S2_typ` 为 1、2、3 时，默认向量分别沿 x、y、z。FAST-LIO 写成 `S2<double, 98090, 10000, 1>`，模长 9.809。

`oplus` 的增量维数是 `DIM`。欧氏向量和 `SO3` 上它与 `boxplus` 相同。`S2` 的 `oplus` 接收三维旋转向量，直接旋转这个向量。

## 复合流形

`MTK_BUILD_MANIFOLD` 生成 `boxplus`、`boxminus`、`oplus`，以及 `build_vect_state`、`build_SO3_state`、`build_S2_state`。宏用双层括号。类型名里不能有逗号，所以先 `typedef`。

FAST-LIO 的状态在 `fast_lio/src/use_ikfom.hpp`，成员名带下划线。下面是同一套宏，只列出和子块示例有关的字段；完整定义以那个头文件为准。

```cpp
typedef mtk::vect<3, double> vect3;
typedef mtk::SO3<double> SO3;
typedef mtk::S2<double, 98090, 10000, 1> S2;

MTK_BUILD_MANIFOLD(StateIkfom,
((vect3, pos_))
((SO3, rot_))
((vect3, vel_))
((S2, grav_))
);
```

成员指针可以拿子块，状态加字段后下标不用手改。过程噪声在同一头文件里是 `ProcessNoiseIkfom`，成员是 `ng_`、`na_`、`nbg_`、`nba_`：

```cpp
mtk::setDiagonal<ProcessNoiseIkfom, vect3, 0>(cov, &ProcessNoiseIkfom::ng_, 0.0001);
mtk::subblock(P, &StateIkfom::rot_, &StateIkfom::pos_);
mtk::subvector(dx, &StateIkfom::vel_);
```

`get_cov<T>::type` 是 `T::DOF × T::DOF` 的协方差矩阵类型。

## 编译

在仓库根目录：

```bash
colcon build --symlink-install --packages-select manifold_toolkit
./build/manifold_toolkit/pose_increment
./build/manifold_toolkit/direction_tilt
./build/manifold_toolkit/manifold_toolkit_tests
```

`colcon test --packages-select manifold_toolkit` 也会跑 `manifold_toolkit_tests`。示例不读外部数据。

依赖 Eigen3、Boost（流形宏用 Boost.Preprocessor，`mtkmath.hpp` 用 `boost::math`）和 C++17。库目标是 `manifold_toolkit::manifold_toolkit`，`INTERFACE` 库，链接它即可带上头文件路径。
