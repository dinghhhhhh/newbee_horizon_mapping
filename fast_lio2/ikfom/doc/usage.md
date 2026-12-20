# 怎么接一个模型

头文件：

```cpp
#include <ikfom/esekfom.hpp>
```

状态用 `manifold_toolkit` 的 `MTK_BUILD_MANIFOLD` 拼。类型名里不能有逗号，带逗号的模板先 `typedef`。宏必须写在函数外面。

```cpp
using Vec1 = mtk::vect<1, double>;

MTK_BUILD_MANIFOLD(Position, ((Vec1, value)))
```

`Position::DOF` 是切空间维数，协方差是这个大小。`Position::DIM` 是 `f(x, u)` 的行数。`vect` 和 `SO3` 上两者相等，`S2` 是 `DOF = 2`、`DIM = 3`。

滤波器：

```cpp
esekfom::Esekf<Position, 1, Position, Position, 1> filter;
```

五个模板参数依次是状态、过程噪声维数、输入、测量、测量噪声维数。后三个可以省略，但测量噪声维数的默认值是 0。用 `updateIterated` 时要把它写成和 `R` 一致的维数，否则 `h_v R h_vᵀ` 是空矩阵。

## 模型函数

`init` / `initDynShare` 接收函数指针，签名必须一致，不能用带捕获的 lambda。

```cpp
// f:    DIM × 1
// f_x:  DIM × DOF
// f_w:  DIM × 过程噪声维数
// h:    预测测量
// h_x:  测量对状态的雅可比，行数是测量 DOF，列数是状态 DOF
// h_v:  测量对噪声的雅可比
```

`predict` 的 `dt`、`Q`，以及 `updateIterated` 的 `z`、`R`，都是非 const 引用，调用前先放进变量。

`init*` 会调用 `build_vect_state`、`build_SO3_state`、`build_S2_state`。这两步之后才能 `predict`。整体替换状态用 `changeX`，替换协方差用 `changeP`。`changeX` 发现索引表是空的会重新建表。

读结果用 `getX()`、`getP()`。

## 一组最小调用

下面这段是常值位置、直接观测位置。完整可运行文件在 [examples/euclidean_tracking.cpp](../examples/euclidean_tracking.cpp)，旋转和角速度在 [examples/rotation_tracking.cpp](../examples/rotation_tracking.cpp)。预测和更新各自在算什么见 [algorithm.md](algorithm.md)。

```cpp
Eigen::Matrix<double, 1, 1> f(Position &, const Position &)
{
    return Eigen::Matrix<double, 1, 1>::Zero();
}

Eigen::Matrix<double, 1, 1> f_x(Position &, const Position &)
{
    return Eigen::Matrix<double, 1, 1>::Zero();
}

Eigen::Matrix<double, 1, 1> f_w(Position &, const Position &)
{
    return Eigen::Matrix<double, 1, 1>::Identity();
}

Position h(Position &state, bool &valid)
{
    valid = true;
    return state;
}

Eigen::Matrix<double, 1, 1> h_x(Position &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 1, 1>::Identity();
}

Eigen::Matrix<double, 1, 1> h_v(Position &, bool &valid)
{
    valid = true;
    return Eigen::Matrix<double, 1, 1>::Identity();
}

double limit[Position::DOF] = {1e-9};
filter.init(f, f_x, f_w, h, h_x, h_v, /*maximum_iteration=*/4, limit);

Position prior;
prior.value[0] = 0.0;
filter.changeX(prior);

double dt = 0.1;
Eigen::Matrix<double, 1, 1> Q;
Q << 1.0;
filter.predict(dt, Q, prior);

Position measurement;
measurement.value[0] = 1.0;
Eigen::Matrix<double, 1, 1> R;
R << 1.0;
filter.updateIterated(measurement, R);
```

`h_x` 或 `h` 把 `valid` 置假时，这一轮更新跳过。每一轮都无效，则 `getX()` 和 `getP()` 保持调用前的值。

变维测量用 `initDynShare` 和 `updateIteratedDynShare`。回调填写 `DynShareDataStruct` 的 `z_`、`h_`、`h_x_`、`h_v_`、`r_`。这个更新函数会向标准输出打印迭代次数。
