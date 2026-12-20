# 怎么拼一个状态

头文件：

```cpp
#include <manifold_toolkit/build_manifold.hpp>
#include <manifold_toolkit/types/vect.hpp>
#include <manifold_toolkit/types/son.hpp>
#include <manifold_toolkit/types/s2.hpp>
```

`build_manifold.hpp` 已经带上 `start_idx.hpp`。类型名里不能有逗号，带逗号的模板先 `typedef`。`MTK_BUILD_MANIFOLD` 必须写在函数外面。

```cpp
using Vec3 = mtk::vect<3, double>;
using Rotation = mtk::SO3<double>;

MTK_BUILD_MANIFOLD(Pose, ((Vec3, position))((Rotation, rotation)))
```

双层括号不能省。生成的 `Pose` 有 `position`、`rotation`，以及 `DOF`、`DIM`、`boxplus`、`boxminus`、`oplus`。

## 加一个增量

`boxplus` 和 `oplus` 接收固定长度的列向量，参数必须是可写的左值。

```cpp
Pose pose;
Eigen::Matrix<double, Pose::DOF, 1> delta;
delta << 0.4, 0.0, 0.0, 0.0, 0.0, 0.3;
pose.boxplus(delta);

Eigen::Matrix<double, Pose::DOF, 1> error;
pose.boxminus(error, Pose());
```

前三维加到位置上，后三维右乘到旋转上。第二个参数是尺度，默认 1，实际增量是 `尺度 * delta`。

可运行的位姿例子在 [examples/pose_increment.cpp](../examples/pose_increment.cpp)，定长方向在 [examples/direction_tilt.cpp](../examples/direction_tilt.cpp)。`DOF` 和 `DIM` 为什么会错开见 [manifold.md](manifold.md)。

## 按成员取子块

成员指针在加字段之后仍然有效，不用手改下标。

```cpp
mtk::get_cov<Pose>::type covariance = mtk::get_cov<Pose>::type::Zero();
mtk::setDiagonal(covariance, &Pose::rotation, 1e-4);
mtk::subblock(covariance, &Pose::rotation, &Pose::position).setZero();

Eigen::Matrix<double, Pose::DOF, 1> tangent;
mtk::subvector(tangent, &Pose::position) << 1.0, 0.0, 0.0;
```

`get_cov<T>::type` 是 `T::DOF × T::DOF`。`setDiagonal` 只改这个成员对应的对角线。`subvector` 切切空间，`subvector_` 切嵌入空间。状态里有 `S2` 时，两者的起点不一样。
