# ikd_tree

增量 k-d 树。FAST-LIO 用它维护局部地图，支持边插入、边按盒子删除、边做 k 近邻搜索，不用每次把整棵树重平衡。

算法来自香港大学 MaRS 实验室的 [ikd-Tree](https://github.com/hku-mars/ikd-Tree)（Yixi Cai）。本目录是拆出来的 ROS 2 功能包，点类型仍是 PCL 的 `PointXYZ`、`PointXYZI`、`PointXYZINormal`。

## 在 FAST-LIO 里怎么用

`fast_lio` 里有一棵 `ikd::KdTree<PointType>`：

- `setDownsampleParam`：体素边长，对应地图降采样 `filter_size_map`
- `addPoints(..., true)`：新点按体素只保留离体素中心最近的一个
- `addPoints(..., false)`：不降采样，直接插入
- `deletePointBoxes`：滑出局部地图的立方体整块标成删除
- `nearestSearch`：为每个当前点找地图上的近邻，用于点到面残差

构造函数会拉起一条重建线程，析构时把它停掉。一棵树不要给多个线程同时调用增删接口；搜索可以和后台重建重叠，库内部用计数器互斥。

## 目录

```
ikd_tree/
  include/ikd_tree/types.h      包围盒、操作枚举、定长堆和环形队列
  include/ikd_tree/ikd_tree.h   树的接口、节点和懒删除标记
  src/ikd_tree.cpp              建树、增删、搜索、重建
  doc/data_structure.md         数据结构
  doc/algorithm.md              算法原理，以及和原始接口的对照
  examples/basic_usage.cpp      建树、增删、盒操作和三种搜索
  test/test_ikd_tree.cpp        与暴力结果对照的测试
```

数据结构和重建准则的说明见 [doc/data_structure.md](doc/data_structure.md)、[doc/algorithm.md](doc/algorithm.md)。原始论文是 [arXiv:2102.10808](https://arxiv.org/abs/2102.10808)，原始示例在 ikd-Tree 仓库的 `examples/` 和 `documents/UserManual.pdf`。

## 示例和测试

在仓库根目录：

```bash
colcon build --packages-select ikd_tree
./build/ikd_tree/basic_usage
./build/ikd_tree/ikd_tree_tests
```

`colcon test --packages-select ikd_tree` 也会跑 `ikd_tree_tests`。示例不读 PCD，点是程序生成的。

头文件安装到 `include/ikd_tree/ikd_tree.h`，库目标是 `ikd_tree::ikd_tree`。

## 树怎么组织

每个节点存一个点，划分轴在 x、y、z 之间选当前点集跨度最大的那一维。中位数放在节点上，左右子树递归建立。节点另外记着：

- 子树包围盒 `node_range_*` 和外接球半径平方 `radius_sq`，用来剪枝
- `tree_size`、`invalid_point_num`：子树节点数和已删除点数
- `alpha_bal`、`alpha_del`：根节点上的平衡比例和删除比例

根上面还有一个不存点的 `static_root_node`，真正的根是它的左孩子。后台替换子树时用它挂住新根。

## 懒删除

删除不立刻摘节点，只把 `point_deleted` 或整棵子树的 `tree_deleted` 置上。整棵子树被盒子盖住时，删除标记先记在当前节点，`need_push_down_to_*` 为真；下次走到这个节点再由 `pushDown` 传给孩子。搜索和展平都会跳过已删除点。

降采样删除单独用 `point_downsample_deleted` / `tree_downsample_deleted`。这种点在重建时不再放回“被删点”缓存，避免和地图滑窗删掉的点混在一起。

## 何时重建

每次插入或删除后，`criterionCheck` 看当前子树：

- 节点数不大于 10：不重建
- 删除点比例大于 `delete_criterion_param`（默认 0.5）：重建
- 一侧子树占比超出 `[1 - balance, balance]`（构造默认 `balance = 0.6`，即允许区间是 0.4 到 0.6）：重建

子树小于 1500 个点时，当前线程立刻抽出未删除点并重建。大于等于 1500 时只把指针交给后台线程：后台先暂停搜索，拷贝有效点，建一棵新树，再把重建期间主线程记在 `rebuild_logger` 里的操作补上，最后换掉旧子树。已有更大的重建任务时，不覆盖那个指针。

`search_mutex_counter == -1` 表示后台正在换树，搜索要等；大于 0 表示有搜索正在跑，后台要等它们结束。

## 编译

在仓库根目录：

```bash
colcon build --symlink-install --packages-select ikd_tree
```

依赖 PCL 和 pthread。点类型在 `src/ikd_tree.cpp` 末尾显式实例化，调用方只包含头文件并链接 `ikd_tree::ikd_tree`。
