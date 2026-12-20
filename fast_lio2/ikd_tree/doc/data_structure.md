# 数据结构

本文对应本包的实现，命名与 [Cai, Xu, Zhang, *ikd-Tree: An Incremental K-D Tree for Robotic Applications*, arXiv:2102.10808](https://arxiv.org/abs/2102.10808) 中的字段一致，但用的是当前代码里的名字。原始接口见该仓库的 `documents/UserManual.pdf`，名称对照见 [algorithm.md](algorithm.md) 末尾。

点类型是 PCL 的 `PointXYZ`、`PointXYZI` 或 `PointXYZINormal`。`KdTree<PointType>::PointVector` 是带 Eigen 对齐分配器的 `std::vector<PointType>`。

## 整体形状

真正存点的树挂在一个不存点的 `static_root_node` 下面，它的左孩子才是 `root_node`。后台线程换掉整棵树时，只改这个左孩子，调用方手里的 `root_node` 指针也会被指到新根。

```
static_root_node          不存点，tree_size 固定写成 0
└─ root_node              中位点，division_axis 为划分轴
   ├─ left_son_ptr        该轴坐标小于父节点的点
   └─ right_son_ptr       大于等于父节点的点
```

`size()` 返回 `root_node->tree_size`，含已懒删除、尚未重建摘掉的节点。`validNum()` 是 `tree_size - invalid_point_num`。

## 包围盒 `BoxPointType`

```cpp
struct BoxPointType {
    float vertex_min[3];  // 含边界
    float vertex_max[3];  // 不含边界
};
```

点 `p` 在盒子内，当且仅当三个轴都满足 `vertex_min[i] <= p <=` 的比较写成 `vertex_min[i] <= 坐标 && vertex_max[i] > 坐标`。搜索、按盒删除、降采样体素都用这个半开区间。

节点上的 `node_range_x/y/z` 是另一套盒子：子树里**尚未整树删除**的点在该轴上的最小值和最大值，两端都是实际点坐标，用来剪枝。`radius_sq` 是这个盒子外接球半径的平方。点到盒子的距离用 `calcBoxDist`，点在盒内时为 0，返回的是平方距离。

`treeRange()` 把根节点的 `node_range_*` 抄进 `BoxPointType`。这里的 `vertex_max` 是点坐标本身，不是半开区间的上界。

## 节点 `KdTreeNode`

| 字段 | 含义 |
| --- | --- |
| `point` | 这个节点保存的点。中位数放在节点上，不单独再存一棵叶子 |
| `division_axis` | 划分轴，0/1/2 对应 x/y/z。小于该点在该轴上的坐标进左子树 |
| `tree_size` | 子树节点数，已删除的也算 |
| `invalid_point_num` | 子树里已懒删除的点数 |
| `down_del_num` | 其中因体素降采样删掉的点数 |
| `point_deleted` | 本节点的点已删除 |
| `tree_deleted` | 整棵子树都已删除，搜索可以直接跳过 |
| `point_downsample_deleted` | 本点是降采样删掉的 |
| `tree_downsample_deleted` | 整棵子树都是降采样删掉的 |
| `need_push_down_to_left/right` | 子树删除标记还没写到对应孩子 |
| `father_ptr`、`left_son_ptr`、`right_son_ptr` | 父节点和两个孩子 |
| `alpha_del` | 仅根节点：`invalid_point_num / tree_size` |
| `alpha_bal` | 仅根节点：较大一侧孩子的 `tree_size / (tree_size - 1)` |
| `working_flag` | 主线程正在改这个节点 |
| `push_down_mutex_lock` | 下推懒标记时与重建线程互斥 |

`alpha_bal`、`alpha_del` 由 `rootAlpha` 读出。树节点数不大于 3 时根上不更新这两个值。

删除标记是懒的。点还挂在节点上，只是搜索、展平、包围盒统计会跳过它。降采样删除和地图滑窗删除分开记：重建时 `flatten` 只把“删了、但不是降采样删的”点放进缓存，避免和滑出地图的点混在一起。

## 重建日志

主线程在后台重建期间对旧树的修改记一条 `OperationLoggerType`，新树建完再重放。

| 字段 | 含义 |
| --- | --- |
| `point` | 点插入、点删除的那个点 |
| `box_point` | 盒删除、盒恢复、降采样删除的盒子 |
| `tree_deleted`、`tree_downsample_deleted` | `PushDown` 要下推的子树标记 |
| `op` | `OperationSet` |

`OperationSet`：

| 值 | 重放时做什么 |
| --- | --- |
| `AddPoint` | 按点插入 |
| `DeletePoint` | 按点懒删除 |
| `DeleteBox` | 盒子里的点标成删除 |
| `AddBox` | 撤销盒子里的懒删除 |
| `DownsampleDelete` | 同上，但是降采样删除 |
| `PushDown` | 把子树删除标记下推一层 |

日志放在 `RingQueue<OperationLoggerType>` 里。这是容量 `Q_LEN`（1000000）的环形队列，数组直接嵌在对象里，避免重建期间用 `std::queue` 反复分配。队列不扩容，写满后尾下标绕回开头。因此一个 `KdTree` 大约几十 MB。原始示例把它放在全局变量里；本包的示例和测试用 `std::make_unique` 放在堆上。不要在栈上声明局部的 `KdTree`。

`DeletePointStorageSet` 只影响 `flatten` 怎么处理已删除点：

| 值 | 行为 |
| --- | --- |
| `NotRecord` | 只收集未删除点 |
| `DeletePointsRec` | 另外把非降采样删除的点放进 `points_deleted` |
| `MultiThreadRec` | 同样的点放进 `multithread_points_deleted` |

`acquireRemovedPoints` 把这两个缓存交出去并清空。盒子很大时，删除往往只打上懒标记，点要等重建才会出现在这个缓存里。原始仓库的异步示例说明的就是这件事。

## k 近邻堆

`PointTypeCmp` 保存一个点和它到查询点的平方距离。距离几乎相等（差小于 `1e-10`）时按 `x` 比较，避免堆序不稳定。

`BoundedMaxHeap<PointTypeCmp>` 是定长最大堆，堆顶是当前结果里最远的点。`nearestSearch` 分配 `2 * k` 的容量。堆未满就放入；调用方在搜索里自行判断“比堆顶更近才替换”。写回结果时从堆顶依次弹出，插到数组头部，所以返回顺序是由近到远。`Point_Distance` 里是平方距离，单位 m²。

## 和平衡、降采样相关的参数

构造函数 `KdTree(delete_param, balance_param, box_length)` 会启动重建线程。三个参数也可以事后用 `setDeleteCriterionParam`、`setBalanceCriterionParam`、`setDownsampleParam` 改。

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `delete_criterion_param` | 0.5 | 子树删除比例超过它就重建 |
| `balance_criterion_param` | 构造参数默认 0.6 | 单侧占比允许上限。超过 `balance` 或低于 `1 - balance` 就重建 |
| `downsample_size` | 0.2 m | 插入降采样的体素边长 |

成员初值里 `balance_criterion_param` 写成 0.7，构造函数会用参数覆盖，实际默认是 0.6。

另外两个编译期阈值：

| 宏 | 值 | 作用 |
| --- | --- | --- |
| `MINIMAL_UNBALANCED_TREE_SIZE` | 10 | 子树节点数不大于它时不检查平衡和删除比例 |
| `MULTI_THREAD_REBUILD_POINT_NUM` | 1500 | 不小于它的子树交给后台线程重建 |
| `DOWNSAMPLE_SWITCH` | true | 编译期关掉则 `addPoints(..., true)` 也不会降采样 |
| `EPSS` | 1e-6 | 两点视为同一个点的坐标差 |
