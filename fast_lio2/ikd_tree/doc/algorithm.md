# 算法原理

ikd-Tree 在平衡 k-d 树上做增量插入、删除和按盒更新，并用懒标记把“改很多点”变成“改一个子树根”。树变斜或者删除太多时，只重建违规的那棵子树，而不是每次把整棵树重排。大子树的重建放到后台线程，主线程继续搜索。

原理来自 Cai, Xu, Zhang, *ikd-Tree: An Incremental K-D Tree for Robotic Applications*, arXiv:2102.10808。下面按本包的实现说明，字段名见 [data_structure.md](data_structure.md)。

## 建树

`build` 先丢掉旧树，再挂一个空的 `static_root_node`，对输入点调用 `buildTree`：

1. 在当前点集上算 x、y、z 的跨度，选最长的轴作为 `division_axis`。
2. 用 `nth_element` 按该轴把中位数放到中间，中位数存进当前节点。
3. 左半边、右半边递归建子树。小于中位数的进左子树，其余进右子树。
4. `update` 汇总 `tree_size`、删除计数和子树包围盒。

空点集直接返回，`root_node` 保持空。`addPoints` 假定树已经 `build` 过；对空树直接插入会碰到空的根指针。

建完后 `static_root_node->tree_size` 被写成 0，`root_node` 指向它的左孩子。

## 懒标记与下推

点删除不摘节点，只把 `point_deleted` 置上，并增加 `invalid_point_num`。盒子若盖住整棵子树，只在根上把 `tree_deleted` 置上，同时 `need_push_down_to_left/right = true`，不继续往下走。

`pushDown` 把这两层标记抄到孩子，但只抄一层。孩子自己的 `need_push_down_*` 再留给以后访问。搜索、展平、继续增删之前都会先 `pushDown`，所以没被访问到的子树不用付出逐点更新的代价。

`update` 从孩子把 `tree_size`、`invalid_point_num`、`down_del_num` 加总到父节点，并重算包围盒。整棵子树都已删除的孩子不参与包围盒。根节点额外维护 `alpha_del` 和 `alpha_bal`。

降采样删除用另一组标记（`point_downsample_deleted`、`tree_downsample_deleted`）。普通删除会连带把点视为无效；降采样删除在重建时不进入“被删点”缓存。

盒恢复 `addPointBoxes` 做相反的事：盒子盖住的子树把删除标记清掉。点如果已经在重建时从树上摘掉，这次调用找不回来，需要重新 `addPoints`。

## 按点插入和删除

插入从根往下走，用当前节点的 `division_axis` 和点坐标比较，直到空孩子，在那里新建节点。新节点的划分轴是父轴的下一个轴，`(father_axis + 1) % 3`。

删除同样往下走。坐标差小于 `EPSS` 的点视为同一个点。找到后打上 `point_deleted`，不释放节点。树上没有这个点则一路走到空指针后返回。

两条路径在返回时都 `update` 父节点，再用下面的准则决定要不要 `rebuild`。

## 按盒删除

`deletePointBoxes` 对每个盒子从根递归：

- 盒子与节点包围盒不相交：返回。
- 盒子盖住整个包围盒：打上子树懒标记，不再递归。
- 否则若当前点落在盒子里就删掉它，然后继续看左右孩子。

返回值是这次新标成删除的点数。半开区间与 `BoxPointType` 的约定一致。

盒子若盖住当前节点的整个包围盒，这里打上懒标记后直接返回，不在这个节点上做重建检查。父节点返回时仍会检查。因此一次盖住整棵树的盒删除只把根标成删除：`validNum()` 变为 0，`size()` 不变，`acquireRemovedPoints` 也还是空的。节点要等之后的插入或删除触发 `criterionCheck`，才会在重建里被摘掉。

另外，`update` 会把已删除点排除出 `node_range_*`。落在新包围盒外面的点，之后的 `addPointBoxes` 会在相交测试时被剪掉，恢复不回来。要按盒恢复，被删点得还留在当前有效点的包围盒里面。

## 降采样插入

`addPoints(points, true)` 且 `DOWNSAMPLE_SWITCH` 为真时，每个新点落进边长 `downsample_size` 的体素：

```
voxel_min = floor(p / voxel) * voxel
voxel_max = voxel_min + voxel
中心 = 体素几何中心
```

先 `boxSearch` 这个体素里已有的点，再在“已有点 + 新点”里留离中心最近的一个。体素里原来的点用盒删除标成降采样删除，胜出的点再插入。新点比已有点更远，并且体素里只有一个点时，新点直接丢掉。

打开降采样时，返回值是做了体素替换或写入的次数。不降采样时新点仍会插入，但返回值一直是 0。FAST-LIO 用地图分辨率作为这个体素边长，让局部地图每个体素只留一个点。

## k 近邻

`nearestSearch(point, k, points, distances, max_dist)`：

1. 用 `BoundedMaxHeap` 保存当前最近的至多 k 个点，堆顶最远。
2. 先算查询点到节点包围盒的平方距离。大于 `max_dist²`，或者堆已满且盒子比堆顶还远，就剪掉这棵子树。
3. 当前点未删除，且不比第 k 近更远，就放进堆。
4. 先递归包围盒更近的一侧，再看另一侧，便于尽早缩小堆顶。

`max_dist` 的单位是米，默认不限制。写回的 `distances` 是平方距离，顺序由近到远。

`boxSearch` 用同样的包围盒相交测试收集盒子内未删除的点。`radiusSearch` 用包围盒中心到球心的距离和 `sqrt(radius_sq)` 判断：球完全盖住盒子就整棵 `flatten`，完全不相交就跳过，相交再逐点用平方距离和 `radius²` 比较。球面上的点算在球内。

## 何时重建

`criterionCheck` 对子树根 T 看两个条件。`tree_size <= 10` 时直接跳过。

删除比例，对应论文的 α-deleted：

```
invalid_point_num / tree_size  >  delete_criterion_param
```

平衡，对应论文的 α-balanced。实现取一个孩子（优先左孩子）的规模占比：

```
child_tree_size / (tree_size - 1)
```

这个值大于 `balance_criterion_param`，或小于 `1 - balance_criterion_param`，就认为一侧过重。构造默认 `balance = 0.6`，允许区间是 0.4 到 0.6。论文把 α 写成两侧都必须小于 α；这里用“一侧占比越出 [1-α, α]”表达同一件事。

论文给出的复杂度结论是：树保持 α 平衡时，单点插入、删除和 k 近邻是树高量级；盒子盖住整棵子树时，按盒删除不用访问每个点；重建一棵 m 个节点的子树是 O(m log m)，并且只在准则被打破时发生，因此可以摊还到之前的增量操作上。本包没有再实现论文里的实验对照。

## 后台重建

`tree_size < 1500` 时，当前线程立刻：

1. `flatten` 出未删除点，非降采样删除的点记入 `points_deleted`。
2. 释放旧子树。
3. 用这些点 `buildTree`，父指针接回原来的父亲。若重建的是整棵树，同时改 `static_root_node` 的左孩子。

`tree_size >= 1500` 时只把子树指针登记到 `rebuild_ptr`，由构造时拉起的线程处理。已有重建任务时，只在新子树更大时替换登记，避免小任务把大任务挤掉。

后台线程的步骤：

1. 锁住搜索计数。`search_mutex_counter == -1` 表示正在换树，新的搜索要等；大于 0 表示还有搜索在跑，换树要等它们结束。
2. 拷贝未删除点，建一棵新树。
3. 把这段时间主线程写进 `rebuild_logger` 的操作按顺序重放到新树上。
4. 用新子树换掉旧子树，再沿父节点 `update` 到根。

主线程在 `rebuild_ptr` 指向的那棵子树上增删时，真正的修改仍发生在旧树上，同时往日志里补一条。搜索可以和建树重叠，只在换根的那一下互斥。一棵树不要给多个线程同时调用增删接口。

析构时停掉重建线程，再释放节点。

## 和原始仓库的接口对照

原始示例在 `/home/hding/github/ikd-Tree/examples`。`ikd_Tree_demo.cpp` 做随机插入、删除和 k 近邻计时；`ikd_Tree_Search_demo.cpp` 演示盒搜索和半径搜索；`ikd_Tree_Async_demo.cpp` 演示大盒子删除后，`acquire_removed_points` 的数量可以小于刚删除的点数。后两个示例依赖 `materials/hku_demo_pointcloud.pcd` 和 PCL 可视化。本包的 [examples/basic_usage.cpp](../examples/basic_usage.cpp) 用同一组操作，但点是程序里生成的。

| 原始接口 | 本包 |
| --- | --- |
| `KD_TREE<PointType>` | `ikd::KdTree<PointType>` |
| `Build` | `build` |
| `Add_Points` | `addPoints` |
| `Delete_Points` | `deletePoints` |
| `Delete_Point_Boxes` | `deletePointBoxes` |
| `Add_Point_Boxes` | `addPointBoxes` |
| `Nearest_Search` | `nearestSearch` |
| `Box_Search` | `boxSearch` |
| `Radius_Search` | `radiusSearch` |
| `validnum` | `validNum` |
| `tree_range` | `treeRange` |
| `root_alpha` | `rootAlpha` |
| `flatten(..., NOT_RECORD)` | `flatten(..., ikd::NotRecord)` |
| `acquire_removed_points` | `acquireRemovedPoints` |
| `Root_Node` / `PCL_Storage` | `root_node` / `pcl_storage` |

头文件：

```cpp
#include <ikd_tree/ikd_tree.h>
```

链接 `ikd_tree::ikd_tree`。显式实例化只有 `pcl::PointXYZ`、`pcl::PointXYZI`、`pcl::PointXYZINormal`。
