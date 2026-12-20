// 自包含调用示例，对应原始仓库 examples 里的建树、增量增删、盒操作和三种搜索。
// 点在程序里生成，不依赖 PCD，也不打开可视化。
#include <ikd_tree/ikd_tree.h>

#include <chrono>
#include <cstdio>
#include <memory>
#include <random>
#include <vector>

using PointType = pcl::PointXYZ;
using Tree = ikd::KdTree<PointType>;
using PointVector = Tree::PointVector;

namespace
{

PointType makePoint(float x, float y, float z)
{
    PointType point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

PointVector randomPoints(int count, std::mt19937 &rng)
{
    std::uniform_real_distribution<float> coord(-5.0f, 5.0f);
    PointVector points;
    points.reserve(count);
    for (int i = 0; i < count; ++i)
    {
        points.push_back(makePoint(coord(rng), coord(rng), coord(rng)));
    }
    return points;
}

ikd::BoxPointType cube(float center, float half)
{
    ikd::BoxPointType box;
    for (int axis = 0; axis < 3; ++axis)
    {
        box.vertex_min[axis] = center - half;
        box.vertex_max[axis] = center + half;
    }
    return box;
}

}  // namespace

int main()
{
    constexpr int kInitialPoints = 2000;
    constexpr int kIncrement = 200;
    constexpr int kDecrement = 100;
    constexpr int kNearest = 5;

    std::mt19937 rng(1);
    // 重建日志是定长数组，整棵树大约几十 MB，放在堆上。
    const auto tree_holder = std::make_unique<Tree>(0.5f, 0.6f, 0.2f);
    Tree &tree = *tree_holder;

    PointVector cloud = randomPoints(kInitialPoints, rng);
    const auto built_at = std::chrono::steady_clock::now();
    tree.build(cloud);
    const auto built_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - built_at)
                              .count();
    std::printf("建树 %d 点，耗时 %.3f ms，size=%d valid=%d\n",
                kInitialPoints, built_ms, tree.size(), tree.validNum());

    const ikd::BoxPointType range = tree.treeRange();
    std::printf("树范围 x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f]\n",
                range.vertex_min[0], range.vertex_max[0],
                range.vertex_min[1], range.vertex_max[1],
                range.vertex_min[2], range.vertex_max[2]);

    PointVector extra = randomPoints(kIncrement, rng);
    const int valid_before = tree.validNum();
    tree.addPoints(extra, false);
    std::printf("不降采样插入 %d 点，valid %d -> %d\n",
                kIncrement, valid_before, tree.validNum());

    PointVector doomed(cloud.begin(), cloud.begin() + kDecrement);
    tree.deletePoints(doomed);
    std::printf("按点删除 %d 个，valid=%d（未重建前 size 仍会计入懒删除节点）\n",
                kDecrement, tree.validNum());

    ikd::BoxPointType box = cube(0.0f, 1.5f);
    std::vector<ikd::BoxPointType> boxes{box};
    const int box_deleted = tree.deletePointBoxes(boxes);
    PointVector in_box;
    tree.boxSearch(box, in_box);
    std::printf("盒子 [-1.5, 1.5) 新删除 %d 点，盒内还剩 %zu 点\n",
                box_deleted, in_box.size());

    tree.addPointBoxes(boxes);
    tree.boxSearch(box, in_box);
    std::printf("同一盒子恢复后盒内 %zu 点。有效包围盒已经缩小，落在外面的删点不会回来\n",
                in_box.size());

    const PointType query = makePoint(0.0f, 0.0f, 0.0f);
    PointVector neighbors;
    std::vector<float> squared_distances;
    tree.nearestSearch(query, kNearest, neighbors, squared_distances, 5.0f);
    std::printf("原点的 %d 近邻（距离上限 5 m，下面是平方距离）：\n", kNearest);
    for (std::size_t i = 0; i < neighbors.size(); ++i)
    {
        std::printf("  (%.3f, %.3f, %.3f)  dist^2=%.4f\n",
                    neighbors[i].x, neighbors[i].y, neighbors[i].z, squared_distances[i]);
    }

    PointVector in_ball;
    tree.radiusSearch(query, 1.0f, in_ball);
    std::printf("半径 1 m 内 %zu 点\n", in_ball.size());

    PointVector removed;
    tree.acquireRemovedPoints(removed);
    std::printf("重建时摘掉的点：%zu（只懒删除、还没重建的点不会出现在这里）\n",
                removed.size());

    tree.pcl_storage.clear();
    tree.flatten(tree.root_node, tree.pcl_storage, ikd::NotRecord);
    std::printf("flatten 得到未删除点 %zu，validNum=%d\n",
                tree.pcl_storage.size(), tree.validNum());
    return 0;
}
