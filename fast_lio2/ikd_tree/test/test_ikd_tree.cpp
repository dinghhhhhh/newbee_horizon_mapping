#include <ikd_tree/ikd_tree.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

using PointType = pcl::PointXYZ;
using Tree = ikd::KdTree<PointType>;
using PointVector = Tree::PointVector;

namespace
{

int g_failures = 0;

void expect(bool condition, const char *expression, int line)
{
    if (!condition)
    {
        std::cerr << "FAIL " << line << ": " << expression << '\n';
        ++g_failures;
    }
}

#define EXPECT(cond) expect((cond), #cond, __LINE__)

PointType makePoint(float x, float y, float z)
{
    PointType point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

float squaredDistance(const PointType &a, const PointType &b)
{
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    const float dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}

bool samePoint(const PointType &a, const PointType &b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

PointVector sortedCopy(PointVector points)
{
    std::sort(points.begin(), points.end(), [](const PointType &a, const PointType &b) {
        if (a.x != b.x)
            return a.x < b.x;
        if (a.y != b.y)
            return a.y < b.y;
        return a.z < b.z;
    });
    return points;
}

PointVector validPoints(Tree &tree)
{
    PointVector points;
    tree.flatten(tree.root_node, points, ikd::NotRecord);
    return points;
}

void expectSameSet(Tree &tree, const PointVector &expected)
{
    const PointVector actual = sortedCopy(validPoints(tree));
    const PointVector wanted = sortedCopy(expected);
    EXPECT(actual.size() == wanted.size());
    if (actual.size() != wanted.size())
        return;
    for (std::size_t i = 0; i < actual.size(); ++i)
        EXPECT(samePoint(actual[i], wanted[i]));
}

std::vector<std::pair<float, PointType>> bruteForceNeighbors(const PointVector &points, const PointType &query, int k, float max_dist)
{
    const float max_sq = max_dist * max_dist;
    std::vector<std::pair<float, PointType>> ranked;
    ranked.reserve(points.size());
    for (const PointType &point : points)
    {
        const float dist_sq = squaredDistance(point, query);
        if (dist_sq <= max_sq)
            ranked.emplace_back(dist_sq, point);
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto &a, const auto &b) {
        if (a.first != b.first)
            return a.first < b.first;
        return a.second.x < b.second.x;
    });
    if (static_cast<int>(ranked.size()) > k)
        ranked.resize(k);
    return ranked;
}

void expectNeighbors(Tree &tree, const PointVector &oracle, const PointType &query, int k, float max_dist)
{
    PointVector neighbors;
    std::vector<float> distances;
    tree.nearestSearch(query, k, neighbors, distances, max_dist);
    const auto ranked = bruteForceNeighbors(oracle, query, k, max_dist);
    EXPECT(neighbors.size() == ranked.size());
    EXPECT(distances.size() == ranked.size());
    if (neighbors.size() != ranked.size())
        return;
    for (std::size_t i = 0; i < ranked.size(); ++i)
    {
        EXPECT(samePoint(neighbors[i], ranked[i].second));
        EXPECT(std::fabs(distances[i] - ranked[i].first) < 1e-4f);
        if (i > 0)
            EXPECT(distances[i] >= distances[i - 1]);
    }
}

// 三个轴上的坐标都互不相同，避免划分轴打平时按点删除走错分支。
PointVector uniquePoints(int count)
{
    PointVector points;
    points.reserve(count);
    for (int i = 0; i < count; ++i)
    {
        points.push_back(makePoint(static_cast<float>(i), static_cast<float>(1000 + i), static_cast<float>(2000 + i)));
    }
    return points;
}

std::unique_ptr<Tree> makeTree()
{
    // RingQueue 内嵌 100 万条日志，对象有几十 MB，不能放在栈上。
    return std::make_unique<Tree>(0.5f, 0.6f, 0.2f);
}

void testEmptyTree()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    EXPECT(tree.size() == 0);
    EXPECT(tree.validNum() == 0);
    PointVector neighbors;
    std::vector<float> distances;
    tree.nearestSearch(makePoint(0, 0, 0), 3, neighbors, distances);
    EXPECT(neighbors.empty());
    EXPECT(distances.empty());
}

void testBuildAndRange()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    const PointVector points = uniquePoints(32);
    tree.build(points);
    EXPECT(tree.size() == static_cast<int>(points.size()));
    EXPECT(tree.validNum() == static_cast<int>(points.size()));
    expectSameSet(tree, points);

    const ikd::BoxPointType range = tree.treeRange();
    EXPECT(range.vertex_min[0] == points.front().x);
    EXPECT(range.vertex_min[1] == points.front().y);
    EXPECT(range.vertex_min[2] == points.front().z);
    EXPECT(range.vertex_max[0] == points.back().x);
    EXPECT(range.vertex_max[1] == points.back().y);
    EXPECT(range.vertex_max[2] == points.back().z);
}

void testSearchesMatchBruteForce()
{
    const PointVector points = uniquePoints(80);
    const auto holder = makeTree();
    Tree &tree = *holder;
    tree.build(points);

    const PointType queries[] = {
        points.front(),
        points[40],
        makePoint(-5.0f, 0.0f, 0.0f),
    };
    for (const PointType &query : queries)
    {
        expectNeighbors(tree, points, query, 5, INFINITY);
        expectNeighbors(tree, points, query, 1, INFINITY);
        expectNeighbors(tree, points, query, 5, 0.5f);
    }

    ikd::BoxPointType box;
    box.vertex_min[0] = 10.0f;
    box.vertex_max[0] = 20.0f;
    box.vertex_min[1] = 1010.0f;
    box.vertex_max[1] = 1020.0f;
    box.vertex_min[2] = 2010.0f;
    box.vertex_max[2] = 2020.0f;
    PointVector found;
    tree.boxSearch(box, found);
    int inside = 0;
    for (const PointType &point : points)
    {
        const bool in_box = point.x >= box.vertex_min[0] && point.x < box.vertex_max[0] &&
                            point.y >= box.vertex_min[1] && point.y < box.vertex_max[1] &&
                            point.z >= box.vertex_min[2] && point.z < box.vertex_max[2];
        if (in_box)
            ++inside;
    }
    EXPECT(static_cast<int>(found.size()) == inside);

    const PointType center = points[40];
    const float radius = 3.0f;
    tree.radiusSearch(center, radius, found);
    int in_ball = 0;
    for (const PointType &point : points)
    {
        if (squaredDistance(point, center) <= radius * radius)
            ++in_ball;
        for (const PointType &hit : found)
        {
            if (samePoint(hit, point))
                EXPECT(squaredDistance(point, center) <= radius * radius);
        }
    }
    EXPECT(static_cast<int>(found.size()) == in_ball);
}

void testHalfOpenBox()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    PointVector points{
        makePoint(0, 0, 0),
        makePoint(1, 0, 0),
        makePoint(0.999f, 0, 0),
    };
    tree.build(points);

    ikd::BoxPointType box;
    for (int axis = 0; axis < 3; ++axis)
    {
        box.vertex_min[axis] = 0.0f;
        box.vertex_max[axis] = 1.0f;
    }
    PointVector found;
    tree.boxSearch(box, found);
    EXPECT(found.size() == 2);
    for (const PointType &point : found)
        EXPECT(point.x < 1.0f);
}

void testLazyDeleteAndRestore()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    PointVector points = uniquePoints(20);
    tree.build(points);

    PointVector removed{points[0], points[1]};
    tree.deletePoints(removed);
    PointVector remaining(points.begin() + 2, points.end());
    expectSameSet(tree, remaining);
    EXPECT(tree.validNum() == static_cast<int>(remaining.size()));
    EXPECT(tree.size() == static_cast<int>(points.size()));
    expectNeighbors(tree, remaining, points[10], 3, INFINITY);

    // 盖住整棵树的盒子只打懒标记；同一盒子再加回去，标记被清掉，点还在。
    ikd::BoxPointType box;
    box.vertex_min[0] = -1.0f;
    box.vertex_max[0] = 20.0f;
    box.vertex_min[1] = 999.0f;
    box.vertex_max[1] = 1020.0f;
    box.vertex_min[2] = 1999.0f;
    box.vertex_max[2] = 2020.0f;
    std::vector<ikd::BoxPointType> boxes{box};
    EXPECT(tree.deletePointBoxes(boxes) == static_cast<int>(remaining.size()));
    EXPECT(tree.validNum() == 0);
    EXPECT(validPoints(tree).empty());
    tree.addPointBoxes(boxes);
    // 整棵子树的标记下推时会清掉点上的删除标记，先前按点删掉的点也会回来。
    expectSameSet(tree, points);
    EXPECT(tree.validNum() == static_cast<int>(points.size()));
}

void testDownsampleKeepsClosestToVoxelCenter()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    tree.setDownsampleParam(1.0f);
    PointVector seed{makePoint(0.1f, 0.1f, 0.1f)};
    tree.build(seed);

    PointVector incoming{
        makePoint(0.8f, 0.8f, 0.8f),
        makePoint(1.2f, 0.1f, 0.1f),
    };
    tree.addPoints(incoming, true);

    PointVector expected{incoming[0], incoming[1]};
    expectSameSet(tree, expected);
    EXPECT(tree.validNum() == 2);
}

void testRebuildDropsDeletedPoints()
{
    const auto holder = makeTree();
    Tree &tree = *holder;
    const PointVector points = uniquePoints(40);
    tree.build(points);

    // 盒子盖住整棵树时只打懒标记，节点还在，摘点要等重建。
    ikd::BoxPointType box;
    box.vertex_min[0] = -1.0f;
    box.vertex_max[0] = 40.0f;
    box.vertex_min[1] = 999.0f;
    box.vertex_max[1] = 1040.0f;
    box.vertex_min[2] = 1999.0f;
    box.vertex_max[2] = 2040.0f;
    std::vector<ikd::BoxPointType> boxes{box};
    EXPECT(tree.deletePointBoxes(boxes) == 40);
    EXPECT(tree.validNum() == 0);
    EXPECT(tree.size() == static_cast<int>(points.size()));
    EXPECT(validPoints(tree).empty());
    PointVector removed;
    tree.acquireRemovedPoints(removed);
    EXPECT(removed.empty());

    // 按点删掉超过一半后，返回路径上的检查会同步重建，节点数下降。
    const auto again = makeTree();
    Tree &rebuilt = *again;
    rebuilt.build(points);
    PointVector doomed(points.begin(), points.begin() + 25);
    rebuilt.deletePoints(doomed);
    PointVector survivors(points.begin() + 25, points.end());
    expectSameSet(rebuilt, survivors);
    EXPECT(rebuilt.validNum() == static_cast<int>(survivors.size()));
    EXPECT(rebuilt.size() < static_cast<int>(points.size()));
    rebuilt.acquireRemovedPoints(removed);
    EXPECT(!removed.empty());
}

void testIncrementalUpdatesKeepSearchCorrect()
{
    PointVector active = uniquePoints(50);
    const auto holder = makeTree();
    Tree &tree = *holder;
    tree.build(active);

    PointVector extra = uniquePoints(15);
    for (PointType &point : extra)
    {
        point.x += 50.0f;
        point.y += 50.0f;
        point.z += 50.0f;
    }
    tree.addPoints(extra, false);
    active.insert(active.end(), extra.begin(), extra.end());

    PointVector doomed(active.begin(), active.begin() + 8);
    tree.deletePoints(doomed);
    active.erase(active.begin(), active.begin() + 8);

    expectSameSet(tree, active);
    expectNeighbors(tree, active, active[20], 7, INFINITY);
    EXPECT(tree.validNum() == static_cast<int>(active.size()));
    EXPECT(tree.size() >= tree.validNum());
}

}  // namespace

int main()
{
    testEmptyTree();
    testBuildAndRange();
    testSearchesMatchBruteForce();
    testHalfOpenBox();
    testLazyDeleteAndRestore();
    testDownsampleKeepsClosestToVoxelCenter();
    testRebuildDropsDeletedPoints();
    testIncrementalUpdatesKeepSearchCorrect();

    if (g_failures != 0)
    {
        std::cerr << g_failures << " assertion(s) failed\n";
        return 1;
    }
    std::cout << "ikd_tree tests passed\n";
    return 0;
}
