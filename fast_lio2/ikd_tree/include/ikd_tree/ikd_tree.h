#ifndef IKD_TREE_IKD_TREE_H
#define IKD_TREE_IKD_TREE_H

// 增量 k-d 树。删除用懒标记，不平衡或删除过多时重建；大子树放到后台线程重建。
#include <stdio.h>
#include <queue>
#include <pthread.h>
#include <chrono>
#include <time.h>
#include <unistd.h>
#include <math.h>
#include <algorithm>
#include <memory.h>
#include <pcl/point_types.h>
#include <ikd_tree/types.h>

#define EPSS 1e-6
#define MINIMAL_UNBALANCED_TREE_SIZE 10          // 小于等于该规模不检查平衡
#define MULTI_THREAD_REBUILD_POINT_NUM 1500      // 大于等于该规模交给后台线程重建
#define DOWNSAMPLE_SWITCH true                   // 编译期总开关，运行时还要看 addPoints 的参数
#define FORCE_REBUILD_PERCENTAGE 0.2

using namespace std;

// typedef pcl::PointXYZINormal PointType;
// typedef vector<PointType, Eigen::aligned_allocator<PointType>>  PointVector;

namespace ikd {

template <typename PointType>
class KdTree
{
    // using RingQueue_ = RingQueue<typename PointType>;
    // using PointVector = std::vector<PointType>;
    
    // using RingQueue_ = RingQueue<typename PointType>;
public:
    using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
    using Ptr = std::shared_ptr<KdTree<PointType>>;
    
    struct KdTreeNode
    {
        PointType point;
        int division_axis;                 // 0/1/2 对应 x/y/z，小于该点进左子树
        int tree_size = 1;                  // 含本节点在内的子树节点数，已删除的也算
        int invalid_point_num = 0;         // 子树里已懒删除的点数
        int down_del_num = 0;              // 其中因体素降采样删掉的点数
        bool point_deleted = false;
        bool tree_deleted = false;         // 整棵子树都已删除，搜索可直接跳过
        bool point_downsample_deleted = false;
        bool tree_downsample_deleted = false;
        bool need_push_down_to_left = false;   // 子树删除标记还没写到孩子
        bool need_push_down_to_right = false;
        bool working_flag = false;
        pthread_mutex_t push_down_mutex_lock;
        float node_range_x[2], node_range_y[2], node_range_z[2]; // 子树包围盒 [min, max]
        float radius_sq;                   // 包围盒外接球半径的平方
        KdTreeNode *left_son_ptr = nullptr;
        KdTreeNode *right_son_ptr = nullptr;
        KdTreeNode *father_ptr = nullptr;
        float alpha_del;                   // 仅根节点维护：删除比例
        float alpha_bal;                   // 仅根节点维护：较大一侧的子树占比
    };

    // 后台重建进行时，主线程对旧树的修改会记一条，建完新树再重放。
    struct OperationLoggerType
    {
        PointType point;
        BoxPointType box_point;
        bool tree_deleted, tree_downsample_deleted;
        OperationSet op;
    };
    // static const PointType zeroP;

    struct PointTypeCmp
    {
        PointType point;
        float dist = 0.0;
        PointTypeCmp(PointType p = PointType(), float d = INFINITY)
        {
            this->point = p;
            this->dist = d;
        };
        
        bool operator<(const PointTypeCmp &a) const
        {
            if (fabs(dist - a.dist) < 1e-10)
                return point.x < a.point.x;
            else
                return dist < a.dist;
        }
    };

private:
    // 后台重建。rebuild_ptr 指向正在重建的那棵子树；为空表示当前没有重建任务。
    bool termination_flag = false;
    bool rebuild_flag = false;
    pthread_t rebuild_thread;
    pthread_mutex_t termination_flag_mutex_lock, rebuild_ptr_mutex_lock, working_flag_mutex, search_flag_mutex;
    pthread_mutex_t rebuild_logger_mutex_lock, points_deleted_rebuild_mutex_lock;
    // queue<OperationLoggerType> rebuild_logger;
    RingQueue<OperationLoggerType> rebuild_logger;
    PointVector rebuild_pcl_storage;
    KdTreeNode **rebuild_ptr = nullptr;
    int search_mutex_counter = 0;
    static void *multiThreadPtr(void *arg);
    void multiThreadRebuild();
    void startThread();
    void stopThread();
    void runOperation(KdTreeNode **root, OperationLoggerType operation);
    // KD Tree Functions and augmented variables
    int tree_size_tmp = 0, valid_num_tmp = 0;
    float alpha_bal_tmp = 0.5, alpha_del_tmp = 0.0;
    float delete_criterion_param = 0.5f;    // 删除比例超过它就重建
    float balance_criterion_param = 0.7f;   // 单侧子树占比的允许上限
    float downsample_size = 0.2f;           // 插入降采样的体素边长，米
    bool delete_storage_disabled = false;
    KdTreeNode *static_root_node = nullptr;
    PointVector points_deleted;
    PointVector downsample_storage;
    PointVector multithread_points_deleted;
    void initTreeNode(KdTreeNode *root);
    void testLockStates(KdTreeNode *root);
    void buildTree(KdTreeNode **root, int l, int r, PointVector &Storage);
    void rebuild(KdTreeNode **root);
    int deleteByRange(KdTreeNode **root, BoxPointType boxpoint, bool allow_rebuild, bool is_downsample);
    void deleteByPoint(KdTreeNode **root, PointType point, bool allow_rebuild);
    void addByPoint(KdTreeNode **root, PointType point, bool allow_rebuild, int father_axis);
    void addByRange(KdTreeNode **root, BoxPointType boxpoint, bool allow_rebuild);
    void search(KdTreeNode *root, int k_nearest, PointType point, BoundedMaxHeap<PointTypeCmp> &q, float max_dist);
    void searchByRange(KdTreeNode *root, BoxPointType boxpoint, PointVector &Storage);
    void searchByRadius(KdTreeNode *root, PointType point, float radius, PointVector &Storage);
    bool criterionCheck(KdTreeNode *root);
    void pushDown(KdTreeNode *root);
    void update(KdTreeNode *root);
    void deleteTreeNodes(KdTreeNode **root);
    void downsample(KdTreeNode **root);
    bool samePoint(PointType a, PointType b);
    float calcDist(PointType a, PointType b);
    float calcBoxDist(KdTreeNode *node, PointType point);
    static bool pointCmpX(PointType a, PointType b);
    static bool pointCmpY(PointType a, PointType b);
    static bool pointCmpZ(PointType a, PointType b);

public:
    // delete_param：删除比例阈值。balance_param：平衡阈值。box_length：降采样体素边长。
    KdTree(float delete_param = 0.5, float balance_param = 0.6, float box_length = 0.2);
    ~KdTree();
    void setDeleteCriterionParam(float delete_param)
    {
        delete_criterion_param = delete_param;
    }
    void setBalanceCriterionParam(float balance_param)
    {
        balance_criterion_param = balance_param;
    }
    void setDownsampleParam(float downsample_param)
    {
        downsample_size = downsample_param;
    }
    void initializeKdTree(float delete_param = 0.5, float balance_param = 0.7, float box_length = 0.2);
    int size();
    int validNum();
    void rootAlpha(float &alpha_bal, float &alpha_del);
    void build(PointVector point_cloud);   // 清空后按点集重建整棵树
    // 返回的距离是平方距离。max_dist 是距离上限，不是平方。
    void nearestSearch(PointType point, int k_nearest, PointVector &Nearest_Points, vector<float> &Point_Distance, float max_dist = INFINITY);
    void boxSearch(const BoxPointType &Box_of_Point, PointVector &Storage);
    void radiusSearch(PointType point, const float radius, PointVector &Storage);
    int addPoints(PointVector &PointToAdd, bool downsample_on); // 仅降采样路径计数，关闭降采样时返回 0
    void addPointBoxes(vector<BoxPointType> &BoxPoints);       // 撤销盒子里的懒删除
    void deletePoints(PointVector &PointToDel);
    int deletePointBoxes(vector<BoxPointType> &BoxPoints);     // 返回新标成删除的点数
    void flatten(KdTreeNode *root, PointVector &Storage, DeletePointStorageSet storage_type);
    void acquireRemovedPoints(PointVector &removed_points);
    BoxPointType treeRange();
    PointVector pcl_storage;
    KdTreeNode *root_node = nullptr;
    int max_queue_size = 0;
};

// template <typename PointType>
// PointType KdTree<PointType>::zeroP = PointType(0,0,0);

}  // namespace ikd

#endif  // IKD_TREE_IKD_TREE_H