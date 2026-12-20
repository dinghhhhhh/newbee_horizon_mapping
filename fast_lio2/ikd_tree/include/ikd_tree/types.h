#ifndef IKD_TREE_TYPES_H
#define IKD_TREE_TYPES_H

// 包围盒、重建操作，以及 k 近邻堆和重建日志队列。
#define Q_LEN 1000000                            // 重建期间操作日志的环形队列容量

namespace ikd {

// 轴对齐盒子。vertex_min 含边界，vertex_max 不含边界。
struct BoxPointType
{
    float vertex_min[3];
    float vertex_max[3];
};

// 重建期间主线程做过、需要补到新树上的操作。
enum OperationSet
{
    AddPoint,
    DeletePoint,
    DeleteBox,
    AddBox,
    DownsampleDelete,
    PushDown
};

// flatten 时如何处理已删除、且不是降采样删掉的点。
enum DeletePointStorageSet
{
    NotRecord,
    DeletePointsRec,
    MultiThreadRec
};

// k 近邻用的定长最大堆。堆顶是当前结果里最远的点，满了就丢掉更远的。
template <typename T>
class BoundedMaxHeap
{
public:
    explicit BoundedMaxHeap(int max_capacity = 100)
    {
        cap = max_capacity;
        heap = new T[max_capacity];
        heap_size = 0;
    }

    ~BoundedMaxHeap()
    {
        delete[] heap;
    }

    void pop()
    {
        if (heap_size == 0)
            return;
        heap[0] = heap[heap_size - 1];
        heap_size--;
        moveDown(0);
    }

    T top()
    {
        return heap[0];
    }

    void push(T point)
    {
        if (heap_size >= cap)
            return;
        heap[heap_size] = point;
        floatUp(heap_size);
        heap_size++;
    }

    int size()
    {
        return heap_size;
    }

    void clear()
    {
        heap_size = 0;
    }

private:
    T *heap;
    int heap_size = 0;
    int cap = 0;

    void moveDown(int heap_index)
    {
        int l = heap_index * 2 + 1;
        T tmp = heap[heap_index];
        while (l < heap_size)
        {
            if (l + 1 < heap_size && heap[l] < heap[l + 1])
                l++;
            if (tmp < heap[l])
            {
                heap[heap_index] = heap[l];
                heap_index = l;
                l = heap_index * 2 + 1;
            }
            else
                break;
        }
        heap[heap_index] = tmp;
    }

    void floatUp(int heap_index)
    {
        int ancestor = (heap_index - 1) / 2;
        T tmp = heap[heap_index];
        while (heap_index > 0)
        {
            if (heap[ancestor] < tmp)
            {
                heap[heap_index] = heap[ancestor];
                heap_index = ancestor;
                ancestor = (heap_index - 1) / 2;
            }
            else
                break;
        }
        heap[heap_index] = tmp;
    }
};

// 固定容量环形队列，避免重建日志用 std::queue 反复分配。
template <typename T>
class RingQueue
{
public:
    void pop()
    {
        if (counter == 0)
            return;
        head++;
        head %= Q_LEN;
        counter--;
        if (counter == 0)
            is_empty = true;
    }

    T front()
    {
        return q[head];
    }

    T back()
    {
        return q[tail];
    }

    void clear()
    {
        head = 0;
        tail = 0;
        counter = 0;
        is_empty = true;
    }

    void push(T op)
    {
        q[tail] = op;
        counter++;
        if (is_empty)
            is_empty = false;
        tail++;
        tail %= Q_LEN;
    }

    bool empty()
    {
        return is_empty;
    }

    int size()
    {
        return counter;
    }

private:
    int head = 0;
    int tail = 0;
    int counter = 0;
    T q[Q_LEN];
    bool is_empty;
};

}  // namespace ikd

#endif  // IKD_TREE_TYPES_H