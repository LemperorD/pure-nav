#pragma once
#include <math.h>
#include <memory.h>
#include <pcl/point_types.h>
#include <pthread.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <queue>
#include <vector>

#define EPSS 1e-6
#define Minimal_Unbalanced_Tree_Size 10
#define Multi_Thread_Rebuild_Point_Num 1500
#define DOWNSAMPLE_SWITCH true
#define ForceRebuildPercentage 0.2
#define Q_LEN 1000000

using namespace std;

/**
 * @brief 与坐标轴平行的包围盒，三个分量按 x、y、z 排列。
 */
struct BoxPointType {
  float vertex_min[3];
  float vertex_max[3];
};

/**
 * @brief 后台重建期间记录的增删操作及标记下推操作。
 */
enum operation_set {
  ADD_POINT,
  DELETE_POINT,
  DELETE_BOX,
  ADD_BOX,
  DOWNSAMPLE_DELETE,
  PUSH_DOWN
};

/**
 * @brief 展开子树时选择是否记录被删除的点，以及写入哪个缓冲区。
 */
enum delete_point_storage_set {
  NOT_RECORD,
  DELETE_POINTS_REC,
  MULTI_THREAD_REC
};

/**
 * @brief 增量 k-d 树。构造时启动后台线程，析构时等待退出。
 * @note 内置大型环形队列，建议在堆上创建，避免复制。外部写操作须串行。
 */
template <typename PointType>
class KD_TREE {
public:
  using PointVector =
      std::vector<PointType, Eigen::aligned_allocator<PointType>>;
  using Ptr = std::shared_ptr<KD_TREE<PointType>>;

  /**
   * @brief 节点同时维护分割轴、有效性、子树范围与延迟删除标记。
   */
  struct KD_TREE_NODE {
    PointType point;
    int division_axis;
    int TreeSize = 1;
    int invalid_point_num = 0;
    int down_del_num = 0;
    bool point_deleted = false;
    bool tree_deleted = false;
    bool point_downsample_deleted = false;
    bool tree_downsample_deleted = false;
    bool need_push_down_to_left = false;
    bool need_push_down_to_right = false;
    bool working_flag = false;
    pthread_mutex_t push_down_mutex_lock;
    float node_range_x[2], node_range_y[2], node_range_z[2];
    float radius_sq;
    KD_TREE_NODE* left_son_ptr = nullptr;
    KD_TREE_NODE* right_son_ptr = nullptr;
    KD_TREE_NODE* father_ptr = nullptr;

    float alpha_del;
    float alpha_bal;
  };

  /**
   * @brief 一次前台操作的快照。后台树构建完成后按原顺序回放。
   */
  struct Operation_Logger_Type {
    PointType point;
    BoxPointType boxpoint;
    bool tree_deleted, tree_downsample_deleted;
    operation_set op;
  };

  /**
   * @brief 候选点及到查询点的距离平方，距离接近时用横坐标打破平局。
   */
  struct PointType_CMP {
    PointType point;
    float dist = 0.0;
    PointType_CMP(PointType p = PointType(), float d = INFINITY) {
      this->point = p;
      this->dist = d;
    };
    bool operator<(const PointType_CMP& a) const {
      if (fabs(dist - a.dist) < 1e-10) {
        return point.x < a.point.x;
      } else {
        return dist < a.dist;
      }
    }
  };

  /**
   * @brief 定容大顶堆。堆顶是当前候选中最远的点，用于剪枝。
   */
  class MANUAL_HEAP {
  public:
    /**
     * @brief 预分配候选点空间。
     */
    MANUAL_HEAP(int max_capacity = 100)

    {
      cap = max_capacity;
      heap = new PointType_CMP[max_capacity];
      heap_size = 0;
    }

    /**
     * @brief 释放堆数组。
     */
    ~MANUAL_HEAP() {
      delete[] heap;
    }
    /**
     * @brief 移除堆顶并恢复堆序。
     */
    void pop() {
      if (heap_size == 0) {
        return;
      }
      heap[0] = heap[heap_size - 1];
      heap_size--;
      MoveDown(0);
      return;
    }
    /**
     * @brief 读取当前最远的候选点。
     */
    PointType_CMP top() {
      return heap[0];
    }
    /**
     * @brief 插入候选点并沿父链上浮。
     */
    void push(PointType_CMP point) {
      if (heap_size >= cap) {
        return;
      }
      heap[heap_size] = point;
      FloatUp(heap_size);
      heap_size++;
      return;
    }
    /**
     * @brief 取得堆中有效元素数量。
     */
    int size() {
      return heap_size;
    }
    /**
     * @brief 清空候选集合并复用存储。
     */
    void clear() {
      heap_size = 0;
      return;
    }

  private:
    PointType_CMP* heap;
    void MoveDown(int heap_index) {
      int l = heap_index * 2 + 1;
      PointType_CMP tmp = heap[heap_index];
      while (l < heap_size) {
        if (l + 1 < heap_size && heap[l] < heap[l + 1]) {
          l++;
        }
        if (tmp < heap[l]) {
          heap[heap_index] = heap[l];
          heap_index = l;
          l = heap_index * 2 + 1;
        } else {
          break;
        }
      }
      heap[heap_index] = tmp;
      return;
    }
    void FloatUp(int heap_index) {
      int ancestor = (heap_index - 1) / 2;
      PointType_CMP tmp = heap[heap_index];
      while (heap_index > 0) {
        if (heap[ancestor] < tmp) {
          heap[heap_index] = heap[ancestor];
          heap_index = ancestor;
          ancestor = (heap_index - 1) / 2;
        } else {
          break;
        }
      }
      heap[heap_index] = tmp;
      return;
    }
    int heap_size = 0;
    int cap = 0;
  };

  /**
   * @brief 定长环形日志，读写端由外部互斥量协调。写入前必须保证有剩余容量。
   */
  class MANUAL_Q {
  private:
    int head = 0, tail = 0, counter = 0;
    Operation_Logger_Type q[Q_LEN];
    bool is_empty;

  public:
    /**
     * @brief 移除最早的操作。
     */
    void pop() {
      if (counter == 0) {
        return;
      }
      head++;
      head %= Q_LEN;
      counter--;
      if (counter == 0) {
        is_empty = true;
      }
      return;
    }
    /**
     * @brief 读取最早的待回放操作。
     */
    Operation_Logger_Type front() {
      return q[head];
    }
    /**
     * @brief 读取尾部写指针所在槽位。
     */
    Operation_Logger_Type back() {
      return q[tail];
    }
    /**
     * @brief 重置读写位置和计数。
     */
    void clear() {
      head = 0;
      tail = 0;
      counter = 0;
      is_empty = true;
      return;
    }
    /**
     * @brief 在写位置记录操作，推进尾指针。
     */
    void push(Operation_Logger_Type op) {
      q[tail] = op;
      counter++;
      if (is_empty) {
        is_empty = false;
      }
      tail++;
      tail %= Q_LEN;
    }
    /**
     * @brief 判断是否还有待回放操作。
     */
    bool empty() {
      return is_empty;
    }
    /**
     * @brief 获取待回放的操作数。
     */
    int size() {
      return counter;
    }
  };

private:
  bool termination_flag = false;
  bool rebuild_flag = false;
  pthread_t rebuild_thread;
  pthread_mutex_t termination_flag_mutex_lock, rebuild_ptr_mutex_lock,
      working_flag_mutex, search_flag_mutex;
  pthread_mutex_t rebuild_logger_mutex_lock, points_deleted_rebuild_mutex_lock;

  MANUAL_Q Rebuild_Logger;
  PointVector Rebuild_PCL_Storage;
  KD_TREE_NODE** Rebuild_Ptr = nullptr;
  int search_mutex_counter = 0;
  static void* multi_thread_ptr(void* arg);
  /**
   * @brief 后台执行快照、重建、回放和替换，减少阻塞查询的时间。
   */
  void multi_thread_rebuild();
  void start_thread();
  void stop_thread();
  void run_operation(KD_TREE_NODE** root, Operation_Logger_Type operation);

  int Treesize_tmp = 0, Validnum_tmp = 0;
  float alpha_bal_tmp = 0.5, alpha_del_tmp = 0.0;
  float delete_criterion_param = 0.5f;
  float balance_criterion_param = 0.7f;
  float downsample_size = 0.2f;
  bool Delete_Storage_Disabled = false;
  KD_TREE_NODE* STATIC_ROOT_NODE = nullptr;
  PointVector Points_deleted;
  PointVector Downsample_Storage;
  PointVector Multithread_Points_deleted;
  /**
   * @brief 初始化节点统计量和推送标记。
   */
  void InitTreeNode(KD_TREE_NODE* root);
  void Test_Lock_States(KD_TREE_NODE* root);
  /**
   * @brief 选择跨度最大的轴，以中位点递归建树。
   */
  void BuildTree(KD_TREE_NODE** root, int l, int r, PointVector& Storage);
  /**
   * @brief 按子树规模选择原地重建或提交后台重建。
   */
  void Rebuild(KD_TREE_NODE** root);
  int Delete_by_range(KD_TREE_NODE** root, BoxPointType boxpoint,
                      bool allow_rebuild, bool is_downsample);
  void Delete_by_point(KD_TREE_NODE** root, PointType point,
                       bool allow_rebuild);
  void Add_by_point(KD_TREE_NODE** root, PointType point, bool allow_rebuild,
                    int father_axis);
  void Add_by_range(KD_TREE_NODE** root, BoxPointType boxpoint,
                    bool allow_rebuild);
  /**
   * @brief 用包围盒距离下界剪枝，递归维护 k 个最近候选。
   */
  void Search(KD_TREE_NODE* root, int k_nearest, PointType point,
              MANUAL_HEAP& q, float max_dist);
  void Search_by_range(KD_TREE_NODE* root, BoxPointType boxpoint,
                       PointVector& Storage);
  void Search_by_radius(KD_TREE_NODE* root, PointType point, float radius,
                        PointVector& Storage);
  /**
   * @brief 检查删除比例与子树失衡程度是否越界。
   */
  bool Criterion_Check(KD_TREE_NODE* root);
  /**
   * @brief 访问子树前向下传递删除标记。
   */
  void Push_Down(KD_TREE_NODE* root);
  /**
   * @brief 子节点改变后向上合并范围、节点数和失效数。
   */
  void Update(KD_TREE_NODE* root);
  void delete_tree_nodes(KD_TREE_NODE** root);
  void downsample(KD_TREE_NODE** root);
  bool same_point(PointType a, PointType b);
  float calc_dist(PointType a, PointType b);
  float calc_box_dist(KD_TREE_NODE* node, PointType point);
  static bool point_cmp_x(PointType a, PointType b);
  static bool point_cmp_y(PointType a, PointType b);
  static bool point_cmp_z(PointType a, PointType b);

public:
  /**
   * @brief 设置删除阈值、平衡阈值与体素边长，启动重建线程。
   */
  KD_TREE(float delete_param = 0.5, float balance_param = 0.6,
          float box_length = 0.2);
  /**
   * @brief 停止后台线程后释放整棵树。
   */
  ~KD_TREE();
  /**
   * @brief 设置触发重建的失效点比例阈值。
   */
  void Set_delete_criterion_param(float delete_param) {
    delete_criterion_param = delete_param;
  }
  /**
   * @brief 设置触发重建的子树失衡比例。
   */
  void Set_balance_criterion_param(float balance_param) {
    balance_criterion_param = balance_param;
  }
  /**
   * @brief 设置降采样体素的边长，与点坐标同单位。
   */
  void set_downsample_param(float downsample_param) {
    downsample_size = downsample_param;
  }
  /**
   * @brief 更新两个重建阈值和体素边长。
   */
  void InitializeKDTree(float delete_param = 0.5, float balance_param = 0.7,
                        float box_length = 0.2);
  /**
   * @brief 返回包含尚未清理的删除点在内的节点数。
   */
  int size();
  /**
   * @brief 查询有效点数，重建期间可能返回缓存值或负值。
   */
  int validnum();
  /**
   * @brief 读取根节点的平衡指标和删除比例。
   */
  void root_alpha(float& alpha_bal, float& alpha_del);
  /**
   * @brief 用输入点云替换原树，建树时允许重排点副本。
   */
  void Build(PointVector point_cloud);
  /**
   * @brief 查询最近的 k 个点。max_dist 是距离上限，Point_Distance
   * 输出距离平方。
   * @pre k_nearest 大于零。匹配不足时先检查输出点数。
   */
  void Nearest_Search(PointType point, int k_nearest,
                      PointVector& Nearest_Points,
                      vector<float>& Point_Distance, float max_dist = INFINITY);
  /**
   * @brief 查询轴对齐盒内的有效点。
   */
  void Box_Search(const BoxPointType& Box_of_Point, PointVector& Storage);
  /**
   * @brief 取球形邻域内的有效点，半径与坐标同单位。
   */
  void Radius_Search(PointType point, const float radius, PointVector& Storage);
  /**
   * @brief 批量插点。降采样开启时优先保留靠近体素中心的点。
   */
  int Add_Points(PointVector& PointToAdd, bool downsample_on);
  /**
   * @brief 恢复指定盒内可恢复的逻辑删除点。
   */
  void Add_Point_Boxes(vector<BoxPointType>& BoxPoints);
  /**
   * @brief 按坐标标记删除点，空间在重建时回收。
   */
  void Delete_Points(PointVector& PointToDel);
  /**
   * @brief 删除多个盒内的点，返回本次累计删除点数。
   */
  int Delete_Point_Boxes(vector<BoxPointType>& BoxPoints);
  /**
   * @brief 展开子树收集有效点，按策略缓存被移除的点。
   */
  void flatten(KD_TREE_NODE* root, PointVector& Storage,
               delete_point_storage_set storage_type);
  /**
   * @brief 取出并清空删除点缓存。
   */
  void acquire_removed_points(PointVector& removed_points);
  /**
   * @brief 返回根节点的空间包围盒。
   */
  BoxPointType tree_range();
  PointVector PCL_Storage;
  KD_TREE_NODE* Root_Node = nullptr;
  int max_queue_size = 0;
};
