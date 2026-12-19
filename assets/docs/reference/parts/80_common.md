## 9. 公共工具与 IMU 标定 API

### 9.1 YAML 配置工具

头文件 `config/yaml.hpp`，目标 `pure_nav_config`，命名空间 `pure::common::config`。

| API | 行为 |
|---|---|
| `load(path)` | 加载映射根，递归拒绝重复键；格式/I/O 的 YAML 错误转 invalid_argument |
| `uniqueKeys(node,context)` | 递归检查重复键，序列元素也检查 |
| `keys(node,allowed,context)` | 严格字段白名单，不代替必填值读取 |
| `value<T>(node,name)` | 必须存在且为 scalar，再按 YAML 转 T |
| `number(node,name,allow_zero=false)` | 有限正数，允许零时为非负 |
| `count(node,name)` | 正整数，范围须可放入 size_t |
| `version(root)` | 可省略 version，显式给出时只支持 1；模块可自行要求必填 |
| `resolve(file,name)` | 非空 name 相对 file 的绝对父目录解析，空字符串返回空路径 |
| `moduleFile(directory,filename="config.yaml")` | 模块目录须为绝对路径，结果文件存在，否则异常 |

配置路径通常相对 YAML 所在位置；日志环境目录等另有 cwd 约定，不能全局推断。
修改文件不更新已创建的算法工厂快照。

### 9.2 坐标变换树

`geometry/frame_transforms.hpp`，目标 `pure_nav_geometry`，
`pure::common::FrameTransforms`。坐标名称独立于 core::Frame 枚举。

| API | 参数 / 返回 |
|---|---|
| `setTransform(parent,child,parent_from_child)` | 每个 child 一个 parent；更新/重新挂接，拒绝空名称、环和非刚体 |
| `lookup(target,source)` | source→target 的 Eigen Isometry3d，同名为单位，不连通抛 out_of_range |
| `canTransform(target,source)` | 查询是否可组合 |
| `transformPoint(target,source,point)` | 旋转+平移 |
| `transformVector(target,source,vector)` | 只旋转 |
| `transformPose(target,source,source_from_object)` | 完整位姿变换 |

共享锁读取、独占锁更新；不包含时间历史、插值、时钟同步或去畸变。批量点云可先
lookup 一次再自行批量应用。所有长度单位由调用者统一。

### 9.3 环与驱动队列

| 类型 / 目标 | 方法与语义 |
|---|---|
| `pure::common::RingBuffer<T>` / `pure_nav_ring_buffer` | `write(ptr,count)/read(ptr,count)` 返回实际元素数；capacity/getOccupied/getFree/clear；满时部分写、不覆盖，非线程安全，构造后读写不分配 |
| 兼容 `ringbuffer<T>` | 进程内 RingBuffer 的全局别名 |
| `pure::common::SharedRingBuffer<T>` / `pure_nav_shared_ring` | 共享广播环，write/read/name；跨进程逐槽 seqlock，满时覆盖旧数据，见驱动章节 |
| `pure::driver::BlockingQueue<T>` | `reset(capacity,policy)/push(item)/pop(out,timeout_ms)/close()`，以及 size/capacity/dropped/closed；push 永不等空位，满时 DropOldest 或 DropNewest |
| `pure::driver::DriverFrequency` / 驱动支持目标 | `reset()/tick()/get()`，原子字段；一个采集线程记录、多个线程查询，少于两个样本为 0；产品停止时的返回由驱动控制 |

RingBuffer 只接受可平凡复制的非 cv 元素，容量/计数以元素为单位，不是字节。
BlockingQueue 默认空容量只用于稍后 reset；reset 需确认没有其他线程访问。
应用层带背压的 BoundedQueue 与上述丢弃式传感器队列不是同一类型。

### 9.4 日志库

`log/log.hpp`，`pure_nav_log`，命名空间 `pure::common::log`。

| API | 行为 |
|---|---|
| `parseLevel(string)` | trace/debug/info/warn/error/off，小写，非法抛 invalid_argument |
| `configure(Options)` | 验证并打开文件后替换配置，失败保留原配置 |
| `configureFromEnvironment(process)` | 读取 PURE_NAV_LOG_*，文件命名 `<process>-<pid>.log` |
| `enabled(level)` | 至少一路接收该等级时 true |
| `write(level,component,message,source=nullptr,line=0,function=nullptr)` | 线程安全同步输出，运行期异常不传播 |
| `flush()` | 刷新用户态缓冲，不执行 fsync |
| `PN_LOG_TRACE/DEBUG/INFO/WARN/ERROR(component,...)` | 流式拼接并附调用点，过滤时不计算消息参数 |

Options 有公共/终端/文件等级、console、file、color、max_file_bytes、backup_count。
默认 stderr INFO、自动终端颜色，文件未启用。默认轮转 10 MiB、保留三份备份。
环境变量为 `PURE_NAV_LOG_LEVEL/CONSOLE_LEVEL/FILE_LEVEL/COLOR/DIR`；DIR 相对 cwd。
文件写入/轮转失败时回退 stderr，重新 configure 可恢复。每个文件只允许一个进程
写入。同步日志含锁和磁盘 I/O，不承诺实时延迟，不能在信号处理函数里调用。

### 9.5 通用滤波与 B 样条

`filters.hpp`，目标 `pure_nav_common_libs`，命名空间 `pure::common`。
`Filter<T>` 提供 update(value)、apply(vector)、reset；当前显式实例化 float/double。
apply 会先 reset，输出与输入等长。各实例由调用者串行使用。

| 产品 | 构造参数 / 行为 |
|---|---|
| `SlidingWindowFilter<T>` / `MovingAverageFilter<T>` | 正窗口长度，未满窗口按已有样本均值 |
| `MedianFilter<T>` | 正窗口长度；偶数样本取两中值均值 |
| `FirstOrderLowPassFilter<T>` | alpha∈(0,1]；首样本为初值，EMA |
| `KalmanFilter1D<T>` | process_noise、measurement_noise、初值、初始误差；不会以首样本自动替换构造初值 |

`bspline_optimizer/bspline_optimizer.hpp`，目标 `pure_nav_bspline`，
`bspline_optimizer::BSplineOptimizer` 是独立二维几何优化工具：

| API | 输入 / 输出 |
|---|---|
| 构造 `BSplineConfig` | 阶数、平滑/距离/ESDF 权重、迭代数、走廊、安全距离等 |
| `fit(path)` | XY 航点拟合，返回 bool；完整 7 阶需足够点，短路径降低有效阶数 |
| `optimize(num_samples=200)` | 返回路径、曲率、控制点、代价和收敛指标的 BSplineResult |
| `sample(N)/curvatureAt(u)/computeCurvatureEnergy()` | 采样、局部曲率、积分曲率能量 |
| `isFitted()/state()/config()` | 查询及访问内部状态；可变 state 仅供懂得维护不变量的调用者 |

BSplineState 的 costmap/ESDF 数组是非拥有指针，调用期必须有效且布局/单位一致。
此工具输出不是底盘运动授权，导航产品仍执行地形和碰撞检查。BasisCache/detail
辅助结构是算法内部接口，不建议业务直接依赖。旧 `pure_math_tools.hpp` 只有一组
遗留函数声明，当前 common 目标未提供对应实现，不列为可链接的公共数学 API。

### 9.6 IMU 六面标定

头文件 `imu_calibration/calibrator.hpp`，目标 `pure_nav::imu_calibration`
（别名对应 `imu_calibration_core`），命名空间 `imu_calibration`。

| API | 合同 |
|---|---|
| `Settings::validate()/to_yaml()/from_yaml(node)` | 校验/序列化标定设置 |
| `Calibrator(settings={})` | 独占采样状态，不自动打开传感器 |
| `add(stamp,accel,gyro,frame_id="")` | stamp 秒、包含重力的比力 m/s²、gyro rad/s；返回 optional Event |
| `reset_pending()` | 清待采集状态，保留已完成面 |
| `completed_count()/has_face(index)/active_face()/remaining_faces()` | 已完成面数、单面、当前面及剩余描述 |
| `solve() const` | 六面求解与质量检查，返回 YAML::Node；条件不满足抛异常 |
| `write_result(path,result)` | 父目录须存在，同目录临时文件+fsync+原子 rename，失败保留旧结果 |

单线程 API，输入时刻须正且严格递增，frame_id 不可混用。移动、断流或坏样本可
重置当前面，完成面保留。默认每面静止 1.5 s、采样 5 s 且至少 200 点。输出为三轴
对角 bias/scale；静止六面不能辨识陀螺仪比例系数，结果会明确标记。

```cpp
imu_calibration::Calibrator calibrator;
auto event = calibrator.add(stamp_s, acceleration, angular_velocity, "livox_imu");
if (calibrator.completed_count() == 6) {
  auto result = calibrator.solve();
  // 在驱动收包线程之外保存；父目录由调用者创建。
}
```

更完整的采样单位、CLI、质量与噪声约定见
[标定说明](../../../src/utils/calibration/imu_calibration/README.md)。
