## 2. 公共数据、坐标与工厂

入口位于 `src/core`，链接 `pure_nav_core` 后包含 `data/...`、`factory/...`。
该目标为 INTERFACE 库，对外传递 C++17 和 Eigen。

### 2.1 通用类型与时钟

| 类型 / 规则 | 含义 |
|---|---|
| `Timestamp` | 有符号 64 位 ns；导航、自瞄使用主机单调时钟 |
| `Vec3d,Quaterniond,Pose3D` | Eigen 向量/四元数；位姿包含 position 和 orientation |
| `DataHeader` | `stamp_ns,sequence,session,frame`；同一次输入链路保留消息身份 |
| `Frame` | Unknown=0、Map=1、Odom=2、Base=3、Lidar=4、Camera=5、Gimbal=6 |
| `DataStatus` | Unavailable=0、Valid=1、Stale=2、Invalid=3 |
| SI 单位 | 位置 m、速度 m/s、角度 rad、角速度 rad/s；像素和配置中明确声明的 ms/us 除外 |
| 四元数 | C++ Eigen 构造顺序 `(w,x,y,z)`；JSON 数组为 `[x,y,z,w]` |

设备时间 ticks、雷达设备 ns、仿真 `time_s`、主机单调 ns、Unix 毫秒是不同时间域。
不得仅乘换算比例就认为已同步。定位/检测时间对应采样，不是处理结束时间。
来源重启应更换 session，不能只将 sequence 归零。图像、共享占据和 SDK 缓冲的
所有权在各模块说明；有 vector/string 的进程内对象不得直接作为共享内存布局。

### 2.2 数据族导航

| 头文件 | 核心数据 |
|---|---|
| `data/nav_ds.hpp` | `PointCloudMap,ImuSample,LocalizationInput,NavigationState,TerrainMap,RobotCapability,NavigationGoal,PlanningInput,Trajectory,ControlInput,ChassisCommand` |
| `data/autoaim_ds.hpp` | `Image,DetectionFrame,CameraModel,ObserverState,AutoAimInput,TargetState,AimSolution` |
| `data/simulation_ds.hpp` | `SimulationState`：世界系真值及仿真秒数 |

`NavigationState.linear_velocity` 在参考系，angular_velocity 为车体系；
`ChassisCommand` 的线/角速度均为车体系。仿真真值的两种速度为世界系。
`valid_until_ns` 是有效期，不代替来源时间、定位状态、观测年龄、会话和地图版本检查。

### 2.3 统一产品与类型化工厂

| API | 生命周期 / 返回 |
|---|---|
| `IProduct::init()` | 初始化或重置；失败抛异常，初始化本身不负责应用线程编排 |
| `IProduct::getFreq() const noexcept` | 算法为建议 Hz；驱动为输出实测 Hz；0 的含义由产品说明 |
| `IFactory::createProduct()` | `unique_ptr<IProduct>`，创建未初始化的新产品，拒绝空结果 |
| `ITypedFactory<T>::createTypedProduct()` | 保留产品族类型的 `unique_ptr<T>` |
| `ConcreteFactory<Product,Factory>::create()` | 具体产品类型；支持保存构造回调，空回调/空结果抛异常 |

| 产品族 | 基类 / 工厂 | 具体工厂别名 |
|---|---|---|
| 驱动 | `IDriver` / `IDriverFactory` | `DriverFactory<Product>` |
| 导航 | `INavigationProduct` / `INavigationFactory` | `NavigationFactory<Product>` |
| 自瞄 | `IAutoAimProduct` / `IAutoAimFactory` | `AutoAimFactory<Product>` |
| 仿真 | `ISimulation` / `ISimulationFactory` | `SimulationFactory<Product>` |

产品调用线程与资源启动不同：驱动有显式 start/stop，仿真由调用线程 step，导航
由应用线程编排，自瞄当前顺序调用。不要对所有产品套用同一“init 后自动运行”假设。
独占产品不可跨线程并发调用，明确标注线程安全的快照/公共工具除外。
