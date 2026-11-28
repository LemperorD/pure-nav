# 自瞄 API 参考

适用范围：本仓库 C++17 原生自瞄接口、进程配置与设备后端。
接口以源代码声明为准；第三方检测/跟踪算法内部接口不属于稳定公共入口。
本文件和同目录 `AUTO_AIM_API.html` 一起维护，后者可离线搜索和打印。

## 1. 数据与调用约定

| 项目 | 约定 |
| --- | --- |
| 距离、速度、角度 | m、m/s、rad、rad/s；不在接口边界使用度 |
| 时间 | `Timestamp=int64_t`，主机单调纳秒 |
| 姿态 | Eigen `Quaterniond(w,x,y,z)` 构造；`Pose3D::orientation` 将局部坐标旋转到消息头参考系 |
| 参考系 | `Frame`：Unknown=0、Map=1、Odom=2、Base=3、Lidar=4、Camera=5、Gimbal=6 |
| 消息身份 | `DataHeader.stamp_ns`、`sequence`、`session`、`frame`；来源重启更换 session |
| 有效期 | `valid_until_ns` 不能代替来源时间检查；过期目标/无效观察者不输出角度 |
| 所有权 | 工厂 `unique_ptr` 转移产品；图像 `pixels` 由输入拥有数据 |
| 并发 | 每个可变产品由单线程独占；进程顺序执行 detect→track→solve |
| 初始化与失败 | 先 `init()` 再算法调用；未初始化抛异常；坏的运行输入返回 `kInvalid`/`kLost` |

`DataStatus`：Unavailable=0、Valid=1、Stale=2、Invalid=3。
`TrackingState`：Lost=0、Acquiring=1、Tracking=2、Predicting=3。
`PixelFormat`：Unknown=0、Mono8=1、Bgr8=2、Rgb8=3。
`AutoAimModule`：Detector=0、Tracker=1、Solver=2。

## 2. 产品与工厂

声明：`src/core/factory/abstract.hpp`、`src/core/factory/autoaim_factory.hpp`。

| API | 行为 |
| --- | --- |
| IProduct::init() | 装配线程初始化/重置，不启动业务线程 |
| IProduct::getFreq() | 建议 Hz；算法返回 0 表示事件触发 |
| IFactory::createProduct() | 创建独立未初始化产品，返回 unique_ptr；不返回空指针 |
| `ITypedFactory<T>::createTypedProduct()` | 保留产品族类型的创建入口 |
| `ConcreteFactory<Product,Factory>::create()` | 创建具体类型，可注入构造回调 |
| IAutoAimProduct::module() | Detector=0、Tracker=1、Solver=2 |
| `AutoAimFactory<Product>` | ConcreteFactory 的自瞄族别名 |

自瞄算法工厂返回 `unique_ptr<IAutoAimFactory>`。产品公共类型是
`IAutoAimProduct`，调用者检查 `dynamic_cast<IDetector/ITracker/IAimSolver*>` 后
转交所有权。工厂创建时校验并保存 YAML 快照，之后修改文件不影响已创建工厂。
每次 `createTypedProduct()` 创建独立状态。

```cpp
#include "autoaim_common/detector.hpp"

auto factory = pure::autoaim::makeDetectorFactoryFor("color_detector");
auto product = factory->createTypedProduct();
auto& detector = dynamic_cast<pure::core::IDetector&>(*product);
product->init();
auto frame = detector.detect(image);  // 空但有效的检测与推理失败分开。
```

## 3. 检测 IDetector

入口：`src/auto_aim/autoaim_common/detector.hpp`；链接 `pure_nav_auto_aim`。

| API | 参数与返回 |
| --- | --- |
| pure::autoaim::defaultDetectorConfigPath(algorithm="color_detector") | 模块绝对参数路径 |
| pure::autoaim::makeDetectorFactoryFor(algorithm) | 按名称选择后端，自动定位内部参数 |
| pure::autoaim::makeDetectorFactory(config_path=default) | 校验内部参数并创建工厂 |
| IDetector::detect(image) | 单帧图像 → DetectionFrame；保留原图时间、序号、会话与相机坐标系 |

`color_detector` 将像素按目标颜色欧氏距离阈值化后提取四邻域连通域，输出
外接框与质心关键点，置信度为框内前景占比。支持 `kRgb8`/`kBgr8`/`kMono8`；
未知格式、尺寸或行跨度非法返回 `kInvalid`。参数位于
`autoaim_common/detector/backends/color_detector/config.yaml`（目标颜色、容差、
最小面积、最大检测数、频率）。

## 4. 跟踪 ITracker

入口：`src/auto_aim/autoaim_common/tracker.hpp`。

| API | 参数与返回 |
| --- | --- |
| pure::autoaim::defaultTrackerConfigPath(algorithm="constant_velocity") | 模块绝对参数路径 |
| pure::autoaim::makeTrackerFactoryFor(algorithm) | 按名称选择后端 |
| pure::autoaim::makeTrackerFactory(config_path=default) | 校验参数并创建工厂 |
| ITracker::track(input, detections) | 原图+标定+同步观察者与同帧检测 → TargetState |

`constant_velocity` 用针孔模型与 `target_size_m` 从检测框恢复相机系深度，经
`camera_in_gimbal`、云台角度与 `base_pose` 变换到观察者参考系后做六维恒速
卡尔曼滤波。无观测在 `max_prediction_s` 内预测（`kPredicting`），超期 `kLost`；
预测与观测距离超过 `gate_distance_m` 视为目标跳变并更换 `track_id`。目标朝向
未知，输出四元数为单位。参数位于
`autoaim_common/tracker/backends/constant_velocity/config.yaml`。

## 5. 解算 IAimSolver

入口：`src/auto_aim/autoaim_common/solver.hpp`。

| API | 参数与返回 |
| --- | --- |
| pure::autoaim::defaultSolverConfigPath(algorithm="gimbal") | 模块绝对参数路径 |
| pure::autoaim::makeSolverFactoryFor(algorithm) | 按名称选择后端 |
| pure::autoaim::makeSolverFactory(config_path=default) | 校验参数并创建工厂 |
| IAimSolver::solve(target, observer, now_ns) | 三维目标+观察者 → AimSolution |

`gimbal` 将参考系目标位置经 `base_pose` 逆变换到车体系，扣除 `gimbal_offset_m`
后解出 yaw（绕 +z）与 pitch（绕 +y、向上为正）。目标 `kLost`、观察者无效、
目标过期或参考系不一致时返回 `kInvalid`。参数位于
`autoaim_common/solver/backends/gimbal/config.yaml`。

## 6. 设备后端

入口：`src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp`。

| API | 行为 |
| --- | --- |
| AutoAimBackend::next(input) | 同步输入，填充 `AutoAimInput`；返回 Waiting/Ready/Finished |
| AutoAimBackend::publish(solution) | 有界云台角度输出 |
| pure::app::loadAutoAimBackend(library_path, config_path) | 载入动态库并绑定销毁，后端释放后才卸载 |

后端动态库导出 `pure_nav_create_autoaim_backend(const char*)` 与
`pure_nav_destroy_autoaim_backend(AutoAimBackend*)` 两个 C 接口。这是 C++ ABI
边界，不是稳定 C 插件协议；结构变更须重新编译后端。`next` 有界返回，所有
回调使用同一单调时钟。

## 7. 进程与命令行

进程 `pure_nav_auto_aim_process`（`src/app/auto_aim.cpp`）读取
`config/autoaim.yaml` 的 `algorithms.detector/predictor/gimbal` 三项算法名，
创建三个产品后单线程顺序执行 `next → detect → track → solve → publish`。

```bash
bin/pure_nav_auto_aim_process --check-config
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --backend /path/to/lib.so
```

`config/autoaim.yaml` 只填写算法名；参数由各模块从自身目录读取。无后端时
进程报错退出，因为图像、标定与同步观察者状态只能由设备适配层提供。
进程与 UI 共用 `runtime/autoaim_config.hpp` 中的 `loadAutoAimConfig(path)`，
读取算法名称，并相对 YAML 所在目录解析设备库路径；配置校验不加载动态库。
运行流程见 [自瞄接入层说明](../../src/auto_aim/autoaim_common/README.md)。

## 8. 接入与验证索引

| 功能 | 测试/说明 |
| --- | --- |
| 工厂类型与参数拒绝 | autoaim_contracts |
| 进程配置校验及 UI 一致性 | app_autoaim_config、app_autoaim_config_validation |
| 颜色检测、卡尔曼、几何解算边界 | autoaim_contracts 内各用例 |
| 构建 | [BUILD](BUILD.md)、[参数体系](CONFIGURATION.md) |

实际执行默认完整 `bash scripts/autoBuild.sh project`，测试构建用 `--tests`，
再运行 `ctest --test-dir build --output-on-failure`。单元测试不能替代真机
检测精度与云台标定验证。

## 9. 精确声明附录

运行 `python3 scripts/generateAutoAimApi.py` 可重新生成下面的公共头文件附录
及离线 HTML（文档生成脚本需要 `python3-markdown`，运行程序不依赖它）。
附录完整保留声明和 Doxygen；内部实现头、第三方代码不属于公共自瞄接口。

<!-- API_HEADERS_BEGIN -->

### src/core/data/type_alias.hpp

```cpp
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace pure::core {
  using Mat3f = Eigen::Matrix3f;           ///< 三阶浮点矩阵。
  using Vec3f = Eigen::Vector3f;           ///< 三维浮点向量。
  using Vec3d = Eigen::Vector3d;           ///< 三维双精度向量。
  using Quaterniond = Eigen::Quaterniond;  ///< 姿态四元数，使用前须归一化。
  using Timestamp = std::int64_t;          ///< 本机单调时钟时间，单位 ns。

  /// @brief 数据坐标系；变换由应用层提供，禁止仅改标识冒充变换。
  enum class Frame : std::uint8_t {
    kUnknown,
    kMap,
    kOdom,
    kBase,
    kLidar,
    kCamera,
    kGimbal
  };
  /// @brief 一次观测的身份；时间 0 合法，业务字段显式表达有效性。
  struct DataHeader {
    Timestamp stamp_ns{0};         ///< 采样时刻，不是处理完成时刻。
    std::uint64_t sequence{0};     ///< 会话内递增序号。
    std::uint64_t session{0};      ///< 来源重启后更换的会话号。
    Frame frame{Frame::kUnknown};  ///< 数据坐标系。
  };
  /// @brief 三维位姿；orientation 将局部坐标旋转到消息头参考系。
  struct Pose3D {
    Vec3d position{Vec3d::Zero()};                     ///< 位置，m。
    Quaterniond orientation{Quaterniond::Identity()};  ///< 单位四元数。
  };
  /// @brief 数据健康状态；有效期限由调度方按单调时钟检查。
  enum class DataStatus : std::uint8_t {
    kUnavailable,
    kValid,
    kStale,
    kInvalid
  };
}  // namespace pure::core
```

### src/core/data/autoaim_ds.hpp

```cpp
#pragma once

#include <vector>

#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 相机像素布局；应用层负责厂商缓冲转换。
  enum class PixelFormat : std::uint8_t { kUnknown, kMono8, kBgr8, kRgb8 };
  /// @brief 拥有像素数据的图像；不借用已经归还的相机缓冲。
  struct Image {
    DataHeader header;  ///< 曝光中点时刻，坐标系为相机。
    std::uint32_t width{0}, height{0}, stride_bytes{0};  ///< 图像尺寸及行跨度。
    PixelFormat format{PixelFormat::kUnknown};           ///< 像素格式。
    std::vector<std::uint8_t> pixels;  ///< 至少 stride_bytes * height 字节。
  };
  /// @brief 图像中的矩形区域，以左上角为原点。
  struct ImageRect {
    double x{0}, y{0}, width{0}, height{0};  ///< 像素单位。
  };
  /// @brief 图像关键点，用于目标几何与位姿估计。
  struct ImagePoint {
    double x{0}, y{0};  ///< 像素坐标，顺序由检测模型契约定义。
  };
  /// @brief 一次比赛目标检测，尚不代表已经获得三维位置。
  struct DetectResult {
    ImageRect bounding_box;  ///< 图像框。
    double confidence{0};    ///< [0,1]。
    int class_id{-1};        ///< 模型类别，-1 表示未知。
    std::vector<ImagePoint>
        keypoints;  ///< 可选几何关键点，缺失时估计器应降级。
  };
  using DetectResults = std::vector<DetectResult>;  ///< 单帧检测集合。
  /// @brief 带来源与状态的单帧检测，空结果可表示有效的未检出。
  struct DetectionFrame {
    DataHeader header;  ///< 原图时刻、序号和相机坐标系。
    DataStatus status{DataStatus::kUnavailable};  ///< 检测是否成功执行。
    DetectResults detections;                     ///< 检测集合。
  };
  /// @brief 云台反馈，角度方向为右手系，零位与外参由标定定义。
  struct GimbalState {
    DataHeader header;                            ///< 反馈时刻，参考系为车体。
    double pitch{0}, yaw{0}, roll{0};             ///< rad。
    double pitch_rate_rps{0}, yaw_rate_rps{0};    ///< rad/s。
    DataStatus status{DataStatus::kUnavailable};  ///< 是否有效。
  };
  /// @brief 已标定的相机参数，矩阵和畸变模型由估计器解释。
  struct CameraModel {
    bool calibrated{false};  ///< 是否完成本相机标定。
    Eigen::Matrix3d intrinsics{Eigen::Matrix3d::Identity()};  ///< 像素内参。
    std::vector<double> distortion;  ///< 模型约定的畸变系数。
    Pose3D camera_in_gimbal;         ///< 相机到云台的外参。
  };
  /// @brief 目标跟踪状态。
  enum class TrackingState : std::uint8_t {
    kLost,
    kAcquiring,
    kTracking,
    kPredicting
  };
  /// @brief 同步后的观察者状态，防止历史图像配上最新位姿。
  struct ObserverState {
    DataHeader header;   ///< 参考系与曝光时刻。
    Pose3D base_pose;    ///< 车体在参考系中的姿态，含坡面俯仰横滚。
    GimbalState gimbal;  ///< 插值到曝光时刻的云台反馈。
    DataStatus status{DataStatus::kUnavailable};  ///< 同步是否有效。
  };
  /// @brief 三维目标状态，用于比赛目标观测和云台跟随。
  struct TargetState {
    DataHeader header;                             ///< 估计时间和位置参考系。
    std::uint64_t track_id{0};                     ///< 会话内跟踪标识。
    Pose3D pose;                                   ///< 目标位姿。
    Vec3d velocity{Vec3d::Zero()};                 ///< 同一参考系速度，m/s。
    TrackingState tracking{TrackingState::kLost};  ///< 跟踪状态。
    double confidence{0};                          ///< [0,1]。
    Timestamp valid_until_ns{0};                   ///< 预测有效期限。
  };
  /// @brief 单帧自瞄输入快照，标定与同步由应用层提供。
  struct AutoAimInput {
    Image image;             ///< 当前图像。
    CameraModel camera;      ///< 对应相机标定。
    ObserverState observer;  ///< 曝光时刻的姿态和云台反馈。
  };
  /// @brief 云台跟随解算结果，不代表驱动已经执行。
  struct AimSolution {
    DataHeader header;                ///< 生成时刻，相对车体的云台角度。
    std::uint64_t track_id{0};        ///< 对应目标。
    double yaw_rad{0}, pitch_rad{0};  ///< 标定零位下的目标角度。
    Timestamp valid_until_ns{0};      ///< 解算有效期限。
    DataStatus status{DataStatus::kUnavailable};  ///< 有效性。
  };
}  // namespace pure::core
```

### src/core/factory/abstract.hpp

```cpp
#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace pure::core {

/// @brief 产品生命周期；初始化由装配线程串行调用。
class IProduct {
public:
  /// @brief 释放产品资源。
  virtual ~IProduct() = default;

  /// @brief 初始化或重置产品；失败抛异常，不启动业务线程。
  virtual void init() = 0;

  /// @brief 频率，单位 Hz；算法返回建议调度频率，驱动返回实测输出频率。
  /// @note 算法返回 0 表示事件触发，驱动返回 0 表示尚无频率数据。
  virtual double getFreq() const noexcept = 0;
};

/// @brief 创建独立算法实例，所有权交给装配层。
class IFactory {
public:
  /// @brief 释放工厂配置。
  virtual ~IFactory() = default;

  /// @brief 创建非空产品；失败抛异常，调用方随后调用 init。
  virtual std::unique_ptr<IProduct> createProduct() const = 0;
};

/// @brief 保留产品类别的工厂接口。
/// @tparam Product 导航、自瞄或驱动产品基类。
template <typename Product>
class ITypedFactory : public IFactory {
public:
  using ProductType = Product;  ///< 允许创建的产品类别。
  /// @brief 创建类型明确的非空实例；失败抛异常。
  virtual std::unique_ptr<Product> createTypedProduct() const = 0;
  /// @brief 向通用装配层返回产品，拒绝空结果。
  std::unique_ptr<IProduct> createProduct() const final {
    auto product = createTypedProduct();
    if (!product) {
      throw std::runtime_error("factory returned an empty product");
    }
    return product;
  }
};

/// @brief 使用默认构造或注入的回调创建具体算法。
/// @tparam Product 非抽象的具体算法类。
/// @tparam Factory 导航或自瞄工厂接口。
template <typename Product, typename Factory>
class ConcreteFactory final : public Factory {
  static_assert(std::is_base_of_v<typename Factory::ProductType, Product>,
                "product does not belong to this factory family");
  static_assert(!std::is_abstract_v<Product>, "product must be concrete");

public:
  using Creator = std::function<std::unique_ptr<Product>()>;  ///< 构造回调。
  /// @brief 使用产品的默认构造函数。
  ConcreteFactory()
      : ConcreteFactory([] { return std::make_unique<Product>(); }) {
  }
  /// @brief 注入配置或依赖，捕获的数据须保持有效。
  /// @param creator 每次创建新实例的回调；空回调抛 invalid_argument。
  explicit ConcreteFactory(Creator creator) : creator_(std::move(creator)) {
    if (!creator_) {
      throw std::invalid_argument("factory creator is empty");
    }
  }
  /// @brief 创建具体类型实例，直接调用其算法接口；空结果抛 runtime_error。
  std::unique_ptr<Product> create() const {
    auto product = creator_();
    if (!product) {
      throw std::runtime_error("factory creator returned an empty product");
    }
    return product;
  }
  /// @brief 向类型化装配层返回未初始化的独立实例。
  std::unique_ptr<typename Factory::ProductType> createTypedProduct()
      const final {
    return create();
  }

private:
  Creator creator_;
};

}  // namespace pure::core
```

### src/core/factory/autoaim_factory.hpp

```cpp
#pragma once

#include "factory/abstract.hpp"
#include "data/autoaim_ds.hpp"

namespace pure::core {
  /// @brief 自瞄算法模块类别。
  enum class AutoAimModule : std::uint8_t { kDetector, kTracker, kSolver };
  /// @brief 自瞄产品公共接口，不负责相机采集或串口收发。
  class IAutoAimProduct : public IProduct {
  public:
    /// @brief 返回模块类别。
    virtual AutoAimModule module() const noexcept = 0;
  };
  /// @brief 自瞄工厂接口，只接受自瞄产品。
  class IAutoAimFactory : public ITypedFactory<IAutoAimProduct> {};
  /// @brief 使用具体算法或构造回调创建自瞄产品。
  /// @tparam Product 具体自瞄产品类。
  template <typename Product>
  using AutoAimFactory = ConcreteFactory<Product, IAutoAimFactory>;
  /// @brief 从图像中检测比赛目标，推理结果保留原图身份。
  class IDetector : public IAutoAimProduct {
  public:
    /// @brief 返回检测模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kDetector;
    }
    /// @brief 处理单帧图像；有效的空检测与推理失败必须区分。
    /// @param image 拥有数据且像素布局明确的输入。
    virtual DetectionFrame detect(const Image& image) = 0;
  };
  /// @brief 结合标定和同步姿态估计三维目标并保持跟踪身份。
  class ITracker : public IAutoAimProduct {
  public:
    /// @brief 返回跟踪模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kTracker;
    }
    /// @brief 更新三维估计；无观测时只能在有效期限内预测。
    /// @param input 原图、标定及曝光时刻的观察者状态。
    /// @param detections 与原图时间、会话、序号一致的检测。
    virtual TargetState track(const AutoAimInput& input,
                              const DetectionFrame& detections) = 0;
  };
  /// @brief 使用三维目标和当前车体姿态解算云台跟随角度。
  class IAimSolver : public IAutoAimProduct {
  public:
    /// @brief 返回解算模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kSolver;
    }
    /// @brief 解算跟随角度，过期目标或无效姿态返回无效结果。
    /// @param target 具有明确参考系的目标估计。
    /// @param observer 当前观察者状态，包含坡面姿态。
    /// @param now_ns 当前单调时钟时间。
    virtual AimSolution solve(const TargetState& target,
                              const ObserverState& observer,
                              Timestamp now_ns) = 0;
  };
}  // namespace pure::core
```

### src/auto_aim/autoaim_common/detector.hpp

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回检测模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的检测算法名称。
  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm = "color_detector");

  /// @brief 按名称选择检测算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的检测算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的检测工厂。
  /// @param config_path 检测算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& config_path = defaultDetectorConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/tracker.hpp

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回跟踪模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的跟踪算法名称。
  std::filesystem::path defaultTrackerConfigPath(
      const std::string& algorithm = "constant_velocity");

  /// @brief 按名称选择跟踪算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的跟踪算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的跟踪工厂。
  /// @param config_path 跟踪算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& config_path = defaultTrackerConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/solver.hpp

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回解算模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的解算算法名称。
  std::filesystem::path defaultSolverConfigPath(
      const std::string& algorithm = "gimbal");

  /// @brief 按名称选择解算算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的解算算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的解算工厂。
  /// @param config_path 解算算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& config_path = defaultSolverConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp

```cpp
#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "factory/autoaim_factory.hpp"

namespace pure::app {

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class AutoAimInputStatus { kWaiting, kReady, kFinished };

  /// @brief 自瞄设备适配表，不要求后端继承应用层基类。
  /// @note next 有界返回；publish 为有界云台角度输出，使用同一单调时钟。
  struct AutoAimBackend {
    std::function<AutoAimInputStatus(core::AutoAimInput&)>
        next;  ///< 同步输入，包含图像、标定与同步观察者状态。
    std::function<void(const core::AimSolution&)> publish;  ///< 云台角度输出。
  };

  using CreateAutoAimBackend = AutoAimBackend* (*)(const char*);
  using DestroyAutoAimBackend = void (*)(AutoAimBackend*);
  using AutoAimBackendHandle =
      std::unique_ptr<AutoAimBackend, std::function<void(AutoAimBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_autoaim_backend 与
  ///        pure_nav_destroy_autoaim_backend 的动态库。
  /// @param config_path 交给后端读取的自瞄配置。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  AutoAimBackendHandle loadAutoAimBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path);

}  // namespace pure::app
```

### src/auto_aim/autoaim_common/runtime/autoaim_config.hpp

```cpp
#pragma once

#include <filesystem>
#include <string>

namespace pure::app {

  /** @brief 自瞄进程的算法选择与设备后端配置。 */
  struct AutoAimConfig {
    std::string detector_algorithm;   ///< 检测算法名。
    std::string predictor_algorithm;  ///< 跟踪算法名。
    std::string gimbal_algorithm;     ///< 解算算法名。
    std::filesystem::path backend;    ///< 相对配置文件解析的绝对路径，可为空。
  };

  /**
   * @brief 读取自瞄进程配置，供进程入口与 UI 校验器共用。
   * @param[in] path 进程 YAML 文件路径。
   * @return 算法名称与已解析的设备后端路径。
   * @throws std::invalid_argument 配置结构、版本或字段不合法。
   * @note 算法名与内部参数由对应工厂校验；此函数不加载设备动态库。
   */
  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path);

}  // namespace pure::app
```

### src/auto_aim/detector/color_detector.hpp

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pure::autoaim::detector {

  /// @brief 颜色连通域检测参数。
  struct Options {
    std::array<double, 3> target_rgb{
        {0, 0, 255}
    };               ///< 目标 RGB，0-255。
    double tolerance{80};           ///< 颜色欧氏距离阈值，0-255*sqrt(3)。
    std::size_t min_area{16};       ///< 连通域最小像素数，用于滤除噪点。
    std::size_t max_detections{8};  ///< 最多输出检测数。
  };

  /// @brief 一个连通域的检测结果，坐标单位为像素。
  struct Detection {
    double x{0}, y{0};                ///< 外接框左上角。
    double width{0}, height{0};       ///< 外接框尺寸。
    double center_x{0}, center_y{0};  ///< 面积质心。
    double confidence{0};             ///< 框内前景占比，即紧凑度。
  };

  /// @brief 从 RGB 三通道像素分割颜色连通域。
  /// @param[in] rgb 连续 RGB 像素，每像素 3 字节，行跨度 stride_bytes。
  /// @param[in] width 图像宽，像素；height 图像高，像素。
  /// @param[in] stride_bytes 每行字节数，必须不小于 width*3。
  /// @param[in] options 已校验的检测参数。
  /// @return 按面积降序、面积不低于 min_area 的检测，最多 max_detections 个。
  std::vector<Detection> detect(const std::uint8_t* rgb, std::size_t width,
                                std::size_t height, std::size_t stride_bytes,
                                const Options& options);

}  // namespace pure::autoaim::detector
```

### src/auto_aim/predictor/constant_velocity.hpp

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::predictor {

  /// @brief 用针孔模型与目标已知尺寸恢复相机系三维位置。
  /// @param[in] fx,fy,cx,cy 相机内参，fx/fy 为正。
  /// @param[in] width_px,height_px 检测框宽高，像素。
  /// @param[in] u,v 检测框中心，像素。
  /// @param[in] target_width,target_height 目标实际宽高，m，为正。
  /// @param[out] point 相机系三维位置（光轴 +z、向右 +x、向下 +y）。
  /// @return 能否恢复有限正深度。
  bool triangulate(double fx, double fy, double cx, double cy, double width_px,
                   double height_px, double u, double v, double target_width,
                   double target_height, Eigen::Vector3d& point);

  /// @brief 六维恒速卡尔曼滤波器，状态为位置与速度。
  /// @note 位置与速度处于同一参考系；单目标单测线程使用，不承诺线程安全。
  class Filter {
  public:
    /// @brief 持有噪声参数，初始为未初始化状态。
    /// @param[in] process_noise 加速度过程噪声，m/s²。
    /// @param[in] measurement_noise 位置测量噪声，m。
    Filter(double process_noise, double measurement_noise);

    /// @brief 以观测位置重置滤波，速度置零，协方差取先验。
    void reset(const Eigen::Vector3d& position);

    /// @brief 按恒速模型外推 dt 秒；未初始化时不产生状态。
    void predict(double dt);

    /// @brief 用位置观测执行卡尔曼量测更新。
    void update(const Eigen::Vector3d& position);

    /// @brief 当前位置估计。
    Eigen::Vector3d position() const;

    /// @brief 当前速度估计。
    Eigen::Vector3d velocity() const;

    /// @brief 是否已初始化（完成过 reset 或首次观测）。
    bool initialized() const noexcept;

  private:
    double process_noise_;
    double measurement_noise_;
    bool initialized_{false};
    Eigen::Matrix<double, 6, 1> state_;
    Eigen::Matrix<double, 6, 6> covariance_;
  };

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/gimbal/gimbal_solver.hpp

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::gimbal {

  /// @brief 由云台原点到目标的向量解算跟随角度。
  /// @param[in] delta 目标相对云台原点的位置，m。
  /// @param[out] yaw_rad 绕 +z 的偏航角，rad。
  /// @param[out] pitch_rad 绕 +y 的俯仰角，向上为正，rad。
  /// @return 水平距离为零或角度非有限时返回 false。
  bool solve(const Eigen::Vector3d& delta, double& yaw_rad, double& pitch_rad);

}  // namespace pure::autoaim::gimbal
```
