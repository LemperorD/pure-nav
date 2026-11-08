# 导航 PID 控制器

`pure_nav::PidControlFactory` 实现 `IControlFactory`，创建独立的 `IController`。
具体产品 `pure_nav::PidController` 用于可横向移动的全向底盘。

```cpp
#include "pure_nav/pid_controller.hpp"

pure_nav::PidControllerConfig config;
config.max_linear_speed = 1.0;
config.max_angular_speed = 1.5;
pure_nav::PidControlFactory concrete_factory(config);
const IControlFactory& factory = concrete_factory;
auto controller = factory.createController();

pure_nav::Path path{{0, 0, 0}, {2, 0, 0}, {2, 2, pure_nav::pi / 2}};
pure_nav::Pose pose{};          // 地图坐标系，m / rad
pure_nav::Velocity measured{}; // 机体坐标系，m/s / rad/s
auto command = controller->control(path, pose, measured, 0.02);
if (command) {
    // 将 command->x、y、yaw 交给底盘速度执行层。
} else {
    // 输入无效或计算失败：调用方停止下发旧指令并执行停车策略。
}
// 更换导航任务、反转路径方向或重新定位之后：
controller->reset();
```

链接 CMake 目标 `pure_nav_controller` 即可获得所需头文件路径和 C++17 要求。
配置在构造时复制并校验，非法配置抛出 `std::invalid_argument`。

控制流程：投影到最近路径线段，沿折线弧长选择前视点；在地图坐标系分别计算
X/Y 的 PI 与实测速度阻尼，再转为机体速度。yaw 跟踪路径中的朝向，插值和误差
均按最短角度处理。D 项使用实测速度负反馈，不对前视点误差差分，避免目标切换
造成冲击。积分采用有界累积，周期取自每次 `control()` 的 `dt`。

平移速度按向量模长限幅，角速度单独限幅。进入位置容差后停止平移并对齐终点
朝向；位置和朝向均满足容差时返回零速度并清空状态。空路径、非有限输入、
非正周期或非有限计算结果返回 `nullopt` 并复位。单点路径和连续重复点均支持。

路径点顺序必须是行驶方向；自交/重叠路径使用最近线段，不能用它表达多圈任务。
本控制器不做碰撞检测、底盘运动学分配或加速度限制；这些由上游规划和下游执行层
负责。接口按单线程使用。

## 独立验证

当前完整导航/仿真正在目录重构，可只构建控制器：

```bash
cmake -S . -B build/controller -DPURE_NAV_CONTROLLER_ONLY=ON \
  -DPURE_NAV_BUILD_TESTS=ON -DPURE_NAV_WARNINGS_AS_ERRORS=ON
cmake --build build/controller -j4
ctest --test-dir build/controller --output-on-failure
```

测试依赖 GTest，包含底层 PID 原有测试、工厂/控制器契约测试和变周期闭环测试。
