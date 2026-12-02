# 导航公共接入层

算法原目录负责算法本身；本目录负责把它们接入 core 与导航运行时。
公共头文件直接位于本目录，通过 `nav_common/模块名.hpp` 引用；工厂命名空间和库名保持不变。
不再保留 `include/pure_nav` 或只转发另一个头文件的包装层。

| 文件/目录 | 职责 |
|---|---|
| `slam.hpp` | `pure::slam` 工厂公共声明 |
| `planner.hpp` | `pure::planner` 工厂公共声明 |
| `controller.hpp` | `pure::controller` 工厂公共声明 |
| `slam/backends/` | 三种 SLAM 的滤波桥接、具体产品、参数解析和配置 |
| `planner/`、`controller/` | core 产品实现、工厂和后端配置 |
| `perception/`、`decision/` | 引入原算法的 CMake 装配 |
| `terrain_guard.hpp` | 地形、车体能力、时间和足迹复核 |
| `point_cloud.hpp` | 原地形实现需要的进程内点云容器 |
| `map_io.hpp`、`maps/` | 共用地图读取及原子保存 |
| `runtime/` | 导航配置、运行状态和回调式设备后端，线程编排在应用入口 |
| `test/` | 接口合同测试和原算法测试的集成注册 |

地图工具支持包含可选强度的 XYZ/XYZI 文本，允许空行与整行 # 注释。
至少五个有限、范围合法的点，返回地图坐标系完整快照。写入通过同目录唯一临时
文件和 rename 替换，失败保留原目标；文件格式不保存序号或时间，也不提供断电持久性保证。
应用和 SLAM 共用这一个读取实现，不再各自解析地图。

```cpp
#include "map_io.hpp"
auto prior = pure::navigation::readPointMap(path);
pure::navigation::writePointMap(output, prior);
```

坐标系树与刚体变换不属于此目录，使用整体 common 中的
`geometry/frame_transforms.hpp` 和 `pure_nav_geometry`。
通用 YAML 读取同样使用整体 common 的 `pure_nav_config`。

独立验证：

```sh
cmake -S . -B build-motion -DPURE_NAV_MOTION_ONLY=ON
cmake --build build-motion -j2
ctest --test-dir build-motion --output-on-failure

cmake -S . -B build -DPURE_NAV_SLAM_ONLY=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

后者验证 SLAM、规划、控制、地形、决策及导航回放。GTest 可用时运行原算法单元测试；
工厂、地图与应用合同测试不依赖 GTest。原生配置仍须由模块工厂创建时自行查找，
不在工作目录搜索，不在进程 YAML 中链接调参位置。
