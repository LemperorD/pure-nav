# 导航公共接入层

公共入口为 `slam.hpp`、`planner.hpp` 和 `controller.hpp`，分别创建符合 core 接口的产品。
算法在相邻的 `slam/`、`perception/`、`planner/` 和 `controller/` 目录中编译。

| 路径 | 职责 |
| --- | --- |
| `slam/` | 输入校验与同步、世界系配准、滤波和索引的公共接口、工厂与离线入口 |
| `perception/` | 组织地形、ROG-Map 和 M-detector 的构建及运行接口 |
| `planner/`、`controller/` | 规划和控制产品配置、地形约束与接入流程 |
| `maps/`、`map_io.hpp` | 读写 XYZ 或 XYZI 先验几何快照，写入在同目录原子替换 |
| `decision/` | Web 目标信箱与任务来源、时间和身份校验 |
| `runtime/` | 运行配置、阶段快照与设备后端接入 |
| `point_cloud.hpp`、`terrain_guard.hpp`、`recovery.hpp` | 公共点云、通行和脱困约定 |
| `test/` | 算法单元测试、接口合同、运行时和回放测试 |

默认验证使用 `bash scripts/autoBuild.sh project --tests`，然后运行
`ctest --test-dir build --output-on-failure`。坐标变换来自 `src/common/geometry`，
YAML 解析和路径解析来自 `src/common/config`。

[导航框架](../../../assets/docs/navigation/NAVIGATION_OVERVIEW.md)
