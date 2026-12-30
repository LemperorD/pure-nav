# 参数目录与读取规则

进程参数统一放在仓库外层 `config/`，供调试时直接编辑；算法与模块参数保存在
各自接入模块中（Point-LIO 统一放在 `config/slam/pointlio.yaml`）。导航接入统一放在 `src/navigation/nav_common`，原算法目录保留仓库结构。
进程只选择算法/模块，不传递调参文件的位置。

启动方式、进程和参数文件的快速对应关系见
[参数目录索引](../../../config/README.md)。

## 进程配置

| 文件 | 负责内容 |
|---|---|
| `config/pure_nav.yaml` | 实机进程启用、可执行文件、各进程配置 |
| `config/navigation.yaml` | 建图/导航模式、算法选择、地图与回放数据、后端库、调试快照和[自动录包](RECORDING_AND_PROFILING.md) |
| `config/driver.yaml` | 驱动进程启用的模块；默认 `[livox, serial, hik]`，Livox 数据由 driver 进程生产、导航进程消费共享内存 |
| `config/autoaim.yaml` | 自瞄算法、运行模式与设备后端选择 |
| `config/ui.yaml` | Pangolin 与 Web 同时运行的开关、共用快照和局域网监听地址，见 [UI 说明](../../../src/ui/README.md) |

所有进程入口和仿真入口都内置默认 YAML，无参数启动时直接加载；`--config FILE`
仅用于覆盖，`--help` 输出实际默认路径。算法和模块工厂在创建时读取模块自带的
默认参数文件，导航 worker 线程不再各自维护一套 YAML，调度参数见
`config/navigation.yaml` 的 `scheduling`，其余线程参数来自模块默认配置。
完整默认路径表见 [参数目录索引](../../../config/README.md#默认参数加载)。

导航模式先按[建图 / 导航与半自主 / 自主](../navigation/NAVIGATION_OVERVIEW.md#navigation-modes)理解。`motion: autonomous` 是规划控制闭环开关，也用于人工目标的半自主调试；目标由 Web 还是裁判决策产生是另一件事。

模式组合与消息对照见[导航接入说明](../navigation/NAVIGATION_INTEGRATION.md)。

导航的算法选择示例：

```yaml
mode: mapping
motion: remote
algorithms:
  slam: superlio
  planner: jps_bspline
  controller: omni_pid
prior_map: ""
output_map: ../maps/site.xyz
backend: ""
scans: []
```

SLAM 可选 `superlio`、`pointlio`、`fasterlio`、`fastlio2`；规划可选 `grid_esdf_ego`、
`grid_esdf_minco`、`grid_esdf_minco_opt`、`grid_esdf_neupan`、`grid_esdf_mppi`、
`pct`、`astar`、`astar_bspline`、`jps`、`jps_bspline`；控制可选 `omni_pid`、`mpc`。
遥控建图只加载 SLAM，规划和控制在自主模式装配时加载。算法说明和回退边界见
[规划产品](../../../src/navigation/nav_common/planner/README.md)与
[导航流程](../navigation/NAVIGATION_FLOW.md)。
`backend` 是实时接入库而非参数文件；`prior_map`、`output_map`、`scans` 是业务数据路径。
这些路径相对所在进程 YAML，不受启动目录影响。

驱动只列出启用的模块：

```yaml
modules: [livox, serial, hik]
```

进程配置不支持 `slam_config`、`profiles`、`serial_config` 等调参路径字段。
未知字段和重复字段会报错，不会静默忽略。进程 YAML 的 version 可以省略，
显式填写时仅支持 1；算法文件沿用各模块的版本合同。

## 模块内部参数

| 算法/模块 | 内部参数文件 |
|---|---|
| Super-LIO | `config/slam/superlio.yaml` |
| Point-LIO | `config/slam/pointlio.yaml` |
| Faster-LIO | `config/slam/fasterlio.yaml` |
| FAST-LIO2 | `config/slam/fastlio2.yaml` |
| A* | `src/navigation/nav_common/planner/backends/astar/config.yaml` |
| A* + B 样条 | `src/navigation/nav_common/planner/backends/astar_bspline/config.yaml` |
| PCT 分层全局搜索 + EGO 局部规划 | `src/navigation/nav_common/planner/backends/pct/config.yaml` |
| JPS | `src/navigation/nav_common/planner/backends/jps/config.yaml` |
| JPS + B 样条 | `src/navigation/nav_common/planner/backends/jps_bspline/config.yaml` |
| 2D ESDF + EGO | `src/navigation/nav_common/planner/backends/grid_esdf_ego/config.yaml` |
| 2D ESDF + MINCO | `src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml` |
| 2D ESDF + MINCO 优化 | `src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml` |
| 2D ESDF + MPPI | `src/navigation/nav_common/planner/backends/grid_esdf_mppi/config.yaml` |
| 2D ESDF + NeuPAN | `src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml` |
| 全向 PID | `src/navigation/nav_common/controller/backends/omni_pid/config.yaml` |
| 底盘 MPC | `src/navigation/nav_common/controller/backends/mpc/config.yaml` |
| ROG-Map | `config/perception/rog_map.yaml` |
| M-detector | `config/perception/m_detector.yaml` |
| Livox | `config/driver/livox.yaml` |
| Livox SDK JSON | `config/driver/livox_mid360.json` |
| 串口 | `config/driver/serial.yaml` |
| Hik 工业相机 | `config/driver/hik.yaml` |

自主配置中，`algorithms.dynamic_obstacles: m_detector` 启用遮挡事件分割。
缺省值 `cluster_tracker` 使用地面聚类和关联。Point-LIO 的 `solver.imu_model`
可选 `input` 或 `output`，后者使用逐轴饱和处理。

SLAM 文件包含该算法自己的外参、初始位姿、IMU、地图、匹配、求解器和噪声参数，
不再通过另一个 profiles 文件列表链接。建图/定位模式与先验地图由进程传入。
Livox 的 `sdk_config` 是 SDK 所需数据，路径相对驱动自己的 YAML。
串口设备、波特率、共享内存名称与容量在串口模块内部配置。

模块通过自身构建目录定义定位内部文件，不在 cwd 或任意目录搜索同名文件。
修改参数后重启进程；工厂创建时读取并保存参数快照，产品创建及控制周期不重复读盘。
缺失文件、未知算法或非法参数立即报错。

调用方只需要算法名：

```cpp
auto slam = pure::slam::makeFactoryFor("superlio", mode, prior_map);
auto planner = pure::planner::makeFactoryFor("jps_bspline");
auto controller = pure::controller::makeFactoryFor("omni_pid");
auto livox = pure::driver::loadLivoxConfig();
auto serial = pure::driver::loadSerialConfig();
```

`makeFactory(path)` 和驱动的显式路径加载接口仍用于模块单独调试及测试；
应用装配不通过进程 YAML 传递这些路径。模块返回的产品仍须显式 init。

## common YAML 工具

所有应用与本项目算法适配代码共用 `src/common/config/yaml.hpp`，链接 `pure_nav_config`。
`load` 读取与检查重复键，`keys` 校验允许字段，`value/number/count` 负责类型与范围，
`resolve` 解析数据相对路径，`moduleFile` 校验模块内部参数文件。
算法语义和默认数值仍归模块维护，通用工具不包含业务算法的名称或参数。
配置文件根节点支持 `extends: base.yaml` 引用同目录基文件：映射递归合并，子文件
覆盖基文件，`extends` 本身不会进入业务参数；缺失基文件、跨目录引用和循环继承
都会报错。仿真自瞄的视觉遮挡和雷达辅助配置使用该机制只声明差异。

## 启动与仿真选择

日常运行 `bin/pure_nav` 即自动读取默认进程配置。单独运行驱动或导航进程也会
读取自己的外层配置。`--config` 只用于选择另一套进程配置。

Gazebo 导航仿真由 `bash scripts/runSimulation.sh` 启动。自定义总入口配置仍可使用
`use_sim` 选择进程。设为 `true` 会跳过 `driver`，并要求已启用的 `simulation` 条目，
该进程和实机导航之间的数据适配由自定义后端提供。
默认场景是 `config/simulation.yaml`，其他后端为
`config/simulation/classic.yaml`、`ignition.yaml` 和 `mujoco.yaml`。
当前自瞄进程默认启用，但实时运行需要相机与云台设备后端：先在
`config/autoaim.yaml` 填写 `backend` 动态库；未接自瞄或缺少后端时把
`config/pure_nav.yaml` 的 `auto_aim.enabled` 改为 `false`。UI 的 Web 与三维
界面按自身配置启用。首次运行分别参见
[仿真上手](../getting-started/SIMULATION_QUICK_START.md)和[实车上手](../getting-started/HARDWARE_QUICK_START.md)。
