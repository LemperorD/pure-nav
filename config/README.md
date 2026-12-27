# 参数目录索引

本目录是进程选择和集中参数入口。进程 YAML 只选择算法、模块或进程，不保存
算法参数文件的路径；算法和模块按自身规则读取内部参数。修改后重启对应进程，
工厂或进程在创建时读取并保存参数快照。

所有进程入口无参数启动时都读取自己的默认 YAML；`--config FILE` 仅用于覆盖，
`--help` 会打印实际使用的默认配置路径。模块内部参数的默认文件由工厂或模块
自行解析，进程 YAML 不重复写这些路径。

## 启动入口与参数

| 启动方式 | 直接读取 | 关联参数 |
|---|---|---|
| `bin/pure_nav` | `config/pure_nav.yaml` | 进程启用列表；各进程的 `config` 字段指向 `driver.yaml`、`navigation.yaml`、`autoaim.yaml`、`ui.yaml` |
| `bin/pure_nav_driver_process` | `config/driver.yaml` | `modules` 只选择设备；选中模块读取 `config/driver/livox.yaml`、`serial.yaml` 或 `hik.yaml` |
| `bin/pure_nav_navigation_process` | `config/navigation.yaml` | 算法名选择 `config/slam/`、规划/控制模块和感知模块的内部参数；`input.driver_config` 指向 `config/driver/livox.yaml` |
| `bin/pure_nav_auto_aim_process` | `config/autoaim.yaml` | 检测、预测和云台算法的内部参数在 `src/auto_aim/`；设备后端由动态库提供 |
| `bin/pure_nav_ui_process` | `config/ui.yaml` | Web/Pangolin 开关、端口和快照位置 |
| `bash scripts/runSimulation.sh` | `config/simulation/arena.yaml` | 车型、后端、GUI、场地与随机巡逻。默认 Gazebo Sim，渲染视觉使用 `config/simulation/vision_rendered.yaml`。输出在 `run/match/` |
| `bin/pure_nav_sim_navigation` | 默认 `config/simulation.yaml`；`--config FILE` 可覆盖 | `config/simulation/{classic,ignition,mujoco}.yaml`；自瞄闭环另传 `--autoaim-config` |
| `bin/tools/pure_nav_simulation_cli` | 默认 `config/simulation.yaml`；`--config FILE` 可覆盖 | 同上 |

默认 `config/driver.yaml` 同时启用 `livox`、`serial`、`hik` 三个驱动模块。Livox
设备由 driver 进程打开并写入 `/pure_nav_livox` 共享内存；导航进程的 `input`
只是该共享内存的消费者，不会再次打开设备。
当前默认 `config/pure_nav.yaml` 启用 driver、navigation、auto_aim、ui 四个进程。
`auto_aim` 需要 `config/autoaim.yaml` 的 `backend` 指向实车设备后端动态库；未接
自瞄硬件或尚未提供后端时，将 `auto_aim.enabled` 改为 `false`，否则总进程会因自瞄
进程启动失败而退出。

## 默认参数加载

进程入口无参数启动时读取上表所列 YAML；`--config FILE` 用于覆盖，`--help`
显示实际默认路径。算法和模块工厂在创建时读取模块自带默认文件；进程 YAML
只在需要覆盖模块默认路径时显式写路径：

- 定位、规划、控制：`config/slam/<算法>.yaml`、`planner/backends/<算法>/config.yaml`、`controller/backends/<算法>/config.yaml`；
- 驱动：`config/driver/{livox,serial,hik}.yaml`；
- 感知与车辆：`config/perception/{rog_map,m_detector,dynamic_tracker}.yaml`、`config/vehicle_frames.yaml`；
- 自瞄：`src/auto_aim/autoaim_common/{detector,tracker,solver}/backends/<算法>/config.yaml`；
- 仿真：`config/simulation.yaml` 及 `config/simulation/` 下的后端子配置。

导航 worker 线程没有独立 YAML：调度频率来自 `config/navigation.yaml` 的
`scheduling`，各线程调用上述模块的默认参数；调试快照、录包和后台任务参数也
由 `navigation.yaml` 提供。因此，driver、navigation、ui 进程和仿真入口都可以
无参数直接启动并完成配置校验；`auto_aim` 的无参数启动还会读取
`config/autoaim.yaml`，其中设备后端仍必须由实车部署填写。

## 常见修改位置

| 要修改的内容 | 参数文件 |
|---|---|
| 导航模式、算法选择、地图、扫描、调度频率、自动录包 | `config/navigation.yaml` |
| 驱动进程启用哪些设备 | `config/driver.yaml` |
| MID360 网络参数 | `config/driver/livox_mid360.json` |
| Livox 共享内存、雷达开关 | `config/driver/livox.yaml` |
| 海康相机曝光、帧率、传输方式 | `config/driver/hik.yaml` |
| 底盘串口设备和共享内存 | `config/driver/serial.yaml` |
| 实机启动哪些进程 | `config/pure_nav.yaml` |
| Web 端口、Pangolin、调试快照 | `config/ui.yaml` |
| 自瞄进程的算法选择 | `config/autoaim.yaml` |
| SLAM 外参、IMU、匹配和噪声 | `config/slam/pointlio.yaml`、`superlio.yaml`、`fasterlio.yaml`、`fastlio2.yaml` |
| 占据地图参数 | `config/perception/rog_map.yaml` |
| 动态障碍分割参数 | `config/perception/m_detector.yaml` |
| 规划器、控制器的算法内部参数 | `src/navigation/nav_common/planner/backends/*/config.yaml`、`src/navigation/nav_common/controller/backends/*/config.yaml` |
| 检测、跟踪、云台算法内部参数 | `src/auto_aim/**/backends/*/config.yaml` |
| 仿真场地、机器人、步长、底盘 link | `config/simulation.yaml` 或 `config/simulation/*.yaml` |
| 仿真自瞄目标运动和遮挡 | `config/simulation/autoaim.yaml` 及两个 `extends` 实验配置 |

完整字段和模块表见[参数体系](../assets/docs/guides/CONFIGURATION.md)，仿真资源
目录见[仿真资源指南](../assets/docs/guides/SIMULATION_ASSETS.md)。

## 仿真配置关系

- `config/simulation.yaml` 是默认 Gazebo Sim 场景，`config/simulation/` 保存
  其他后端和自瞄实验变体。
- `config/simulation/mujoco.yaml` 是 MuJoCo 运动学验证场景。
- `config/simulation/autoaim_visual.yaml` 通过 `extends: autoaim.yaml` 只声明视觉
  遮挡差异；`autoaim_lidar.yaml` 再通过 `extends: autoaim_visual.yaml` 只声明
  雷达辅助差异。三个文件共享同一套目标运动基准。
- `bash scripts/runSimulation.sh --single --world/--robot/--team` 生成
  `run/guganav/simulation.yaml` 和对应 SDF；该生成文件不要在仓库配置中手改。

配置文件支持同目录继承：

```yaml
extends: base.yaml
section:
  value: 2
```

加载时先递归合并 `base.yaml`，子文件的映射递归覆盖基文件，`extends` 本身不会
进入业务参数。基文件必须与子文件在同一目录，路径按文件所在目录解析；循环
继承、缺失基文件和跨目录继承都会报错。

## 脚本入口

构建、仿真、文档和实验脚本的入口与参数对应关系见
[scripts/README.md](../scripts/README.md)。
