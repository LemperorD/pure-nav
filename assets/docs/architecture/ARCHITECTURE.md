# 系统架构总览：进程、模块与数据流

> **一句话看懂整个工程怎么搭起来的：** Pure Nav 把整台哨兵拆成**四个独立进程**（驱动、导航、自瞄、UI），由总控进程 `pure_nav` 统一拉起和回收；跨进程传大块传感器数据用 **POSIX 共享内存环**，进程内部按不同频率跑多线程（高频控制绝不被低频规划卡住）；所有算法都通过 `src/core` 里的统一接口和工厂按名称装配，不依赖 ROS。

阅读各模块精确的字段、维度、单位与过期条件，请查[模块输入输出与数学模型](MODULE_CONTRACTS.md)；导航进程内部的线程与快照机制见[导航线程与数据流](NAVIGATION_THREAD_TOPOLOGY.md)；目录索引见[仓库目录导航](../guides/REPOSITORY.md)。

> 注：早期骨架阶段的 `iceoryx` 共享内存设计草稿已于 2026-11-18 替换为原生 POSIX 共享内存环并清理相关子模块，本页反映当前代码库的真实架构。

---

## 1. 四进程架构：为什么要拆进程？

如果把雷达驱动、SLAM、规划、自瞄和网页界面全塞进一个进程，任何一个调试界面或实验算法崩掉，整台车就瞬间失控。按职责拆成四个进程，由 `bin/pure_nav` 统一管理生命周期：

<div class="flow" aria-label="四进程数据流"><span>驱动进程<br><small>雷达 / 相机 / 串口<br>独占硬件，不含算法</small></span><b>→</b><span>导航进程<br><small>SLAM / 感知 / 决策 / 规划 / 控制</small></span><b>＋</b><span>自瞄进程<br><small>检测 / PnP / 预测 / 云台解算</small></span><b>→</b><span>UI 进程<br><small>Web / Pangolin<br>严格只读展示</small></span></div>

| 可执行文件 | 配置文件 | 职责边界 |
|---|---|---|
| `bin/pure_nav` | `config/pure_nav.yaml` | 进程组管理器：负责按配置拉起、监测和优雅退出子进程，自身不跑算法 |
| `bin/pure_nav_driver_process` | `config/driver.yaml` | 独占物理传感器（Livox 雷达、海康相机、串口），只做采集、打包与协议收发，**不写任何业务算法** |
| `bin/pure_nav_navigation_process` | `config/navigation.yaml` | 导航主进程：遥控建图或自主闭环（定位、地形感知、决策、全局/局部规划、底盘控制与可选 MCAP 录包） |
| `bin/pure_nav_auto_aim_process` | `config/autoaim.yaml` | 自瞄主进程：目标检测、PnP 几何估计、目标跟踪预测与云台解算（默认在总配置启用，但需在 `config/autoaim.yaml` 配置实车设备后端） |
| `bin/pure_nav_ui_process` | `config/ui.yaml` | 可视化与参数工作台：启动 Web（导航 8080 / 自瞄 8081）和可选 Pangolin 三维界面；只读快照，崩溃绝不影响控制 |
| `bin/pure_nav_sim_navigation` | `config/simulation.yaml` | 独立仿真入口：在单进程内直接驱动 Gazebo Sim / MuJoCo 物理引擎、导航规划控制工厂与虚拟相机自瞄 |

---

## 2. 分层依赖：代码怎么组织才不会互相缠绕？

整个 `src/` 严格遵循**自底向上的单向依赖**，核心设计理念是“算法实现与进程装配解耦”：

```text
src/app/         ── 进程入口、命令行、线程编排、信号处理（最薄的一层）
   ├── src/navigation/  ── SLAM、感知、规划、控制算法 + nav_common 统一工厂与运行时
   ├── src/auto_aim/    ── 检测、预测、云台算法 + autoaim_common 统一工厂与运行时
   ├── src/driver/      ── Livox / 海康相机 / 串口硬件驱动
   ├── src/simulation/  ── Gazebo Sim / Ignition / Classic / MuJoCo 仿真后端与桥接
   └── src/ui/          ── 调试快照序列化、Pangolin 渲染器与 Web 调试工作台
         ↓ 全部共同依赖 ↓
src/core/        ── 纯数据结构（nav_ds / autoaim_ds / type_alias）与抽象接口（ISlam / ITerrain / IPlan / IControl ...）
src/common/      ── 基础设施：POSIX 共享内存环、YAML 校验、几何、滤波器、B 样条、日志、MCAP 录包
src/thirdparty/  ── 预编译第三方库接入层（Livox-SDK2 / Pangolin / acados / matplotlib-cpp 等）
```

**这套分层带来的三个直接好处：**
1. **换算法不改主流程**：把 `grid_esdf_ego` 换成 `grid_esdf_minco_opt` 或 `grid_esdf_mppi`，只需要改 `config/navigation.yaml` 里的一个字符串，工厂自动加载对应后端和参数文件；
2. **导航、自瞄、仿真共用同一套算法工厂**：你在 Gazebo 里测通的规划器和控制器，与实车导航进程调用的是完全相同的 C++ 实现；
3. **第三方库彻底隔离**：`scripts/autoBuild.sh` 将第三方库编译安装到独立的 `build/thirdparty/install`，`src/thirdparty/CMakeLists.txt` 只做 `find_package` / imported target 接入，不污染业务代码编译树。

---

## 3. 通信与多速率调度：为什么不能串成一条死流水线？

机器人里不同模块天生不在同一个时间尺度上工作：IMU 是 200 Hz、控制是 50 Hz、激光雷达是 10 Hz、全局规划只有 5 Hz。如果硬把它们写成一个 `while` 循环串行跑，一次 80 ms 的全局规划就会把 50 Hz 的底盘控制彻底卡停。

仓库采用三条通信与调度原则：
- **跨进程用 POSIX 共享内存环（`SharedRingBuffer<T>`）**：零守护进程依赖、固定布局、单写多读、写满覆盖最旧样本，通过序号显式检测丢包（详见[环形缓冲模块](../../../src/common/ring_buffer/README.md)与[传感器数据链路](SENSOR_DATA_PIPELINE.md)）；
- **导航进程内用“数据依赖处串行 + 多速率快照解耦”**：定位（SLAM）与传感器预处理并行消费同一原始帧并按帧汇合（绝不拿上一帧位姿配准这一帧点云），而决策（10 Hz）、全局规划（5 Hz）、局部规划（50 Hz）、控制（50 Hz）各自在独立线程按时钟读取最新快照，互不卡死（详见[导航线程与数据流](NAVIGATION_THREAD_TOPOLOGY.md)）；
- **单调时钟 + 有效期合同**：每份位姿、地图、目标、轨迹和指令都带 `DataHeader`（`stamp_ns`、`sequence`、`session`、`frame`）和 `valid_until_ns`。消费者绝不盲目信任过期、错会话或错坐标系的快照；任一安全前提不满足时，控制层直接输出**无效零速**，驱动侧同时由看门狗兜底停车。

---

## 4. 配置与构建布局

### 两层配置规则
- **外层 `config/*.yaml`**：只选进程、运行模式、算法名字和业务数据路径（如先验地图路径、录包目录）；
- **模块内参数文件**：算法自己的数值调参放在 `config/slam/*.yaml`、`config/perception/*.yaml`、`config/driver/*.yaml` 以及各 `backends/<algorithm>/config.yaml`。

所有配置文件均由 `src/common/config/yaml.hpp` 做强校验——**拼错键名、重复键或数值越界会立即报错，绝不静默忽略**。详见[参数目录与读取规则](../guides/CONFIGURATION.md)。

### 编译与输出目录

使用仓库一键脚本从根目录构建（C++17，CMake ≥ 3.22，显式列出源文件，不使用 `GLOB` 通配）：

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

| 目录 | 存放内容 |
|---|---|
| `build/thirdparty/` | 第三方库的独立编译树、安装前缀（`install/`）与日志 |
| `build/lib/` | 本项目生成的静态库 `libpure_nav_*.a` |
| `bin/` | 正式进程与仿真主程序（如 `pure_nav`、`pure_nav_sim_navigation`） |
| `bin/tools/` | 独立工具、基准测试与手动调试 UI（默认构建即产出） |
| `bin/test/` | 自动化单元与集成测试可执行文件（开启 `--tests` 时构建） |
| `run/` & `maps/` | 运行时调试快照、MCAP 录包与建图输出（不入库） |

构建细节与依赖安装见[构建说明](../getting-started/BUILD.md)，C++ 编码与提交规范见[代码编写规范](../guides/CODING_STANDARD.md)。
