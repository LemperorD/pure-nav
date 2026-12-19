## 11. 命令行、参数入口与可选依赖

下表列主要稳定入口；完整选项以相应程序 `--help` 和源码为准。
常驻程序通过 SIGINT/SIGTERM 退出。配置校验成功通常为退出码 0，失败为 1；
算法诊断、测试和标定工具的额外退出码分别说明。

### 11.1 可执行文件

| 程序 | 主要选项 / 作用 |
|---|---|
| `bin/pure_nav` | `--config FILE --check-config`，进程组总入口 |
| `bin/pure_nav_driver_process` | `--config FILE --check-config`；另保留 livox/serial/hik、baud、共享内存等覆盖参数 |
| `bin/pure_nav_navigation_process` | `--config FILE --backend LIB.so --check-config` |
| `bin/pure_nav_auto_aim_process` | `--config FILE --backend LIB.so --check-config` |
| `bin/pure_nav_ui_process` | `--config FILE --check-config` |
| `bin/pure_nav_config_check` | `kind candidate.yaml [original.yaml]`，供参数服务校验临时文件；kind 支持模块归属 |
| `bin/pure_nav_sim_navigation` | 真值闭环，支持 `--config`、`--snapshot`、`--planner`、`--controller`、`--spin-rate`、`--goal`、`--duration`、`--fast`、`--trace`、`--trace-poses`、`--render-sensors`、`--require-arrival`、`--check-config`、`--autoaim-config`、`--autoaim-snapshot` |
| `bin/tools/pure_nav_slam_cli` | `--algorithm superlio|pointlio|fasterlio --config FILE [scan.txt ...]`；模式/先验/输出由配置读取 |
| `bin/tools/pure_nav_simulation_cli` | `--config FILE --check-config --steps N --fast`，同步物理入口 |
| `bin/tools/pure_nav_sim_robot` | vx/vy/yaw-rate/gimbal-yaw/gimbal-pitch/duration/output/fast/render-sensors，物理控制诊断 |
| `bin/tools/imu_calibration_cli` | `--input CSV|- --config FILE --frame-id NAME --output FILE` |
| `bin/test/test_driver_ui` | 驱动共享内存取流与诊断，可选图形能力，见驱动 README |
| `bin/test/test_armor_inference` | `backend model v5|v8 input_scale [image.rgb width height]`，真实网络检查 |

导航仿真用 `--profile` 输出分阶段耗时，用 `--record DIR` 启用自动 MCAP 录包。
`--record-start-motion`、`--record-stationary-stop`、`--record-event-hold` 均以秒为单位。
实机导航读取 `recording.directory`，详见[录包与性能采样](../guides/RECORDING_AND_PROFILING.md)。

不将示例 shell 中省略号当作实际命令参数；字符串路径通过单独 argv 传入。
IMU 标定 CLI 退出 0 成功、1 参数/格式/求解错误、2 输入结束但六面未完成；未完成不写结果。

### 11.2 配置组织与参数文件索引

进程配置选模块/算法，算法内部 YAML 保存参数；路径按该文件所在目录解析。
`--check-config` 不打开硬件、模型或物理引擎，不证明运行条件已满足。
旧工厂持有快照，保存 YAML 后重启或重建工厂才会生效。

下表自动同步参数 Web 白名单，是可由服务读取/修改的配置；SDK 网络 JSON、
原算法资源及其他部署文件不因存在于仓库就自动成为写接口。

<!-- CONFIG_CATALOG -->

完整字段规则见各模块章节和 [参数体系](../guides/CONFIGURATION.md)。
默认共享内存、端口和模型等只是配置默认值，不能据文档跳过读取运行配置。

### 11.3 构建与脚本

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

应用输出 `bin/`，手动工具输出 `bin/tools/`，名称含 test 的程序输出 `bin/test/`，库输出 `build/lib/`。
`autoBuild.sh thirdparty` 单独准备第三方，project 使用预编译安装前缀。
基础依赖为 C++17、CMake≥3.22、Eigen、yaml-cpp；网络检测需 OpenCV core/imgproc，
SLAM 需 PCL/Boost 等。具体可复现构建规则见 [BUILD](../getting-started/BUILD.md)。

| 开关 / 路径 | 作用 |
|---|---|
| `PURE_NAV_BUILD_TESTS` | 注册自动化测试；手工诊断程序仍按相应默认构建规则生成 |
| `PURE_NAV_UI_VISUAL` | Pangolin 本地窗口；OFF 时仍可运行 Web |
| `PURE_NAV_WITH_GAZEBO_SIM` / `PURE_NAV_WITH_GAZEBO_CLASSIC` | Sim 8 / Classic 11 SDK |
| `PURE_NAV_TEST_RENDERING` | 运行需要 Ogre2/EGL 的传感器测试，不是核心算法能力开关 |
| `PURE_NAV_DETECTOR_TENSORRT/ONNXRUNTIME/OPENVINO` | AUTO/ON/OFF；SDK 自动发现/强制存在/禁用 |
| `PURE_NAV_THIRDPARTY_PREFIX` | 默认 `build/thirdparty/install` |
| `TENSORRT_ROOT,ONNXRUNTIME_ROOT,OpenVINO_DIR,Pangolin_DIR` | 外部 SDK 查找提示 |
| `PURE_NAV_BUILD_IMU_CALIBRATION` | IMU 标定库与 CLI |
| `PURE_NAV_BIN_DIR` | 自定义可执行文件根目录，保留 tools 和 test 子目录 |

`*_ONLY/STANDALONE` 是互斥的独立验证构建方式，不能替代默认完整构建验收。
脚本会清除部分旧独立模式缓存再应用本次显式 -D，详细行为以 autoBuild.sh 为准。

| 脚本（相对于 `scripts/`） | 接入入口 |
|---|---|
| `runSimulation.sh` / `simulation/runGazeboSim.sh` | 世界/模型/队伍选择和仿真应用启动；`--help` 查资源选项 |
| `simulation/prepareGuganavSimulation.py` | 生成本工程使用的派生 SDF / 仿真资源，不启动原 ROS 导航 |
| `simulation/prepareGuganavVisuals.py` | 为异常 STL 法向量生成视觉缓存，保持碰撞原资源 |
| `simulation/guganavAssets.py` / `simulation/guganavResources.sh` | 校验/准备仿真资源；目录与清单见 assets/simulation |
| `fetchArmorModel.py --format all|onnx|openvino --output-dir DIR` | 固定版本模型 SHA256 下载；不会创建 TensorRT engine |
| `acceptance.sh` | 构建 standalone 并运行 CTest，报告输出到 `build/standalone/acceptance/` |
| `docs/generateNavigationApi.py` / `docs/generateAutoAimApi.py` / `generateApiManual.py` | 专题和统一 API 文档再生成 |

gitPush 等仓库操作脚本属于开发工具，不是机器人运行时 API；第三方原仓库的全部
C++/ROS 接口、生成网格和论文资料不列为本工程承诺的对外接口。
