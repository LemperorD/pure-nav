# 仿真静态资源目录

仿真资源统一按用途放在 `assets/simulation/`，不再设置 `guganav/` 中间目录。
入口脚本在 `scripts/`，默认赛场配置为 `config/simulation/arena.yaml`，后端与自瞄参数集中在 `config/simulation/`：

| 配置文件 | 用途 |
| --- | --- |
| `arena.yaml` | 双车型赛场、后端、可视化与地图 |
| `../simulation.yaml` | 二进制直接启动的 Gazebo Sim 场景 |
| `autoaim.yaml` | 理想虚拟相机自瞄闭环的基础目标运动与遮断参数 |
| `autoaim_visual.yaml` | 通过 `extends` 在基础场景上加入 1 s 视觉遮挡 |
| `autoaim_lidar.yaml` | 通过 `extends` 在视觉基准上启用模拟雷达动态航迹 |
| `classic.yaml` | Gazebo Classic 后端最小测试配置 |
| `ignition.yaml` | Ignition Gazebo 后端配置 |
| `mujoco.yaml` | MuJoCo 运动学导航配置 |

场地菜单保留 RMUL 2026、RMUC 2026 和本地安装的 RMUC 2027。默认使用 RMUL 2026。
直接启动二进制时，配置中的 `world` 相对配置文件所在目录解析。后端测试使用 `fixtures/` 下的样例。

| 目录 | 内容 | 维护方式 |
| --- | --- | --- |
| `models/` | 场地、机器人、传感器、裁判模块的网格、贴图及模型定义 | 保持模型内部相对路径和原始字节 |
| `worlds/` | RM 比赛场地 | 仅注册已安装的赛场，启动时生成带车和关节的 SDF |
| `robots/` | BUAA 2026 和大 Yaw 两种整车 SDF | BUAA 保留 xmacro，大 Yaw 由 `prepareMujocoSentryRobot.py` 生成 |
| `maps/` | PGM + YAML 二维地图 | `image` 路径相对 YAML 文件；`origin` 使用仿真 Map=World 坐标 |
| `pointclouds/` | 两份 2026 赛场点云的无损 gzip 归档及本地解压文件 | 归档纳入版本管理，解压后的 PCD 忽略 |
| `gui/` | 当前 GUI 配置和原 Fortress 配置 | 启动加载 `gui.config`；`fortress.config` 保留作参考 |
| `reference/` | 出生位姿及机器人描述参数 | 场景生成器读取 `spawn_poses.yaml` |
| `fixtures/` | 后端测试样例 | 含 `rmul_2026.sdf`、`ignition.sdf`、`default.world` |
| `cache/` | 可再生成的视觉网格法向量缓存 | Git 忽略，构建和启动时自动准备 |

`manifest.json` 保留原资源来源、大小和 SHA-256；路径相对 `assets/simulation/`。
资源的模型坐标、地图分辨率、贴图路径、点云精度均不因目录整理而改变。
原许可证目录已移除，不再纳入资源清单。

二维先验底图的 `origin` 必须与仿真 `Map=World` 一致。仓库中除
`rmuc_2026.yaml` 外，原 guganav 地图以红方出生时刻的 odom 为原点，迁移时已把
红方出生平移加到 YAML `origin`；`rmuc_2026.yaml` 原本就是 World 坐标。若替换或
新增地图，不能直接复制原 odom 元数据，否则会出现底图与车辆、地形或规划轨迹
错位。

`model://` 原模型从 `models/` 解析，`model://pure_nav_visuals/` 从 `cache/` 解析。
运行 `source scripts/simulation/guganavResources.sh` 可设置资源搜索路径，已有环境路径会保留。
脚本名和 `GUGANAV_ASSET_ROOT` 环境变量保留兼容，其中根路径现在指向 `assets/simulation/`。
赛场输出到 `run/match/`，其中 `rmul_2026_world.pcd` 由场地 STL 在世界系采样。旧入口 `--single` 输出到 `run/guganav/`。

自定义配置若引用旧的 `assets/guganav/` 或 `assets/simulation/guganav/`，
应改为 `assets/simulation/`；旧 GUI 参考文件改为 `gui/fortress.config`。
检测器权重在 `assets/models/`，文档截图在 `assets/docs/simulation_render/`。

## RMUC 2027 旋转前哨站和能量机关

本地资源来自 [RM27_DRONE 的固定版本](https://github.com/abing-coder/RM27_DRONE/tree/7d5e2cc55b02d864d338c3730a9f726f87ea77ef)。
STEP 衍生网格和 DJI 贴图保留各自的来源及权利声明，相关文件仅存放在本地工作区。
`assets/simulation/reference/rmuc2027_official/manifest.json` 记录上游路径、版本、文件大小和 SHA-256。

| 路径（相对 `assets/simulation/`） | 内容 |
| --- | --- |
| `worlds/rmuc2027_official.sdf` | 适配 Gazebo Sim Harmonic 的静态世界 |
| `models/rmuc2027_official/` | 场地模型、DAE 视觉网格和 STL 碰撞网格 |
| `models/rmuc2027_energy_unit/`、`models/rm_field/` | 独立能量单元、场景使用的面板网格和贴图 |
| `reference/rmuc2027_official/field_map_official.yaml` | 场地尺寸、三维障碍盒和地面三角面，使用上游 YAML 格式 |

从仓库根目录启动动态赛场。Gazebo 按仿真时间驱动关节，暂停时停转。

```bash
bash scripts/runSimulation.sh --world rmuc2027_official
# 大能量机关变速，两类机关反向旋转
bash scripts/runSimulation.sh --world rmuc2027_official --rune-mode large --rune-direction -1 --outpost-direction -1
```

默认两座前哨站各绕竖直轴以 0.4 转/秒旋转。能量机关两面各带 5 片扇叶，默认小能量机关每 6 秒一圈。方向按各面朝外的局部 X 轴取正。中心 R 标志和立柱固定。
这些转速沿用项目的仿真参数。

生成器以原场地六块装甲的位置拟合两条转轴，保留装甲姿态、贴纸和灯条。原 CAD 将支架和活动件合并在一起，生成时移除相应静态网格，用独立的底座和关节模型替代。基地装甲保持不动。
直接用 `gz sim` 打开源 SDF 只能预览静态场地。RMUC 2027 没有配套的 PGM 和单个场地 STL，启动时跳过二维先验底图与静态点云采样。

## 资源验证

在仓库根目录验证和离线还原点云：

```bash
python3 scripts/simulation/guganavAssets.py
python3 scripts/simulation/guganavAssets.py --extract
python3 src/simulation/test/test_guganav_visuals.py
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R 'simulation_|gazebosim_|guganav_' --output-on-failure
```

还原操作拒绝覆盖与原始哈希不同的已有 PCD 文件，不需要网络或 Git LFS。
PCD 字段布局并不统一，读取程序应解析头部，不能假定 XYZ 总在前三列。
运行方式见 [仿真模块说明](../../../src/simulation/README.md)。

## STEP 底盘在 MuJoCo 中绕障

直接看[导航录像](../simulation_render/step-navigation.mp4)。[场景 MJCF](../../simulation/mujoco/step_chassis/scene.xml)、同目录的四个 STL 和 [导航配置](../../simulation/mujoco/step_chassis/navigation.yaml) 已随仓库提供。不需要原始 CAD 就能运行；请保留相对目录，场景还引用了 RMUL 2026 场地网格。`config/simulation/mujoco.yaml` 仍可单独使用。

在已装项目依赖和 MuJoCo C++ SDK 的机器上，从仓库根目录执行。验证环境的 C++ SDK 是 4.1.1，需要支持带法向量输出的 `mj_ray`；仅安装 Python 渲染包不能替代 CMake 所需的 SDK。

```bash
bash scripts/autoBuild.sh project --tests -DPURE_NAV_WITH_MUJOCO=ON
ctest --test-dir build -R 'mujoco_|grid_esdf_ego' --output-on-failure
bin/pure_nav_sim_navigation --config assets/simulation/mujoco/step_chassis/navigation.yaml \
  --goal 0.6 -2.3 --duration 25 --fast --require-arrival --snapshot run/step.json
```

如果本机 MVS 头文件缺少 `MV_E_GC_NODE_NOT_FOUND`，只做仿真时可给构建命令追加 `-DPURE_NAV_MVS_INCLUDE:PATH=`，不启用海康硬件驱动。恢复硬件构建时需传回兼容 SDK 的头文件目录。

从 `(-4.4, 2.9)` 绕过高台到 `(0.6, -2.3)`，到点容差 0.12 m。仓库录像是合并前的 STEP 分支基线（MPC 首次到达 18.00 s，25 s 末误差 0.0475 m）。合入主线后，使用默认 EGO 规划器和 acados MPC 复测，首次到达 18.60 s，25 s 末误差 0.0958 m，轨迹长约 8.91 m。将上述命令的 `--duration 25` 替换为 `--controller omni_pid --duration 40`，首次到达 29.40 s，末端误差 0.0990 m。将目标设为高台内的 `(-2, 1)`，2 s 内没有有效运动指令，位移为零。

**验证边界**：使用仿真真值位姿、地形射线、雷达点云、占据地图、全局和局部规划、底盘速度闭环。完整点云用于建图，动态跟踪只使用 MuJoCo 判定未固定到世界的物体回波，避免把静止墙面当成移动障碍。这是带真值辅助的静态场景，不是实车 SLAM 或动态避障精度验证。模型只有一个自由刚体，速度直接注入，零重力，车轮不独立转动，不计算接触；质量和惯量沿用旧场景占位值，雷达位置也是虚拟挂载。不能用这次结果评估打滑、过坎或训练轮腿策略。

### 重新转换

可在独立 Python 3.10 环境运行。以下是验证过的版本。

```bash
python -m pip install cadquery-ocp==7.7.2
python scripts/simulation/step2mjcf.py --step assets/简化模型.STEP --output run/new-chassis
```

脚本需要本地 STEP；省略 `--output` 会重写仓库中的 `step_chassis` 场景。先在独立目录生成并复核，再用对应 `navigation.yaml` 运行。

转换器针对当前以 Y 向上、车身中心为水平原点的装配，读取实体的装配变换，将 CAD 毫米坐标映射为 `(X, -Z, Y) / 1000` 米。当前 17 个实体按外观分成四组；颜色分组规则不识别运动副。底盘原点离地 96.82 mm，出生点地面高 0.5 m，规划包络向上取整为 **593 × 593 × 469 mm**，额外安全余量 0.1 m。更换模型须核对方向、原点、轮底高度、雷达外参、包络和起点净空。`--deflection-mm` 只控制曲面离散误差，不能去掉整车上的紧固件，也不会自动还原关节或材料。

## 完整装配如何保真并减重

让机械组只维护完整装配，另存可重复导出的仿真配置。**模型按相对运动拆分，不按零件总数拆分**。每个刚体使用稳定名称，三类数据分别维护：

| 数据 | 来源和处理 | 验收方式 |
| --- | --- | --- |
| 外观 | 从装配配置抑制螺纹、细小倒角、不可见内部件，按刚体合并。回放用中等精度网格，批量训练可关闭外观。 | 叠加 CAD 检查轮廓、离地间隙和传感器遮挡；记录面数、内存和每秒仿真步数。 |
| 接触 | 轮胎保留实测半径、宽度和轴向；车身使用多个盒或凸块，保留底部突出物和轮间空隙。场地显示网格也不能直接当成单个凸碰撞体。 | 先做落地、原地转向、贴边、斜坡和越坎测试，检查接触点及是否提前碰撞。 |
| 动力学 | 从未简化装配按刚体导出实际质量、质心及质心处惯量张量，计入电池、线束等遗漏质量。统一坐标轴和 SI 单位后写入 `inertial`；不得由减面网格反推。 | 对照称重、轮载、加减速与滑行曲线。单独记录关节原点、轴向、零位、限位、传动比、扭矩曲线和控制延迟。 |

建议第一版只替换底盘：固定部分合并、独立轮保留关节，先在简单平面上恢复重力与接触，改为轮端驱动，再切换场地。当前速度注入后端要保留为导航基线，动力学使用独立场景与控制接口。若是闭链轮腿，再按实际机构补约束、校验自由度与全行程。把装配版本、每个刚体参数和网格哈希一起保存，换版后只重建变化的刚体，并对比同一组测试。

公开案例可借鉴流程，不能据此推断多数战队的做法：[复旦星云 EGA](https://bbs.robomaster.com/article/1941627) 强调模型、装配、观测和控制延迟的一致性；[华南虎](https://github.com/scutrobotlab/wheeled-legged_RL) 提供轮腿训练工程。建议先用实测日志标定摩擦、响应和延迟，再在测量范围内随机化，最后用独立仿真回放相同动作，逐项对齐关节顺序、单位和采样频率。几何与惯量约定见 [MuJoCo 建模指南](https://mujoco.readthedocs.io/en/3.3.7/modeling.html) 和 [MJCF 参考](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#body-inertial)。
