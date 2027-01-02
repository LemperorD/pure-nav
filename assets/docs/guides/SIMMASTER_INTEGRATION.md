# SimMaster 2027 MuJoCo 赛场集成

## 为什么只导入 MuJoCo 物理场景

SimMaster 是包含 Electron 桌面端、Web 前端、QEMU 单片机仿真和 3D 渲染资源的
完整全栈模拟器。它的 MuJoCo `physics/mujoco.xml` 已经使用内联顶点完整描述了
2027 赛场几何与道具，是自包含的物理场景；pure-nav 的 MuJoCo 运动学导航后端
只需要这些静态几何来生成雷达真值与地形。

因此 `scripts/simulation/import_simmaster.py` 只复制 `assets/arenas/<arena>/physics/`
下的 MJCF XML（以及 `rmuc2027_7v7` 引用的 `props.xml`），不引入 Electron、Web、
QEMU、glTF/GLB 或贴图资源，避免与 pure-nav 现有导航链路和构建产物耦合。导入时
执行两项适配：

- 将 `<option>` 规范为 `timestep="0.001" gravity="0 0 0"`，保留 `integrator`；
- 若 `<compiler meshdir="...">` 指向不存在的目录则移除该属性，并检查所有
  `<include>` 都能在输出目录内解析。

支持的四个场景为 `rmuc2027_7v7`、`rmul2027_3v3`、`rmul2027_1v1` 和 `lab_flat`，
导入后分别对应 `world: simmaster_<arena>`。

## 导入与测试

先在本地准备 SimMaster 仓库（默认路径 `/tmp/SimMaster`）：

```bash
git clone --depth 1 https://github.com/njupt-robomasters/SimMaster.git /tmp/SimMaster
python3 scripts/simulation/import_simmaster.py
```

常用参数：

```bash
# 只导入指定赛场，或预览但不写入
python3 scripts/simulation/import_simmaster.py \
  --arenas rmuc2027_7v7 lab_flat
python3 scripts/simulation/import_simmaster.py --dry-run
# 自定义源目录与输出目录
python3 scripts/simulation/import_simmaster.py \
  --source /path/to/SimMaster --output assets/simulation/mujoco
```

输出位于 `assets/simulation/mujoco/simmaster_<arena>/`，包含 `model.xml`、
可选的 `props.xml` 与记录源路径、Git 提交和 XML SHA-256 的 `manifest.json`。
该目录被 `assets/simulation/.gitignore` 忽略，可随时按上游重新生成。

验证导入器与场地生成逻辑：

```bash
python3 -m unittest scripts/simulation/test_import_simmaster.py
```

测试会导入临时目录中的合成夹具；若 `/tmp/SimMaster` 存在，也会额外校验真实仓库
的四个场景。

## 使用 MuJoCo 后端启动

在 `config/simulation/arena.yaml` 或命令行中指定 `backend: mujoco` 与
`world: simmaster_*`：

```bash
bash scripts/runSimulation.sh --backend mujoco --world simmaster_lab_flat
bash scripts/runSimulation.sh --backend mujoco --world simmaster_rmul2027_3v3
bash scripts/runSimulation.sh --backend mujoco --world simmaster_rmuc2027_7v7
```

也可以直接修改配置：

```yaml
backend: mujoco
world: simmaster_rmuc2027_7v7
```

生成 `run/match/simulation.xml` 时会保留静态赛场几何，注入带自由关节、惯量、
底盘碰撞盒与 `lidar` site 的 `chassis` 刚体，并将 `props.xml` 的 `<include>`
路径改写为绝对路径。MuJoCo 后端仅做平面运动学导航，仍拒绝 `duck`、录像和
`gate` 等 Gazebo 专用选项；需要这些功能时请使用 Gazebo 后端。

## 后续可选方案（Phase 2）

若需要完整动力学、动态机关或单片机闭环，可由 pure-nav 启动外部
`SimMaster.Engine`，不再使用进程内 MuJoCo 运动学后端：SimMaster 引擎通过
Livox MID-360 UDP 点云/IMU 数据流输出传感器数据，并通过虚拟串口桥接底盘速度
指令与反馈。pure-nav 侧只需接入对应 UDP 与虚拟串口驱动配置，本次集成的静态
MJCF 场景和导入脚本仍可复用。
