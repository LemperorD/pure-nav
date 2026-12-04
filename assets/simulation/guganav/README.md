# guganav 仿真静态资源

从本机 `guganav` 仓库迁入，源版本为
`4efd9182307130172eac85ebf367ea7eb639b4e3`，上游仓库为
<https://github.com/LemperorD/guganav>。不依赖主目录中的旧仓库；原文件未移动或修改。

## 目录

| 目录 | 内容 | 原仓库位置 |
| --- | --- | --- |
| `models/` | 23 组场地、机器人、传感器及裁判系统模型，含网格和贴图 | `guga_sim/rmu_gazebo_simulator/.../resource/models`、`guga_sim/rmoss_gz_resources/resource/models`、`guga_description/resource/models` |
| `worlds/` | 9 份 SDF 世界：RMUL 2024–2027、RMUC 2024–2026、room_207、empty | `guga_sim/rmu_gazebo_simulator/.../resource/worlds` |
| `robots/` | 4 份整车 xmacro：simulation、PB2025 步兵/哨兵、BUAA2026 哨兵 | `guga_description/resource/xmacro` |
| `maps/` | 9 组 PGM + YAML 二维地图，含 floor2 | `guga_bringup/map/simulation` |
| `pointclouds/` | 5 份真实点云的无损 gzip 归档及本地解压文件 | `guga_bringup/pcd/simulation` |
| `gui/` | 原 Gazebo GUI 配置 | `guga_sim/rmu_gazebo_simulator/.../resource/ign` |
| `reference/` | 原机器人生成位姿及描述参数，供后续适配参考 | `gz_world.yaml`、`robot_description.yaml` |
| `licenses/` | 原仓库及资源包许可证、机器人描述包许可声明 | 对应包的 LICENSE/package.xml |

`manifest.json` 记录逐文件来源、原始大小和 SHA-256。除点云无损压缩外，
迁入文件保持原字节内容，地图分辨率、原点、模型坐标和贴图相对路径均未改变。
`model://` 统一解析到本目录 `models/`，二维地图的 `image` 仍相对 YAML 文件。
`assets/maps/` 保持原用途；`assets/simulation/` 存放供原生后端使用的派生场景和展开整车，
其来源、适配和启动方式见 [仿真说明](../../../src/simulation/README.md)。

## 点云离线还原与校验

源仓库的 5 个 `.pcd` 实际是 Git LFS 指针。本次已从该版本下载 LFS 对象，
逐一校验指针中的 SHA-256 和长度，迁入的是实际数据而非指针。
最大原文件约 116 MiB；为避免单个普通 Git 对象过大，全部以 `.pcd.gz` 提交。
不需要 Git LFS、旧仓库或网络即可还原，点云格式和精度不变：

```bash
# 在 pure-nav 根目录执行；依赖 Python 3 和项目已有的 PyYAML
python3 scripts/guganavAssets.py           # 校验归档、源文件和资源引用
python3 scripts/guganavAssets.py --extract # 还原到 assets/simulation/guganav/pointclouds/*.pcd
```

还原文件被本目录 `.gitignore` 忽略，脚本拒绝覆盖与原始哈希不符的已有点云。
当前工作目录已还原全部 5 个文件。地图名称为 `rmuc_2025`、`rmuc_2026`、
`rmul_2025`、`rmul_2026`、`rmul_2027`；其中 `rmul_2026` 原文件为
PCD `binary_compressed` 且字段顺序以法向量开头，其余是原始 PCD 格式。
读取程序应按 PCD 头解析字段，不能假定 XYZ 总在前三列。

## 模型资源搜索路径

```bash
source scripts/guganavResources.sh
# 已设置 GUGANAV_ASSET_ROOT，以及 GZ_SIM_RESOURCE_PATH、
# IGN_GAZEBO_RESOURCE_PATH、GAZEBO_MODEL_PATH；保留已有路径。
```

`runSimulation.sh` / `runGazeboSim.sh` 自动加载此环境，默认运行原 RMUL 2026
世界及 simulation_robot。可通过 `--world`、`--robot`、`--team` 切换原场地、整车
和出生点，具体清单见 [原仿真逻辑与运行说明](../../../src/simulation/README.md)。

迁入文件保留原始 Ignition/Fortress 插件及 xmacro；运行时不直接加载旧插件，
而是使用 `scripts/prepareGuganavSimulation.py` 和 `assets/simulation/robots/`
派生出 Harmonic 世界。原生 `GazeboSim` 已支持这些静态网格场地的碰撞射线查询。
原描述的整车几何、惯量和安装关系用于物理仿真；派生模型将空辅助 link 改为语义 frame，
显式绑定 chassis，并由原生 C++ 底盘速度环和独立云台伺服控制。GUI 模式恢复原 GPU MID360、
IMU 和相机话题，真实扫描可转换成本项目 Map 点云；不包含旧裁判、灯条/发射插件或 ROS 桥接。
视觉 STL 单独生成单位法向量缓存以兼容 Harmonic，碰撞和本目录原文件不变。
原 PCD/PGM/YAML 保留为资源，不接入当前仿真导航流程。
`reference/` 的出生位姿被场景生成器读取，机器人描述 ROS 参数仅作来源参考。

## 来源与许可

保留 guganav、rmu_gazebo_simulator、rmoss_gz_resources 的 Apache-2.0
许可证全文和模型文件中的作者信息。`guga_description/package.xml` 声明 MIT，
原目录没有单独 LICENSE 文件，因此保留该声明，不自行补写或更改许可。
完整文件对应关系见 `manifest.json`，资源沿用各自原有许可和归属。
