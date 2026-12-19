# 仿真静态资源目录

仿真资源统一按用途放在 `assets/simulation/`，不再设置 `guganav/` 中间目录。
入口脚本在 `scripts/`，默认仿真入口为 `config/simulation.yaml`，后端与自瞄参数集中在 `config/simulation/`：

| 配置文件 | 用途 |
| --- | --- |
| `../simulation.yaml` | 默认 Gazebo Sim 场景，供启动脚本和主进程使用 |
| `autoaim.yaml` | 理想虚拟相机自瞄闭环的目标运动与遮断参数 |
| `gazebosim.yaml` | Gazebo Sim 后端兼容与测试配置 |
| `classic.yaml` | Gazebo Classic 后端最小测试配置 |
| `ignition.yaml` | Ignition Gazebo 后端配置 |

配置中的 `world` 相对配置文件所在目录解析：顶层入口使用 `../assets/simulation/worlds/`，
子目录配置使用 `../../assets/simulation/worlds/`。原 `simulation_*.yaml` 已迁移，
手动启动命令应使用上述新路径。

| 目录 | 内容 | 维护方式 |
| --- | --- | --- |
| `models/` | 场地、机器人、传感器、裁判模块的网格、贴图及模型定义 | 保持模型内部相对路径和原始字节 |
| `worlds/` | 原始场景及本项目适配场景 | `*_world.sdf` 为生成器输入，`rmul_2026.sdf` 为默认适配场景；另含 `ignition.sdf`、`default.world` |
| `robots/` | 四种整车的 xmacro 源文件和展开 SDF | `*.sdf.xmacro` 为输入，`*.sdf` 由场景准备脚本展开 |
| `maps/` | PGM + YAML 二维地图 | `image` 路径相对 YAML 文件 |
| `pointclouds/` | 五份点云的无损 gzip 归档及本地解压文件 | 归档纳入版本管理，解压后的 PCD 忽略 |
| `gui/` | 当前 GUI 配置和原 Fortress 配置 | 启动加载 `gui.config`；`fortress.config` 保留作参考 |
| `reference/` | 出生位姿及机器人描述参数 | 场景生成器读取 `spawn_poses.yaml` |
| `fixtures/` | 仿真测试静态样本 | 测试通过 CMake 定位 |
| `cache/` | 可再生成的视觉网格法向量缓存 | Git 忽略，构建和启动时自动准备 |

`manifest.json` 保留原资源来源、大小和 SHA-256；路径相对 `assets/simulation/`。
资源的模型坐标、地图分辨率、贴图路径、点云精度均不因目录整理而改变。
原许可证目录已移除，不再纳入资源清单。

`model://` 原模型从 `models/` 解析，`model://pure_nav_visuals/` 从 `cache/` 解析。
运行 `source scripts/simulation/guganavResources.sh` 可设置资源搜索路径，已有环境路径会保留。
脚本名和 `GUGANAV_ASSET_ROOT` 环境变量保留兼容，其中根路径现在指向 `assets/simulation/`。
场景生成器的临时世界和配置仍输出到 `run/guganav/`，不写入静态资源目录。

自定义配置若引用旧的 `assets/guganav/` 或 `assets/simulation/guganav/`，
应改为 `assets/simulation/`；旧 GUI 参考文件改为 `gui/fortress.config`。
RMUL 2025 导航地图统一使用 `assets/simulation/maps/rmul_2025.yaml`。
检测器权重在 `assets/models/`，文档截图在 `assets/docs/simulation_render/`。

## RMUC 2027 静态场地

本地资源来自 [RM27_DRONE 的固定版本](https://github.com/abing-coder/RM27_DRONE/tree/7d5e2cc55b02d864d338c3730a9f726f87ea77ef)。
STEP 衍生网格和 DJI 贴图保留各自的来源及权利声明，相关文件仅存放在本地工作区。
`assets/simulation/reference/rmuc2027_official/manifest.json` 记录上游路径、版本、文件大小和 SHA-256。

| 路径（相对 `assets/simulation/`） | 内容 |
| --- | --- |
| `worlds/rmuc2027_official.sdf` | 适配 Gazebo Sim Harmonic 的静态世界 |
| `models/rmuc2027_official/` | 场地模型、DAE 视觉网格和 STL 碰撞网格 |
| `models/rmuc2027_energy_unit/`、`models/rm_field/` | 独立能量单元、场景使用的面板网格和贴图 |
| `reference/rmuc2027_official/field_map_official.yaml` | 场地尺寸、三维障碍盒和地面三角面，使用上游 YAML 格式 |

Harmonic 场景用 SDF 材质加载 PNG 贴图和灯条颜色，静态几何沿用上游位姿。
在仓库根目录运行以下命令可预览场地。

```bash
source scripts/simulation/guganavResources.sh
gz sim -r assets/simulation/worlds/rmuc2027_official.sdf
```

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
