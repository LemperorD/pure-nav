# 仿真静态资源目录

仿真资源统一放在 `assets/simulation/`，入口脚本仍在 `scripts/`，
运行参数仍在 `config/simulation*.yaml`。

| 目录 | 用途 | 维护方式 |
| --- | --- | --- |
| `guganav/` | 上游原始模型、贴图、世界、xmacro、地图、点云及许可 | 保持原始字节与目录关系，通过 `manifest.json` 校验 |
| `worlds/` | 本项目可直接运行的 Harmonic、Fortress、Classic 场景 | 配置文件通过相对路径引用 |
| `robots/` | 适配本项目的展开整车 SDF | 由 `scripts/prepareGuganavSimulation.py --expand-robots` 生成 |
| `gui/` | 本项目使用的 Gazebo GUI 配置 | 启动脚本加载 |
| `fixtures/` | 仿真测试所需的小型静态样本 | 测试通过 CMake 定位 |
| `cache/` | 可重新生成的视觉网格法向量缓存 | Git 忽略，构建和启动时自动准备 |

`model://` 原始资源从 `guganav/models/` 解析；
`model://pure_nav_visuals/` 从 `cache/` 解析。
运行 `source scripts/guganavResources.sh` 可设置资源搜索路径，已有环境路径会保留。
场景生成器的临时世界和配置仍输出到 `run/guganav/`，不写入静态资源目录。

原 `assets/guganav/` 已迁入 `assets/simulation/guganav/`；
原 `assets/simulation/` 根目录的世界和 GUI 配置分别迁入 `worlds/` 和 `gui/`。
自定义配置或外部启动命令如引用旧路径，需要按此更新。

通用导航地图 `assets/maps/`、检测器权重 `assets/models/` 和文档截图
`assets/docs/simulation_render/` 继续按各自用途管理。
上游原始世界保留在 `guganav/worlds/`，不要与已适配的 `worlds/` 混用。

在仓库根目录验证：

```bash
python3 scripts/guganavAssets.py
python3 src/simulation/test/test_guganav_visuals.py
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R 'simulation_|gazebosim_|guganav_' --output-on-failure
```

来源、许可和归档说明见 [guganav 资源说明](../../simulation/guganav/README.md)，
运行方式见 [仿真模块说明](../../../src/simulation/README.md)。
