# 脚本入口索引

常用入口保留在顶层，仿真实现、文档工具和实验脚本按用途分开。当前只保留
实际会运行或维护仓库的工具；被删除的旧脚本仍可从 `main` 分支和 Git 历史
找回。参数文件对应关系见 [config/README.md](../config/README.md)。

```text
scripts/
  autoBuild.sh             构建
  runSimulation.sh         仿真总入口
  fetchArmorModel.py       模型下载
  recordAutoAimLidarAssist.py  自瞄对照录像
  buildDocs.py             文档门户
  generateApiManual.py     API 手册
  testDocs.py              文档校验
  simulation/              场景生成、资源校验、模型转换
  experiments/             NeuPAN 基准、组合实验与 MCAP 回放
```

## 常用入口

| 脚本 | 用途 | 读取的参数 |
|---|---|---|
| `autoBuild.sh` | 第三方库与项目构建、测试和清理 | 构建参数通过命令行 `--tests`、`-D` 传入，不读取机器人配置 |
| `runSimulation.sh` | Gazebo Sim + 导航 + Web + 自瞄联合仿真；自瞄默认走 Gazebo 渲染相机，`--virtual-camera` 退回理想虚拟相机 | `config/simulation.yaml`、`config/simulation/autoaim.yaml`；`--world` 等资源选项生成 `run/guganav/` 下的场景配置 |
| `fetchArmorModel.py` | 下载并校验固定版本装甲板/符模型 | 输出到 `assets/models/robotpilots/`，不读取运行参数 |
| `recordAutoAimLidarAssist.py` | 生成视觉遮挡与雷达辅助自瞄对照录像 | `config/simulation/autoaim_visual.yaml`、`autoaim_lidar.yaml`，场景来自 `config/simulation.yaml` |
| `buildDocs.py` | 生成离线文档门户；`--check` 校验，`--site` 打包 Pages 站点 | 不读取运行参数 |
| `generateApiManual.py` | 生成导航、自瞄和全仓库 API 手册及 HTML | 不读取运行参数 |
| `testDocs.py` | 检查文档分组、链接、搜索和离线/在线门户 | 不读取运行参数 |

## 仿真与模型工具

| 脚本 | 用途 | 读取/生成 |
|---|---|---|
| `simulation/guganavResources.sh` | 设置 `model://` 资源搜索路径 | 使用 `assets/simulation/`，由仿真入口 source |
| `simulation/prepareGuganavSimulation.py` | 合成指定场地、机器人、队伍的场景 SDF 和入口 YAML | 读取 `assets/simulation/`，输出到 `run/guganav/` |
| `simulation/prepareGuganavVisuals.py` | 为原始 STL 生成法向量归一化的视觉缓存 | 读取 `assets/simulation/models/`，不修改碰撞资源 |
| `simulation/guganavAssets.py` | 校验资源清单和引用，必要时无损还原 PCD | 读取 `assets/simulation/manifest.json` |
| `simulation/sdf2mjcf.py` | 将展开后的 SDF 场景转换为 MuJoCo 导航 MJCF | 输入为 SDF，输出 MJCF |
| `simulation/step2mjcf.py` | 从 STEP 底盘装配生成 MuJoCo 导航场景 | 输入为 STEP 和 `assets/simulation/mujoco/rmul_2026.xml`，输出场景及 `navigation.yaml` |

## 实验

| 脚本 | 用途 | 读取的参数 |
|---|---|---|
| `experiments/neupan_replay/benchmark.py` | 顺序运行同一组 Gazebo 导航任务并输出 JSONL | `config/simulation.yaml` |
| `experiments/neupan_replay/install.sh` | 安装隔离的 NeuPAN CPU 环境 | 不读取运行参数 |
| `experiments/neupan_replay/replay.py` | 离线回放导航调试快照的 NeuPAN 预测 | 命令行快照文件 |
| `experiments/simulation_study.py` | 跑规划器/控制器矩阵、调参和路线验证，输出 CSV/JSON 与 MCAP | `config/simulation.yaml`；临时覆盖规划器/控制器 `config.yaml` 后恢复 |
| `experiments/render_navigation.py` | 从 MCAP 录制生成俯视回放 MP4 和预览帧 | MCAP、运行报告，可选二维先验地图 |

`scripts/experiments/review_20261219/` 是本地复核材料，不属于运行入口。

## 整理结果

本分支把原 `scripts/docs/` 的生成与测试工具合并到顶层三个入口，把 Gazebo
启动实现并入 `runSimulation.sh`，并移除了重复的文档脚本、Git 代理脚本、
Standalone 验收包装、一次性录像脚本、地图内存探针和旧 NeuPAN 旋转/烟雾
测试。`main` 分支仍保留这些历史文件。
