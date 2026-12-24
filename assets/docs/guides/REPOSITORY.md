# 仓库目录导航

仓库按代码、配置、资源、文档和运行产物划分。文档统一集中在 `assets/docs`，按用途分类，不改动第三方子模块和构建目标路径。

| 目录 | 职责 | 修改建议 |
|---|---|---|
| `src/app` | 进程入口与调度 | 修改运行方式时查看 |
| `src/navigation` | 导航算法与 nav_common 接入层 | 新算法通过统一接口接入 |
| `src/auto_aim` | 检测、预测、跟踪与云台解算 | 自瞄功能入口 |
| `src/driver` | 雷达、相机、串口驱动 | 设备与通信入口 |
| `src/core` | 消息、类型与工厂合同 | 修改需检查所有消费者 |
| `src/common` | 通用组件 | 避免放入业务专用逻辑 |
| `src/common/recording` | [MCAP 写入与自动启停](../../../src/common/recording/README.md) | 导航主题编码见 `src/navigation/nav_common/runtime/navigation_recorder.cpp` |
| `src/simulation` | [仿真后端与桥接](../../../src/simulation/README.md) | 引擎在 `backends/`，适配在 `bridge/`，公共构造在 `common/`，测试在 `test/` |
| `src/ui` | 运行时可视化 | 文档门户与运行时 UI 相互独立 |
| `src/thirdparty` | 第三方依赖和子模块 | 保留上游布局 |
| `config` | 进程、设备和集中配置；入口见 [config/README.md](../../../config/README.md) | 算法内部参数仍遵循模块读取规则 |
| `assets` | 模型、场地、机器人等资源 | 仿真资源见[资源指南](SIMULATION_ASSETS.md) |
| `assets/docs/getting-started` | 快速上手、构建、实机测试 | 新用户入口 |
| `assets/docs/learning` | 项目总览、建模与验证 | [阅读入口](../learning/INTRODUCTION.md) |
| `assets/docs/navigation`、`assets/docs/autoaim` | 任务链路与模块说明 | 单项算法分列在各 `*-algorithms/` 目录 |
| `assets/docs/guides` | 调参、配置、开发规范、目录说明 | 日常开发入口 |
| `assets/docs/architecture` | 架构、线程与数据链路 | 理解设计 |
| `assets/docs/reference` | 生成的 API 手册与专题 | 用生成器更新 |
| `assets/docs/research` | 研究报告与论文 | 历史证据与参考 |
| `assets/docs/site` | 文档门户样式与交互源码 | 修改后重新生成 |
| `scripts/` | 构建、仿真、文档、模型下载和实验；入口见 [scripts/README.md](../../../scripts/README.md) | 常用入口保留在顶层，如 `autoBuild.sh`、`runSimulation.sh` 和三个文档入口 |
| `scripts/simulation/` | 场景生成、资源校验、资源路径和模型转换 | 单独设置资源路径用 `source scripts/simulation/guganavResources.sh` |
| `scripts/experiments/` | NeuPAN 回放、规划/控制组合实验、MCAP 俯视回放和历史实验材料 | 按实验查看依赖和结果；20261224 结果见 `assets/docs/simulation_render/20261224/` |
| `build` / `bin` | 构建中间文件与可执行产物 | 不手动当源码维护 |
| `run` / `maps` | 运行快照与实测地图 | 清理前确认是否需要保留 |

## 文档维护

门户按任务分组，Markdown 文件保留原目录和链接。新增页面时检查 `scripts/buildDocs.py` 中的分组和顺序，文件名应全局唯一。API 手册的通用章节维护在 `assets/docs/reference/parts/`，修改后先生成手册，再生成门户。普通指南只需重新生成门户。

生成文档需要 Python 3 和 Python-Markdown（`python3 -m pip install Markdown`）。
阅读已生成的 HTML 门户无需安装此依赖。

```bash
python3 scripts/generateApiManual.py
python3 scripts/buildDocs.py
python3 scripts/generateApiManual.py --check
python3 scripts/buildDocs.py --check
python3 scripts/testDocs.py
```

打开 `assets/docs/index.html` 即可离线阅读和检索。门户由 Markdown 与当前 API 手册生成，
不需要 Node、CDN 或联网。新增 Markdown 自动进入对应分类。`reference/parts` 是拼接 API
正文的源片段，其链接按生成后的 `reference/API_MANUAL.md` 位置书写。
