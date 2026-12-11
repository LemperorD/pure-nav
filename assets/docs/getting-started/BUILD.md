# 自定义脚本构建

默认入口是 `scripts/autoBuild.sh`，可在任意工作目录调用。
发布在线文档见 [GitHub Pages 配置与本地预览](PUBLISHING.md)。
当前驱动使用 `SharedRingBuffer<T>` 的 POSIX 共享内存，不依赖 iceoryx、RouDi 或 ACL 开发头文件。
旧 iceoryx 子模块、封装和测试已删除。

```bash
# 第三方库增量构建、安装，再构建全部已有模块及测试
scripts/autoBuild.sh all --tests
ctest --test-dir build --output-on-failure

# 可分开执行
scripts/autoBuild.sh thirdparty -j4
scripts/autoBuild.sh project --tests -j4
```

`--tests` 负责构建和注册测试，不自动执行 ctest。默认并行度为 `min(nproc, 4)`，
避免三种定位后端同时进行模板编译时耗尽内存；可用 `-j N` 覆盖。

## 构建范围

默认完整构建：公共配置、日志、几何、地图、滤波器、环形缓冲、B 样条、Livox/串口驱动、
三种原生 SLAM、地形、ROG-Map、M-detector、A*/JPS 与局部轨迹规划、底盘 PID/MPC、自瞄检测/预测/云台产品、
仿真适配、调试界面及各应用进程。Gazebo 和推理 SDK 按各自构建开关启用，
具体仿真版本与入口见[仿真快速上手](SIMULATION_QUICK_START.md)。
不会接入已删除的旧 `odometry`、`sim` 和决策源码。
自主导航的决策通过实时后端回调提供。

第三方脚本构建 Livox-SDK2、Pangolin、matplotlib-cpp 和 acados，统一安装到
`build/thirdparty/install`。中间产物位于 `build/thirdparty/build`，日志位于 `build/thirdparty/logs`。
`project` 检测到缺少 acados 时会构建仓库中的 acados 和它的 HPIPM、BLASFEO 依赖。
项目静态库放 `build/lib`，应用程序默认放 `bin/`，手动工具放 `bin/tools/`，
名称含 `test` 的可执行文件放 `bin/test/`。
从旧版增量构建时，确认 `bin/tools/` 已有新的 SLAM CLI、物理步进 CLI、底盘诊断及 IMU 标定工具后，
可以移走 `bin/` 顶层的同名旧文件。
自定义 `PURE_NAV_BIN_DIR` 时，测试程序输出到该目录的 `test/` 子目录；CTest 自动使用新路径。
基本系统依赖为 CMake ≥ 3.22、C++17、Eigen3、yaml-cpp，原生定位需要 PCL 和 Boost。
Web 同帧图像编码需要系统 libjpeg 开发库（Ubuntu：`libjpeg-dev`），默认 CMake 通过 `JPEG::JPEG` 链接。
Pangolin 与 matplotlib-cpp 的可视化依赖由各自配置检查。

## 独立模式与缓存

```bash
scripts/autoBuild.sh project --tests -D PURE_NAV_APP_ONLY=ON
scripts/autoBuild.sh project --tests -D PURE_NAV_DRIVER_ONLY=ON
scripts/autoBuild.sh project --tests -D PURE_NAV_SLAM_ONLY=ON
scripts/autoBuild.sh project --tests -D PURE_NAV_MOTION_ONLY=ON
scripts/autoBuild.sh project --tests -D PURE_NAV_STANDALONE=ON
```

这些模式互斥，脚本每次先重置模式，再应用本次 `-D` 参数，避免上次的独立模式污染默认构建。
直接使用 CMake 时需要自己关闭缓存中的其他模式。
`STANDALONE` 现在表示不接入硬件 SDK 的现有导航模块，不再表示已删除的历史仿真程序。

## 测试与实车配置

驱动测试创建临时 YAML 并显式传入 `--config`，不会修改或依赖用户的实车模块选择。
当前设备实现支持 Livox 和串口；配置中的 `hik` 仍需对应驱动接入后才能启用。
编译成功不代表无硬件时能运行采集，也不代表已经完成实时后端或实车导航闭环。


## 构建离线文档与数学公式

导航教程中的公式使用 TeX 源码，在构建时由 Pandoc 转为原生 MathML，并与正文一起内嵌到 HTML。构建文档需要 Python 的 `markdown` 包与本机 `pandoc`；阅读生成的页面不需要联网、公式 CDN 或额外的数学脚本。

```bash
python3 scripts/buildDocs.py
python3 scripts/buildDocs.py --check
```

Markdown 用独占行的 `$$` 包围显示公式，用 `\(` 与 `\)` 包围行内公式。代码块和行内代码保持原样，shell 的美元符号不会被当作数学表达式。公式解析失败会终止生成，不会静默留下未渲染的 TeX。
