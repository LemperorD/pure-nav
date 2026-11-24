# 自定义脚本构建

默认入口是 `scripts/autoBuild.sh`，可在任意工作目录调用。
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
三种原生 SLAM、地形、JPS/B 样条规划、PID 控制、总入口与导航/驱动进程。
不会接入已删除的旧 `odometry`、`sim` 和决策源码，也不会为尚未实现的界面或自瞄创建假入口。
自主导航的决策通过实时后端回调提供。

第三方脚本构建 Livox-SDK2、Pangolin、matplotlib-cpp，统一安装到
`build/thirdparty/install`；中间产物在 `build/thirdparty/build`，日志在 `build/thirdparty/logs`。
项目静态库放 `build/lib`，正式程序默认放 `bin/`，名称含 `test` 的可执行文件放 `bin/test/`。
自定义 `PURE_NAV_BIN_DIR` 时，测试程序输出到该目录的 `test/` 子目录；CTest 自动使用新路径。
基本系统依赖为 CMake ≥ 3.22、C++17、Eigen3、yaml-cpp，原生定位需要 PCL 和 Boost。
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
