# common

通用模块，存放共享内存（shared memory）、通用库（common_libs）、类型别名（type_alias）等

## common_libs/filters

模板化数字滤波器。头文件 `common_libs/include/filters.hpp` 只放类模板**声明**，
实现与显式实例化（explicit instantiation）在 `common_libs/src/filters.cpp`，
当前支持 `float` / `double` 两种标量类型。

| 滤波器 | 说明 |
|---|---|
| `SlidingWindowFilter<T>`（别名 `MovingAverageFilter<T>`） | 滑动窗口均值滤波，窗口未满时按已有样本求平均 |
| `MedianFilter<T>` | 滑动窗口中值滤波，对脉冲野值不敏感 |
| `FirstOrderLowPassFilter<T>` | 一阶低通 / 指数加权移动平均（EMA） |
| `KalmanFilter1D<T>` | 一维卡尔曼滤波（常值状态 + 随机游走过程模型） |

统一接口（继承自 `Filter<T>`）：

- `update(v)`：在线逐点滤波，喂入一个样本返回当前输出；
- `apply(data)`：离线批量滤波，先 `reset()` 再逐点处理，返回等长结果；
- `reset()`：清空历史状态。

构造参数非法（窗口为 0、`alpha` 越界、噪声为负等）时抛 `std::invalid_argument`。

```cpp
pure::common::SlidingWindowFilter<double> filter(5);
double smoothed = filter.update(3.14);              // 在线
std::vector<double> out = filter.apply(samples);    // 离线
```

## 环形缓冲与共享内存

`ring_buffer/ring_buffer.hpp` 是进程内固定容量环，链接 `pure_nav_ring_buffer`。
`ring_buffer/shared_ring_buffer.hpp` 是驱动当前使用的 POSIX 共享内存广播环，
链接 `pure_nav_shared_ring`。它通过 `shm_open`、`mmap` 和文件锁同步，不依赖外部守护进程。
每个连接有独立读游标，慢消费者可能丢失被覆盖的旧数据，需要检查序号和有效期。

旧 `common/shm` 封装和 iceoryx 依赖已移除。消息必须使用无指针、固定布局的数据，
不把 `std::vector` 或裸指针直接写入跨进程共享内存。
完整接口与生命周期见 [环形缓冲说明](ring_buffer/README.md)。

## 测试

`src/test/test_common/` 下的测试目标共用 `test_check.hpp` 迷你框架：

| 目标 | 内容 |
|---|---|
| `test_common` | 手工构造小数据的单元测试（边界、异常、多态、float 实例化） |
| `test_filters_data` | 读取 `src/test/test_data/filters/*.csv` 的数据驱动测试：与 Python 参考实现的 golden 逐点比对 + 降噪/稳态指标 |
| `test_filters_consumer` | 模拟下游模块引用：只链接 `pure_nav_common_libs`、不加 `-I`，验证 PUBLIC include 传递与显式实例化符号可链接 |

```bash
cmake -S . -B build -DPURE_NAV_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

数据文件的格式与重新生成方式见 `src/test/test_data/README.md`。

## YAML 配置

`config/yaml.hpp` 提供所有模块共用的读取、重复键检查、字段/数值校验及路径解析。
链接 `pure_nav_config` 即可使用，详见 [配置工具](config/README.md)。

## 坐标系管理

`geometry/frame_transforms.hpp` 提供独立于导航消息的三维刚体变换树，
链接 `pure_nav_geometry`，可供导航、自瞄等模块共用。详见 [坐标变换](geometry/README.md)。
导航地图读写则位于 `src/navigation/nav_common/maps`。

## 日志

`log/log.hpp` 提供统一级别过滤、线程安全终端输出和文件轮转，链接 `pure_nav_log` 使用。
运行入口支持 `PURE_NAV_LOG_LEVEL` 和 `PURE_NAV_LOG_DIR`，详见 [日志模块](log/README.md)。

## 自动录包

`recording/` 提供轻量 MCAP 写入器和按车速/事件自动启停的后台录包器，链接
`pure_nav_recording` 使用。导航进程的 `recording` 配置和仿真 `--record` 都通过
这个模块输出可由 Foxglove 打开的文件。触发策略、主题和限制见
[自动录包](recording/README.md)。
