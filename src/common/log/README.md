# 日志

`pure_nav_log` 是仅依赖 C++17 标准库和 Threads 的同步日志库，默认 INFO 级别、输出到 stderr。
总入口、驱动进程和导航进程在启动时读取环境变量；Livox 和串口驱动共用同一日志实例。
帮助文本、配置检查结果仍输出到 stdout，便于脚本读取。

```bash
PURE_NAV_LOG_CONSOLE_LEVEL=info PURE_NAV_LOG_FILE_LEVEL=debug \
PURE_NAV_LOG_DIR=/tmp/pure-nav-logs bin/pure_nav
```

- `PURE_NAV_LOG_LEVEL`：`trace`、`debug`、`info`、`warn`、`error`、`off`，大小写敏感；非法值使入口启动失败。
- `PURE_NAV_LOG_CONSOLE_LEVEL`：终端独立等级，覆盖公共等级；`off` 只关闭终端。
- `PURE_NAV_LOG_FILE_LEVEL`：文件独立等级，覆盖公共等级；`off` 只关闭文件记录。
- `PURE_NAV_LOG_COLOR`：`auto`（默认）、`always`、`never`；非法值使入口启动失败。
- `PURE_NAV_LOG_DIR`：可选，自动创建目录；相对路径基于启动时 cwd。
  子进程继承上述环境变量，每个进程写入 `<process>-<pid>.log`。
- 文件默认 10 MiB，轮转保留 `.1` 至 `.3` 三份备份；错误级别也立即刷新文件。
  所有记录均立即刷新，不依赖正常退出才能落盘，但不执行磁盘 fsync。

终端只显示 `[等级] 事件描述`，不显示时间、模块和源码位置。TRACE 为灰色、DEBUG 为青色、
INFO 为绿色、WARN 为黄色、ERROR 为亮红色；默认仅连接真实终端时启用颜色，
重定向到文件或管道时不添加颜色码。`Options::color` 可设为 `kAuto`、`kAlways` 或 `kNever`。

文件记录包含本地时间（毫秒和 UTC 偏移）、级别、模块、PID、线程 ID；宏还附带完整源文件路径、行号和函数名。
换行、回车和控制字符会转义，每条记录独占一行，记录文件始终不包含终端颜色码。
同一进程内配置和完整记录的输出由互斥锁保护；不同进程的终端输出由操作系统调度。

## 使用

```cmake
target_link_libraries(your_target PRIVATE pure_nav_log)
```

```cpp
#include "log/log.hpp"

PN_LOG_INFO("navigation", "started workers=", workers);
PN_LOG_ERROR("driver", "device=", device, " error=", error.what());
```

参数按流式输出拼接，过滤掉的宏不会计算消息参数。无需初始化也可使用默认终端日志。
`pure::common::log::Options` 和 `configure()` 可在代码中调整级别、终端开关、文件路径、
文件大小及备份数（0–100）。`max_file_bytes` 必须大于 0。
例如让终端只显示警告和错误，同时在文件保留 TRACE 及以上的完整记录：

```cpp
pure::common::log::Options options;
options.console_level = pure::common::log::Level::kWarn;
options.file_level = pure::common::log::Level::kTrace;
options.file = "logs/navigation.log";
pure::common::log::configure(options);
```

`console_level`、`file_level` 未设置时继承 `level`，设置后各自独立过滤；
公共 `level` 为 `kOff` 时，显式设置的独立等级仍然有效。终端关闭、文件路径为空
或对应等级为 `kOff` 时，该输出不参与过滤；两路均不接受时，宏不会计算消息参数。
配置时目录或文件打开失败会抛异常，保留原配置；运行中轮转或写文件失败则报告错误，
关闭文件并将该文件等级接受的后续日志回退至 stderr，终端保持简洁格式，
原有终端等级配置不被改写。即使终端已关闭也会报告故障并回退，避免静默丢失记录；
同一记录只显示一次。后续可通过 `configure()` 恢复文件输出并退出回退状态。

轮转在写下一条记录前执行；超过大小限制的单条记录完整保留，之后再轮转。
每个文件只能由一个进程写入，自定义同名路径不提供跨进程锁。
跨重启的旧 PID 文件需由部署侧定期清理，备份限制只针对单个文件。
同步日志会等待锁及文件 I/O，不应在信号处理函数或高频控制/传感器数据路径逐帧调用。
日志 API 不向业务代码传播格式化或写入异常；不提供异步队列或实时延迟保证。

## 验证

```bash
cmake -S src/common/log -B /tmp/pure-nav-log-build
cmake --build /tmp/pure-nav-log-build -j
ctest --test-dir /tmp/pure-nav-log-build --output-on-failure
```

源码位置指日志调用点，不是自动捕获的异常抛出点或调用栈；应在关键失败分支调用日志宏，
并在消息中补充失败原因。直接调用 `write()` 或旧 `record()` 时只记录显式传入的位置。

测试覆盖双路等级组合、独立关闭、颜色与重定向、精确源码位置、环境变量覆盖、过滤时跳过参数求值、单行转义、并发完整性、轮转/零备份/超长记录、
配置失败保留旧配置、环境变量以及运行中 I/O 故障回退。
