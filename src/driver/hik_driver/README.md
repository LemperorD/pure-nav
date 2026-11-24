# Hik 工业相机驱动

按项目 `IDriver` / `DriverFactory` 接口实现，不依赖 ROS、image_transport 或 OpenCV。
仅参考 `drone_auto_inspection` 中海康驱动的 MVS 调用流程，不移植其 ROS 节点生命周期。

```cpp
#include "hik_driver/hik_driver.hpp"

auto config = pure::driver::loadHikConfig();
pure::driver::HikDriverFactory factory([config] {
  return std::make_unique<pure::driver::HikDriver>(config);
});
auto driver = factory.createTypedProduct();
driver->init();
driver->start();
// 运行期间可查询 running()、getFreq()、sharedMemoryName()。
driver->stop();
```

配置在根目录 `config/driver/hik.yaml`。构造不打开硬件；init 枚举并打开设备、
设置参数、排他创建共享内存；start 采集并发布；stop 等待线程并停止采集。
正常 stop 后可再次 start；重新 init 创建新共享内存会话。析构停止采集并释放
MVS 帧、设备、SDK 引用和本实例创建的共享内存，不会清除其他实例的对象。

## 自动构建与启用

本机已安装的 `/opt/MVS` 会被 CMake 自动检测并链接；自定义安装可使用
`bash scripts/autoBuild.sh project -D PURE_NAV_MVS_ROOT=/path/to/MVS`。
使用厂商 MVS 安装包安装 SDK，不把厂商二进制复制进仓库。
SDK 缺失时仍可编译全部项目，启用真实 Hik 驱动会明确报错，图像共享内存和 UI
仍可独立测试。普通自动脚本默认构建驱动和 `test_driver_ui`，不需 `--tests`。

```bash
bash scripts/autoBuild.sh project
# config/driver.yaml 改为 modules: [livox, hik]，同时启用雷达和相机
./bin/pure_nav_driver_process --check-config
./bin/pure_nav_driver_process
# 另开终端；默认跟随 config/driver.yaml
./bin/test/test_driver_ui
```

只测相机可使用（已有驱动进程时不要重复打开同一设备）：

```bash
./bin/pure_nav_driver_process --hik config/driver/hik.yaml
# 另开终端
./bin/test/test_driver_ui --modules hik
# 不需要窗口时，5 秒内始终无图像将返回非零退出码
./bin/test/test_driver_ui --modules hik --headless --duration 5
```

`--hik FILE` 是驱动进程的临时模块配置覆盖，与 `--livox`、`--serial` 同属显式选择；
日常使用在 `config/driver.yaml` 选择模块即可。`--check-config` 只校验配置，
不验证硬件、SDK 节点范围或实际取帧。串口目前不提供图像诊断界面。

## 参数与采集约束

- `transport`: `usb` 或 `gige`。默认 USB。`serial_number` 和 `camera_ip` 用于
  筛选枚举结果，再按 `device_index` 选择；多相机优先填写序列号。
  GigE 使用相机现有 IP，与网卡处于可通信网络；配置不设置网卡，也不强制修改相机 IP。
- `pixel_format`: 空字符串保留相机格式；也可填相机支持的 MVS 枚举名称，
  如 `BayerBG8`。使用 `MV_CC_ConvertPixelTypeEx` 转换为紧密排列 RGB8 后发布。
  颜色转换依赖真实相机报告的源格式，不手写 Bayer 插值。
- `frame_rate`（Hz）、`exposure_us`（us）、`gain`（dB）：关闭自动曝光/增益后
  应用手动值；设备不支持或超出 SDK 节点范围时明确失败，避免静默忽略。
  实际帧率受曝光、USB/网卡带宽和像素转换/共享内存复制速度影响。
  `GainAuto` 写入失败时会检查当前值和访问模式：已关闭，或节点缺失/不可用，
  则告警后继续设置手动 Gain；手动 Gain 设置仍必须成功。若自动增益仍开启且
  无法关闭，或节点可写但操作失败，则报错，避免误报手动增益配置成功。
- `white_balance`: -1 保留相机设置；0 关闭、1 连续、2 单次。单色相机建议 -1。
- `trigger_mode`: 默认 false 连续采集。true 时应用 `trigger_source` 和
  `trigger_activation`，等待相机触发输入；当前进程不主动发送软件触发命令。
- `timeout_ms`: 1–1000ms，默认 200ms。取帧超时允许继续等待，避免外部触发间隔
  较长时误退出；UI 会显示 STALE。其他取帧/转换异常停止工作线程，驱动进程检测后非零退出。
  当前不自动重连，相机或驱动重启后同时重启 UI。

## 图像共享内存协议

`HikSharedMemory` 使用带版本头的动态大小 POSIX 共享内存，默认名称 `/pure_nav_hik`，
`max_frame_bytes` 默认 24 MiB（像素区）。2600×2160 RGB8 需要 16,848,000 字节。
创建时预分配空间，空间不足立即报错，避免采集时因 `/dev/shm` 空间不足触发 SIGBUS。
生产者与消费者必须使用相同 max_frame_bytes，权限为 0600，使用同一用户。

它是“最新完整帧”缓冲，不是雷达小消息环：带锁完成整帧复制后提交发布序号，
读者不会看到撕裂的半帧。慢消费者跳过中间帧，跳过数包含首次连接前已有的发布，
不等同于相机、USB 或网络丢帧。每个消费者独立读取，互不耗尽数据。
只读快照包含宽、高、stride、RGB8 像素、SDK 帧号、设备原始 ticks 和主机单调时钟 ns。
设备 ticks 未换算为 ns，也未与雷达做时钟同步。图像未去畸变，不发布 ROS CameraInfo。

```cpp
pure::driver::HikSharedMemory reader(config.shm_name, config.max_frame_bytes, false);
pure::driver::HikFrame frame;
uint64_t skipped = 0;
if (reader.read(frame, &skipped)) {
  // frame.pixels 是本进程完整 RGB8 副本；frame.info.stride == width * 3。
}
```

UI 的 Hik 帧数和 FPS 来自这个独立共享内存消费者，画面最多以 10Hz 刷新，
接收线程持续工作。`RECEIVING` 表示最近 1 秒读到新发布；`STALE` 保留最后一帧。
相机帧号/发布序号持续增长和画面随场景变化一起验证数据流；ATTACHED 不能证明持续采集。
`Pause display` 只冻结画面和曲线，统计继续更新。RGB8 行宽无需 4 字节对齐。

## 自动验证

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R '^(hik_shared_memory|hik_process)$' --output-on-failure
```

共享内存测试验证逐字节图像、元数据、独立消费者、尺寸/越界拒绝、跳帧统计和跨进程发布。
本机有 SDK 时另用测试专用 `LD_PRELOAD` 替身驱动真实进程，覆盖设备枚举、取帧、
RGB 转换、共享内存、UI 消费、超时等待、配置/转换失败和析构清理，不访问真实相机。
替身仅在测试子进程显式启用，正常程序链接真实 MVS。

可选 EGL 离屏检查两种相机布局，并在 `/tmp` 保存测试截图：

```bash
python3 src/test/test_driver/test_hik_process.py \
  bin/pure_nav_driver_process bin/test/test_driver_ui build/lib/libtest_mock_mvs.so \
  config/driver/hik.yaml --visual
```

硬件曝光、实际颜色、镜像方向、相机带宽与长时间稳定性须在真实设备上验证。
