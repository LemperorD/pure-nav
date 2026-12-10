# IMU 六面标定（纯 C++）

参考 `/home/ld/drone_auto_inspection/src/utils/imu_calib` 的采集及拟合流程移植。
**不使用 ROS / ROS 2**，依赖 C++17、Eigen3、yaml-cpp，适用于 Linux。
包含可直接接收驱动样本的 `imu_calibration_core` 库和读取 CSV/标准输入的
`imu_calibration_cli`。参数与原版算法一致，YAML 保留相同的修正系数、噪声和质量字段；
来源信息用 `source` 替代原来的话题字段。

## 编译和运行

从 pure-nav 根目录独立编译，不需要硬件 SDK：

```bash
cd /home/ld/pure-nav
cmake -S src/utils/calibration/imu_calibration -B build/imu_calibration -DCMAKE_BUILD_TYPE=Release
cmake --build build/imu_calibration -j2
ctest --test-dir build/imu_calibration --output-on-failure

./build/imu_calibration/imu_calibration_cli \
  --input samples.csv \
  --config src/utils/calibration/imu_calibration/config/imu_calib.yaml \
  --frame-id imu \
  --output calib_session/imu.yaml
```

也已接入项目顶层 CMake，默认启用 `PURE_NAV_BUILD_IMU_CALIBRATION`；使用项目现有构建目录时，
构建 `imu_calibration_cli` 目标即可，可执行文件按项目设置输出到 `bin/tools/`。
`-DPURE_NAV_BUILD_IMU_CALIBRATION=OFF` 可关闭整个模块，
`-DPURE_NAV_BUILD_TESTS=OFF` 可关闭测试。

参数文件可省略，使用结构体默认值。输出路径可省略，在当前目录生成带微秒时间戳的文件；
显式指定同名路径会原子替换原文件。父目录自动创建，输出路径支持 `~/`。
程序六面完成后自动保存并退出；退出码 `0` 为成功，`1` 为参数/格式/求解错误，
`2` 为输入结束但六面未完成。未完成不会写入或修改结果。
保存失败会每 5 秒重试，修复权限或磁盘空间后无需重新采样；Ctrl+C 可终止程序。

## 数据格式与操作

```csv
timestamp,ax,ay,az,gx,gy,gz
1.000,0.02,-0.01,9.80,0.001,0.002,-0.001
1.005,0.01,0.00,9.81,0.001,0.002,-0.001
```

恰好 7 列，表头可省略，支持空行及以 `#` 开头的注释。`timestamp` 为采集时间（秒），
必须为正且严格递增；加速度是**包含重力的比力，m/s²**，角速度为 **rad/s**。
`--frame-id` 标识整个输入流的坐标系，文件中的所有行必须来自同一个 IMU 坐标系。
不能直接输入 g 单位、去重力加速度或将不同 IMU 的数据拼接。

省略 `--input` 或指定 `--input -` 会逐行读取标准输入，可以接入实时驱动数据管道：

```bash
./build/imu_calibration/imu_calibration_cli --input - --output calib_session/imu.yaml
```

上游应输出上述 CSV，每行及时 flush，状态提示写入 stderr。
CLI 不主动打开传感器；已有 pure-nav 驱动可直接调用下文的 C++ 接口。
CSV 格式错误会立即报错并退出；NaN、Inf、非正/重复/倒退时间戳会丢弃并重置当前面，
已完成面保留。时间回绕后应重启标定。

1. 充分预热并保持温度稳定，任意顺序让 +X、-X、+Y、-Y、+Z、-Z 轴向上。
   面名对应加速度读数方向，以 IMU 坐标系为准。
2. 每面连续静止默认 1.5 秒后开始采样，再保持至少 5 秒且满足 200 点。
   收到“已校准 … 面”提示后才换面，重复面不会重复计数。
3. 移动、波动或超过 0.2 秒的采样间隔会重置当前面；低频数据需调整配置。
4. 六面完成后自动拟合、检查质量并保存。出现“YAML 已保存”才表示成功。

## 在 pure-nav 中直接调用

链接 CMake 目标 `pure_nav::imu_calibration`（或 `imu_calibration_core`）：

```cmake
target_link_libraries(your_target PRIVATE pure_nav::imu_calibration)
```

下面的调用可放在 `LivoxDriver::setImuCallback` 回调中；`sample` 为
`pure::driver::ImuSample`，使用已转换成国际单位的 `acc_*` 和 `gyro_*`，而非 `raw_acc_*`。

```cpp
#include "imu_calibration/calibrator.hpp"

imu_calibration::Calibrator calibrator;

// 在同一 IMU 消费线程上逐样本执行：
auto event = calibrator.add(
    static_cast<double>(sample.timestamp_ns) * 1e-9,
    {sample.acc_x, sample.acc_y, sample.acc_z},
    {sample.gyro_x, sample.gyro_y, sample.gyro_z}, "livox_imu");
if (event) {
    // 将 event->message 交给项目日志。
}
if (calibrator.completed_count() == 6) {
    auto result = calibrator.solve();  // 质量检查失败抛出异常。
    std::filesystem::create_directories("calib_session");
    imu_calibration::write_result("calib_session/imu.yaml", result);
    // 保存成功后停止调用；保存失败可缓存 result 并在消费线程之外重试。
}
```

对于 `pure::core::ImuSample`，对应传入
`sample.header.stamp_ns * 1e-9`、`sample.acceleration`、`sample.angular_velocity`
和坐标系名称。核心 API 不是线程安全的，多线程访问需要外部同步；求解和磁盘写入应避免阻塞
驱动收包线程。核心 `write_result()` 要求父目录已存在，来源/创建时间由调用方按需补充，
CLI 会自动补充这些信息。

## 算法及输出

六面均值拟合三轴对角重力椭球，容忍轻微摆放倾斜，不估计轴间非正交和安装外参：

```text
accel_corrected = (accel_raw - accelerometer.bias) * accelerometer.scale
gyro_corrected  = (gyro_raw  - gyroscope.bias)     * gyroscope.scale
```

`*` 表示逐轴相乘，数组顺序 `[x, y, z]`，`scale` 是乘法修正系数。
静止六面只能估计陀螺仪零偏，无法辨识其比例系数，输出 `[1,1,1]`，
并标记 `gyroscope.scale_calibrated: false`。

两类传感器均输出 `bias`、`scale`、`scale_calibrated`、`noise_std`、
`noise_covariance`（3×3）、`noise_density`、`unit`。噪声使用修正后各面独立去均值的样本，
按自由度合并，不混入方向变化。`noise_density = noise_std * sqrt(mean_dt)`，采用双边 PSD
约定；单边 PSD 需要乘 `sqrt(2)`。这是当前采样率/带宽下的白噪声近似，不是 Allan
方差或零偏随机游走。采样间隔变异系数超过 10% 时标记 `noise_density_reliable: false`。

输出还包含参数快照、坐标系、各面样本数及均值、有效采样率、重力模长 RMS。
临时文件与结果位于同一目录，写入并 fsync 后原子 rename，失败清理临时文件。
驱动如已应用出厂标定，本工具得到的是输入测量值的剩余修正，应避免重复补偿。

## 验证范围

C++ 测试覆盖倾斜六面的已知零偏/比例系数/噪声恢复、采样率与抖动标志、运动重采、
重复面、断流、异常数值、时间戳高水位、坐标系变化、参数及比例系数质量检查。
命令行集成测试覆盖 CSV → 六面采样 → YAML、保存失败重试、格式错误、采集不全及保留已有结果。
不需要 ROS、Python 或真实 IMU 硬件；实机精度仍需用实际传感器数据验证。
