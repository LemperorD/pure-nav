# 快速上手

## 第一步：选择雷达安装位置与坐标链

先修改 `config/navigation.yaml`，再接入设备和启动导航：

```yaml
frames:
  lidar_mount: chassis   # chassis：雷达固定在底盘；gimbal：雷达固定在云台
```

两种选择都使用雷达内置 IMU 做 LIO。选择依据是雷达与哪个机构刚性连接，
不是希望速度指令发到哪个坐标系。修改后重启进程。

| 选择 | 物理坐标链（父 → 子） | 定位后恢复底盘 |
|---|---|---|
| `chassis` | 底盘 → IMU → LiDAR；底盘 → 云台为另一分支 | `T_world_base = T_world_imu · T_imu_base`，安装外参固定 |
| `gimbal` | 底盘 → 云台关节 → IMU → LiDAR | `T_world_base = T_world_imu · T_imu_gimbal · T_gimbal_base(t)`，需要同步关节反馈 |

`T_A_B` 把 B 中坐标变换到 A。world 是 LIO 的地图参考系；IMU、底盘中心、
云台旋转中心通常不重合。LIO 的估计顺序是先得到 world → IMU，再恢复上述
物理链中的底盘；不要把估计顺序误当成机械安装顺序。

**两种模式都保持 LiDAR → IMU 外参为刚性外参。**
`config/slam/pointlio.yaml` 的 `frames.lidar_in_base` 中，历史名称 `base`
指 LIO 跟踪的 IMU 系，不是底盘中心。不要把云台编码器角度写入这个固定外参。
IMU 原始测量也继续在这个跟踪系输入，不要仅修改坐标标签。

遥控建图时，两种安装方式均可直接使用内置 Livox 输入，不依赖底盘关节反馈；
此时运行时状态的 `tracked_frame` 为 `kImu`，显示的位置是 IMU 位置。
这不代表已经得到了底盘中心的位置。云台安装仍须满足雷达与其内置 IMU刚性连接。

自主导航时，设备后端必须提供 `AutonomousModules::tracking_from_base`。
运行时会按选定的安装类型调用它，将 LIO 状态转换为真正的底盘状态，再交给规划控制：

- 底盘安装：返回标定后的固定 `T_imu_base`，相对线速度和角速度为零。
- 云台安装：使用扫描末时刻的关节角、角速度和安装外参求 `T_imu_base(t)`；
  返回其平移导数（在 IMU 系表达）及底盘相对 IMU 的角速度（在 IMU 系表达）。
  若包含 yaw、pitch 两个运动关节，必须同时计入，不能只补 yaw。
- `stamp_ns` 必须与请求时间相等，所有时间使用主机同一单调时钟；真实反馈需同步/插值，
  不能把最新反馈直接重新打戳。`valid_until_ns` 限制这次变换的有效期限。
- 运行时包含旋转引起的杆臂速度项，校验四元数、有限值及时间；无效反馈使定位失效。
  缺少适配器的显式安装配置禁止启动自主模式。
- `register_scan` 仍须提供同帧去畸变后的世界点云与真实雷达位姿；传给它的 state
  已是底盘状态，不可再把底盘位姿直接当作雷达位姿。

不配置 `frames` 的旧后端保留原合同：其定位输出已是底盘状态。
新实机配置应显式选择安装类型。接口结构有变化，外部 C++ 后端需要重新编译。

安装选择不自动切换速度输出到云台系，也不自动启用小陀螺。
当前控制命令仍是底盘系；持续旋转的速度协议和独立旋转控制需另外接入。

## 第二步：连接设备、标定外参

1. 按实际网卡与雷达地址修改 `config/driver/livox_mid360.json`，并配置主机网卡。
2. 检查 `config/driver/livox.yaml` 同时开启点云和 IMU。
3. 检查 `config/slam/pointlio.yaml` 的 LiDAR → IMU 外参、初始姿态及重力。
   初始姿态不会自动重力对齐；首次测试水平静止启动，倾斜安装需配置实际初始姿态。
4. 自主导航再标定底盘/云台安装外参，接入关节反馈和设备后端。

默认进程为 `mapping + remote`，仅建图，不发送底盘命令。
完整设备参数及数据同步说明见 [Point-LIO 实机测试](POINTLIO_LIVE_TEST.md)。

## 第三步：构建并检查

依赖安装见 [构建说明](BUILD.md)。从仓库根目录执行：

```bash
scripts/autoBuild.sh project --tests
bin/pure_nav --check-config
bin/pure_nav_driver_process --check-config
bin/pure_nav_navigation_process --check-config
bin/pure_nav_ui_process --check-config
```

导航日志会输出所选安装类型；非法类型会报错。`--check-config` 检查配置和算法参数，
不会验证现场接线、实际关节时间同步或运行时后端反馈。

## 第四步：遥控建图和验收

```bash
bin/pure_nav
```

浏览器访问 `http://<主机局域网IP>:8080`。默认输出地图为 `maps/site.xyz`，
`Ctrl+C` 停止并保存；无有效地图时不会覆盖文件。

先静止观察地图，再缓慢平移和转动。底盘安装检查固定外参；云台安装先固定底盘、
单独转动云台，检查点云是否稳定。接入自主适配器后再检查：转动云台时恢复出的
底盘中心与朝向应保持稳定；考虑 IMU 杆臂后底盘线速度应接近零。
分别验证反馈延迟、断流以及过期时停止输出有效导航命令。

## 第五步：接入自主模式

先准备先验地图、车体尺寸、地形模块、决策、安装变换回调、配准回调及底盘输出。
内置 Livox 后端仅提供遥控建图输入，不能单靠把 `motion` 改成 `autonomous`
就获得实机自主导航。设备后端接入见
[应用运行时](../../../src/navigation/nav_common/runtime/README.md)。
