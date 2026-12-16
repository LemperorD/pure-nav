# 自瞄云台 PID 与 MPC 控制

`gimbal` 为原有几何角度解算；`gimbal_pid` 和 `gimbal_mpc` 在同一 `IAimSolver`
接口下提供真正使用角度、角速度反馈的双轴闭环，输出设备速度环指令；
`gimbal_ballistic` 输出无阻力弹道拦截位置角度和 `fire_authorized` 建议位。
算法内核在 `src/auto_aim/gimbal/`，工厂、配置与 core 转换在
`src/auto_aim/autoaim_common/solver/`。

## 选择与接入

在 `config/autoaim.yaml` 中设置：

```yaml
algorithms:
  detector: onnxruntime
  predictor: vehicle_ekf
  gimbal: gimbal_pid  # 或 gimbal_mpc / gimbal / gimbal_ballistic
```

参数分别由 `solver/backends/gimbal_pid/config.yaml`、
`solver/backends/gimbal_mpc/config.yaml` 与
`solver/backends/gimbal_ballistic/config.yaml` 管理，不在进程配置传参数文件路径。
Web 参数界面可选择算法并编辑其内部参数；原生配置校验和运行时使用同一工厂。

`AimSolution` 的执行合同：

| 字段 | 几何 gimbal / 弹道 gimbal_ballistic | PID / MPC |
|---|---|---|
| `control_mode` | `kPosition` | `kVelocity` |
| `yaw_rad/pitch_rad` | 执行目标角度 / 弹道拦截方向 | 当前瞄准参考角，供诊断 |
| `yaw_rate_rps/pitch_rate_rps` | 0 | 实际角速度指令，rad/s |
| `flight_time_s` | 弹道预计飞行时间；几何解算为 0 | 0 |
| `fire_authorized` | 弹道模型、反馈和期限满足时的建议位 | 恒为 false |
| `status/valid_until_ns` | 有效性和期限 | 有效性和期限，无效输出为零速 |

设备后端 `publish()` 按模式执行，失效或超期停止速度输出。此处实现角度外环及
速度指令规划，电机速度/电流内环仍由设备执行。结构发生扩展，后端动态库须重新编译。

## 预测序列接口

预测器 `track(input, detections)` 更新并返回图像时刻的 `TargetState` 估计快照。
控制器通过 `predictionRequest(now_ns)` 指定网格，预测器的只读
`predict(request)` 返回 `TargetPrediction`：

| 数据 | 作用 |
|---|---|
| `TargetPredictionRequest.start_ns/step_ns/count` | 当前控制时刻、采样间隔、含当前点的样本数 |
| `TargetPrediction.header` | 原始估计的时间、参考系和来源，预测不会刷新估计年龄 |
| `track_id/tracking/confidence/valid_until_ns` | 整个序列共用的身份、跟踪状态和期限 |
| `points[k].stamp_ns/pose/velocity` | 绝对时间戳、该时刻靶位/姿态及瞬时速度 |

进程在检测和滤波完成后确定 `now_ns`，再生成预测，确保首点是本次控制时刻。
PID 和几何解算只请求并读取 `points.front()`；`gimbal_ballistic` 请求覆盖
发射延迟加最大飞行时间的 10 ms 网格，并把样本截断到预测有效期；MPC 请求
`horizon+1` 个点，其中首点为当前状态，后续 `horizon` 点作为优化参考。
读取不会修改共享序列。
MPC 只做位置/速度到角度/角速度的坐标变换，不再用当前速度生成目标未来运动。

各预测器负责各自的模型：恒速卡尔曼做线性传播；整车 EKF 传播车心、旋转相位与
所选面；前哨站按固定中心、三板相位传播；小符用线性相位，大符用拟合的积分正弦
相位及其瞬时速度。一次预测固定同一面/扇叶，避免序列内切换目标。
预测操作不会推进真实滤波时刻、修改关联或重复更新协方差。

网格限制为最多 201 点、总跨度不超过 2 s；整数 ns 时间戳防止步长累积漂移。
失效、获取中或过期快照返回空序列；超出有效期的尾部截断。
MPC 要求首点对齐当前时刻，所需后续点完整、有限、等步长且不超过有效期；
缺点、错时间或预测失败返回无效零速，不补点、不额外外推。

## 参考与时间

目标经 `base_pose` 逆变换后扣除 `gimbal_offset_m`，由相对位置求 yaw/pitch，
并用相对位置、目标速度的几何导数生成角速度前馈。yaw 选最短旋转方向；pitch
使用非周期误差。MPC 的 yaw 参考按相邻预测点连续展开，避免穿越 ±π 时跳变。

要求目标、观察者均未超过 `max_feedback_age_s`，目标未过有效期，且目标参考系
与观察者参考系一致。反馈须为有效 `kBase` 消息，时间戳与观察者曝光时刻相同；
未来时间、非有限数据、非单位姿态和退化目标方向使输出失效。

目标的当前/未来状态统一由预测器提供，反馈角度用反馈角速度对齐控制时刻。
短时窗内仍将底盘位姿视为固定；没有底盘未来运动补偿。
控制有效期同时受目标期限、配置有效时长和原始估计/反馈剩余新鲜度限制。

`init()`、输入失效、目标 ID、目标/观察者/反馈会话、参考系切换或超过
`reset_interval_s` 的调用间隔，都会清除积分及热启动。重复或倒退的控制时间返回无效解。
PID 用实际调用间隔积分，首次或重置后用 `1/frequency_hz`。

## PID

yaw 和 pitch 各自配置 `kp/ki/kd/integral_limit_rps`：

```text
u = reference_rate + kp * angle_error + integral
    + kd * (reference_rate - feedback_rate)
integral += ki * angle_error * dt
```

积分项限幅，输出饱和时仅允许积分朝解除饱和的方向变化。微分项来自速度反馈，
避免直接差分角度误差造成目标阶跃冲击。指令按各轴 `max_*_rate_rps` 限幅。
默认增益为初始整定值，需要按设备速度环响应和实际反馈噪声调整。

## MPC

每轴的状态为相对当前反馈角的角度 `q` 与实际角速度 `v`，输入 `u` 为设备速度环指令：

```text
q' = v
v' = (u - v) / response_time_s
```

采用零阶保持精确离散化。默认 `step_s=0.01`、`horizon=20`，覆盖 0.2 s，
`response_time_s=0.04` 是需要实机辨识的速度环时间常数。

```text
J = sum_k terminal_factor[k] * (
      angle_weight * (q[k+1] - qref[k+1])²
    + rate_weight * (v[k+1] - vref[k+1])²)
    + effort_weight * u[k]² + slew_weight * (u[k] - u[k-1])²
subject to abs(u[k]) <= max_rate_rps
```

仅最后一步使用 `terminal_weight` 倍数，`u[-1]` 为上次首步指令。
正 `effort_weight` 保证严格凸；预计算代价矩阵，带盒约束的坐标下降求解 QP，
移位上次控制序列热启动。以对角缩放投影梯度的无穷范数判定收敛，
`iterations` 内未达到 `tolerance` 或数值异常时返回无效零速并清除历史。

`step_s` 必须匹配 `1/frequency_hz`。目前进程仍按输入帧调用解算器，
频率字段不创建独立控制线程；应让设备/相机输入节奏接近配置频率，避免模型时间尺度失配。
速度指令有硬幅值约束；`slew_weight` 是软平滑项，不保证硬加速度限幅。
MPC 未加入机械行程、轴间动力学耦合、弹道补偿及发射控制；这些由独立位置模式
产品 `gimbal_ballistic` 提供弹道方向与建议发射位，仍不操作扳机。

## 验证

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R autoaim --output-on-failure
```

`autoaim_gimbal_control` 包含独立速度环对象上的双轴闭环、移动目标跟踪、
yaw 环绕、限速、抗饱和、反馈阻尼、MPC 两步网格最优解对照与不收敛检查，
以及输入拒绝、配置拒绝和目标/会话/长间隔重置。
新增测试用当前状态完全相同、未来左右相反的序列，验证 MPC 指令随未来变化而
PID 只使用首点；覆盖缺点、错时间、未来坏值及过期尾部。
整车/前哨/大小符测试核对非线性预测点和速度，并检查预测不污染后续真实滤波更新。
软件测试不代替实机增益整定、速度环辨识、机械限位或真实跟随精度验收。
