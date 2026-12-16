# 自瞄弹道拦截与发射许可接入

2026-12-17。本轮在 `feat/autoaim-ballistics` 分支进行，分支基于完成导航
动态障碍和文档整理后的 `856dc4c`。目标是把自瞄从“把云台指向目标”推进到
“在考虑发射延迟、弹丸飞行时间和重力的情况下给出拦截方向，并在满足条件时
给出建议发射位”，同时保持现有 `gimbal`/`gimbal_pid`/`gimbal_mpc` 的行为
不变。这里的“发射许可”是 `AimSolution.fire_authorized` 建议位，不是扳机
协议，也不保证命中。

## 1. 为什么先做弹道，而不是继续调云台增益

原有几何解算把目标当前预测位置当作瞄准点，只回答视线方向。实际射击中，
弹丸从发射到命中需要时间，目标在这段时间里会移动，弹丸还会被重力拉低。
如果云台已经能稳定跟随目标，继续调 PID/MPC 增益并不能消除这些系统误差；
必须把“发射后多久到达、到达时目标在哪里”放进解算。

这也符合本仓库已有的职责划分：

- 跟踪器 `ITracker` 负责目标身份、运动模型和预测序列；
- 解算器 `IAimSolver` 负责观察者变换、云台方向、控制模式与期限；
- 设备后端负责相机、云台速度/位置执行和实际发射；
- `AimSolution` 只表达算法建议，不把“算法有效”当作“设备已经执行”。

因此本轮把弹道求解和发射许可放在新的位置模式云台产品 `gimbal_ballistic`
中：它复用现有目标预测和观察者坐标变换，不改动 PID/MPC 的速度环，也不
新增设备协议。

## 2. 拦截模型与数值解

设发射点为云台转轴偏移加枪口附加偏移，发射时刻为当前时刻加
`launch_latency_s`。目标在 base 系中的位置为

<div class="equation">p_B(t)=R_BW(p_W(t)−t_WB)−(gimbal_offset_m+muzzle_offset_m)</div>

重力在 base 系中为 g_B=R_BW(0,0,−g)。无阻力、恒定重力下，飞行时间 T 满足

<div class="equation">p_proj(T)=½g_B T²+v₀ T d，‖d‖=1<br>F(T)=‖p_B(t_l+T)−½g_B T²‖²−(v₀T)²=0</div>

求解器在 `[0, min(max_flight_time_s, 预测覆盖−发射延迟)]` 上以 2 ms 步长扫描
`F(T)`，取从正到负的首个变号区间，再二分求根，即选择低弧解。根处回代：

<div class="equation">w=(p_B(t_l+T)−½g_B T²)/T，d=w/‖w‖<br>yaw=atan2(d_y,d_x)，pitch=atan2(d_z,√(d_x²+d_y²))</div>

`flight_time_s` 是发射后的飞行时间，不包含 `launch_latency_s`。如果目标样本
不覆盖 `t_l+T`、弹丸射程不够、枪口与目标几乎重合、水平距离退化或样本时间
不递增，弹道求解返回无效；产品回退到几何视线角度继续跟随，但撤销发射许可。

该模型没有空气阻力、弹道系数、目标预测外加速度、移动底盘在飞行时间内的
运动、枪口随云台旋转的随动偏移或初速随温度/电压变化。它们是实车标定与后续
扩展项，不能因为求解器有效就当作已经命中。

## 3. 发射许可

`fire_authorized` 只在以下条件都为真时置位：

- 目标状态为 `kTracking` 或 `kPredicting`，目标观测年龄不超过
  `max_target_age_s`；
- 云台反馈有效、处于 `kBase` 且反馈年龄不超过 `max_feedback_age_s`；
- 目标预测覆盖发射延迟加整个飞行时间，且命中时刻不越过 `valid_until_ns`；
- 将云台反馈按反馈年龄外推到当前时刻后，与弹道 yaw/pitch 的误差不超过
  `fire_tolerance_rad`。

<div class="equation">|wrap(yaw_ref−yaw_fb(t_now))|≤tol，|pitch_ref−pitch_fb(t_now)|≤tol</div>

该判断只给出“此刻可以放手”的建议位，设备端仍必须检查 `status`、
`valid_until_ns`、`control_mode`、扳机状态、射频/弹药和设备自身的机械边界。
本仓库没有发射通道协议、连发调度、弹膛状态或命中反馈，因此不能把
`fire_authorized=true` 报告为“开火成功”或“命中成功”。

## 4. 接口与配置

- `AimSolution` 新增 `flight_time_s` 与 `fire_authorized`，旧产品默认分别为
  `0` 和 `false`。
- 新算法 `gimbal_ballistic` 复用 `GimbalSolver` 产品；`predictionRequest`
  请求覆盖发射延迟加最大飞行时间的 10 ms 预测网格（最多 201 点、2 s）。
- 新配置在 `solver/backends/gimbal_ballistic/config.yaml`，参数包含初速、重力、
  发射延迟、枪口附加偏移、最大飞行时间、发射容差、目标/反馈最大年龄。
- 工厂校验：初速和重力为正，发射延迟加最大飞行时间不超过 2 s，飞行时间与
  延迟不越界，发射容差、目标年龄和反馈年龄有上限；`gimbal`、`gimbal_pid`、
  `gimbal_mpc` 不允许携带 `ballistics` 块，避免误以为它们已启用弹道。
- Web 参数页加入 `gimbal_ballistic` 配置映射、字段标签与单位；自瞄快照新增
  `flight_time_s` 与 `fire_authorized`；自瞄页面显示发射许可和飞行时间。
- 新增算法文档：[弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md)；同时更新
  总览、云台控制、模块合同、硬件快速上手与算法索引。

## 5. 验证

默认构建与测试：

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

`autoaim_gimbal_control` 新增：

- 静止与移动目标独立抛体回代，拦截位置误差小于 1e-6 m；
- 位置模式输出、飞行时间、移动目标横向提前量；
- 目标观测过期、反馈过期、对准误差超限、预测覆盖不足和丢失状态下的
  `fire_authorized=false` 或无效解；
- 配置拒绝非正初速、过大最大飞行时间、延迟加飞行超过 2 s 和过大发射容差。

`ui_snapshot` 检查新字段的 JSON 输出；`ui_parameters` 检查
`gimbal_ballistic` 的表单、单位、零初速拒绝和保存；2026-12-17 在本机 Release
构建上完整 CTest 为 `80/80` 通过。这些测试验证数学和接口合同，不验证实弹
命中率、云台速度环、真实发射延迟或枪口外参精度。

## 6. 复现与实车调参顺序

```bash
git switch feat/autoaim-ballistics
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R 'autoaim|ui_snapshot|ui_parameters' --output-on-failure
```

1. 固定距离、固定高度、静止目标：标定 `muzzle_offset_m` 与 `initial_speed_mps`；
2. 改变距离和俯仰角：检查 base 系重力方向、零位和 pitch 符号；
3. 测量从解算到实际发射的延迟，填入 `launch_latency_s`；
4. 用移动靶检查横向提前量，再调 `fire_tolerance_rad`；
5. 最后才接速度环/位置环并记录跟随误差、发射成功率和命中率。

## 7. 下一步

- 把弹道求解接入 PID/MPC 速度模式，使每个参考时刻对应各自发射时刻的拦截解，
  并重新验收时域、预测覆盖和控制延迟；
- 加入枪口随云台姿态旋转的随动模型和更准确的外参标定；
- 建立发射/弹药状态接口和命中反馈，把“建议位”变成可审计的发射状态机；
- 对不同的初速、温度、电池电压和弹丸批次记录标定与不确定度；
- 在没有实弹条件时，至少补充弹道仿真和发射延迟注入测试，避免只靠静态数学
  测试宣称实战可用。
