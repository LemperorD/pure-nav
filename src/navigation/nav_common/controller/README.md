# 控制产品

公共入口为 `nav_common/controller.hpp` 中的
`pure::controller::makeFactoryFor("omni_pid")`，自动读取 `backends/omni_pid/config.yaml`。
与 SLAM 相同，工厂保存已校验的配置快照，每次创建独立、未初始化的产品。
链接 `pure_nav_controller`，通过 `createTypedProduct()` 获取产品，调用 `init()`，
然后经 `core::IControl::control()` 输入快照。`getCtrlAlg()` 返回 `kPid`。

`algorithm: omni_pid` 使用原有 PID 核心进行全向平移和航向跟踪。
PID 使用每次输入的 `dt_s`（0 < dt_s <= 1），保留积分及微分历史；`init()`、
任务切换或拒绝输入时重置 PID。控制器应由独立控制线程按 `getFreq()` 调度，
不要依赖规划更新唤醒。

检查定位、轨迹、地形期限、坐标系、地形版本及路径足迹，并复核短时预测运动。
共用规划器的保守二维地形约束。车体系输出受机器人速度及角速度上限约束，
有效期限不超过定位、轨迹、地形和配置的命令期限。无效输入、重复/倒退时间或
预测碰撞返回无效零速。尚未 `init()` 时抛异常。

通过 `ControlInput::motion` 选择路径左法线（默认）或小陀螺。两种模式共用位置
轨迹，切换后限制角速度变化，并使用当前实测 yaw 变换平移指令。Arrived 停止
平移；活动任务处于小陀螺模式时继续自转。模式设置和设备接入见
[底盘控制](../../../../assets/docs/navigation/MOTION_CONTROL.md)。

默认 `Trajectory::translation = kTrackTrajectory`。仅显式选择
`TranslationMode::kTimedVelocity` 的局部轨迹（NeuPAN、MPPI）将各段
`linear_velocity` 作为参考系平移指令。PID 跳过平移位置环，MPC 普通模式只取航向解。
自转时直接合成受限角速度。两者均按实测 yaw 转换，检查实际指令的扫掠区域，
并把命令有效期截到当前段末。缺失实际任务终点、速度越限、时序错误或无可用区间时停车。
详见 [NeuPAN 速度接口](../../../../assets/docs/navigation/NEUPAN.md)。

默认配置列出频率、命令期限、地形年龄、前视距离、终点位置容差及平移/旋转
PID 参数。未知键、重复键、非法算法或数值在创建工厂时即报错。

独立构建和联合工厂合同测试参见 `../planner/README.md`。

进程不配置调参文件路径；`makeFactory(path)` 保留供模块单独调试和测试。

## MPC

`makeFactoryFor("mpc")` / `algorithms.controller: mpc` 返回 `kMpc` 产品。
实现位于 `navigation/controller/mpc_controller`。acados 的多阶段 QP 接口生成
并求解世界系 `x/y/yaw` 的离散全向运动模型。输入为 `vx/vy/wz`，优化参考位置、
航向、速度偏差和输入变化，包含末端权重。输入增广约束、速度多边形和角速度界限
由 HPIPM 联合求解。小陀螺模式把角速度作为固定输入。成功时执行首个命令，
求解失败或输入不合法时清除上一命令并返回无效零速。

默认预测 20 步 × 0.05 s，控制线程 50 Hz。所有权重及数值范围在工厂校验。
保持 PID 的输入合同和期限检查，并检查完整预测轨迹及命令期限内的扫掠足迹；
碰撞、失定位、旧地形、乱序时间等返回无效零速。模型覆盖平面速度运动学，
电机、轮胎和动力学参数由设备执行层处理。
