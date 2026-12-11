# 全向底盘 MPC

世界系状态为 `q = [x, y, yaw]`，输入为 `u = [vx, vy, ω]`，离散模型为
`q[k+1] = q[k] + dt * u[k]`。增广状态保存上个输入，使跟踪误差、参考速度偏差和
输入变化量都能写成阶段二次成本。平移约束用速度圆内接正 32 边形表示，
角速度遵守上下限。小陀螺模式把固定角速度放入模型的仿射项。

`Solver` 复用 acados 多阶段 QP 工作区，通过部分凝聚 HPIPM 求解。
`Solution` 包含第一步速度、预测位姿和 KKT 残差。产品接入层在执行前验证预测
与短时扫掠足迹，并将世界系速度变换为底盘系速度。配置位于
[mpc/config.yaml](../../nav_common/controller/backends/mpc/config.yaml)。

[目标函数与模型细节](../../../../assets/docs/control-algorithms/BASE_MPC.md)
