# 底盘控制算法

`pid_controller` 沿前视点方向调节速度大小，在普通模式跟踪路径左法线或末端航向。
`mpc_controller` 用离散全向底盘模型和 acados 预测世界系轨迹，执行优化的首个输入。
两者通过 `nav_common/controller.hpp` 创建 `core::IControl` 产品。

普通模式的车头沿路径左法线，平移沿路径推进。小陀螺模式使用独立的自转角速度。
运行时将平移速度旋转到底盘系，并检查地形、车体包络、速度和命令有效期。

[控制建模](../../../assets/docs/navigation/MOTION_CONTROL.md) ·
[控制工厂](../nav_common/controller/README.md) ·
[acados MPC](mpc_controller/README.md)
