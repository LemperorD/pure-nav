# 自瞄系统：从像素到云台闭环

阅读接口时先对照[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)：其中逐项定义驱动、同步、定位、感知、规划、控制、自瞄、仿真和 UI 的输入输出、维度、单位、参考系及时间有效性。

视觉自瞄需要从离散图像推断目标的三维状态，再把预测视线转换成云台动作。先把“看见”“估计”“预测”“跟随”和“拦截”分清，才能建立正确的模型。

## 1. 一次图像经历什么

<div class="flow"><span>图像检测<br><small>框 / 类别 / 关键点</small></span><b>→</b><span>几何估计<br><small>PnP / 坐标变换</small></span><b>→</b><span>目标跟踪<br><small>关联 / 状态 / 协方差</small></span><b>→</b><span>预测与云台<br><small>未来视线 / 反馈控制</small></span></div>

检测网络不直接知道目标在地图中的坐标。PnP 需要已知目标几何、相机内参与关键点对应关系。跟踪需要多时刻量测，区分目标运动、观察者运动与装甲板换面。云台控制则需要当前位置和角速度反馈。

## 2. 三类状态和两类模型

**目标状态**如位置、速度、车心、旋转相位；**观察者状态**如底盘位姿、云台角度、相机外参；**执行器状态**如云台实际角度、角速度与速度环响应。它们的时间与参考系都要明确。

目标模型预测“目标会去哪里”；执行器模型预测“给定指令后云台会怎样动”。不能让控制器另建一个与预测器不一致的整车模型，再把两个预测结果叠加。

<div class="equation">观测：像素 z = projection(观察者变换 × 目标几何) + 噪声<br>目标预测：x_target(t+τ) = f_target(x_target(t), τ)<br>云台控制：x_gimbal,ₖ₊₁ = f_gimbal(x_gimbal,ₖ, uₖ)</div>

## 3. 跟随与拦截的目标不同

几何跟随令云台视线指向目标在控制时刻的预测位置。弹道拦截还需要计算弹丸与目标在同一未来时刻相遇，包含发射延迟、飞行时间、重力、速度和阻力等假设。

当前仓库除 `gimbal`、`gimbal_pid`、`gimbal_mpc` 的几何与反馈跟随外，
新增 `gimbal_ballistic` 位置模式：它求解无阻力弹道拦截并给出
`fire_authorized` 建议位，但不控制扳机、不保证命中，PID/MPC 速度环
也没有启用弹道。详见[弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md)。

## 4. 当前算法各自扮演什么角色

| 环节 | 当前选择 | 特点与适用边界 |
|---|---|---|
| 检测 | color_detector | 颜色连通域原型，不具备完整四点整车观测合同 |
| 检测 | onnxruntime / openvino / cuda | 推理运行后端；模型结构与关键点契约比后端名字更决定几何信息 |
| 目标估计 | constant_velocity | 易理解的恒速原型，尺寸反投影；旋转换面描述弱，可选雷达动态航迹辅助短时视觉丢失保持 |
| 目标估计 | vehicle_ekf | 四角点 PnP + 11 维整车模型，可表达双半径和高度差 |
| 专用目标 | outpost / rune_small / rune_large | 分别使用三板固定中心或圆周相位模型 |
| 云台 | gimbal / gimbal_pid / gimbal_mpc / gimbal_ballistic | 位置参考 / 反馈速度控制 / 有限时域速度控制 / 弹道拦截与发射许可 |

符检测使用独立五点模型；整车装甲板类别与符激活类别不是同一任务域。工作模式由设备显式选择，不能凭分类编号猜大小符模式。

## 5. 数据有效性也是模型的一部分

有效空检测表示“这一帧推理成功但没看到目标”，推理失败表示“没有可靠的新观测”。跟踪器可在有限窗口预测，超期应丢失；未来预测点不能续期原始观测。解算应拒绝参考系错配、反馈过期、目标身份变化或预测覆盖不足。视觉丢失时可选雷达动态航迹提供短时速度辅助，但状态会标记 `lidar_assisted`，不能刷新视觉观测年龄，也不能用来授权发射。

下一章：[视觉几何与相机建模](VISION_GEOMETRY.md)，之后是[目标状态估计](TARGET_ESTIMATION.md)和[云台控制](AIM_CONTROL.md)。


## 在自瞄章节内继续学习

自瞄相关模型、算法、云台接入和研究记录都归在左侧“自瞄”目录下。按检测、几何、状态估计和控制逐层学习，避免把推理后端、目标模型与执行器模型混为一种算法。

| 模块 | 概念入口 | 独立算法与实践 |
|---|---|---|
| 图像检测 | [视觉量测与相机模型](VISION_GEOMETRY.md) | [颜色检测](../autoaim-algorithms/COLOR_DETECTOR.md)、[装甲板网络](../autoaim-algorithms/ARMOR_NETWORK.md) |
| 几何估计 | [像素到三维](VISION_GEOMETRY.md) | [PnP / IPPE](../autoaim-algorithms/PNP_IPPE.md) |
| 目标跟踪与预测 | [目标状态估计](TARGET_ESTIMATION.md) | [恒速卡尔曼](../autoaim-algorithms/CONSTANT_VELOCITY.md)、[整车 EKF](../autoaim-algorithms/VEHICLE_EKF.md)、[前哨站 EKF](../autoaim-algorithms/OUTPOST_EKF.md)、[小符](../autoaim-algorithms/RUNE_SMALL.md)、[大符](../autoaim-algorithms/RUNE_LARGE.md) |
| 云台控制 | [控制与拦截模型](AIM_CONTROL.md) | [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)、[PID](../autoaim-algorithms/GIMBAL_PID.md)、[MPC](../autoaim-algorithms/GIMBAL_MPC.md) |
| 设备接入 | [实车硬件确认](../getting-started/HARDWARE_QUICK_START.md) | [云台接入与调试](../guides/GIMBAL_CONTROL.md)、[自瞄接口参考](../reference/AUTO_AIM_API.md) |

每篇算法保留独立的模型、参数、失败条件和论文入口。研究记录用于理解方案与实验边界，不能代替当前配置和设备验收。
