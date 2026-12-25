# 自瞄系统：从像素到云台闭环

> **一句话看懂自瞄在干什么：** 相机拍到的是一张扁平的二维照片，而云台要打的是三维空间里正在高速移动甚至旋转的敌人。自瞄要连续做四件事：**认出目标像素（检测） → 算出真实三维位置（几何） → 摸清怎么动并预测未来（估计） → 算好提前量和云台动作（控制与弹道）**。

阅读具体接口字段、维度、单位与过期条件时，可对照[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。

## 1. 一帧图像在自瞄里经历什么？

<div class="flow" aria-label="自瞄数据流"><span>图像检测<br><small>框 / 类别 / 关键点</small></span><b>→</b><span>几何估计<br><small>PnP / 坐标变换</small></span><b>→</b><span>目标跟踪<br><small>关联 / 状态 / 协方差</small></span><b>→</b><span>预测与云台<br><small>未来视线 / 弹道 / 反馈控制</small></span></div>

每一环都各司其职，不能混为一谈：
- **检测网络**只负责在二维画面里标出目标框和角点像素，它并不知道目标离你几米远；
- **PnP 几何估计**结合相机内参、装甲板真实物理尺寸和曝光时刻的车体/云台姿态，把二维像素还原成三维世界坐标；
- **目标跟踪与预测**融合多帧观测，分清“敌人自己在动”“我们车自己在转”和“敌方小陀螺换面”，并预测未来 0.1~0.5 秒的位置；
- **云台控制与弹道**根据预测序列和云台当前角度/角速度反馈，输出位置或角速度指令。

## 2. 必须分清“三类状态”和“两类模型”

自瞄调参最容易乱套的原因，是把“目标的运动”和“云台自身的响应”揉成了一团。建模时请严格拆成三类状态：

- **目标状态 \(\mathbf x_{\mathrm{target}}\)**：敌人在世界系里的车心位置、速度、旋转相位与半径；
- **观察者状态**：我方底盘位姿、曝光时刻云台转角、相机安装外参（决定“相机此刻歪在哪看世界”）；
- **执行器状态 \(\mathbf x_{\mathrm{gimbal}}\)**：云台电机当前实际角度、实际角速度与速度环响应滞后。

两类模型各自独立、互不越界：

$$
\begin{aligned}
\text{观测：}\quad \mathbf z &= \pi(\mathbf T_{\mathrm{obs}} \cdot \mathbf P_{\mathrm{target}}) + \mathbf v,\\
\text{目标预测：}\quad \mathbf x_{\mathrm{target}}(t+\tau) &= f_{\mathrm{target}}(\mathbf x_{\mathrm{target}}(t),\tau),\\
\text{云台控制：}\quad \mathbf x_{\mathrm{gimbal},k+1} &= f_{\mathrm{gimbal}}(\mathbf x_{\mathrm{gimbal},k},\mathbf u_k).
\end{aligned}
$$

**目标模型**回答“敌人接下来会去哪”，**执行器模型**回答“给电机发这个速度后云台能跟多快”。绝不要在控制器里另编一套与预测器矛盾的目标运动假设，更不能把两个预测提前量重复叠加。

## 3. “视觉跟随”和“弹道拦截”不是一回事

- **几何跟随**（`gimbal`、`gimbal_pid`、`gimbal_mpc`）：目标是让枪口视线精准指着目标在**当前控制时刻**的预测位置；
- **弹道拦截**（`gimbal_ballistic`）：不仅要算目标现在在哪，还要把**发射延迟 + 弹丸飞行时间 \(T\) + 重力下坠**全算进去，让弹丸与目标在未来同一时刻相遇。

当前仓库的 `gimbal_ballistic` 运行在位置模式：它会求解无空气阻力抛体拦截解，并输出 `fire_authorized` **发射许可建议位**，但不直接控制扳机、不保证实弹命中；`gimbal_pid` / `gimbal_mpc` 速度环目前仍做几何预测跟随，尚未接入弹道拦截。详见[弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md)。

## 4. 仓库里各环节有哪些可选算法？

| 环节 | 可选产品 | 通俗定位与适用边界 |
|---|---|---|
| **检测** | `color_detector` | 颜色阈值连通域原型，无需神经网络即可跑通仿真与调试；不提供整车四点合同 |
| **检测** | `onnxruntime` / `openvino` / `cuda` | 神经网络推理后端；真正决定几何精度的是模型关键点契约，而不是推理框架名字 |
| **目标估计** | `constant_velocity` | 简单直观的恒速卡尔曼原型；应对小陀螺换面能力弱，可选雷达动态航迹辅助短时视觉丢失保持 |
| **目标估计** | `vehicle_ekf` | 四角点 PnP + 11 维双半径整车模型，专门解决旋转目标的换面与车心估计 |
| **专用目标** | `outpost` / `rune_small` / `rune_large` | 分别针对三板固定中心前哨站、匀速小符、正弦变速大符建立专用运动模型 |
| **云台控制** | `gimbal` / `gimbal_pid` / `gimbal_mpc` / `gimbal_ballistic` | 几何位置参考 / 角速度前馈+反馈 / 一阶执行器模型 MPC / 无阻力弹道拦截与发射许可 |

能量机关使用独立的五关键点模型；整车装甲板类别与能量机关扇叶类别分属不同任务域。大小符模式应由上层任务或设备显式切换，不能靠分类编号去猜。

## 5. 数据有效性也是数学模型的一部分

- **“有效空检测” ≠ “推理失败”**：前者说明相机正常拍了、模型正常算了、这一帧确实没看到敌人；后者说明图像或推理异常、没有拿到任何可靠新信息。
- **预测不能续命**：跟踪器可以在目标短暂遮挡时用运动模型短时外推，但数据有效期永远只由**最后一次真实视觉观测**决定；预测点、空帧或可选的雷达速度辅助（`lidar_assisted=true`）都不能刷新视觉观测年龄，也不能用来授权发射。
- **拒绝脏输入**：参考系不匹配、云台反馈过期、目标 `track_id` 切换或预测窗口覆盖不足时，解算层必须显式拒绝并安全停转。

## 在自瞄章节内继续深入

建议按下面从上到下的顺序逐章读完，再按需查阅单项算法页：

| 学习阶段 | 核心原理页 | 独立算法与实践 |
|---|---|---|
| **1. 成像与检测** | [视觉几何与相机模型](VISION_GEOMETRY.md) | [颜色检测](../autoaim-algorithms/COLOR_DETECTOR.md) · [神经网络关键点](../autoaim-algorithms/ARMOR_NETWORK.md) |
| **2. 二维到三维** | [视觉几何与相机模型](VISION_GEOMETRY.md) | [PnP / IPPE](../autoaim-algorithms/PNP_IPPE.md) |
| **3. 跟踪与预测** | [目标状态估计](TARGET_ESTIMATION.md) | [恒速卡尔曼](../autoaim-algorithms/CONSTANT_VELOCITY.md) · [整车 EKF](../autoaim-algorithms/VEHICLE_EKF.md) · [前哨站 EKF](../autoaim-algorithms/OUTPOST_EKF.md) · [小符](../autoaim-algorithms/RUNE_SMALL.md) · [大符](../autoaim-algorithms/RUNE_LARGE.md) |
| **4. 云台与弹道** | [云台控制与拦截模型](AIM_CONTROL.md) | [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md) · [云台 PID](../autoaim-algorithms/GIMBAL_PID.md) · [云台 MPC](../autoaim-algorithms/GIMBAL_MPC.md) · [弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md) |
| **5. 硬件与接口** | [实车硬件确认](../getting-started/HARDWARE_QUICK_START.md) | [云台接入与调试](../guides/GIMBAL_CONTROL.md) · [自瞄 API 参考](../reference/AUTO_AIM_API.md) |

下一章：[视觉几何：相机、关键点与三维位姿](VISION_GEOMETRY.md)。
