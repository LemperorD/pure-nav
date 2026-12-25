# 模块输入输出与数学模型

> **怎么用这页“全仓库接口字典”？** 本页把代码里的数据结构一一翻译成数学对象，明确写出每个模块**吃什么、吐什么、什么单位、在哪个坐标系、什么时候算过期**。如果你刚接触项目，先看[导航入门指南](../navigation/NAVIGATION_TUTORIAL.md)或[自瞄总览](../autoaim/AUTOAIM_OVERVIEW.md)建立直觉；写代码、接硬件或排查坐标/单位错配时，把本页当速查表翻阅。

下文方程只描述**当前接口和实现边界**，不把未实现的概率估计、动力学或安全证明补写成已有功能。单个算法的推导与原样参数见各算法专题页。

## 共同约定：坐标、时间、状态与误差

令 \(W\) 为消息指定的固定参考系（`map` 或 `odom`，二者不能默认相等），\(B\) 为车体（底盘），\(I\) 为 IMU，\(L\) 为雷达，\(G\) 为云台，\(C\) 为光学相机。\(\mathbf T_{AB}\in SE(3)\) 把 \(B\) 中的坐标变换到 \(A\)：

$$
\begin{aligned}
\mathbf T_{AB} &= \begin{bmatrix}\mathbf R_{AB}&\mathbf t_{AB}\\\mathbf 0^\mathsf T&1\end{bmatrix},
\qquad \mathbf p^A = \mathbf R_{AB}\mathbf p^B + \mathbf t_{AB},\\
\mathbf T_{AC} &= \mathbf T_{AB}\mathbf T_{BC},\qquad \mathbf T_{BA} = \mathbf T_{AB}^{-1},\\
\mathbf R^\mathsf T\mathbf R &= \mathbf I,\qquad \det\mathbf R = 1,\qquad \|\mathbf q\| = 1.
\end{aligned}
$$

- **统一单位**：距离 m，角度 rad，线速度 m/s，角速度 rad/s。
- **坐标系方向**：相机光学系 \(+x\) 向右、\(+y\) 向下、\(+z\) 向前；导航底盘通常 \(+x\) 向前、\(+y\) 向左、\(+z\) 向上。旋转外参带方向，不是三个欧拉角随意相加。
- **误差与协方差**：位置误差 \(\delta\mathbf p\in\mathbb R^3\)，小旋转误差 \(\delta\boldsymbol\theta\in\mathbb R^3\)；旋转更新写作 \(\mathbf R\leftarrow\mathbf R\operatorname{Exp}([\delta\boldsymbol\theta]_\times)\)，绝不能把 9 个矩阵元素各自当标量独立滤波。协方差 \(\mathbf P=\mathbb E[\delta\mathbf x\delta\mathbf x^\mathsf T]\) 中，\(P_{ij}\) 的单位是第 \(i,j\) 分量单位的乘积，标准差 \(\sigma\) 与方差 \(\sigma^2\) 不可混用。当前 `NavigationState` 不输出完整滤波协方差，不能从状态枚举反推 \(\mathbf P\)。
- **时间与有效性合同**：`DataHeader` 的 `stamp_ns`、`sequence`、`session`、`frame` 分别表示采样时刻、序号、数据源会话与参考系。纳秒转秒应先作差再缩放：\(\Delta t=(t_2-t_1)\times 10^{-9}\)。消费者必须共同校验：

$$
t_{\mathrm{sample}} \le t_{\mathrm{now}} \le t_{\mathrm{valid\_until}},\qquad
\text{session 一致}\ \land\ \text{sequence 对应}\ \land\ \text{frame 可比较}\ \land\ \text{status 有效}.
$$

数值有限、几何合法和来源新鲜是三条独立条件；接收时刻或渲染时刻绝不能覆盖原始观测时刻。
源码入口：[公共类型](../../../src/core/data/type_alias.hpp) · [导航数据](../../../src/core/data/nav_ds.hpp) · [自瞄数据](../../../src/core/data/autoaim_ds.hpp)。

---

## 1. 驱动与采集：原始字节到有时间含义的测量

| 输入 | 数学对象与含义 | 输出 |
| --- | --- | --- |
| 雷达数据包、标定与设备时间 | 每点 \((x,y,z,I,\delta t_{\mathrm{ns}})\)，单位统一到 m、ns | `PointCloudMap`，完整性 `complete` 另行标注 |
| IMU 数据包 | \(\boldsymbol\omega_m\in\mathbb R^3\)、\(\mathbf a_m\in\mathbb R^3\)（比力，非世界系净加速度） | 严格按时间递增排序的 `ImuSample` |
| 相机缓冲 | \(H\times W\times\text{channels}\) 字节及 `stride_bytes`、曝光时间、像素格式 | 自有内存 `Image`，不借用已归还的厂商缓冲 |
| 设备反馈 / 控制帧 | 协议单位、序号与坐标系约定 | `GimbalState` 或实际下发命令 |

测量模型不是“真值原样读取”：\(\boldsymbol\omega_m=\boldsymbol\omega_I+\mathbf b_g+\mathbf n_g\)，\(\mathbf a_m=\mathbf R_{IW}(\mathbf a_W-\mathbf g_W)+\mathbf b_a+\mathbf n_a\)。静止时 \(\mathbf a_W=\mathbf 0\)，比力约为 \(-\mathbf R_{IW}\mathbf g_W\)，不能先清零再喂给 LIO。雷达单点采样时刻为 \(t_i=t_{\mathrm{scan\_start}}+\mathrm{offset\_ns}_i\)，必须落在扫描起止区间内。图像第 \(v\) 行起点为 `pixels + v * stride_bytes`，不能无条件假设行紧凑。驱动不做去畸变、目标定位或通行判断。

---

## 2. 同步与共享内存：建立同一次观测快照

输入是独立的雷达、IMU、相机、位姿与云台时间序列，输出是 `LocalizationInput` 或 `AutoAimInput` 等时间一致快照——**同步不是把各路最新值硬拼在一起**。

$$
\begin{aligned}
\alpha &= \frac{t - t_0}{t_1 - t_0},\qquad
\mathbf p(t) = (1-\alpha)\mathbf p_0 + \alpha\mathbf p_1,\qquad
\mathbf q(t) = \operatorname{SLERP}(\mathbf q_0,\mathbf q_1,\alpha)\quad(t_0\le t\le t_1),\\
&\text{IMU 覆盖区间} \supseteq [\text{前次积分边界},\ \text{扫描结束}].
\end{aligned}
$$

插值必须在同一 `session` 与参考系内进行，四元数先按等价符号取短弧，禁止用任意长外推掩盖断流。共享内存环解决传输与所有权，不自动等价于时间同步；图像曝光时刻必须匹配插值后的 `ObserverState`，否则车体或云台转动会被误算成目标运动。

---

## 3. 定位（SLAM）：扫描与 IMU 到位姿和配准扫描

输入 `LocalizationInput`（带逐点时间的雷达扫描 \(\mathcal P_L=\{\mathbf p_i^L, t_i\}\) 及覆盖区间的 IMU 序列）；配置提供初值与固定外参 \(\mathbf T_{IL}\)。输出 `NavigationState`（\(\mathbf T_{WB}\) 或显式标注的 \(\mathbf T_{WI}\)、\(\mathbf v_W\)、\(\boldsymbol\omega_B\)、健康枚举与有效期），以及同一扫描身份的 `registered_scan` 和真实雷达原点 `sensor_pose`。

$$
\begin{aligned}
\dot{\mathbf R}_{WI} &= \mathbf R_{WI}[\boldsymbol\omega_m - \mathbf b_g]_\times,\qquad
\dot{\mathbf p}_{WI} = \mathbf v_W,\qquad
\dot{\mathbf v}_W = \mathbf R_{WI}(\mathbf a_m - \mathbf b_a) + \mathbf g_W,\\
\mathbf p_i^W &= \mathbf T_{WI}(t_i)\,\mathbf T_{IL}\,\mathbf p_i^L,\qquad
r_i = \mathbf n_i^\mathsf T(\mathbf p_i^W - \mathbf q_i)\in\mathbb R\quad(\text{单位：m}).
\end{aligned}
$$

点面残差 \(r_i\) 依赖局部法向 \(\mathbf n_i\) 与平面锚点 \(\mathbf q_i\)；误差滤波按 \(\mathbf P^-=\mathbf F\mathbf P\mathbf F^\mathsf T+\mathbf G\mathbf Q\mathbf G^\mathsf T\) 传播、\(r\approx r_0+\mathbf H\delta\mathbf x\) 修正。Point-LIO、Faster-LIO、Super-LIO 的状态维数与传播实现各自独立。若估计对象是 IMU 而下游需要底盘状态，必须按标定/关节变换 \(\mathbf T_{WB}=\mathbf T_{WI}\mathbf T_{IB}\) 换算并补偿杆臂速度。退化、IMU 空洞或匹配不足必须体现在健康状态中，禁止把旧位姿重新打戳续期。

详见 [Point-LIO](../slam-algorithms/POINT_LIO.md) · [Faster-LIO](../slam-algorithms/FASTER_LIO.md) · [Super-LIO](../slam-algorithms/SUPER_LIO.md)。

---

## 4. 感知与地图：几何观测到占据、地面及通行证据

输入 `TerrainInput`（同帧世界系配准点云、雷达原点 \(\mathbf T_{WL}\)、底盘状态与 `RobotCapability`）；输出 `TerrainMap`（单层 2.5D `surface`、可选 3D `volume`、动态障碍列表与通道字段）。

$$
\begin{aligned}
i &= \left\lfloor\frac{x - o_x}{r}\right\rfloor,\qquad
j = \left\lfloor\frac{y - o_y}{r}\right\rfloor,\\
\text{idx}_{2\mathrm D} &= j\cdot W + i,\qquad
\text{idx}_{3\mathrm D} = (k\cdot H + j)\cdot W + i,\\
\boldsymbol\ell(s) &= \mathbf o_W + s(\mathbf p_W - \mathbf o_W),\qquad s\in[0,1].
\end{aligned}
$$

射线更新对端点增加占据证据、沿途增加自由证据（**没有回波 ≠ 整条射线空闲**）。地表高程可取低分位数 \(z_g=\operatorname{quantile}(Z_{ij},q)\)，相对高度 \(h=z-z_g\)，坡度 \(\alpha=\arccos(\operatorname{clamp}(\mathbf n\cdot\mathbf e_z,-1,1))\)。未观测单元可为 `NaN`，绝不能补成 `0`。通行性合同为：

$$
\begin{aligned}
\text{可通行} &\iff \text{有支撑}\ \land\ \text{坡度/台阶/落差满足能力}\ \land\ \text{净空足够}\ \land\ \text{证据未过期},\\
t_{\mathrm{now}} - t_{\mathrm{observed}} &\le \text{max\_cell\_age\_s}\times 10^9,\\
\texttt{volume}&\in\{\mathrm{Unknown},\mathrm{Free},\mathrm{Occupied}\},\qquad
\texttt{surface}\ \text{每格仅表示单层地表}.
\end{aligned}
$$

详见 [ROG-Map](../perception-algorithms/ROG_MAP.md) · [历史体素](../perception-algorithms/PERSISTENT_VOXEL.md) · [高程图](../perception-algorithms/HEIGHT_MAP.md)。

---

## 5. 任务与规划：目标和地形到带时间的轨迹

输入 `PlanningInput`（`NavigationState`、`NavigationGoal`、`TerrainMap`、`RobotCapability`）；输出带任务编号、地形会话/版本和有效期的 `Trajectory`（\(\{(\mathbf T_{WB,k},\mathbf v_{W,k},\omega_k,\tau_k)\}\) 与状态枚举，相对时间 \(\tau_k\) 严格递增）。

$$
\begin{aligned}
\mathcal G &= (\mathcal V,\mathcal E),\qquad
\pi^* = \arg\min_{\pi}\sum c(\mathbf v_i,\mathbf v_{i+1}),\\
r_{\mathrm{robot}} &= \frac{1}{2}\sqrt{L^2 + W^2} + m_{\mathrm{safe}},\\
\text{边合法} &\implies \text{沿边所有采样处车体足迹均通过 TerrainGuard},\\
\tau_{k+1} &= \tau_k + \frac{\|\mathbf p_{k+1}-\mathbf p_k\|}{v_{\mathrm{cruise}}}.
\end{aligned}
$$

最后一式描述基础长度/巡航速度的时间分配，不等同于动力学时间最优轨迹。`kReady` 必须携带非空有效轨迹；`kUnreachable`、`kUnsafe` 与输入无效必须明确区分。动态障碍按跟踪身份和预测时间轴做分时碰撞复核。

详见 [JPS](../planning-algorithms/JPS.md) · [B 样条](../planning-algorithms/BSPLINE.md) · [MINCO](../planning-algorithms/MINCO.md) · [默认两级规划](../navigation/GRID_ESDF_EGO.md)。

---

## 6. 底盘控制：轨迹与反馈到车体系速度

输入 `ControlInput`（`now_ns`、`dt_s`、最新定位、局部轨迹、最新地形与车体能力）；输出底盘系速度命令 `ChassisCommand`（\(\mathbf v_B,\omega_z,\text{status},t_{\mathrm{valid\_until}}\)），控制周期独立于规划周期。

$$
\begin{aligned}
\mathbf e_W &= \mathbf p_{\mathrm{ref}} - \mathbf p_W,\qquad
e_\psi = \operatorname{atan2}\bigl(\sin(\psi_{\mathrm{ref}}-\psi),\cos(\psi_{\mathrm{ref}}-\psi)\bigr),\\
\mathbf v_B &= \mathbf R_{BW}\mathbf v_W,\qquad
\|\mathbf v_{B,xy}\| \le v_{\max},\qquad |\omega_z| \le \omega_{\max},\\
t_{\mathrm{cmd,end}} &= \min(t_{\mathrm{now}}+\text{validity},\ t_{\mathrm{state,end}},\ t_{\mathrm{traj,end}},\ t_{\mathrm{map,end}}).
\end{aligned}
$$

注意圆盘限速 \(\|\mathbf v_{B,xy}\|\le v_{\max}\) 与分轴独立截断不同。任务切换、时间倒退、地形会话错配或轨迹过期时，控制器清除内部状态并返回**无效零速**，由驱动与底盘看门狗执行安全停车。

详见 [全向 PID](../control-algorithms/OMNI_PID.md) · [底盘 MPC](../control-algorithms/BASE_MPC.md)。

---

## 7. 图像检测：像素到二维观测

输入 `Image` 与模型契约；输出 `DetectionFrame` 内每个 `DetectResult` 的边界框 \((u,v,w,h)\)、置信分数、类别/颜色、任务域与关键点 \(\{\mathbf k_i\in\mathbb R^2\}\)（**全部还原到原始图像像素坐标**）。

$$
\begin{aligned}
\mathbf X &\in \mathbb R^{1\times 3\times H_{\mathrm{net}}\times W_{\mathrm{net}}},\qquad
u_{\mathrm{net}} = a\,u_{\mathrm{orig}} + b_x,\quad v_{\mathrm{net}} = a\,v_{\mathrm{orig}} + b_y,\\
u_{\mathrm{orig}} &= \frac{u_{\mathrm{net}} - b_x}{a},\qquad v_{\mathrm{orig}} = \frac{v_{\mathrm{net}} - b_y}{a},\\
\operatorname{IoU}(A,B) &= \frac{\operatorname{area}(A\cap B)}{\operatorname{area}(A\cup B)}.
\end{aligned}
$$

边界框与关键点必须一并做逆 letterbox 变换。网络得分不是校准概率，NMS 门限基于 IoU。有效的空检测（正常推理但画面无目标）与推理失败（无可靠新观测）必须区分。

详见 [颜色检测](../autoaim-algorithms/COLOR_DETECTOR.md) · [神经网络关键点检测](../autoaim-algorithms/ARMOR_NETWORK.md)。

---

## 8. 几何估计：像素、内外参到三维量测

输入关键点、目标物理尺寸、相机内参 \(\mathbf K\)、畸变 \(\mathbf D\) 与曝光时刻观察者状态；输出相机系/世界系目标位姿与重投影误差（PnP 不输出速度）。

$$
\begin{aligned}
\mathbf K &= \begin{bmatrix}f_x&0&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix},\qquad
\begin{bmatrix}u\\v\end{bmatrix} = \pi_{\mathbf K,\mathbf D}(\mathbf R_{CO}\mathbf P_O + \mathbf t_{CO}),\\
(\mathbf R_{CO},\mathbf t_{CO}) &= \arg\min\sum_i\left\|\pi_{\mathbf K,\mathbf D}(\mathbf R_{CO}\mathbf P_i+\mathbf t_{CO})-\mathbf k_i\right\|^2,\\
\mathrm{RMSE} &= \sqrt{\frac{1}{N}\sum_i\|\mathbf r_i\|^2}\quad(\text{px}),\qquad
\mathbf T_{WO} = \mathbf T_{WB}(t_{\mathrm{exp}})\mathbf T_{BG}(t_{\mathrm{exp}})\mathbf T_{GC}\mathbf T_{CO}.
\end{aligned}
$$

畸变作用在归一化平面坐标，不是直接作用于三维米制坐标；平面四点 PnP 存在姿态镜像二义性，最小重投影误差不单独保证朝向正确，需配合下游时序门限。详见 [PnP / IPPE](../autoaim-algorithms/PNP_IPPE.md)。

---

## 9. 目标估计：三维量测到状态、不确定度和预测

输入三维量测与同步观察者状态；输出 `TargetState` 与按需生成的 `TargetPrediction`。恒速 6 维、整车 EKF 11 维、前哨站 EKF 5 维、能量机关为三维圆周加连续相位拟合，状态布局不可互换。

$$
\begin{aligned}
\mathbf x^- &= f(\mathbf x,\Delta t), & \mathbf P^- &= \mathbf F\mathbf P\mathbf F^\mathsf T + \mathbf Q,\\
\mathbf r &= \mathbf z - h(\mathbf x^-), & \mathbf S &= \mathbf H\mathbf P^-\mathbf H^\mathsf T + \mathbf R,\qquad \mathbf K = \mathbf P^-\mathbf H^\mathsf T\mathbf S^{-1},\\
\mathbf x^+ &= \mathbf x^- + \mathbf K\mathbf r, & \mathbf P^+ &= (\mathbf I-\mathbf K\mathbf H)\mathbf P^-(\mathbf I-\mathbf K\mathbf H)^\mathsf T + \mathbf K\mathbf R\mathbf K^\mathsf T,\\
d^2 &= \mathbf r^\mathsf T\mathbf S^{-1}\mathbf r & &\text{（角度创新先 wrap 到 }[-\pi,\pi)\text{）}.
\end{aligned}
$$

`TargetPredictionRequest` 请求 \(t_k = t_{\mathrm{start}} + k\cdot\Delta t_{\mathrm{step}}\) 共 `count` 个点；有效期永远基于最后一次真实有效观测，预测尾部越界截断。`AutoAimInput.lidar_obstacles` 仅在恒速原型视觉短时丢失时提供速度辅助（置 `lidar_assisted=true`），不刷新视觉观测年龄，也不能用于发射授权。详见[目标估计](../autoaim/TARGET_ESTIMATION.md)。

---

## 10. 云台解算与控制：目标预测到角度或角速度

输入目标/预测序列、当前车体与云台反馈和安装偏移。令 \(\mathbf d_B=\mathbf R_{BW}(\mathbf p_{\mathrm{target}}^W-\mathbf p_{\mathrm{base}}^W)-\mathbf o_B\)，输出 `AimSolution`（yaw/pitch、角速度、`control_mode`、`track_id`、有效期，以及弹道模式下的 `flight_time_s` 和 `fire_authorized` 建议位）。

$$
\begin{aligned}
\rho &= \sqrt{d_x^2 + d_y^2}, & \psi &= \operatorname{atan2}(d_y,d_x), & \theta &= \operatorname{atan2}(d_z,\rho),\\
\dot\psi &= \frac{d_x v_y - d_y v_x}{\rho^2}, & \dot\theta &= \frac{\rho v_z - d_z\dot\rho}{\rho^2+d_z^2}.
\end{aligned}
$$

\(\rho\approx 0\) 时存在几何奇异，禁止硬除。`gimbal` 与 `gimbal_ballistic` 输出位置模式，`gimbal_pid` 与 `gimbal_mpc` 输出速度模式。`gimbal_ballistic` 基于无阻力恒定重力模型求低弧拦截解；`fire_authorized` 是安全建议位，不直接控制扳机、不保证实弹命中。详见 [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md) · [PID](../autoaim-algorithms/GIMBAL_PID.md) · [MPC](../autoaim-algorithms/GIMBAL_MPC.md) · [弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md)。

---

## 11. 仿真：控制输入到引擎真值与合成测量

输入世界/机器人模型、固定物理步长 \(\Delta t\)、底盘与云台指令；输出 `SimulationState`（\(t_{\mathrm{sim}},\mathbf T_{WB},\mathbf v_W,\boldsymbol\omega_W\)）及后端提供的雷达/地形真值。

$$
\begin{aligned}
\mathbf x_{\mathrm{sim},k+1} &= \Phi_{\mathrm{engine}}(\mathbf x_{\mathrm{sim},k},\mathbf u_k,\Delta t),\qquad
t_{\mathrm{sim},k+1} = t_{\mathrm{sim},k} + \Delta t,\\
r &= \min\{s>0:\mathbf o+s\mathbf d\ \text{与场景首次相交}\},\qquad \mathbf p_W = \mathbf o + r\mathbf d.
\end{aligned}
$$

仿真时间不等同于主机单调时钟，必须做显式时钟映射并在重置时切新会话。真值定位与无噪声扫描适合验证算法链路，不能替代实机 LIO、噪声、遮挡与硬件标定验收。详见[仿真接口](../reference/parts/50_simulation.md)与[构建说明](../getting-started/BUILD.md)。

---

## 12. UI、配置与运行时：快照展示和命令生命周期

配置模块校验 YAML 后产出只读快照；运行时编排各模块快照与任务；UI 消费只读调试快照并可选发送 Web 目标/取消请求，但网页画面绝不作为传感器观测源。

$$
\begin{aligned}
a &= t_{\mathrm{now}} - t_{\mathrm{sample}}\quad(\text{刷新页面不得把年龄 }a\text{ 清零}),\\
\text{执行条件} &= \text{session 一致}\ \land\ \text{版本对应}\ \land\ \text{status 有效}\ \land\ t_{\mathrm{now}}\le t_{\mathrm{valid\_until}}.
\end{aligned}
$$

新目标必换新 `task_id`，取消请求转入 `Hold`/停车流程；网页画布的图像坐标 \(y\) 向下与地图坐标 \(y\) 方向不同，展示变换同样严格遵守 \(\mathbf T_{AB}\) 方向。新增模块时请同步在本页补充其输入输出合同、单位、有效期与异常处理边界。
