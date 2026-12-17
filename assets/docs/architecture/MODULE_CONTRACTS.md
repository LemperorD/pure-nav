# 模块输入输出与数学模型

本章把代码中的数据类型对应到数学对象。下面的方程用于解释**当前接口和实现边界**，
不是把未实现的概率估计、动力学或安全证明补写成已有功能。算法细节见各算法页开头的来源与参数表。

## 共同约定：坐标、时间、状态与误差

令 W 为消息指定的固定参考系（Map 或 Odom，二者不能默认相等），B 为车体，I 为 IMU，
L 为雷达，G 为云台，C 为光学相机。T_AB∈SE(3) 把 B 中的坐标变换到 A：

<div class="equation">T_AB=[R_AB,t_AB;0,1]，p_A=R_AB p_B+t_AB<br>T_AC=T_AB T_BC，T_BA=T_AB⁻¹<br>RᵀR=I，det(R)=1，四元数 ‖q‖=1</div>

距离 m，角 rad，线速度 m/s，角速度 rad/s。相机光学系 +x 向右、+y 向下、+z 向前；
旋转与平移是带方向的外参，不是任意三个欧拉角的简单加法。空间位置误差 δp∈R³，
小旋转误差 δθ∈R³；旋转更新可写 R←R Exp([δθ]×)，不能把旋转矩阵的九个元素独立滤波。
若提供协方差 P=E[δxδxᵀ]，Pᵢⱼ 的单位是第 i、j 状态单位的乘积；标准差 σ 与方差 σ² 不可混用。
当前 `NavigationState` 没有输出完整滤波协方差，不能由状态枚举反推 P。

`DataHeader` 的 stamp_ns、sequence、session、frame 分别表达采样时刻、序号、数据源会话和坐标系。
把 ns 变成积分秒数应先作差：Δt=(t₂−t₁)×10⁻⁹。消费者须同时检查：

<div class="equation">t_sample ≤ t_now ≤ t_valid_until<br>session 一致，sequence 对应，frame 可比较，status 有效</div>

具体边界比较以各产品检查函数为准；上式是接口含义，不要求所有模块使用同一过期策略。
数值有限、几何合法和来源新鲜是三个独立条件。接收或显示时刻不能覆盖原始观测时刻。

代码：[公共类型](../../../src/core/data/type_alias.hpp)、[导航数据](../../../src/core/data/nav_ds.hpp)、
[自瞄数据](../../../src/core/data/autoaim_ds.hpp)。

## 1. 驱动与采集：原始字节到有时间含义的测量

| 输入 | 数学对象与含义 | 输出 |
| --- | --- | --- |
| 雷达数据包、标定与设备时间 | 每点 (x,y,z,intensity,offset_ns)，单位由驱动转换到 m、ns | `PointCloudMap`，完整性 `complete` 另行给出 |
| IMU 包 | ω_m∈R³、a_m∈R³；a_m 是比力而非直接的世界系加速度 | 严格时间排序的 `ImuSample` |
| 相机缓冲 | H×W×通道字节及 stride，曝光时间、像素格式 | 自有内存 `Image`，不借用已归还的厂商缓冲 |
| 设备反馈 / 控制帧 | 协议单位、序号与坐标系约定 | `GimbalState` 或设备实际命令 |

测量模型不是“真实状态原样读取”：ω_m=ω_I+b_g+n_g，a_m=R_IW(a_W−g_W)+b_a+n_a。
静止时 a_W=0，因此比力约为 −R_IW g_W，不能先把它清零再交给 LIO。
雷达点采样时刻 t_i=t_scan_start+offset_ns_i；必须满足扫描起止区间。
图像行起点是 pixels+v×stride_bytes，不能无条件当作紧密的 W×channels。
驱动的输出不包含去畸变点云、目标位置或通行判断；这些属于下游估计。

## 2. 同步与共享内存：建立同一次观测快照

输入是独立的雷达、IMU、相机、位姿与云台时间序列，输出是 `LocalizationInput` 或
`AutoAimInput` 等一致快照。同步不是把最新值拼到一起。

<div class="equation">α=(t−t₀)/(t₁−t₀)，p(t)=(1−α)p₀+αp₁<br>q(t)=SLERP(q₀,q₁,α)，t₀≤t≤t₁<br>IMU 覆盖区间 ⊇ [前次积分边界,扫描结束]</div>

插值须在同一会话与参考系内，四元数先按等价符号选择短弧；不允许用任意长外推掩盖断流。
共享内存环形缓冲解决传输与所有权，不自动满足时间同步；重复序号、乱序、重启应与新观测区分。
曝光时刻使用插值后的 `ObserverState`，否则机器人转动会被错误解释为目标运动。

## 3. 定位：扫描与 IMU 到位姿和配准扫描

输入 `LocalizationInput=(P_L,{a_m(t),ω_m(t)})`，其中 P_L={p_i^L,t_i}；配置给定初始状态及 T_IL。
输出 `NavigationState` 的 T_WB（或明确标记的 T_WI）、v_W、ω_B、健康枚举和有效期限，
以及同一扫描身份的 `registered_scan`、真实雷达原点 `sensor_pose`。

<div class="equation">Ṙ_WI=R_WI[ω_m−b_g]×，ṗ_WI=v_W<br>v̇_W=R_WI(a_m−b_a)+g_W<br>p_i^W=T_WI(t_i)T_IL p_i^L<br>r_i=n_iᵀ(p_i^W−q_i)，r_i∈R，单位 m</div>

点面模型把局部法向 n_i 与平面锚点 q_i 当作当前匹配结果；噪声、外参和姿态误差都会影响 r_i。
误差滤波预测 P⁻=F P Fᵀ+G Q Gᵀ，量测模型 r≈r₀+Hδx，再以 R_r 权衡几何证据。
Point-LIO、Faster-LIO、Super-LIO 的状态维度与传播实现不同，不共享一个虚构的统一内核。
若估计对象是 IMU，而消费者需要车体，须使用安装标定转换 T_WB=T_WI T_IB。
长走廊退化、IMU 空洞或匹配不足必须体现在状态，不得反复发布旧位姿续期。

详见 [Point-LIO](../slam-algorithms/POINT_LIO.md)、[Faster-LIO](../slam-algorithms/FASTER_LIO.md)、
[Super-LIO](../slam-algorithms/SUPER_LIO.md)。

## 4. 感知与地图：几何观测到占据、地面及通行证据

输入 `TerrainInput` 包含同一扫描的世界系点、雷达 T_WL、状态和 `RobotCapability`。
雷达射线原点 o_W=t_WL，不是车体中心。输出 `TerrainMap` 包含单层 `surface`、可选 `volume`
及通道集合；三维占据与二维通行语义不同。

<div class="equation">i=floor((x−origin_x)/resolution_m)，j=floor((y−origin_y)/resolution_m)<br>二维存储下标=j·width+i；三维下标=(k·height+j)·width+i<br>射线 ℓ(s)=o_W+s(p_W−o_W)，s∈[0,1]</div>

占据更新利用终点命中与沿途自由空间；没有回波不等于整条射线自由。
地面点集 Z_ij 的高程可以取分位数 z_g=quantile(Z_ij,q)，物体相对高度 h=z−z_g。
法向 n 向上时坡度 α=acos(clamp(n·e_z,−1,1))；粗糙度可由局部平面残差统计给出。
这些几何量进入车辆尺寸与能力约束，输出 `support/traversal/cost`；未观测数值可能为 NaN，不能补成零。

<div class="equation">可通行需要：有支撑 ∧ 几何能力满足 ∧ 净空足够 ∧ 证据未过期<br>t_now−observed_ns ≤ max_cell_age_s·10⁹<br>volume 占据值∈{Unknown,Free,Occupied}；surface 每个 (i,j) 只表达一层</div>

当前 ROG 原生适配提供概率占据；地形内核的历史体素与分位数高程是不同阶段，不得假定每个
占据体素自动有坡度、支撑概率或动态速度。`confidence` 也不是严格的可通行概率。
详见 [ROG-Map](../perception-algorithms/ROG_MAP.md)、[历史体素](../perception-algorithms/PERSISTENT_VOXEL.md)、
[高程](../perception-algorithms/HEIGHT_MAP.md)。

## 5. 任务与规划：目标和地形到带时间的轨迹

输入 `PlanningInput=(NavigationState,NavigationGoal,TerrainMap,RobotCapability)`。
目标有 task_id、目标 SE(3) 位姿、任务类别、位置/朝向容差及期限。
输出 `Trajectory` 是 {T_WB,k,v_W,k,ω_k,τ_k} 和状态，不只是一个二维点数组；
τ_k 是从轨迹头时刻开始的相对秒数，须递增；task_id、terrain_sequence/session 绑定本次输入。

<div class="equation">G=(V,E)，π*=argmin_π Σ c(v_i,v_i+1)<br>r_robot=½√(length_m²+width_m²)+safety_margin_m<br>边合法 ⇒ 沿边各采样处足迹通过 TerrainGuard<br>τ_k+1=τ_k+‖p_k+1−p_k‖/cruise_speed_mps</div>

最后一式解释当前时间参考的长度/速度构造，不等于满足加速度约束的时间最优轨迹。
`kReady` 必须有有效路径；`kUnreachable`、`kUnsafe` 与输入不可用要区分，空路径不是成功。
当前二维规划不能把桥上桥下当作同一格；动态障碍按跟踪身份和预测时间轴做
几何碰撞复核，仍不是完整时空最优避障。
详见 [JPS](../planning-algorithms/JPS.md)、[B 样条](../planning-algorithms/BSPLINE.md)。

## 6. 底盘控制：轨迹与反馈到车体系速度

输入 `ControlInput` 给出 now_ns、dt_s、状态、轨迹、最新地形与能力；控制周期独立于规划周期。
输出 `ChassisCommand=(v_B,ω_z,status,valid_until_ns)`，是速度命令而非轮子力矩。

<div class="equation">e_W=p_ref−p_W，e_ψ=atan2(sin(ψ_ref−ψ),cos(ψ_ref−ψ))<br>v_B=R_BW v_W，‖v_B,xy‖≤max_speed_mps，|ω_z|≤max_yaw_rate_rps<br>t_cmd_end=min(t_now+validity,state_end,trajectory_end,map_end)</div>

PID/MPC 在各自模型里求命令；执行前仍需地形足迹复核。圆盘限速不同于分别截断 vx、vy。
任务切换、时间倒退、地图会话不匹配及过期路径清除控制状态并返回无效零速；驱动必须执行失效停车。
目前这一接口不能直接证明电机电流或轮胎摩擦满足约束。
详见 [PID](../control-algorithms/OMNI_PID.md)、[MPC](../control-algorithms/BASE_MPC.md)。

## 7. 图像检测：像素到二维观测

输入 `Image` 及模型合同，输出 `DetectionFrame` 内每个 `DetectResult` 的框 (u,v,w,h)、
置信分数、类别/颜色、任务域和关键点 {k_i∈R²}。输出坐标属于**原始图像像素**。

<div class="equation">输入张量 X∈R^(1×3×H_net×W_net)，X=s·RGB（具体缩放依模型）<br>letterbox：u_net=a u_orig+b_x，v_net=a v_orig+b_y<br>逆变换：u_orig=(u_net−b_x)/a，v_orig=(v_net−b_y)/a<br>IoU(A,B)=area(A∩B)/area(A∪B)</div>

框和关键点都要逆变换；不能只还原框。网络分数不是标定后的概率，NMS 门限是 IoU 而非像素距离。
装甲板四角点顺序和符五点顺序各自受模型合同约束，不能靠数量猜类别。
有效的空检测表示本帧没找到目标；失败的检测帧表示算法没有产生可信观测，二者不相同。
详见 [颜色检测](../autoaim-algorithms/COLOR_DETECTOR.md)、[网络检测](../autoaim-algorithms/ARMOR_NETWORK.md)。

## 8. 几何估计：像素、内外参到三维量测

输入检测关键点、真实目标尺寸、内参 K、畸变参数 D 和曝光时刻观察者状态。
输出为相机系或固定参考系下的目标位姿及重投影误差；PnP 不直接输出目标速度。

<div class="equation">K=[fx,0,cx;0,fy,cy;0,0,1]，[u,v]ᵀ=π_K,D(R_CO P_O+t_CO)<br>(R_CO,t_CO)=argmin Σ ‖π_K,D(R_CO P_i+t_CO)−k_i‖²<br>RMSE=√(Σ‖r_i‖²/N)，单位 px<br>T_WO=T_WB(t_exposure)T_BG(t_exposure)T_GC T_CO</div>

distort 表示对归一化坐标执行所选畸变模型，再用 K 投影；不是对三维米制向量直接做多项式。
尺寸缩放错误会造成深度尺度错误。平面 PnP 有姿态二义性；正深度与最小重投影误差不足以保证朝向正确，
下游还要用时序和角度创新门限。内参 K 的焦距单位为像素，外参平移为米。
详见 [PnP/IPPE](../autoaim-algorithms/PNP_IPPE.md)。

## 9. 目标估计：三维量测到状态、不确定度和预测

输入真实三维量测及同步观察者状态，输出 `TargetState` 与可选 vehicle/outpost/rune 模型。
恒速模型 x=[pᵀ,vᵀ]ᵀ∈R⁶；整车模型 11 维；前哨模型 5 维；符模型为三维圆周加连续相位拟合。
不同模型的状态不能用相同数组布局互换。

<div class="equation">x⁻=f(x,Δt)，P⁻=F P Fᵀ+Q<br>r=z−h(x⁻)，S=H P⁻ Hᵀ+R，K=P⁻ HᵀS⁻¹<br>x⁺=x⁻+Kr，P⁺=(I−KH)P⁻(I−KH)ᵀ+KRKᵀ<br>d²=rᵀS⁻¹r；角度创新先 wrap</div>

这些是滤波关系；各产品是否返回协方差及所用更新形式应以具体实现为准。
`TargetPredictionRequest` 请求 t_k=start_ns+k·step_ns，共 count 个样本；预测器使用自己的
非线性模型产生同一 track_id、同一面或扇叶的 `TargetPrediction`。
有效期来自最后一次真实有效观测；未来预测点、空帧或调用次数不能刷新它。
预测尾部超过期限时截断，控制器不得用线性外推伪造缺少的样本。
`AutoAimInput.lidar_obstacles` 是可选的同参考系雷达动态航迹；当前恒速原型只
在视觉短时丢失时用它做速度辅助，保持状态标记 `lidar_assisted`，不刷新视觉
观测年龄，也不能作为发射许可。它不改变目标身份、装甲面或视觉几何来源。
详见[目标估计](../autoaim/TARGET_ESTIMATION.md)及各模型页。

## 10. 云台解算与控制：目标预测到角度或角速度

输入目标/预测序列、当前车体与云台反馈和安装偏移。令 d_B=R_BW(p_target,W−p_base,W)−offset_B，
输出 `AimSolution` 的 yaw/pitch、角速度、control_mode、track_id、有效期限，
以及弹道模式下的 flight_time_s 和 fire_authorized 建议位。

<div class="equation">ρ=√(d_x²+d_y²)，yaw=atan2(d_y,d_x)，pitch=atan2(d_z,ρ)<br>yaw_dot=(d_x·v_y−d_y·v_x)/ρ²<br>pitch_dot=(ρ·v_z−d_z·ρ_dot)/(ρ²+d_z²)</div>

速度公式用于解释角速度前馈，须先正确计算相对速度并处理观察者运动；ρ≈0 时几何奇异，不能硬除。
几何产品输出位置模式；PID/MPC 输出速度模式，设备按 control_mode 解释字段。
几何跟随与弹道拦截是两个产品：`gimbal_ballistic` 在位置模式下用无阻力、
恒定重力和目标预测样本求拦截飞行时间与方向；`fire_authorized` 只是建议位，
不控制扳机，也不保证命中。空气阻力、移动平台未来运动、发射机制和命中率仍
需要独立建模与实车验证。
详见 [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)、[PID](../autoaim-algorithms/GIMBAL_PID.md)、
[MPC](../autoaim-algorithms/GIMBAL_MPC.md)。

## 11. 仿真：控制输入到引擎真值与合成测量

输入世界/模型、固定物理步长 Δt、底盘速度以及后端支持的云台命令；输出
`SimulationState=(time_s,T_WB,v_W,ω_W)`，并由支持的后端提供雷达、地形等扩展。

<div class="equation">x_sim,k+1=Φ_engine(x_sim,k,u_k,Δt)<br>t_sim,k+1=t_sim,k+Δt<br>激光测距 r=min{s&gt;0:o+s·d 与场景首次相交}，p_W=o+r·d</div>

Φ_engine 取决于物理引擎、接触参数、约束及执行器实现；速度设定、施力控制和真实电机模型不能混称。
仿真时间不等于主机单调时间，转成导航消息必须明确时钟映射，暂停或重置需处理新会话。
真值定位与无噪声 CPU 扫描可验证算法链路，但不能替代实机 LIO、遮挡、反射和噪声测试。
目前仅 Gazebo 系列有工厂；MuJoCo/Genesis 环境检测不生成该产品。
详见[仿真接口](../reference/parts/50_simulation.md)与[引擎安装选型](../getting-started/BUILD.md)。

## 12. UI、配置与运行时：快照展示和命令生命周期

配置模块输入 YAML，输出通过类型、取值范围和未知键检查的配置快照；它不产生传感器证据。
运行时输入各模块快照与目标命令，组织定位→感知→规划→控制，以及检测→预测→云台链路。
UI 输入只读调试快照，输出目标/取消请求；网页画面不作为新的定位或观测源。

<div class="equation">快照年龄 a=t_now−t_sample；显示的 a 不得通过刷新页面清零<br>目标接受 → 新 task_id；取消 → Hold/停车流程<br>执行条件=会话一致 ∧ 版本对应 ∧ 状态有效 ∧ now≤valid_until</div>

显示坐标变换也要遵守 T_AB 方向；网页的图像坐标 y 向下与地图 y 轴不能直接等同。
公共数学库（几何、滤波、B 样条）、日志与传输层不改变上述所有权和时序语义。
新增模块时应在本章增加：输入类型/维度/单位/参考系、输出含义、有效期、异常策略及可核验的方程。
