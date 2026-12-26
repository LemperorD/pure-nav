# 定位建模：传感器输入到状态与配准扫描

> **核心原理概要：** 激光雷达提供局部几何约束，但单帧扫描跨度通常为几十毫秒且在运动中存在帧内畸变；IMU 提供高频角速度与比力测量（200–1000 Hz），但独立积分会产生累积漂移。紧耦合 LIO 以 IMU 传播补偿点云运动畸变，并以点面配准残差持续修正位姿与零偏，再经刚体/时变安装链恢复底盘状态。详情见 [整车坐标系与挂载运动学](../architecture/VEHICLE_FRAMES.md)。

这一层把统一输入 \(\mathcal Z_k\) 转成后续需要的底盘状态 \(\mathcal S_k\) 和当前扫描 \(\mathcal P_k^W\)。先验 \(\mathcal M_0\) 是否存在，决定几何匹配是依靠已有地图还是逐步建立的地图；不会改变点、IMU、外参和时间需要一致这一前提。

![一帧扫描内的激光点与 IMU 采样时间、去畸变和配准输出](../media/navigation-lio-timing.svg)

从调用方看，每次交付的是当前 LiDAR 扫描和覆盖该扫描及上次积分边界的雷达 IMU。LIO 在扫描末端返回里程计状态，以及同帧配准后的点云与雷达位姿。若系统以局部 `odom` 记录里程计，则配准点云也表达在 `odom`。本仓库原生 LIO 以初始化地图系 `Frame::kMap` 作为世界参考，已有先验时直接在该地图系配准。下游读取消息头识别参考系。

## 1. 本层输入输出

| 输入 | 物理含义 | 输出 |
|---|---|---|
| 扫描点及 \(t_{k,i}\) | 每个点在 L 系及其采样时刻 | 去畸变并配准的 \(\mathcal P_k^W\) |
| 比力 \(\mathbf a_m\)、角速度 \(\boldsymbol\omega_m\) | 高频运动观测 | IMU 状态 \(\hat{\mathbf x}_k\) |
| 固定 \(\mathbf T_{IL}\)、安装链 \(\mathbf T_{IB}(t)\) | 雷达 / IMU / 底盘的关系 | 底盘状态 \(\mathcal S_k\)、扫描原点 \(\mathbf o_k^W\) |
| 先验或建图中的匹配地图 | 几何约束来源 | 误差修正与定位健康状态 |

完整记号见[数学链路](NAVIGATION_OVERVIEW.md#navigation-model)。输出继续进入[感知与 Map 分类](PERCEPTION.md)，再根据任务选择[地图表示](MAP_REPRESENTATIONS.md)。

## 2. 状态与惯性传播

下游所需的状态可简写为 IMU 姿态、位置、速度、两类零偏和重力：

$$
\mathbf x=(\mathbf R_{WI},\mathbf p_{WI},\mathbf v_{WI},\mathbf b_g,\mathbf b_a,\mathbf g^W).
$$

连续时间惯性模型为：

$$
\begin{aligned}
\dot{\mathbf R}_{WI}&=\mathbf R_{WI}[\boldsymbol\omega_m-\mathbf b_g-\mathbf n_g]_\times,\\
\dot{\mathbf p}_{WI}&=\mathbf v_{WI},\\
\dot{\mathbf v}_{WI}&=\mathbf R_{WI}(\mathbf a_m-\mathbf b_a-\mathbf n_a)+\mathbf g^W,\\
\dot{\mathbf b}_g&=\mathbf n_{bg},\qquad
\dot{\mathbf b}_a=\mathbf n_{ba}.
\end{aligned}
$$

\([\cdot]_\times\) 是反对称叉乘矩阵，\(\mathbf n\) 表示对应白噪声项。加速度计测量的是惯性系下剔除引力后的**比力（specific force）** \(\mathbf f^I = \mathbf R_{WI}^\mathsf T(\mathbf a_{WI}^W - \mathbf g^W)\)，因此静止平放时读数近似等于 \(-\mathbf R_{WI}^\mathsf T\mathbf g^W\)（竖直向上约 \(+9.81\,\text{m/s}^2\)），必须先左乘当前姿态 \(\mathbf R_{WI}\) 映射至世界系并叠加 \(\mathbf g^W\) 才能恢复线加速度。三维姿态定义在李群 \(\mathrm{SO}(3)\) 上，增量更新须通过群乘法与指数映射完成，禁止对欧拉角直接线性叠加。

## 3. 逐点时刻与几何修正

一帧点云采集期间机器人在运动，所以点的配准使用 \(t_{k,i}\) 的姿态。展开平移与旋转后：

$$
\begin{aligned}
\mathbf p_{k,i}^W
 &=\mathbf R_{WI}(t_{k,i})
   \bigl(\mathbf R_{IL}\mathbf p_{k,i}^L+\mathbf t_{IL}\bigr)
   +\mathbf p_{WI}(t_{k,i}),\\
r_{k,i}&=\mathbf n_i^\mathsf T(\mathbf p_{k,i}^W-\mathbf a_i^W).
\end{aligned}
$$

\(\mathbf a_i^W\) 是匹配地图局部平面上的参考点，\(\mathbf n_i\) 为单位法向，\(r_{k,i}\) 为点面有符号距离残差。由于一帧激光扫描持续数十毫秒，各采样点必须按自身精确时刻 \(t_{k,i}\) 对应的插值位姿 \(\mathbf T_{WI}(t_{k,i})\) 投影至世界系以消除帧内运动畸变，随后由点面残差构造观测方程修正 IMU 状态预测。

当环境缺乏沿某一方向 \(\mathbf u\) 的法向分量（如长直光滑走廊中所有局部平面法向均与走廊轴线正交，即 \(\mathbf n_i^\mathsf T\mathbf u \approx 0\)）时，海森矩阵 \(\sum_i \mathbf n_i\mathbf n_i^\mathsf T\) 在 \(\mathbf u\) 方向出现近零特征值，系统发生几何退化：沿 \(\mathbf u\) 的平移变化几乎不引起点面残差变化，状态不可观。因此低残差不自动等价于全自由度可观，必须联合残差分布、健康状态、时间覆盖与协方差特征值综合判定。

## 4. 从 IMU 恢复底盘状态

设 \(\mathbf r^I=\mathbf t_{IB}\) 是 IMU 到底盘参考点的杆臂。一般运动安装链的速度关系为：

$$
\begin{aligned}
\mathbf R_{WB}&=\mathbf R_{WI}\mathbf R_{IB},\\
\mathbf p_{WB}&=\mathbf p_{WI}+\mathbf R_{WI}\mathbf r^I,\\
\mathbf v_{WB}^W
 &=\mathbf v_{WI}^W+\mathbf R_{WI}
 \left(\boldsymbol\omega_{WI}^I\times\mathbf r^I+\dot{\mathbf r}^I\right).
\end{aligned}
$$

底盘安装时，\(\mathbf T_{IB}\) 为常量且 \(\dot{\mathbf r}^I=\mathbf 0\)；云台安装时，\(\mathbf T_{IB}(t)\) 及其相对导数 \(\dot{\mathbf r}^I, \boldsymbol\omega_{IB}^I\) 必须由同一时刻的电控关节反馈历史解析求得（详见 [整车坐标系与挂载运动学](../architecture/VEHICLE_FRAMES.md)）。杆臂速度项 \(\mathbf R_{WI}(\boldsymbol\omega_{WI}^I\times\mathbf r^I)\) 不可省略：底盘原地自旋（\(\mathbf v_{WB}^W=\mathbf 0\)）时，偏心安装雷达/IMU 具有非零切向速度 \(-\mathbf R_{WI}(\boldsymbol\omega_{WI}^I\times\mathbf r^I)\)，若直接复制 IMU 速度将引入与角速度和偏心距成正比的虚假底盘平移速度。角速度亦须经 \(\boldsymbol\omega_{WB}^B = \mathbf R_{IB}^\mathsf T(\boldsymbol\omega_{WI}^I+\boldsymbol\omega_{IB}^I)\) 还原至底盘参考系。

当前 `frames.lidar_mount` 指定分支，`tracking_from_base` 提供同步变换与相对运动。定位失效、变换时间错配或期限无效时，不能继续把上次状态作为有效底盘反馈。

## 5. 当前扫描与累计地图分别交给谁

| 结果 | 正确用途 | 需要保留的区别 |
|---|---|---|
| \(\mathcal S_k\) | 反馈与地图配准 | 位姿属于 IMU 还是底盘；观测时刻与有效期 |
| \((\mathcal P_k^W,\mathbf o_k^W)\) | 射线占据与地形分析 | 当前帧、真实原点、同一扫描身份 |
| 累计地图 / \(\mathcal M_0\) | 匹配、展示、保存与载入 | 不包含单次扫描的统一射线起点；无显式支撑语义 |

初始位姿需要与先验对齐，载入文件不等于完成全局重定位。建图保存与导航局部更新的区别见[模式说明](NAVIGATION_OVERVIEW.md#navigation-modes)。

## 6. 原生 LIO 后端的共同边界

| 产品 | 配准索引 | 更新时序 |
| --- | --- | --- |
| Faster-LIO | 线性 iVox | IMU 传播、逐点补偿、扫描末迭代 |
| Point-LIO | Point-LIO iVox | 按点时间组传播并更新，支持 24 维输入状态及 30 维 IMU 输出状态 |
| Super-LIO | OctVox 八子体素代表点与查表近邻 | IMU 传播、逐点补偿、扫描末误差状态更新 |

三者共用同步、固定外参、点面残差组装、序号管理和地图导出。在线外参估计和全局重定位需要独立实现。

这不是性能排名。比较时固定传感器、外参和数据，记录漂移、退化、时延、失定位与资源使用；不能搬用上游设备上的性能数字。接设备先读[实车安装链](../getting-started/HARDWARE_QUICK_START.md)。


## 逐个算法深入阅读

- [Point-LIO：逐点时序与惯性融合](../slam-algorithms/POINT_LIO.md)：支持 24 维输入状态与带饱和处理的 30 维输出状态。
- [Faster-LIO：紧耦合滤波与 iVox](../slam-algorithms/FASTER_LIO.md)：使用迭代误差状态滤波及增量 iVox。
- [Super-LIO：误差状态滤波与紧凑地图](../slam-algorithms/SUPER_LIO.md)：使用 ESKF 和 OctVox。

每篇独立说明数学模型、计算步骤、参数、验证与论文引用关系。也可从[完整算法目录](../learning/ALGORITHMS.md)选择。
