# LIO：位姿估计与配准扫描

LiDAR-Inertial Odometry（激光惯性里程计）融合雷达几何与 IMU 高频运动信息。它估计传感器如何运动，并把不同时刻的点对齐。这里关注供下游使用的模型边界，再理解后端差异。

## 1. 状态与 IMU 模型

一个常见 LIO 状态写为 x={R_WI,p_WI,v_WI,b_g,b_a,g_W}：IMU 的姿态、位置、速度、陀螺和加速度偏置，以及重力。具体算法还可能估计外参等变量。

<div class="equation">ω_meas = ω_true + b_g + n_g<br>a_meas = R_WIᵀ(a_world − g_W) + b_a + n_a<br>ṗ = v，v̇ = R_WI(a_meas − b_a) + g_W</div>

加速度计测的是比力。静止时读数不应被直接解释成机器人正在加速；旋转更新应在旋转群上进行，不能把三个欧拉角无条件当普通向量相加。

## 2. 点云为何需要去畸变

扫描期间机器人仍在运动。每个点 pᵢ 有自己的采样时刻 tᵢ，要使用该时刻姿态变换：pᵂᵢ=T_WI(tᵢ)T_IL pᴸᵢ。把整帧都用一个姿态变换，在快速旋转时会弯曲墙面；点的时间、IMU 覆盖与外参均参与误差。

一种常见几何残差是点到平面距离 rᵢ=nᵢᵀ(pᵂᵢ−qᵢ)，qᵢ、nᵢ 来自局部地图平面。滤波或优化利用这些残差修正惯性预测。走廊、单一平面与运动不足会造成某些方向约束弱，视觉上“地图很整齐”不保证全部自由度可靠。

## 3. 三类输出不能混用

| 输出 | 下游用途 | 不能据此推断 |
|---|---|---|
| 状态估计 | 底盘位姿、坐标变换、反馈控制 | 一定无漂移或永远有效 |
| 当前帧配准扫描 + 真实雷达位姿 | 射线占据更新、同帧地形分析 | 所有未命中位置都是空闲 |
| 累计点云地图 | 匹配、展示、保存先验 | 可用当前原点重放所有历史射线 |

ROG-Map 需要当前观测与该帧传感器原点；累计点云的每一点来自不同历史位置，不能当一次扫描输入。先验地图用于定位，也需要在线证据处理变化场景。

## 4. 后端差异应怎样学习

本仓库接入 `pointlio`、`superlio`、`fasterlio`，共用下游合同。比较时应关注处理粒度、状态更新方式、地图数据结构、实时性和退化条件，而不是只比较最终点数。

| 后端 | 入门关注点 | 本仓库阅读入口 |
|---|---|---|
| Point-LIO | 点级更新怎样利用逐点时序；采样时间为何重要 | `src/navigation/slam/Point-LIO` 与 `config/slam/pointlio.yaml` |
| Faster-LIO | 论文 iVox 与迭代误差状态滤波；原生产品使用统一 KD-tree 地图 | `src/navigation/slam/faster-lio` |
| Super-LIO | 论文 OctVox/HKNN 与 ESKF；原生产品仅接入滤波内核和统一匹配 | `src/navigation/slam/Super-LIO` |

**原生接入边界：** 三种产品均采用公共体素去重地图、PCL KD-tree 与点面残差。Point-LIO 按不同逐点时间组更新；另外两者扫描末迭代。Faster-LIO 的上游专用 iVox、Super-LIO 的 OctVox 概率/混合残差、Point-LIO 的 30 维 output-state/饱和 IMU 模型和在线外参估计未完整接入。

上述为阅读重点，不是性能排名；原始算法机制以各源码及[论文索引](../research/PAPERS.md)为依据。统一数据上比较漂移、时延、失定位和资源使用，不能直接搬用上游设备上的指标。

## 5. 从 IMU 状态恢复底盘状态

T_WB=T_WI T_IB。雷达固定底盘时 T_IB 固定；固定云台时还依赖曝光/扫描时刻的关节反馈。位置和姿态变换之外，还要处理旋转杆臂引起的线速度变化。

当前工程用 `frames.lidar_mount` 明确安装方式，状态健康、会话与有效期沿链路传播。定位降级后不能继续拿上次有效位姿行驶。验证先做静止、直线、原地旋转，再测闭环返回误差与时间错配。

下一章：[地图表示](MAP_REPRESENTATIONS.md)。接设备前读[快速上手中的坐标链](../getting-started/QUICK_START.md)。

## 逐个算法深入阅读

- [Point-LIO：逐点时序与惯性融合](../slam-algorithms/POINT_LIO.md)：已接入 24 维 input-state 内核。
- [Faster-LIO：紧耦合滤波与 iVox 的边界](../slam-algorithms/FASTER_LIO.md)：已接入迭代误差状态滤波内核。
- [Super-LIO：误差状态滤波与紧凑地图](../slam-algorithms/SUPER_LIO.md)：已接入 ESKF 内核。

每篇独立说明数学模型、计算步骤、参数、验证与论文引用关系。也可从[完整算法目录](../learning/ALGORITHMS.md)选择。
