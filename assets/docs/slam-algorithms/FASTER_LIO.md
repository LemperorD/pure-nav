# Faster-LIO：紧耦合滤波与 iVox 的边界

> **实现状态：已接入迭代误差状态滤波内核。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

Faster-LIO 需要分两层学习：LIO 如何估计运动，以及原论文如何用稀疏增量体素加速近邻查询。本工程保留前者的滤波内核，地图查询经过统一适配。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 紧耦合意味着什么

紧耦合直接让雷达几何残差参与惯性状态更新，而非先独立算出两条位姿再平均。状态包含姿态、位置、速度、偏置及其他算法定义量，旋转误差在局部切空间表达。


$$
\begin{aligned}
\hat{\mathbf x}_k^-&=f(\hat{\mathbf x}_{k-1},\mathrm{IMU},\Delta t),\\
r_i(\mathbf x)&=\mathbf n_i^\mathsf T[\mathbf R_{WI}(\mathbf x)(\mathbf R_{IL}\mathbf p_i^L+\mathbf t_{IL})+\mathbf p_{WI}(\mathbf x)-\mathbf a_i^W],\\
\delta\mathbf x^*&=\underset{\delta\mathbf x}{\arg\min}\left(
\|\delta\mathbf x\|_{\mathbf P^{-1}}^2+\sum_i\|r_i(\hat{\mathbf x}_k^-\boxplus\delta\mathbf x)\|_{\mathbf R_i^{-1}}^2\right).
\end{aligned}
$$


\(\mathbf a_i^W\)、\(\mathbf n_i\) 是匹配平面的点与单位法向；\(\boxplus\) 表示把局部误差注入状态，MAP 是最大后验估计。迭代更新会在线性化点变化后重新计算残差/Jacobian；不能把每次迭代当作独立新观测反复增加信息。

## 2. 原论文 iVox 的作用

稀疏增量体素把局部点按空间位置索引，减少大地图维护与近邻查找的负担；并行近邻查询用于提升匹配效率。它改变的是几何查询组织，仍需可靠时序、局部平面和惯性模型。

不要把“体素索引”与“概率占据地图”混淆：索引里有点不等于沿途空间已知空闲，iVox 本身不输出地面支撑或规划净高。

## 3. 本工程实际流程

1. 公共管线接收扫描和 IMU，完成时序与身份检查。
2. 用 Faster-LIO 的 IKFoM 状态与过程模型传播。
3. 对运动补偿后的扫描，在统一 KD-tree 地图查询邻域并建立点面残差。
4. 在扫描末尾执行迭代观测更新，按公共策略维护地图。
5. 输出统一状态、健康状态与当前帧配准扫描。

因此这个产品适合比较不同滤波内核的行为，却不能直接用来宣称复现论文 iVox 的速度增益。原生版本未接入上游专用 iVox 加速路径及在线外参估计。

## 4. 参数与代价

地图体素决定保留多少空间细节；近邻半径与平面阈值决定匹配证据质量；迭代次数影响收敛与时延，不能保证弥补差初值。地图上限达到后覆盖策略会限制继续扩图，应同时记录有效地图范围。

**例子：** 在长走廊中，墙面可能强约束横向而弱约束纵向。增加点数可以降低已有约束的噪声，却不一定增加缺失方向的信息。

## 5. 比较与验收

使用相同扫描、IMU、外参、初始状态和公共地图设置，比较位姿误差、匹配率、处理延迟分布与内存。若希望评测 iVox，应另外明确上游完整系统与本工程原生桥接的区别。

## 仓库实现与配置

- [src/navigation/slam/faster-lio](../../../src/navigation/slam/faster-lio)
- [src/navigation/nav_common/slam/backends/fasterlio](../../../src/navigation/nav_common/slam/backends/fasterlio)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: fasterlio`，参数见 [后端配置](../../../src/navigation/nav_common/slam/backends/fasterlio/config.yaml)。三种原生产品统一使用项目的体素去重地图、PCL KD-tree 和点面残差，初始化猜测由配置给定；安装先验只提供局部匹配，不是全局重定位。定位降级时不得用旧状态续期。

## 论文与进一步阅读

- [C. Bai et al., Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022)](https://doi.org/10.1109/LRA.2022.3152830)：原始论文；地图加速与滤波模型分开阅读。
- [Faster-LIO 本地 PDF](../research/papers/faster-lio.pdf)：离线阅读。
- [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829)：上游算法背景，不是第四个原生 SLAM 产品。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
