# Point-LIO 从一个激光点到一帧里程计

地图里有一面墙，位置是 \(x=4.00\) m。小车转弯时，按当前位姿把一个激光点投到地图上，得到 \(x=4.10\) m。**这 10 cm 的偏差能告诉我们车在哪里吗？应该把车移回整整 10 cm 吗？**

![一个墙面点的预测、法向误差和位置修正](../media/point-lio-wall.svg)

先假设只有车的 x 坐标不确定。预测位置的标准差为 20 cm，点面测量的标准差为 10 cm。卡尔曼滤波用的是**方差**，所以先把标准差平方。此次观测的权重叫卡尔曼增益 \(K\)。

$$
K=\frac{0.20^2}{0.20^2+0.10^2}=0.8,\qquad
\Delta x=0.8(4.00-4.10)=-0.08\ \mathrm{m}.
$$

车的估计位置向左修正 8 cm，重新投影的点落在 4.02 m。还剩 2 cm，因为预测和测量都可能有误差。车沿墙平移时，点到墙的距离几乎不变，单靠这面墙就很难确定这个方向的位置。

真实系统还要处理姿态、速度、传感器偏置，以及每个点各自的采集时刻。下面沿着这一个点看它们怎样进入同一次修正。第一次阅读可以先看第 1、2、5、6 节，跑通第 9 节的例子，再回来推导矩阵。

这里的 LIO 指激光雷达与惯性里程计。IMU 是惯性测量单元，包含陀螺仪和加速度计。Point-LIO 用 IMU 推算短时间内的运动，再用地图上的局部平面纠正逐渐积累的误差。

## 先读来源：论文与实现关系

- [Point-LIO 原论文](https://doi.org/10.1002/aisy.202200459)和[仓库内的预印本](../research/papers/point-lio.pdf)可对照阅读。预印本第 4.2 节给出运动和测量模型，第 4.3 节推导预测、残差与更新。图 2 对应上面的墙面例子。
- [流形上的卡尔曼滤波](https://arxiv.org/abs/2102.03804)解释旋转的局部误差。需要补充向量、矩阵和坐标变换时，先读[建模基础](../learning/MODELING.md)和[定位总览](../navigation/LOCALIZATION.md)。
- 本页对照[当前实现](../../../src/navigation/slam/Point-LIO-new)与[公共 SLAM 层](../../../src/navigation/nav_common/slam)。下文的“原版”指仓库 `main` 的 `4f7c9e1`。论文、仓库原版和新模板有以下区别。

| 问题 | 论文预印本 | 本仓库 |
| --- | --- | --- |
| IMU 扮演什么角色 | 式 (4) 的 24 维状态含角速度和比力，IMU 是观测 | `output` 最接近这个模型，多保留六维固定外参，共 30 维。默认 `input` 为另一套 24 维状态 |
| 如何找平面 | 第 4.3.2 节用 ikd-Tree 查找 5 m 内的五个近邻 | 原版用 iVox，新版用独立体素索引。默认取邻域内距离小于 1 m 的五点 |
| 何时更新 | 每次测量到达时推进 | 两版都按时间推进，同刻雷达点合组，只线性化一次。对外按扫描输出 |
| 协方差怎样处理 | 式 (11) 对传播前姿态线性化，式 (23)–(24) 描述校正后切空间的重投影 | 两版都在推进后的姿态处构造转移块，更新后没有额外实施该重投影。大姿态修正时要注意此近似 |

## 参数概要

第一次运行可以直接使用 [pointlio.yaml](../../../config/slam/pointlio.yaml)。在导航配置中选择 `algorithms.slam: pointlio`。先记住下面四个开关和尺度，其余参数放在文末备查。

| 参数 | 默认值 | 首先影响什么 |
| --- | --- | --- |
| `solver.imu_model` | `input` | IMU 读数直接驱动传播，还是用来校正运动状态 |
| `map.voxel_size_m` | 0.2 m | 地图中相距很近的点是否落在同一格 |
| `map.index_resolution_m` | 0.5 m | 查询时每个搜索格的边长，决定候选点范围 |
| `solver.measurement_variance` | 0.01 m² | 开篇算例中的测量方差，标准差为 0.1 m |

### 概括性的调参顺序

1. 静止放置传感器，核对加速度单位、重力方向、时间戳和外参。匀速转动，再检查墙有没有分成两层。
2. 检查地图点密度、近邻数量和拟合平面的质量。拿不到五个近邻时，增大滤波增益没有用。
3. 最后用同一段数据调过程噪声和测量方差。记录漂移、跟踪状态、耗时和有真值时的轨迹误差。

## 输入输出的数学合同

| 边界 | 内容 |
| --- | --- |
| 输入 | `LocalizationInput` 中有一帧完整点云和覆盖积分区间的 IMU 序列。每个点带相对扫描起点的 `offset_ns`。IMU 时刻严格递增，至少两个样本 |
| 输出 | `localize` 返回扫描末时刻的 `NavigationState`，含世界系位姿、线速度、机体系角速度、状态和有效期限。`registeredScan` 给出地图系去畸变点云和扫描末雷达位姿 |
| 建图 | `map` 可用同一帧取回地图快照。定位模式只查询先验地图，不融合当前扫描 |

### 参数怎样进入计算

`frames.lidar_in_base` 把雷达点变到 IMU 坐标系。`imu.gravity_mps2` 决定重力项。`noise` 控制预测不确定性增长，`matching` 决定哪些点能进入滤波，`solver.measurement_variance` 才决定接受一个点之后信它多少。完整接口约定见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。

## 1. 同一帧的四个点，为什么只做三组匹配

车以 1 rad/s 转动，若把相隔 10 ms 的两个点都用同一时刻的姿态投影，方向误差约为 0.01 rad。10 m 外的目标就可能横向错开约 10 cm。这个量级与开篇那次墙面偏差相同。

![扫描中雷达点和 IMU 的交错时序，2 毫秒处有两个同刻点](../media/point-lio-events.svg)

已经有地图时，假设一帧从 0 到 10 ms，IMU 在 0、5、10 ms 采样。点的绝对时间为 \(t_i=t_{\mathrm{start}}+\mathrm{offset\_ns}_i\,10^{-9}\)，等式两边都按秒计。代码先按偏移量稳定排序。

| 时刻 | 实际发生的事情 |
| --- | --- |
| 0 ms | 首次使用时，以初始位姿和首个 IMU 样本初始化。后续帧从前次积分终点继续 |
| 2 ms | 推进到 A、B 的共同采集时刻。用同一预测位姿分别匹配，合成一组观测 |
| 5 ms | 推进到真实 IMU 时刻。输出模型先同化这次 IMU 观测，然后用点 C 校正 |
| 8 ms | 推进到 D 的采集时刻，只要该点匹配有效就能校正一次 |
| 10 ms | 推进到扫描末，处理真实 IMU 样本，导出这一帧的状态和配准点云 |

在 2 和 8 ms，输入模型使用两侧 IMU 样本的线性插值。输出模型靠估计的角速度和比力推进，不把插值读数当成新观测。**重复使用同一次测量会使滤波器过度自信。**

图中演示三次匹配机会。若只有这四个点，整帧最多四个有效匹配，仍达不到默认的六个跟踪门限。建图第一帧没有地图可查，会先建立地图。参见 [`advance` 和 `process`](../../../src/navigation/nav_common/slam/lio_product.cpp)。

## 2. 从雷达坐标到地图坐标

用 \(L\) 表示雷达系，\(I\) 表示 IMU 系，\(W\) 表示地图世界系。本例把机体系定义在 IMU 上。读下标时从右往左读，\(R_{IL}\) 把 L 系向量转入 I 系。\(p\) 是 IMU 原点在世界系的位置，\(R=R_{WI}\) 是它的朝向。

$$
s=R_{IL}p^L+t_{IL},\qquad y=R(t_i)s+p(t_i).
$$

第一步用固定安装关系得到机体系点 \(s\)，第二步用**采点时刻**的位姿得到世界系点 \(y\)。平移发生在旋转之后。安装偏移已经在第一步加过，滤波更新时不能再加一遍。

**自己算一遍。** 假设雷达和 IMU 对齐，雷达在 IMU 前方 0.1 m。雷达读到正前方 2 m 的点，得到 \(s=(2.1,0,0)^\top\)。车在 \((1,2,0)\)，绕世界 z 轴正转 90°，则点落在 \((1,4.1,0)\)。若得到 \((3.1,2,0)\)，漏掉了车的旋转。

## 3. 滤波器究竟在估计什么

### 3.1 静止时，加速度计为什么会读到 9.81

陀螺仪读角速度，加速度计读**比力**。令 \(\omega_m,a_m\) 为读数，\(b_g,b_a\) 为慢变偏置，\(n_g,n_a\) 为噪声，\(v\) 为世界系速度。重力向量 \(g=(0,0,-9.80665)^\top\) 取默认值。

$$
\omega_m=\omega+b_g+n_g,\qquad
a_m=f+b_a+n_a,\qquad f=R^\top(\dot v-g).
$$

水平静止、两系重合且无偏置时，\(\dot v=0\)，传感器读到 \(f=(0,0,9.80665)^\top\)。预测时 \(Rf+g=0\)，速度保持不变。若上游已去重力再把零传进来，预测会出现接近 9.81 m/s² 的向下加速度。

### 3.2 两种 IMU 模型的状态布局

下表给出[状态定义](../../../src/navigation/slam/Point-LIO-new/state.hpp)中的**误差向量列号**，从零开始。每个区间有三列。位置和速度在世界系，角速度、比力及传感器偏置在 IMU 系。

| 误差块 | `InputState` | `OutputState` | 单位 |
| --- | --- | --- | --- |
| 位置 \(p\) | 0–2 | 0–2 | m |
| 局部旋转误差 \(\delta\theta\) | 3–5 | 3–5 | rad |
| 外参旋转、外参平移 | 6–8、9–11 | 6–8、9–11 | rad、m |
| 速度 \(v\) | 12–14 | 12–14 | m/s |
| 角速度 \(\omega\)、比力 \(f\) | 由读数减偏置得到 | 15–17、18–20 | rad/s、m/s² |
| 重力 \(g\) | 21–23 | 21–23 | m/s² |
| 陀螺仪偏置、加速度计偏置 | 15–17、18–20 | 24–26、27–29 | rad/s、m/s² |

**输入模型**在每次预测时用 \(\omega=\omega_m-b_g,\ f=a_m-b_a\)。读数削顶会直接影响预测。对外输出的角速度沿用最近的陀螺仪读数，内部去偏传播和对外接口要分开看。

**输出模型**把 \(\omega,f\) 纳入状态。预测期间保持其均值，随机游走噪声允许它们逐渐变化。真实 IMU 样本到来时校正这两个量及偏置。对外返回估计角速度。固定外参在两套布局中都占六列，但匹配只用位姿六列，初始外参没有交叉协方差，也没有在线外参估计。

### 3.3 姿态为什么只占三列

滤波器保存一份最可能的状态，叫名义状态。同时保存对这份估计的不确定程度，叫误差协方差 \(P\)。位置可以直接相加，旋转用单位四元数存储，误差则用三个数表示一个很小的机体系旋转。右乘表示在当前机体系上施加修正。

$$
p_{\mathrm{true}}=\hat p+\delta p,\qquad
R_{\mathrm{true}}=\hat R\operatorname{Exp}(\delta\theta).
$$

对向量 \(a\)，叉乘矩阵满足 \([a]_\times b=a\times b\)。把旋转向量 \(\phi\) 变成旋转矩阵可用 Rodrigues 公式。令 \(A=[\phi]_\times,\ \theta=\|\phi\|\)。

$$
\operatorname{Exp}(\phi)=I+\frac{\sin\theta}{\theta}A
+\frac{1-\cos\theta}{\theta^2}A^2.
$$

零角度取极限 \(I\)。小角度下只保留一阶项就得到 \(I+A\)，第 5 节会用到。代码的 `expSO3` 用等价的轴角转四元数实现。把每个欧氏量加上增量、两个旋转右乘增量的操作合起来，常写成 \(x\boxplus\delta x\)。

## 4. 两次测量之间怎样预测

### 4.1 先推进名义状态

用上标 \(-\) 表示尚未融合这次观测的预测，用 \(+\) 表示已校正的估计。令 \(\Delta t\) 为相邻事件间隔，\(\phi=\omega\Delta t\)。[`predict`](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 采用以下离散化。

$$
\begin{aligned}
p^-_{k+1}&=p^+_k+v^+_k\Delta t,\\
v^-_{k+1}&=v^+_k+(R^+_k f+g)\Delta t,\\
R^-_{k+1}&=R^+_k\operatorname{Exp}(\phi).
\end{aligned}
$$

这里位置使用步初速度，速度使用步初姿态。代码没有在位置上另加 \(\tfrac12 a\Delta t^2\)。若步初速度为 1 m/s、净加速度为 2 m/s²、步长为 5 ms，则本步前进 5 mm，步末速度变为 1.01 m/s。将纳秒直接代入会使步长放大十亿倍。

### 4.2 再推进误差协方差

\(P_{ii}\) 是第 i 维误差的方差，非对角项记录不同误差怎样一起变化。例如位置预测用到了速度，之后位置与速度会有关联。雷达虽然只直接测到几何误差，也能通过这层关联修正速度。

令 \(F\) 表示“上一时刻的误差怎样影响下一时刻”，\(Q\) 是代码填入的对角过程噪声系数矩阵。当前两版均计算

$$
P^-_{k+1}=F P^+_k F^\top+\Delta t^2 Q.
$$

为读懂 \(F\)，令 \(R_*=R^-_{k+1}\) 表示**代码计算协方差时**已经更新的姿态。用 \(\delta u_\omega,\delta u_f\) 表示用于传播的角速度和比力的误差。输入模型取 \(-\delta b_g,-\delta b_a\)，输出模型取 \(\delta\omega,\delta f\)。暂时省去噪声，只有三组误差的传播不是原样复制。

$$
\begin{aligned}
\delta p' &= \delta p+\Delta t\,\delta v,\\
\delta\theta' &= \operatorname{Exp}(-\phi)\delta\theta
                  + J_r(\phi)\Delta t\,\delta u_\omega,\\
\delta v' &=\delta v-\Delta t\, R_*[f]_\times\delta\theta
             +\Delta t\,R_*\delta u_f+\Delta t\,\delta g.
\end{aligned}
$$

第二行把旧姿态误差转到新的局部坐标系。第三行中的负号来自 \(\delta\theta\times f=-[f]_\times\delta\theta\)。直观上，若把重力方向估歪 1°，水平面就可能残留约 \(9.81\sin(1^\circ)\approx0.17\) m/s² 的假加速度。

**右雅可比的作用。** 转动过程中叠加一个很小的角速度误差，不能把所有误差都当成步末才发生。定义 \(\operatorname{Exp}(\phi+\epsilon)\approx\operatorname{Exp}(\phi)\operatorname{Exp}(J_r\epsilon)\)。沿用上一节的 \(A,\theta\)，有

$$
J_r(\phi)=I-\frac{1-\cos\theta}{\theta^2}A
+\frac{\theta-\sin\theta}{\theta^3}A^2.
$$

`rightJacobian` 在 \(\theta<10^{-4}\) 时使用 \(I-A/2+A^2/6\)，避免接近零的两个数相减造成精度损失。

**噪声加在哪里。** 输入模型把陀螺仪、加速度计噪声分别加到姿态和速度块。输出模型对速度、角速度、比力使用独立的随机游走系数，默认分别为 20、1000、500。两者都使用偏置随机游走。这里按代码的 \(\Delta t^2\) 离散化解释参数，设备手册中的连续噪声密度需要先换算。

**为什么这一段值得优化。** 把上面三行公式作用到任意矩阵 \(X\) 的每一列，就得到了 \(FX\)。新版 `propagateCovariance` 先算 \(B=FP\)，再算 \((FB^\top)^\top=FPF^\top\)。只重算三组受影响的行，保留全部互协方差。逐点采集时，这一步在一帧内可能发生上千次。

## 5. 一束激光怎样变成一行观测

### 5.1 找到一个可信的小平面

第 2 节得到预测点 \(y\)。[体素索引](../../../src/navigation/slam/Point-LIO-new/voxel_index.cpp)按每轴 \(\lfloor y_j/s_{\mathrm{index}}\rfloor\) 计算格号。以 0.5 m 为格宽，−0.01 m 在 −1 格，+0.01 m 在 0 格。查询只遍历中心格和 26 个相邻格，按距离取严格小于半径的最近五点。增大半径不会增加格数。

[`observe`](../../../src/navigation/nav_common/slam/lio_product.cpp) 依次检查下面几件事。

1. 五点 \(q_j\) 的中心是 \(\bar q=\sum_jq_j/5\)。计算散布矩阵 \(C=\sum_j(q_j-\bar q)(q_j-\bar q)^\top\)。三个特征值按 \(\lambda_0\le\lambda_1\le\lambda_2\) 排列，表示沿三个主方向的离散程度。
2. 平面应该有两个展开方向和一个很薄的方向。若 \(\lambda_1<10^{-8}\)，点几乎挤在一条线上。若 \(\lambda_0>0.1\lambda_1\)，默认认为平面太厚。两种情况都跳过。
3. 以 \(q_j^\top\) 为矩阵 \(D\) 的各行，最小二乘求 \(Du\approx-\mathbf1\)。若 \(\|u\|>10^{-6}\) 且 \(|u^\top\bar q+1|<0.1\)，用 \(n=u/\|u\|,\ d=1/\|u\|\)。否则用最小特征值的单位特征向量作 \(n\)，令 \(d=-n^\top\bar q\)。后一种写法也能表示过原点的平面。
4. 对每个近邻都要求 \(|n^\top q_j+d|\le0.1\) m。对当前点还要求 \(\|s\|>81e^2\)，其中 \(e=n^\top y+d\)。后一条是实现里按米制数值计算的经验筛选条件。前者检验邻域自身，后者检验当前点与平面是否相称。

### 5.2 从有符号距离推导雅可比

平面满足 \(n^\top y+d=0\)，\(n\) 是单位法向，\(d\) 是平面常数。代入当前估计，得到带符号的距离 \(e=n^\top(Rs+p)+d\)。理想距离为零，所以交给滤波器的残差是 \(z=0-e\)。

给位置加一个小位移，给姿态右乘一个小旋转。用第 3 节的近似展开。

$$
\begin{aligned}
y'&=R\operatorname{Exp}(\delta\theta)s+p+\delta p\\
  &\approx y+\delta p-R[s]_\times\delta\theta,\\
e'&\approx e+n^\top\delta p-n^\top R[s]_\times\delta\theta.
\end{aligned}
$$

令 \(e'\) 接近零，便有 \(H\delta x\approx z\)。

$$
H=\begin{bmatrix}n^\top&-n^\top R[s]_\times&0_{1\times(N-6)}\end{bmatrix},
\qquad z=-e.
$$

这就是 `Observation::h` 只存六列的原因。\(N\) 为 24 或 30。若把法向和常数同时反号，\(H,z\) 也一起反号，最终修正不变。**只反转其中一项会把估计推离墙面。**

回到开篇那堵墙，取 \(n=(1,0,0)^\top\)，\(d=-4\)。若 \(R=I\)，点在机体系为 \(s=(4.1,1,0)^\top\)，位置为零，则位姿六列是 \([1,0,0,0,0,-1]\)。向左移 1 cm 或绕 z 轴正转约 0.01 rad，都能让这个点的 x 坐标减小约 1 cm。滤波器要靠更多朝向、不同力臂的点和先验不确定性区分这两种解释。

## 6. 怎样把一行观测变成整个状态的修正

### 6.1 从标量增益到矩阵增益

预测协方差记为 \(P^-\)。一组 m 个点的残差组成 \(z\)，各行拼成 \(H\)，测量协方差为 \(V=\sigma_L^2 I_m\)。当预测误差和测量噪声独立时，线性化后的滤波更新可以写成一个加权最小二乘问题。

$$
\min_{\delta x}
\delta x^\top(P^-)^{-1}\delta x
+(z-H\delta x)^\top V^{-1}(z-H\delta x).
$$

第一项限制估计偏离预测太远，第二项希望点贴近平面。对增量求导并令导数为零，可以写成卡尔曼增益形式。这里的逆矩阵用于表达数学关系。

$$
\begin{aligned}
S &= HP^-H^\top+V,\qquad K=P^-H^\top S^{-1},\\
\delta x &= Kz,\qquad P^+=(I-KH)P^-,\\
x^+ &= x^-\boxplus\delta x .
\end{aligned}
$$

\(S\) 衡量本来就可能出现多大的残差。\(P^-H^\top\) 把一维测距信息传到有关联的状态上。以只测 x 位置为例，速度增益是 \(P_{v_x,p_x}/(P_{p_x,p_x}+\sigma_L^2)\)。这个互协方差为零时，此次观测不会直接修正速度。

在开篇一维例子里，\(P^-=0.04\)，\(V=0.01\)，\(H=1\)，\(z=-0.10\)。算出 \(K=0.8\)，位置增量 −0.08 m，后验方差为 \(0.2\times0.04=0.008\) m²。把测量标准差改为 20 cm 再算，增益降为 0.5，只修正 5 cm。

### 6.2 代码为什么一行一行算

同一时间组的点共用一个线性化位姿。用 \(h_i\) 表示第 i 行雅可比的转置，先令 \(\Delta=0,\ P=P^-\)。[`correct`](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 每行执行

$$
\begin{aligned}
u &= Ph_i,\qquad s_i=h_i^\top u+\sigma_i^2,\\
\Delta &\leftarrow \Delta+u\,(z_i-h_i^\top\Delta)/s_i,\\
P &\leftarrow P-uu^\top/s_i.
\end{aligned}
$$

分母只有一个数。括号里的 \(h_i^\top\Delta\) 是之前各行已经解释的部分。若两个相同的点都说“偏了 10 cm”，第一行已经修了 8 cm，第二行就只剩 2 cm 要解释。在同一线性化点、各行噪声独立的假设下，这与整组更新等价。最后 `inject` 只把累计误差注入一次。逐行处理和反复重找近邻、重新线性化是两种不同操作。

### 6.3 为什么 1200 个点能压成六行

去掉全零列后，几何雅可比 \(H_6\) 只有六列。如果行数超过六，[`compressObservation`](../../../src/navigation/slam/Point-LIO-new/filter.cpp) 对它做 QR 分解。

$$
U^\top H_6=\begin{bmatrix}T\\0\end{bmatrix},\qquad
U^\top z=\begin{bmatrix}z_1\\z_2\end{bmatrix}.
$$

\(U\) 正交，\(T\) 是六行上三角矩阵。旋转后的残差平方和等于 \(\|z_1-T\delta x_{\mathrm{pose}}\|^2+\|z_2\|^2\)。第二项与状态无关，舍去它不会改变最优增量。等方差独立噪声经过正交变换仍是等方差独立噪声。若将来给每个点不同的方差，应先按标准差缩放对应的行和残差，也就是白化。压缩不会凭空增加约束，只有一面墙时仍可能退化。

## 7. 输出模型怎样处理 IMU 饱和

在真实 IMU 时刻，输出模型把读数和预测读数相减。下式中的量都在 IMU 坐标系。

$$
z_\omega=\omega_m-(\hat\omega+\hat b_g),\qquad
z_a=a_m-(\hat f+\hat b_a).
$$

以陀螺仪 x 轴为例，雅可比在角速度 x 和陀螺仪偏置 x 两列各填 1，其余为零。一行就可以复用第 6 节的 `correct`。两个量都能解释相同的读数，要靠各自的过程噪声、已有协方差和几何观测来分配修正。

假设初始角速度与偏置的方差都是 1，没有交叉项，测量方差为 0.1。若残差为 0.21 rad/s，则 \(S=1+1+0.1=2.1\)，两项分别增加 \(0.21/2.1=0.1\) rad/s。这也是[饱和测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)中检查的数值。

读数绝对值达到设定量程的 **99%** 即跳过该轴。默认陀螺仪门限是 \(0.99\times35=34.65\) rad/s。若读数为 (36, 0.2, 0.3)，x 轴不产生观测行，y、z 轴仍可更新。首样本饱和时，对应角速度轴初值为零，比力轴初值来自静止假设 \(-R^\top g\)。运行中跳过饱和轴时保留预测，不强制把该轴清零。持续饱和且缺少几何约束时，估计仍会漂移。

## 8. 点如何去畸变，何时写入地图

设第 i 个点时刻的位姿为 \((R_i,p_i)\)，扫描末位姿为 \((R_e,p_e)\)。用位姿历史先把各点送到世界系，再统一表达到扫描末机体系。

$$
y_i=R_i s_i+p_i,\qquad
s_i^{e}=R_e^\top(y_i-p_e),\qquad
y_i^{\mathrm{out}}=R_e s_i^{e}+p_e .
$$

这里 \(s_i\) 表示第 i 个机体系点。对 Point-LIO，几何更新已经发生在各个时间组，扫描末不会重复做一次整帧滤波。上式最后一步还原出逐时刻的世界点。若车沿 x 轴移动了 0.1 m，一开始在前方 4 m 的静止墙点，到扫描末在车前 3.9 m。直接拿最初的 4 m 加上末端位移会把墙画到 4.1 m。

| 状态 | 触发条件 | 地图和下游处理 |
| --- | --- | --- |
| `kInitializing` | 无先验时的建图首帧 | 建立第一批地图点，尚未验证配准 |
| `kTracking` | 整帧累计有效点数达到 `min_matches` | 建图模式融合点，默认有效到帧末后 100 ms |
| `kDegraded` | 有地图但整帧有效点不足 | 不写入新地图，有效期止于帧末。已经发生的单点修正不会回滚 |
| `kLost` | 位姿或线速度数值异常 | 不写地图，需重新初始化 |

公共地图用 `voxel_size_m` 去重，已有格的代表点可以被后来观测替换。新索引只在首次插入该地图格时收到点，用自己的 `index_resolution_m` 划分搜索格。因此地图快照和索引内的坐标可能不同。定位模式下先验保持固定。

## 9. 第一次运行与排错

在仓库根目录执行下列命令。基准程序会自己生成雷达点和 IMU 样本，无需接硬件。标准输出是逐帧 CSV，终端中显示分组耗时和误差摘要。

```bash
bash scripts/autoBuild.sh project
result_dir=$(mktemp -d)
./bin/tools/benchmark_pointlio > "$result_dir/input.csv"
sed 's/imu_model: input/imu_model: output/' config/slam/pointlio.yaml > "$result_dir/output.yaml"
./bin/tools/benchmark_pointlio "$result_dir/output.yaml" > "$result_dir/output.csv"
head -n 4 "$result_dir/input.csv"
```

第一列 `shift_m` 是给三面墙各轴增加的平移。`group` 是同一时刻的点数。`frame` 从 0 开始。`ms` 只统计 `localize` 调用，`error_m` 是估计位置与真值之间的欧氏距离，`error_rad` 是姿态的相对转角。最后一列是地图点数。每组首帧初始化，其余帧若未跟踪，程序会报出帧号。单次运行每组会输出一条摘要。P50 是中位数，P95 是按耗时从小到大排列后第 95 百分位的值，能反映较慢帧的代价。

**第一个练习**是比较 `group=1` 和 `group=1200`。点数一样，前者一帧有 1200 个雷达时刻，后者只有一个。比较耗时前先确认时间分组。不要把实测点的偏移量全部改成零来提速，那会丢失运动信息。

**第二个练习**是用真实文件替换合成场景。按 [CLI 文件格式](../../../src/navigation/nav_common/slam/README.md)准备连续两帧，再运行 `./bin/tools/pure_nav_slam_cli --algorithm pointlio scan_001.txt scan_002.txt`。不带扫描文件时 CLI 只做初始化。实机输入步骤见 [Point-LIO 实机测试](../getting-started/POINTLIO_LIVE_TEST.md)。

| 看到的现象 | 先做哪一项检查 | 理由 |
| --- | --- | --- |
| 静止时速度持续增大 | 检查 \(Rf+g\) 是否接近零，核对 g 与 m/s² | 错误加速度会积分成速度误差 |
| 原地旋转时墙面分层 | 看各点偏移量、IMU 覆盖范围和外参方向 | 时间误差造成的横向误差随量程放大 |
| 连续降级 | 先看五近邻和拟合门限，再看全帧有效点数 | 没有合格的观测时调量测方差不起作用 |
| 长走廊沿走向漂移 | 检查能否同时看到端墙或拐角 | 平行墙的法向难以约束沿墙平移 |
| 地图点数跳变，位姿却很平滑 | 比较两组 `shift_m`，检查坐标是否贴着格界 | 浮点位移很小，向下取整的格号仍可改变 |

## 10. 新旧实现对照与性能

### 先看比较条件

对比仓库原版 `4f7c9e1`、首次独立模板版 `0c72e69` 和分块传播版 `5d887ca`。三者链接[同一份基准程序](../../../src/navigation/nav_common/test/slam/benchmark_pointlio.cpp)，使用 GCC 11.4、Eigen 3.4、Release `-O3 -DNDEBUG`，在 Intel Core Ultra 7 255HX 上固定到逻辑 CPU 4 串行测量。轮次交替正反顺序。每个模型、每种分组和场景各跑 5 轮，每轮 50 帧，前 10 帧预热。表中 P50、P95 来自合并后的 200 个计时样本。单次命令摘要只统计本轮的 40 个样本。

每帧 100 ms，1200 点来自三面互相垂直的平面，法向加入幅值 1 mm 的确定性扰动。IMU 为 200 Hz。初始姿态为单位旋转，真值为 \(p_x(t)=0.04t^2\) m、偏航角 \(0.35t\) rad。每个点都用自己的真值位姿和配置外参反变换。时间包含匹配、滤波、配准和内部地图更新，不包含生成输入、额外读取地图快照、写 CSV、驱动或显示。

### 场景平移 2 cm 后的结果

下面将场景沿三个轴各平移 0.02 m。单位为毫秒每帧，越小越快。加速比为原版 P50 除以优化后 P50。

| 模型 | 同刻点数 | 原版 P50 | 模板优化前 P50 | 优化后 P50 | 原版 → 优化后 P95 | 加速比 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| input | 1 | 7.34 | 5.09 | 2.15 | 9.33 → 2.86 | 3.41× |
| input | 12 | 2.00 | 1.74 | 1.48 | 2.79 → 1.75 | 1.35× |
| input | 1200 | 1.53 | 1.21 | 1.17 | 2.27 → 1.36 | 1.31× |
| output | 1 | 11.36 | 8.44 | 2.61 | 12.98 → 2.81 | 4.36× |
| output | 12 | 2.38 | 2.17 | 1.67 | 3.00 → 1.81 | 1.43× |
| output | 1200 | 1.62 | 1.31 | 1.24 | 1.92 → 1.44 | 1.31× |

逐点传播最频繁时，单看本次分块优化，输入模型从 5.09 降到 2.15 ms，输出模型从 8.44 降到 2.61 ms。同刻点越多，传播次数越少，整帧时间里近邻搜索和平面拟合占比就越大。

### 位姿一致到什么程度

新旧差衡量两个版本彼此有多近。真值误差衡量估计有多准。下表前两列比较原版和分块版所有帧的最大差，最后一列比较两者对真值的误差。位置均方根误差为 \(\sqrt{\sum_{i=1}^{M}\|\hat p_i-p_i^{\mathrm{true}}\|^2/M}\)，取预热后各组的范围。

| 场景 | 最大位置差 | 最大姿态差 | 同帧地图点数最大差 | 原版 / 分块版位置均方根误差范围 |
| --- | ---: | ---: | ---: | --- |
| 平移 2 cm | 0.00137 mm 以内 | 0.000002 rad 以内 | 0 | 0.0022–0.0134 / 0.0021–0.0135 mm |
| 墙面贴格界 | 0.0858 mm 以内 | 0.000056 rad 以内 | 245 | 0.0185–0.0318 / 0.0171–0.0325 mm |

所有组合都从初始化进入跟踪。单独用 15000 个随机地图点对 20000 个查询位置做近邻对照，按距离排序后，两版返回的近邻距离全部一致。该抽样没有覆盖所有格界和等距情况。

原版会丢弃不超过 \(10^{-7}\) rad 的旋转，新版保留这些转动。近邻查询的浮点精度、等距点选择、矩阵计算顺序也有差异。默认格宽 0.2 m 时，3.99999 m 在第 19 格，4.00001 m 在第 20 格。墙恰好在 4 m 附近时，微小偏差会改变去重和后续关联。平移后的点数一致也不能证明所有点坐标完全相同。

只比较分块优化前后，全部场景的最大位置差小于 \(7\times10^{-13}\) m，地图点数逐帧相同。[自动测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)还用完整的 \(FPF^\top\) 和整组增益作独立对照。

**适用范围。** 这些数字反映本机这组短时、几何充足、理想 IMU 的合成输入。真实传感器还有时钟误差、偏置漂移、反射异常和动态物体。这里没有测量实车精度、峰值内存或长时间稳定性。不同分组的采点时刻也不同，只在相同分组内比较版本。

## 附录 · 参数和源码速查

### 上游原名与当前适配对应

从 [state.hpp](../../../src/navigation/slam/Point-LIO-new/state.hpp) 查看两种状态的成员和误差块位置。
[filter.cpp](../../../src/navigation/slam/Point-LIO-new/filter.cpp) 根据工厂选择实例化
`Ikfom<InputState>` 或 `Ikfom<OutputState>`，两者共用 [ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 中的传播和观测更新。
下表是语义对应与实现路径，不宣称数值可以不经单位/离散化核对直接复制。

| 上游配置原名 | 当前配置/状态 | 对应关系与限制 |
| --- | --- | --- |
| `mapping.gyr_cov_input` | `noise.gyro_variance` | input-state 陀螺过程噪声方向，填 Q 的旋转块 |
| `mapping.acc_cov_input` | `noise.acceleration_variance` | input-state 加速度过程噪声方向，填速度块 |
| `mapping.b_gyr_cov` / `mapping.b_acc_cov` | `noise.gyro_bias_variance` / `noise.acceleration_bias_variance` | 偏置过程噪声 |
| `mapping.lidar_meas_cov` | `solver.measurement_variance` | 每行点面残差的方差，观测行数变化时含义不变 |
| `mapping.extrinsic_R` / `mapping.extrinsic_T` | `frames.lidar_in_base.orientation_xyzw` / `position_m` | 旋转矩阵与四元数表示不同，必须核对变换方向 |
| `mapping.plane_thr` / `mapping.match_s` | 项目 `matching.*` | 体素近邻、平面阈值与基于量程的点面门限 |
| `mapping.acc_cov_output` / `mapping.gyr_cov_output` / `mapping.imu_meas_acc_cov` / `mapping.imu_meas_omg_cov` | 输出模型的默认常量 | 角速度和比力的随机游走与 IMU 量测噪声 |
| `mapping.satu_acc` / `mapping.satu_gyro` / `mapping.extrinsic_est_en` | `solver.acceleration_saturation_mps2` / `solver.gyro_saturation_rps` | 输出模型逐轴屏蔽饱和观测，雷达外参固定标定 |

24 维误差状态由位置、旋转、雷达外参旋转与平移、速度、两种偏置和重力八个三维局部块组成。
30 维输出状态在速度后插入角速度和比力，重力在两个偏置之前。导航接口从中读取位姿、速度和角速度。

当前配置见[ `config/slam/pointlio.yaml` ](../../../config/slam/pointlio.yaml)。下表保留配置键的大小写与层级，默认值是仓库示例，实机需要按标定设置。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `pointlio` | 工厂选择标识，必须与加载器支持的算法一致。 |
| `frames.initial_pose.position_m` | `[0.0, 0.0, 0.0]` | 三维平移 m，initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.initial_pose.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]，旋转方向由父配置块决定，不能填欧拉角。 |
| `frames.lidar_in_base.position_m` | `[-0.011, -0.02329, 0.04412]` | 三维平移 m，initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.lidar_in_base.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]，旋转方向由父配置块决定，不能填欧拉角。 |
| `imu.gravity_mps2` | `9.80665` | 重力模长 m/s²，须与驱动单位和惯性模型一致。 |
| `imu.max_gap_s` | `0.05` | IMU 相邻采样允许间隔 s，超限属时序问题而非量测噪声。 |
| `map.voxel_size_m` | `0.2` | 公共地图的去重体素边长，单位 m。 |
| `map.index_resolution_m` | `0.5` | 点面匹配时用于查找近邻的体素边长，单位 m。 |
| `map.max_points` | `200000` | 公共匹配地图点数预算，影响内存与保留范围。 |
| `matching.max_distance_m` | `1.0` | 最近邻匹配最大距离 m，大值增多候选也增大错误关联风险。 |
| `matching.plane_tolerance_m` | `0.1` | 项目平面拟合容差 m，不保证与上游同名/近名判据完全等价。 |
| `matching.plane_eigenvalue_ratio` | `0.1` | 局部协方差特征值平面性门限，无量纲，越严格越少几何量测。 |
| `matching.min_matches` | `6` | 整帧进入跟踪状态的匹配总数门限，单个时间组只需一个有效点即可修正。 |
| `state.validity_ms` | `100.0` | 状态有效期 ms，不是更新频率。 |
| `solver.imu_model` | `input` | 可设为 `output`，用 IMU 校正运动状态。 |
| `solver.gyro_saturation_rps` | `35` | 输出模型的角速度量程，rad/s。 |
| `solver.acceleration_saturation_mps2` | `29.41995` | 输出模型的比力量程，m/s²。 |
| `solver.measurement_variance` | `0.01` | 米制点面残差量测方差 m²，小值更信任平面约束。 |
| `solver.initial_covariance` | `1.0` | 初始化协方差对角缩放，状态含 m/rad/速度等混合单位，不能当单一物理方差。 |
| `noise.gyro_variance` | `0.0001` | 传入滤波过程噪声矩阵的陀螺噪声系数，具体离散化由后端 predict 实现，不再平方。 |
| `noise.acceleration_variance` | `0.01` | 传入过程噪声矩阵的加速度噪声系数，不再平方，不要与标准差配置混用。 |
| `noise.gyro_bias_variance` | `1e-06` | 陀螺偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |
| `noise.acceleration_bias_variance` | `1e-06` | 加速度偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |

### 仓库实现与配置

- [模板滤波器](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp)
- [整组更新对照、微小转动与饱和测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)
- [产品装配](../../../src/navigation/slam/Point-LIO-new/product.cpp)和[参数解析](../../../src/navigation/slam/Point-LIO-new/parameters.cpp)
- [近邻与模型配置测试](../../../src/navigation/nav_common/test/slam/test_pointlio_product.cpp)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: pointlio`，实际参数见 [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml)。产品使用增量体素索引做逐点时间组匹配，默认选 `input`，支持切换 `output`。先验地图提供从初始位姿开始的局部匹配。

返回[算法目录](../learning/ALGORITHMS.md)。
