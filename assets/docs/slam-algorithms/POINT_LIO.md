# Point-LIO 的流形状态建模与逐测量递推

> **一句话看懂：** 传统 LIO 等整帧激光扫描攒完（比如 100 ms）再统一更新一次状态，剧烈晃动或 IMU 爆量程时容易崩；**Point-LIO 把角速度和加速度也放进估计状态，每来一个激光点或一条 IMU 样本就立刻递推更新一次**，抗高动态冲击、也能跳过饱和轴继续定位。

给定截至 \(t_k\) 的激光点和惯性测量单元（IMU）读数，如何估计下一条测量到来时的姿态、位置、速度和传感器偏置？Point-LIO 把角速度和比力也放进状态，让运动模型在任意相邻测量间传播，让每个激光点或 IMU 样本提供一次校正机会。**下标 \(k\) 计数的是测量事件，一帧扫描可以包含上千个 \(k\)。**

全文要推导的是同一个递推。带横线的量表示已融合当前观测的后验，带帽的量表示尚未融合新观测的预测。中间的 \(P^\star\) 特意单列出来，因为它和最终的 \(\bar P\) 使用不同的局部坐标。

$$
(\bar x_k,\bar P_k)
\overset{\ \Delta t_k\ }{\longrightarrow}
(\hat x_{k+1},\hat P_{k+1})
\overset{\ r,H,V\ }{\longrightarrow}
(\delta x^\star,P^\star)
\overset{\ \boxplus,J\ }{\longrightarrow}
(\bar x_{k+1},\bar P_{k+1}).
$$

## 先读来源：论文与实现关系

正文以 [Point-LIO 论文](https://doi.org/10.1002/aisy.202200459)的[仓库预印本](../research/papers/point-lio.pdf)第 4 节为准。下表中的式号均指该预印本。为了能把每一列雅可比与状态对上，第 1 至 7 节保持论文的变量顺序，第 8 节再换到[当前模板实现](../../../src/navigation/slam/Point-LIO-new)和[公共 SLAM 层](../../../src/navigation/nav_common/slam)的顺序。

| 预印本 | 本文 | 要推导的量 |
| --- | --- | --- |
| 第 4.1 节，式 (1) | 第 1 节 | 如何度量两个状态之差 |
| 第 4.2.1 节，式 (2)–(4) | 第 2 节 | 连续运动、随机过程和离散转移 \(\Phi_k\) |
| 第 4.2.2 节，式 (5)–(8) | 第 3 节 | 激光隐式约束与 IMU 显式测量 |
| 第 4.3.1 节，式 (9)–(11) | 第 4 节 | 预测均值、误差转移 \(F_x,F_w\) 与预测协方差 |
| 第 4.3.2 节，式 (12)–(16) | 第 5 节 | 残差 \(r\)、状态雅可比 \(H\) 与等效噪声 \(V\) |
| 第 4.3.3 节，式 (17)–(24) | 第 6 节 | 最大后验估计、卡尔曼增益与协方差重投影 |
| 算法 1、第 4.4 节 | 第 7 节 | 完整事件循环与跨两步的数值验算 |

旋转微分还可对照 [IKFoM 论文](../research/papers/ikfom.pdf)的表 III 和式 (57)。坐标变换与矩阵运算见[建模基础](../learning/MODELING.md)，导航系统中的定位接口见[定位总览](../navigation/LOCALIZATION.md)。运行方法和新旧版本的性能对照在第 9、10 节。“原版”指仓库 `main` 的 `4f7c9e1`。

## 1. 状态空间与局部误差

### 1.1 坐标系、物理量和状态顺序

论文取第一时刻的 IMU 系为全局系 \(G\)，当前 IMU 系为机体系 \(I\)，另记雷达系为 \(L\)。约定 \(R_{AB}\) 把 B 系向量转到 A 系。写 \(R=R_{GI}\)，\(p\) 是 IMU 原点在 G 系的位置。任一机体系点 \(s\) 在世界中的坐标是 \(Rs+p\)。

把论文式 (4) 的状态先列出来。用 \(f\) 表示论文的 \({}^{I}a\)，即加速度计理想输出的**比力**，用 \(\mathcal F\) 表示论文的状态变化率函数。下文元组按列堆叠。

$$
x=(R,p,v,b_g,b_a,g,\omega,f)\in\mathcal M
=SO(3)\times\mathbb R^{21},\qquad \dim\mathcal M=24.
$$

| 块号 | 状态 | 物理含义 | 局部误差及单位 |
| --- | --- | --- | --- |
| 1 | \(R\) | 从 I 系到 G 系的姿态 | \(\delta\theta\)，机体系小转角，rad |
| 2 | \(p\) | G 系位置 | \(\delta p\)，m |
| 3 | \(v\) | G 系速度 | \(\delta v\)，m/s |
| 4、5 | \(b_g,b_a\) | I 系陀螺仪和加速度计偏置 | \(\delta b_g,\delta b_a\)，rad/s、m/s² |
| 6 | \(g\) | G 系重力向量 | \(\delta g\)，m/s² |
| 7、8 | \(\omega,f\) | I 系角速度和比力 | \(\delta\omega,\delta f\)，rad/s、m/s² |

旋转矩阵要满足 \(R^\top R=I_3,\ \det R=1\)，只有三个独立自由度。直接给九个元素加增量会破坏约束。式 (1) 在每个估计处选三维局部坐标表示旋转误差，其余七个向量照常相加。

### 1.2 式 (1) 的加减法与误差方向

把七个欧氏量拼成 \(u\)，令 \(x=(R,u)\)。\(\boxplus\) 把切空间的增量注入状态，\(\boxminus\) 给出从右侧参考状态到左侧目标状态的局部增量。

$$
\begin{aligned}
(R,u)\boxplus(\phi,d)&=(R\operatorname{Exp}(\phi),u+d),\\
(R_1,u_1)\boxminus(R_2,u_2)
&=(\operatorname{Log}(R_2^\top R_1),u_1-u_2).
\end{aligned}
$$

因此 \(x=\hat x\boxplus\delta x\) 与 \(\delta x=x\boxminus\hat x\) 在局部互逆。本文始终采用**右扰动**，即 \(R=\hat R\operatorname{Exp}(\delta\theta)\)。误差向量与其在参考状态处的协方差为

$$
\delta x=(\delta\theta,\delta p,\delta v,\delta b_g,\delta b_a,\delta g,\delta\omega,\delta f)
\in\mathbb R^{24},\qquad
P=\mathbb E[(\delta x-\mathbb E\delta x)(\delta x-\mathbb E\delta x)^\top].
$$

\(P\) 是 \(24\times24\) 矩阵。对角块记录各自的不确定性，交叉块记录两组误差的相关性。后面会看到，激光观测能修正速度的关键就是位置与速度的交叉块。

### 1.3 后续推导要用的旋转恒等式

定义 \([a]_\times b=a\times b\)，\(( [a]_\times )^\vee=a\)。记 \(A=[\phi]_\times,\ \theta=\|\phi\|\)。指数映射由 Rodrigues 公式给出，主值对数映射在 \(0<\alpha<\pi\) 时可按下式计算。

$$
\begin{aligned}
\operatorname{Exp}(\phi)&=I_3+\frac{\sin\theta}{\theta}A+
\frac{1-\cos\theta}{\theta^2}A^2,\\
\alpha&=\arccos\frac{\operatorname{tr}(R)-1}{2},\qquad
\operatorname{Log}(R)=\frac{\alpha}{2\sin\alpha}(R-R^\top)^\vee .
\end{aligned}
$$

零角度取极限，接近 \(\pi\) 时需要单独提取旋转轴。本文只在局部展开对数。小扰动满足 \(\operatorname{Exp}(\epsilon)\simeq I_3+[\epsilon]_\times\)。若已有一段有限转动 \(\phi\)，则要用指数映射的右雅可比 \(J_r\) 将旋转向量的加法换成右乘。

$$
\begin{aligned}
\operatorname{Exp}(\phi+\epsilon)
&=\operatorname{Exp}(\phi)\operatorname{Exp}(J_r(\phi)\epsilon)
+O(\|\epsilon\|^2),\\
J_r(\phi)&=I_3-\frac{1-\cos\theta}{\theta^2}A+
\frac{\theta-\sin\theta}{\theta^3}A^2 .
\end{aligned}
$$

还会用到 \(E^\top\operatorname{Exp}(a)E=\operatorname{Exp}(E^\top a)\)，以及两个小旋转相乘后一阶近似为旋转向量相加。第 4 节用这些关系传播误差，第 6 节用它们更换后验的参考姿态。

## 2. 从连续运动到离散状态转移

记截至 \(t_k\) 的全部观测为 \(\mathcal Y_k\)。假设给定当前状态后，下一状态只依赖当前状态和这一步的独立过程噪声，且新测量只依赖测量时刻的状态和已知地图。贝叶斯滤波就分为预测与校正两步。

$$
\begin{aligned}
p(x_{k+1}\mid\mathcal Y_k)
&=\int_{\mathcal M}p(x_{k+1}\mid x_k)\,p(x_k\mid\mathcal Y_k)\,\mathrm d x_k,\\
p(x_{k+1}\mid\mathcal Y_{k+1})
&\propto p(y_{k+1}\mid x_{k+1})\,p(x_{k+1}\mid\mathcal Y_k).
\end{aligned}
$$

第一行需要转移模型，第二行需要观测模型。Point-LIO 使用扩展卡尔曼滤波（EKF），在参考状态附近用高斯分布描述误差，通过一阶线性化近似这两步。第 2、3 节建立这两个概率模型，第 4 至 6 节把概率递推化成均值和协方差的递推。

### 2.1 式 (2) 的运动模型

根据角速度的机体系表达和比力的定义 \(f=R^\top(\dot v-g)\)，有

$$
\begin{aligned}
\dot R&=R[\omega]_\times,& \dot p&=v,&
\dot v&=Rf+g,& \dot g&=0,\\
\dot b_g&=n_{bg},&\dot b_a&=n_{ba},&
\dot\omega&=w_\omega,&\dot f&=w_f .
\end{aligned}
$$

第一行是刚体运动学。静止且坐标轴对齐时，若 \(g=(0,0,-9.80665)^\top\) m/s²，理想加速度计读到 \(f=(0,0,9.80665)^\top\) m/s²，二者在 \(Rf+g\) 中抵消。初始系有倾斜时应使用 \(f=-R^\top g\)。

第二行是统计假设。偏置缓慢游走，角速度和比力也各用一阶随机过程描述。例如 \(\omega(t+h)=\omega(t)+\int_t^{t+h}w_\omega(\tau)\,\mathrm d\tau\)。即使不同时段的驱动噪声独立，相邻角速度仍共享前一时刻积累的运动信息，这就是论文所说的时间相关性。给定上一步的状态，短时间内 \(\omega,f\) 的预测均值保持不变，而允许变化的幅度由过程噪声决定。把四个相互独立的三维驱动项堆叠起来，在离散步内记作

$$
w_k=(n_{bg},n_{ba},w_\omega,w_f)_k\sim\mathcal N(0,Q_k),\qquad
Q_k=\operatorname{diag}(Q_{bg},Q_{ba},Q_\omega,Q_f).
$$

这里的 \(w_\omega,w_f\) 描述**真实运动可能变化多少**。第 3 节的 \(n_g,n_a\) 描述**传感器读数偏离真实运动和偏置之和多少**。这两组噪声分别进入预测和校正。这样的建模允许在某一轴读数饱和时仍然传播该轴状态。

### 2.2 式 (3)–(4) 的事件离散化

取按时间排序的两个相邻测量，令 \(h=\Delta t_k=t_{k+1}-t_k\)，单位为秒。对欧氏量用步初导数作一阶积分，对姿态按步内恒角速度积分。得到一个从流形到流形的函数

$$
\begin{aligned}
\mathcal F(x,w)&=(\omega,v,Rf+g,n_{bg},n_{ba},0_3,w_\omega,w_f),\\
x_{k+1}&=\Phi_k(x_k,w_k)
=x_k\boxplus\big(h\,\mathcal F(x_k,w_k)\big).
\end{aligned}
$$

例如 \(p_{k+1}=p_k+h v_k\)，\(v_{k+1}=v_k+h(R_k f_k+g_k)\)。本步的速度变化在下一步才进入位置。若改用带 \(\tfrac12 h^2(R_k f_k+g_k)\) 的位置积分，第 4 节的状态转移矩阵也必须随之改变。

## 3. 从传感器读数建立两类测量方程

### 3.1 式 (5)–(6) 的激光点面约束

雷达在采样时刻测得 \(p^L_m\)。使用已标定外参把它变到机体系。为简化符号，下文 \(s\) 始终指带噪声的机体系点。

$$
s=R_{IL}p^L_m+t_{IL}=s_{\mathrm{true}}+n_L,\qquad
n_L\sim\mathcal N(0,\mathcal R_L).
$$

若点噪声最初给在 L 系，则 \(\mathcal R_L=R_{IL}\mathcal R_L^{(L)}R_{IL}^\top\)。设地图局部平面上有一点 \(q\)，单位法向为 \(n\)，二者都在 G 系。真实点 \(R(s-n_L)+p\) 应满足平面方程，于是

$$
0=h_L(x,n_L)=n^\top\big(R(s-n_L)+p-q\big).
$$

这是一个标量隐式观测。左侧零表示点落在平面上，右侧有符号距离以米计。预测位姿决定去哪片地图找 \(n,q\)。一次线性化期间固定关联和平面，暂不计入地图本身的误差。若近邻选错，单纯减小点噪声方差会放大错误约束。

**坐标验算。** 雷达和 IMU 对齐，雷达在 IMU 前方 0.1 m，读到正前方 2 m 的点，则 \(s=(2.1,0,0)^\top\)。车位于 \((1,2,0)\)，绕世界 z 轴正转 90°，点落在 \((1,4.1,0)\)。外参平移已在第一步计入。

### 3.2 式 (7)–(8) 的 IMU 观测与统一记号

陀螺仪测得角速度加偏置，加速度计测得比力加偏置。六轴读数可以直接写在等号左侧。

$$
y_I=\begin{bmatrix}\omega_m\\a_m\end{bmatrix}
=h_I(x,n_I)=
\begin{bmatrix}\omega+b_g\\f+b_a\end{bmatrix}
+\begin{bmatrix}n_g\\n_a\end{bmatrix},\qquad
n_I\sim\mathcal N(0,\mathcal R_I),\quad
\mathcal R_I=\operatorname{diag}(\mathcal R_g,\mathcal R_a).
$$

统一写作 \(y=h_{\mathrm{obs}}(x,n_{\mathrm{obs}})\)。激光取 \(y=0\)，IMU 取 \(y=y_I\)。假设给定状态与关联后，当前测量噪声与预测误差独立。这样两种传感器共用同一套贝叶斯更新，只需分别计算测量函数和导数。

## 4. 预测递推与误差转移矩阵

### 4.1 式 (9) 的名义状态预测

已知时刻 \(k\) 的后验 \((\bar x_k,\bar P_k)\)。将过程噪声置零得到一阶预测 \(\hat x_{k+1}=\Phi_k(\bar x_k,0)\)。记 \(\phi=h\bar\omega_k,\ E=\operatorname{Exp}(\phi)\)。以下不带下标的横线量均取自步初，带帽量取自步末。

$$
\begin{aligned}
\hat R&=\bar R E,& \hat p&=\bar p+h\bar v,&
\hat v&=\bar v+h(\bar R\bar f+\bar g),\\
\hat b_g&=\bar b_g,& \hat b_a&=\bar b_a,&
\hat g&=\bar g,\\
\hat\omega&=\bar\omega,&\hat f&=\bar f .
\end{aligned}
$$

### 4.2 从真实轨迹与预测轨迹之差求导

协方差描述局部误差，因而要对**传播后的两个状态之差**求导。令 \(\delta x_k=x_k\boxminus\bar x_k\)，定义

$$
\begin{aligned}
\psi(\delta x_k,w_k)&=
\Phi_k(\bar x_k\boxplus\delta x_k,w_k)\boxminus\Phi_k(\bar x_k,0),\\
\delta x_{k+1}^-&=x_{k+1}\boxminus\hat x_{k+1}
\simeq F_x\delta x_k+F_w w_k,\\
F_x&=\left.\frac{\partial\psi}{\partial\delta x_k}\right|_{0,0},\qquad
F_w=\left.\frac{\partial\psi}{\partial w_k}\right|_{0,0}.
\end{aligned}
$$

**姿态行。** 省略步初误差的下标。把真实姿态与真实角速度分别代入转移式，左乘预测姿态的转置，得到

$$
\begin{aligned}
\hat R^\top R_{k+1}
&=E^\top\operatorname{Exp}(\delta\theta)
  \operatorname{Exp}(\phi+h\delta\omega)\\
&\simeq E^\top\operatorname{Exp}(\delta\theta)E
  \operatorname{Exp}(hJ_r(\phi)\delta\omega)\\
&=\operatorname{Exp}(E^\top\delta\theta)
  \operatorname{Exp}(hJ_r(\phi)\delta\omega).
\end{aligned}
$$

取对数并丢弃两个小误差的乘积，得到
\(\delta\theta^-\simeq E^\top\delta\theta+hJ_r(\phi)\delta\omega\)。
第一项把旧误差转到步末机体系，第二项是角速度误差在本步积累的姿态误差。预印本式 (11) 的第 1 行第 7 块写作 \(hI_3\)。保留离散指数映射的导数时该块为 \(hJ_r(\phi)\)，两者在步长的一阶上相同，因为 \(hJ_r(h\bar\omega)=hI_3+O(h^2)\)。

**速度与位置行。** 在真实速度减去预测速度后，展开涉及姿态和比力的乘积，利用 \([\delta\theta]_\times\bar f=-[\bar f]_\times\delta\theta\)。

$$
\begin{aligned}
\delta v^-&=\delta v+h\left(
\bar R\operatorname{Exp}(\delta\theta)(\bar f+\delta f)-\bar R\bar f+\delta g\right)\\
&\simeq\delta v-h\bar R[\bar f]_\times\delta\theta
+h\bar R\delta f+h\delta g,\\
\delta p^-&=\delta p+h\delta v .
\end{aligned}
$$

例如静止时倾角误差 1° 会留下约 \(9.81\sin(1^\circ)=0.17\) m/s² 的水平假加速度。它先进入速度误差，再进入位置误差。这个耦合也使得后续位置观测有机会校正姿态。

### 4.3 式 (10)–(11) 的完整分块矩阵

沿第 1 节的八块顺序，以下每个 \(I,0\) 都是 \(3\times3\) 块。取 \(B=hJ_r(\phi)\)，\(C=-h\bar R[\bar f]_\times\)，\(D=h\bar R\)。偏置、角速度、比力各自保留旧误差并叠加随机增量，重力误差保持不变。用 \(G_w\) 表示增量的注入位置。

$$
F_x=
\begin{bmatrix}
E^\top&0&0&0&0&0&B&0\\
0&I&hI&0&0&0&0&0\\
C&0&I&0&0&hI&0&D\\
0&0&0&I&0&0&0&0\\
0&0&0&0&I&0&0&0\\
0&0&0&0&0&I&0&0\\
0&0&0&0&0&0&I&0\\
0&0&0&0&0&0&0&I
\end{bmatrix},\qquad
G_w=
\begin{bmatrix}
0&0&0&0\\0&0&0&0\\0&0&0&0\\
I&0&0&0\\0&I&0&0\\0&0&0&0\\
0&0&I&0\\0&0&0&I
\end{bmatrix}.
$$

\(F_x\) 为 \(24\times24\)，\(G_w\) 为 \(24\times12\)。假设步初误差与本步过程噪声独立，展开 \(\mathbb E[\delta x_{k+1}^-(\delta x_{k+1}^-)^\top]\) 时两个交叉项为零，得到

$$
\hat P_{k+1}=F_x\bar P_k F_x^\top+F_w Q_k F_w^\top.
$$

**步长放在哪里？** 预印本式 (11) 展示的噪声矩阵是上面的单位块形式 \(G_w\)。对照式 (3) 时必须统一噪声单位。若 \(w_k\) 是步内保持的变化率噪声，则 \(F_w=hG_w\)。若使用一步增量 \(\eta_k=h w_k\)，则注入矩阵就是 \(G_w\)，此时

$$
Q_{\eta,k}=h^2 Q_k,\qquad
(hG_w)Q_k(hG_w)^\top=G_w Q_{\eta,k}G_w^\top.
$$

两种写法只能计入一次步长因子。连续白噪声谱密度又有不同单位。例如 \(\dot b=n(t)\) 且 \(\mathbb E[n(t)n(s)^\top]=Q_c\delta(t-s)\) 时，一步积分的方差是 \(hQ_c\)。将器件手册参数代入前要先确定它表示哪种量。

## 5. 观测线性化与残差协方差

以下省略 \(k+1\) 下标，令 \(\delta x=x\boxminus\hat x\)。统一取**观测值减预测值**为残差 \(r=y-h_{\mathrm{obs}}(\hat x,0)\)。对右边的真实测量函数在 \((\hat x,0)\) 处展开，就能把残差写成局部误差和测量噪声的线性组合。

### 5.1 式 (12)–(13) 的激光雅可比

预测点为 \(\hat y_L=\hat R s+\hat p\)。在其附近拟合局部平面，记 \(d=-n^\top q\)。预测有符号距离为 \(e=n^\top\hat y_L+d\)，所以 \(r_L=-e\)。将真实状态代入式 (6) 并略去 \([\delta\theta]_\times n_L\) 等二阶项。

$$
\begin{aligned}
0&=n^\top\big(\hat R\operatorname{Exp}(\delta\theta)(s-n_L)
+\hat p+\delta p-q\big)\\
&\simeq e-n^\top\hat R[s]_\times\delta\theta
+n^\top\delta p-n^\top\hat R n_L,\\
r_L&\simeq H_L\delta x+D_L n_L .
\end{aligned}
$$

把各项的系数按状态顺序排列，得到一行状态雅可比和一行噪声雅可比。

$$
\begin{aligned}
H_L&=\begin{bmatrix}-n^\top\hat R[s]_\times&n^\top&0_{1\times18}\end{bmatrix},\\
D_L&=-n^\top\hat R,\qquad
V_L=D_L\mathcal R_LD_L^\top=n^\top\hat R\mathcal R_L\hat R^\top n .
\end{aligned}
$$

三维点误差沿世界系法向投影后只剩一个方差。若 \(\mathcal R_L=\sigma_L^2 I_3\)，则 \(V_L=\sigma_L^2\)。若将平面法向和常数同时反号，\(r_L,H_L,D_L\) 同时变号，修正量不变。

**从雅可比读出几何退化。** 若 \(n^\top\delta p=0\) 且 \(\delta\theta=0\)，沿墙平移不会改变残差。只有一面墙时，绕墙法向旋转也不会改变点面距离。即使堆叠很多行，只要 \(H_L\delta x=0\)，该方向就没有新增的直接几何信息。不同法向和不同力臂 \(s\) 才能进一步区分平移和旋转。

### 5.2 式 (14)–(15) 的 IMU 雅可比与饱和通道

逐项减去预测读数，便得到一个精确的线性关系。用前 9 列表示姿态、位置、速度，中间 6 列表示偏置，再跳过重力的 3 列，最后 6 列表示角速度和比力。

$$
\begin{aligned}
r_I&=\begin{bmatrix}
\omega_m-\hat\omega-\hat b_g\\
a_m-\hat f-\hat b_a
\end{bmatrix}
=\begin{bmatrix}
\delta\omega+\delta b_g+n_g\\
\delta f+\delta b_a+n_a
\end{bmatrix},\\
H_I&=\begin{bmatrix}0_{6\times9}&I_6&0_{6\times3}&I_6\end{bmatrix},\qquad
D_I=I_6 .
\end{aligned}
$$

单次陀螺仪读数只约束 \(\omega+b_g\)。若 \(\delta\omega=-\delta b_g\)，残差也不变。两者的修正比例取决于各自的先验方差、互协方差以及历史激光约束。把偏置设为慢变而让真实角速度变化更快，正是通过第 2 节的过程噪声表达这种区分。

饱和读数只说明真实读数达到或超过量程。将其当成等于上限的高斯观测，会把估计向上限拉回。用 \(M\) 从 \(I_6\) 中选取未饱和的行，实际送入更新的是

$$
r=M r_I,\qquad H=M H_I,\qquad V=M\mathcal R_I M^\top .
$$

仅去掉饱和轴对应的行，其他行可以照常更新。若没有可用行，则直接保留预测。即使某一轴没有观测，它仍可能通过交叉协方差得到其他观测的间接修正。

### 5.3 式 (16) 的统一接口

对任一种测量，将其原始噪声写成 \(\nu\sim\mathcal N(0,\mathcal R)\)。若保留 \(m\) 行观测，则

$$
r\simeq H\delta x+D_{\mathrm{obs}}\nu,\qquad
V=D_{\mathrm{obs}}\mathcal R D_{\mathrm{obs}}^\top,\qquad
r\in\mathbb R^m,\quad H\in\mathbb R^{m\times24},\quad V\in\mathbb R^{m\times m}.
$$

这里的 \(V\) 对应论文的 \(\bar R_{k+1}\)，特意换字母以区别于旋转矩阵。单个激光点 \(m=1\)，一条 IMU 读数最多 \(m=6\)。到这一步，后续求解只需知道 \(r,H,V\)。

## 6. 从贝叶斯后验推到状态和协方差更新

### 6.1 式 (17)–(19) 的最大后验问题

把过去的测量都包含在预测分布中。第 4 节给出先验，第 5 节给出似然。线性化后两者都是高斯分布。

$$
\delta x\sim\mathcal N(0,\hat P),\qquad
r\mid\delta x\sim\mathcal N(H\delta x,V),\qquad
p(\delta x\mid r)\propto p(r\mid\delta x)p(\delta x).
$$

对后验取负对数，去掉与 \(\delta x\) 无关的常数。假设 \(\hat P,V\) 正定，最大化后验等价于最小化

$$
\ell(\delta x)=
\frac12\delta x^\top\hat P^{-1}\delta x+
\frac12(r-H\delta x)^\top V^{-1}(r-H\delta x).
$$

第一项用预测的不确定性衡量偏离预测的代价，第二项用测量的不确定性衡量剩余残差。求梯度并令其为零，得到正规方程。

$$
\begin{aligned}
\nabla\ell&=\hat P^{-1}\delta x-H^\top V^{-1}(r-H\delta x),\\
\Lambda&=\nabla^2\ell=\hat P^{-1}+H^\top V^{-1}H,\qquad
\Lambda\delta x^\star=H^\top V^{-1}r .
\end{aligned}
$$

配方后 \(\ell=\tfrac12(\delta x-\delta x^\star)^\top\Lambda(\delta x-\delta x^\star)+\mathrm{const}\)。因此在**以预测状态为原点**的坐标里，后验均值为 \(\delta x^\star\)，协方差为 \(P^\star=\Lambda^{-1}\)。每个观测新增的信息量正是 \(H^\top V^{-1}H\)。

### 6.2 式 (20) 的卡尔曼增益从哪里来

直接求解上面的方程涉及 24 维矩阵。利用 \(\delta x\) 与当前测量噪声独立，可先算新息协方差 \(S=\operatorname{Cov}(r)=H\hat P H^\top+V\)。将 \(\Lambda\) 右乘 \(\hat P H^\top\) 得

$$
\Lambda\hat P H^\top
=H^\top+H^\top V^{-1}H\hat P H^\top
=H^\top V^{-1}S .
$$

左乘 \(\Lambda^{-1}\)，右乘 \(S^{-1}\)，就得到同一解的两种写法。把后者代回 \(\Lambda P^\star=I_{24}\) 可验证协方差更新。

$$
\begin{aligned}
K&=\Lambda^{-1}H^\top V^{-1}=\hat P H^\top S^{-1},\\
\delta x^\star&=Kr,\qquad
P^\star=(I_{24}-KH)\hat P
=\hat P-\hat P H^\top S^{-1}H\hat P .
\end{aligned}
$$

\(K\) 是 \(24\times m\)，所需求解的 \(S\) 只有 \(m\times m\)。单个激光点时只需除以一个标量。若第 \(j\) 个状态块没有出现在 \(H\) 中，但 \(\hat P_{j,:}H^\top\ne0\)，该块仍能被修正。数值实现也可由误差 \((I-KH)\delta x-KD_{\mathrm{obs}}\nu\) 得到等价的 Joseph 形式

$$
P^\star=(I-KH)\hat P(I-KH)^\top+KVK^\top .
$$

### 6.3 式 (21) 的状态注入

求解出的增量属于预测状态的切空间。通过第 1 节定义的加法把它送回流形。

$$
\bar x_{k+1}=\hat x_{k+1}\boxplus\delta x^\star,\qquad
\bar R=\hat R\operatorname{Exp}(\delta\theta^\star),\qquad
\bar u=\hat u+\delta u^\star .
$$

这里 \(u\) 仍表示全部欧氏量。此时均值已经位于 \(\bar x\)，而式 (20) 的 \(P^\star\) 描述的是 \(\delta x-\delta x^\star\) 在旧坐标中的波动。

### 6.4 式 (22)–(24) 的切空间重投影

下一轮预测要求的误差是 \(\delta x^+=x\boxminus\bar x\)。把 \(x=\hat x\boxplus\delta x\) 代入，记 \(\epsilon=\delta x-\delta x^\star\)，在 \(\delta x^\star\) 处做一阶展开。

$$
\begin{aligned}
c(\delta x)&=(\hat x\boxplus\delta x)\boxminus\bar x,\qquad c(\delta x^\star)=0,\\
\delta x^+&\simeq J\epsilon,\qquad
J=\left.\frac{\partial c}{\partial\delta x}\right|_{\delta x^\star},\\
\bar P_{k+1}&=J P^\star J^\top .
\end{aligned}
$$

欧氏部分直接相减，导数为单位阵。姿态部分令 \(a=\delta\theta^\star\)，用第 1.3 节的右雅可比展开。

$$
\begin{aligned}
c_\theta(a+\epsilon_\theta)
&=\operatorname{Log}\left(\operatorname{Exp}(-a)
                         \operatorname{Exp}(a+\epsilon_\theta)\right)\\
&\simeq\operatorname{Log}\left(\operatorname{Exp}(-a)
\operatorname{Exp}(a)\operatorname{Exp}(J_r(a)\epsilon_\theta)\right)\\
&=J_r(a)\epsilon_\theta,\qquad
J=\operatorname{diag}(J_r(a),I_{21}).
\end{aligned}
$$

例如 \(\bar P_{\theta v}=J_r(a)P^\star_{\theta v}\)，而 \(\bar P_{\theta\theta}=J_r(a)P^\star_{\theta\theta}J_r(a)^\top\)。只改姿态对角块会漏掉交叉项。若本次没有姿态修正，\(J_r(0)=I_3\)，这一步自然退化为恒等变换。

**核对预印本式 (23) 的方向。** 预印本右端印作 \(A(a)^{-T}\)，同页给出的定义是

$$
A(a)^{-1}=I_3-\tfrac12[a]_\times+
\left(1-\tfrac{\|a\|}{2}\cot\tfrac{\|a\|}{2}\right)
\frac{[a]_\times^2}{\|a\|^2}.
$$

按此定义，\(A(a)^{-T}\) 的一阶项为 \(+[a]_\times/2\)。从式 (1) 和式 (23) 左端的导数直接算出的一阶项为 \(-[a]_\times/2\)，对应 \(J_r(a)=A(a)^\top\)。两者互逆。本文采用上面从旧坐标到新坐标的直接推导。可以取任一单位轴 \(e_i\)，用下式检查第 \(i\) 列的方向，避免仅凭矩阵名称选取转置或逆。

$$
J_{\theta\theta} e_i=
\lim_{\tau\to0}\frac{c_\theta(a+\tau e_i)-c_\theta(a-\tau e_i)}{2\tau}.
$$

例如取 \(a=(0.2,-0.1,0.3)^\top\) rad 和 \(\tau=10^{-6}\) rad，中心差分得到第一列约为 \((0.983450,-0.151568,-0.039489)^\top\)。第二个分量的符号可以直接用于排查扰动方向。

## 7. 算法 1 的完整递推与数值验算

### 7.1 一次事件如何成为下一次的先验

给定初值 \((\bar x_0,\bar P_0)\) 和局部地图，按时间合并激光点与 IMU 样本。每个新事件都执行以下过程。

1. **传播到测量时刻。** 计算 \(h\)，按第 4 节得到 \(\hat x,\hat P\)。若两事件同刻且采用步长缩放的噪声，第二次传播取 \(h=0\)，状态和协方差保持不变。
2. **形成观测。** 对激光点，先用 \(\hat R s+\hat p\) 寻找平面，匹配成功才构造 \(r_L,H_L,V_L\)。对 IMU，抽取量程内的轴，构造 \(r_I,H_I,V_I\) 的有效子集。
3. **求后验。** 有效行数大于零时，依次计算 \(S,K,\delta x^\star,P^\star\)，注入增量并重投影。没有有效行时取 \(\bar x=\hat x,\ \bar P=\hat P\)。
4. **维护地图并继续。** 论文算法 1 对匹配成功的点用校正位姿入图，无匹配的点用预测位姿入图。IMU 事件只更新滤波器。将本次后验作为下一次传播的起点。

将第 4 至 6 节合并，有观测时一次递推的全部依赖关系如下。

$$
\begin{aligned}
\hat x_{k+1}&=\Phi_k(\bar x_k,0),\\
\hat P_{k+1}&=F_{x,k}\bar P_k F_{x,k}^\top+F_{w,k}Q_k F_{w,k}^\top,\\
r&=y-h_{\mathrm{obs}}(\hat x_{k+1},0),\quad
S=H\hat P_{k+1}H^\top+V,\\
K&=\hat P_{k+1}H^\top S^{-1},\\
\bar x_{k+1}&=\hat x_{k+1}\boxplus(Kr),\\
\bar P_{k+1}&=J(I_{24}-KH)\hat P_{k+1}J^\top .
\end{aligned}
$$

这里的 \(J\) 取决于 \(Kr\) 中的姿态增量。每次只在预测状态处线性化一次。论文第 4.4 节利用相邻点时间间隔短、单点观测维数小、IMU 观测线性的特点，省去同一观测上的反复迭代。初始位姿偏差过大或关联错误时，短时间间隔本身不能保证线性化有效。

### 7.2 激光点怎样同时修正位置和速度

![一个墙面点的预测、法向误差和位置修正](../media/point-lio-wall.svg)

墙面位于 \(x=4.00\) m，\(n=(1,0,0)^\top\)。若 \(\hat R=I_3,\hat p=0,\ s=(4.1,1,0)^\top\)，则 \(e=0.10\) m，\(r=-0.10\) m。代入第 5.1 节，按论文姿态在前的顺序，前六列为 \([0,0,-1,1,0,0]\)。向左平移 1 cm 或绕 z 轴正转约 0.01 rad 都能使这个点的 x 坐标减小约 1 cm。

为单独看清位置与速度的相关性，现假定姿态已知，只保留 \((\delta p_x,\delta v_x)\)。用国际单位制，给定预测协方差和测量方差

$$
\hat P=\begin{bmatrix}0.04&0.02\\0.02&0.09\end{bmatrix},\qquad
H=\begin{bmatrix}1&0\end{bmatrix},\qquad V=0.01 .
$$

位置预测标准差为 0.2 m，速度预测标准差为 0.3 m/s，交叉项单位为 m²/s。逐步代入第 6 节可得

$$
\begin{aligned}
S&=0.04+0.01=0.05,\qquad
K=\frac{1}{0.05}\begin{bmatrix}0.04\\0.02\end{bmatrix}
=\begin{bmatrix}0.8\\0.4\end{bmatrix},\\
Kr&=\begin{bmatrix}-0.08\\-0.04\end{bmatrix},\qquad
\bar P=(I_2-KH)\hat P
=\begin{bmatrix}0.008&0.004\\0.004&0.082\end{bmatrix}.
\end{aligned}
$$

位置修正 −8 cm，点落在 4.02 m。虽然 \(H\) 的速度列为零，速度仍修正了 −0.04 m/s，因为 \(K_v=\hat P_{vp}/S\)。这里都是欧氏量，\(J=I_2\)。

再过 0.1 s，假设匀速且暂时忽略过程噪声。将刚算出的后验送回预测式。

$$
F=\begin{bmatrix}1&0.1\\0&1\end{bmatrix},\qquad
\hat P_{\mathrm{next}}=F\bar P F^\top=
\begin{bmatrix}0.00962&0.0122\\0.0122&0.082\end{bmatrix}.
$$

位置方差从 0.008 增至 0.00962，增加量为 \(2h\bar P_{pv}+h^2\bar P_{vv}\)。即使本步过程噪声为零，已有的速度不确定性仍会传给位置。这也是传播时必须保留交叉项的原因。

### 7.3 一轴 IMU 读数怎样分配给运动和偏置

只保留 \((\delta\omega_x,\delta b_{g,x})\)。取 \(\hat P=I_2,\ H=[1,1],\ V=0.1,\ r=0.21\) rad/s。则

$$
S=2.1,\qquad K=\frac{1}{2.1}\begin{bmatrix}1\\1\end{bmatrix},\qquad
Kr=\begin{bmatrix}0.1\\0.1\end{bmatrix},\qquad
P^\star=I_2-\frac{1}{2.1}\begin{bmatrix}1&1\\1&1\end{bmatrix}.
$$

两项各增加 0.1 rad/s，互协方差变成负值。测量约束了两者之和，因此在同一读数下，角速度估计更大就对应更小的偏置。若偏置先验方差远小于角速度方差且交叉项为零，大部分修正就落在角速度上。可对照[单轴与饱和测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)。

## 8. 从论文矩阵到仓库的 C++ 模板

### 8.1 两套状态布局与初始化

论文主模型对应 `output` 的建模思路。默认 `input` 对应论文消融实验中的 IMU 输入方案。**论文的 24 维和代码默认的 24 维含义不同。** 两者都要先确认列顺序，再填写矩阵。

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

初始化采用配置位姿、世界系重力 \(g=(0,0,-g_0)^\top\) 和 \(P_0=cI_N\)，其中 \(c\) 为 `solver.initial_covariance`，\(N\) 为 24 或 30。输出模型用首个样本中未饱和的读数初始化相应运动轴。

读数绝对值达到设定量程的 **99%** 即跳过该轴。默认陀螺仪门限是 \(0.99\times35=34.65\) rad/s。若读数为 (36, 0.2, 0.3)，x 轴不产生观测行，y、z 轴仍可更新。首样本饱和时，对应角速度轴初值为零，比力轴初值来自静止假设 \(-R^\top g\)。运行中跳过饱和轴时保留预测，不强制把该轴清零。持续饱和且缺少几何约束时，估计仍会漂移。

### 8.2 从第 4 节的矩阵得到两种传播

在 [`predict`](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 中，输入模型把去偏读数代入第 4.1 节，输出模型使用估计的运动状态。把这两种情况写成一对用于积分的变量及其对状态误差的响应。

$$
\begin{aligned}
\mathrm{input}:\quad &(u_\omega,u_f)=(\omega_m-b_g,a_m-b_a),&
(\delta u_\omega,\delta u_f)&=(-\delta b_g,-\delta b_a),\\
\mathrm{output}:\quad &(u_\omega,u_f)=(\omega,f),&
(\delta u_\omega,\delta u_f)&=(\delta\omega,\delta f).
\end{aligned}
$$

名义速度用步初姿态推进。与论文式 (11) 不同，仓库原版和新模板在构造速度误差块时都使用**已推进的姿态** \(R_*=\bar R\operatorname{Exp}(\phi)\)，其中 \(\phi=h u_\omega\)。按代码列顺序，只有以下三组行偏离单位阵。

$$
\begin{aligned}
\delta p^-&=\delta p+h\delta v,\\
\delta\theta^-&=\operatorname{Exp}(-\phi)\delta\theta+hJ_r(\phi)\delta u_\omega,\\
\delta v^-&=\delta v-hR_*[u_f]_\times\delta\theta+hR_*\delta u_f+h\delta g .
\end{aligned}
$$

因此从零计数的第 15–17 列在姿态行里，输入模型填 \(-hJ_r(\phi)\)，输出模型填 \(+hJ_r(\phi)\)。同样，第 18–20 列在速度行里分别填 \(-hR_*\) 和 \(+hR_*\)。`rightJacobian` 在 \(\|\phi\|<10^{-4}\) 时用 \(I_3-[\phi]_\times/2+[\phi]_\times^2/6\)。

两版实现都计算 \(\hat P=F\bar P F^\top+h^2 Q_{\mathrm{code}}\)。这里的 \(Q_{\mathrm{code}}\) 已经铺到状态维度，与论文的 12 维驱动噪声矩阵要区分开。两种布局都给两个偏置块添加噪声。输入模型另外给姿态和速度块添加陀螺仪与加速度计噪声。输出模型给速度、角速度、比力块的默认系数依次为 20、1000、500，其中速度项是相对第 4.3 节额外加入的过程噪声。

**为什么这一段值得优化。** 把上面三行公式作用到任意矩阵 \(X\) 的每一列，就得到了 \(FX\)。新版 `propagateCovariance` 先算 \(B=FP\)，再算 \((FB^\top)^\top=FPF^\top\)。只重算三组受影响的行，保留全部互协方差。逐点采集时，这一步在一帧内可能发生上千次。

### 8.3 点和 IMU 样本的时间顺序

车以 1 rad/s 转动，若把相隔 10 ms 的两个点都用同一时刻的姿态投影，方向误差约为 0.01 rad。10 m 外的目标就可能横向错开约 10 cm。这个量级与第 7.2 节的墙面偏差相同。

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

### 8.4 从预测点拟合平面并填写观测行

论文用 ikd-Tree 搜索 5 m 内的五个近邻，要求每个近邻到拟合平面的距离都不超过 0.1 m。仓库原版用 iVox，新版用独立体素索引。以下将预测世界点记为 \(y=\hat R s+\hat p\)。[体素索引](../../../src/navigation/slam/Point-LIO-new/voxel_index.cpp)按每轴 \(\lfloor y_j/s_{\mathrm{index}}\rfloor\) 计算格号。以 0.5 m 为格宽，−0.01 m 在 −1 格，+0.01 m 在 0 格。查询只遍历中心格和 26 个相邻格，按距离取严格小于半径的最近五点。增大半径不会增加格数。

[`observe`](../../../src/navigation/nav_common/slam/lio_product.cpp) 依次检查下面几件事。

1. 五点 \(q_j\) 的中心是 \(\bar q=\sum_jq_j/5\)。计算散布矩阵 \(C=\sum_j(q_j-\bar q)(q_j-\bar q)^\top\)。三个特征值按 \(\lambda_0\le\lambda_1\le\lambda_2\) 排列，表示沿三个主方向的离散程度。
2. 平面应该有两个展开方向和一个很薄的方向。若 \(\lambda_1<10^{-8}\)，点几乎挤在一条线上。若 \(\lambda_0>0.1\lambda_1\)，默认认为平面太厚。两种情况都跳过。
3. 以 \(q_j^\top\) 为矩阵 \(D\) 的各行，最小二乘求 \(Du\approx-\mathbf1\)。若 \(\|u\|>10^{-6}\) 且 \(|u^\top\bar q+1|<0.1\)，用 \(n=u/\|u\|,\ d=1/\|u\|\)。否则用最小特征值的单位特征向量作 \(n\)，令 \(d=-n^\top\bar q\)。后一种写法也能表示过原点的平面。
4. 对每个近邻都要求 \(|n^\top q_j+d|\le0.1\) m。对当前点还要求 \(\|s\|>81e^2\)，其中 \(e=n^\top y+d\)。后一条是实现里按米制数值计算的经验筛选条件。前者检验邻域自身，后者检验当前点与平面是否相称。

把第 5 节的前两个三维块交换位置，就得到 `Observation::h` 保存的位姿六列。固定外参已用于计算 \(s\)，无需再次变换。

$$
H_{\mathrm{code}}=\begin{bmatrix}n^\top&-n^\top\hat R[s]_\times&0_{1\times(N-6)}\end{bmatrix},
\qquad z=r_L=-e.
$$

每个有效点采用相同的标量方差 \(V_L\)，由 `solver.measurement_variance` 指定。

### 8.5 同刻多点的等价更新

同一时间组的点共用一个线性化位姿，记堆叠后的残差为 \(z\)。用 \(h_i\) 表示第 i 行雅可比的转置，先令 \(\Delta=0,\ P=\hat P\)。[`correct`](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 每行执行

$$
\begin{aligned}
u &= Ph_i,\qquad s_i=h_i^\top u+\sigma_i^2,\\
\Delta &\leftarrow \Delta+u\,(z_i-h_i^\top\Delta)/s_i,\\
P &\leftarrow P-uu^\top/s_i.
\end{aligned}
$$

分母只有一个数。括号里的 \(h_i^\top\Delta\) 是之前各行已经解释的部分。若两个相同的点都说“偏了 10 cm”，第一行已经修了 8 cm，第二行就只剩 2 cm 要解释。在同一线性化点、各行噪声独立的假设下，这与整组更新等价。最后 `inject` 只把累计误差注入一次。仓库原版和新模板在注入后都直接保留这里算出的协方差，相当于在第 6.4 节取 \(J=I_N\)。当姿态修正较大时，这个近似会影响下一步的协方差。逐行处理和反复重找近邻、重新线性化是两种不同操作。

### 8.6 为什么 1200 个点能压成六行

去掉全零列后，几何雅可比 \(H_6\) 只有六列。如果行数超过六，[`compressObservation`](../../../src/navigation/slam/Point-LIO-new/filter.cpp) 对它做 QR 分解。

$$
U^\top H_6=\begin{bmatrix}T\\0\end{bmatrix},\qquad
U^\top z=\begin{bmatrix}z_1\\z_2\end{bmatrix}.
$$

\(U\) 正交，\(T\) 是六行上三角矩阵。旋转后的残差平方和等于 \(\|z_1-T\delta x_{\mathrm{pose}}\|^2+\|z_2\|^2\)。第二项与状态无关，舍去它不会改变最优增量。等方差独立噪声经过正交变换仍是等方差独立噪声。若将来给每个点不同的方差，应先按标准差缩放对应的行和残差，也就是白化。压缩不会凭空增加约束，只有一面墙时仍可能退化。

### 8.7 点如何去畸变，何时写入地图

设第 i 个点时刻的位姿为 \((R_i,p_i)\)，扫描末位姿为 \((R_e,p_e)\)。用位姿历史先把各点送到世界系，再统一表达到扫描末机体系。

$$
y_i=R_i s_i+p_i,\qquad
s_i^{e}=R_e^\top(y_i-p_e),\qquad
y_i^{\mathrm{out}}=R_e s_i^{e}+p_e .
$$

这里 \(s_i\) 表示第 i 个机体系点。仓库按扫描输出状态，地图融合也推迟到扫描末，具体时机与论文算法 1 的逐点入图不同。对 Point-LIO，几何更新已经发生在各个时间组，扫描末不会重复做一次整帧滤波。上式最后一步还原出逐时刻的世界点。若车沿 x 轴移动了 0.1 m，一开始在前方 4 m 的静止墙点，到扫描末在车前 3.9 m。直接拿最初的 4 m 加上末端位移会把墙画到 4.1 m。

| 状态 | 触发条件 | 地图和下游处理 |
| --- | --- | --- |
| `kInitializing` | 无先验时的建图首帧 | 建立第一批地图点，尚未验证配准 |
| `kTracking` | 整帧累计有效点数达到 `min_matches` | 建图模式融合点，默认有效到帧末后 100 ms |
| `kDegraded` | 有地图但整帧有效点不足 | 不写入新地图，有效期止于帧末。已经发生的单点修正不会回滚 |
| `kLost` | 位姿或线速度数值异常 | 不写地图，需重新初始化 |

公共地图用 `voxel_size_m` 去重，已有格的代表点可以被后来观测替换。新索引只在首次插入该地图格时收到点，用自己的 `index_resolution_m` 划分搜索格。因此地图快照和索引内的坐标可能不同。定位模式下先验保持固定。

## 参数概要

第一次运行可以直接使用 [pointlio.yaml](../../../config/slam/pointlio.yaml)。在导航配置中选择 `algorithms.slam: pointlio`。先记住下面四个开关和尺度，其余参数放在文末备查。

| 参数 | 默认值 | 首先影响什么 |
| --- | --- | --- |
| `solver.imu_model` | `input` | IMU 读数直接驱动传播，还是用来校正运动状态 |
| `map.voxel_size_m` | 0.2 m | 地图中相距很近的点是否落在同一格 |
| `map.index_resolution_m` | 0.5 m | 查询时每个搜索格的边长，决定候选点范围 |
| `solver.measurement_variance` | 0.01 m² | 第 7.2 节算例中的测量方差，标准差为 0.1 m |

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

## 公式与代码逐项对应

下表将本文推导的流形状态建模、逐点/逐 IMU 递推、点面观测、QR 压缩及体素匹配公式与仓库中的真实 C++ 实现逐项对应。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 状态与误差布局：\(x=(p,R,R_{IL},t_{IL},v,\dots)\)，右扰动 \(R\operatorname{Exp}(\phi)\) | \(p,v\) 为世界系位置/速度；\(R\) 为 I 到 G 姿态；\(\omega,f,b_g,b_a\) 在 I 系 | [state.hpp](../../../src/navigation/slam/Point-LIO-new/state.hpp)、[ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) | `InertialState`、`InputState`（`kSize = 24`）、`OutputState`（`kSize = 30`）、`expSO3`、`Ikfom::inject` | 代码将位置（0–2）置于旋转（3–5）前，与第 1 节论文顺序不同；外参占 6–11 列但不参与激光雅可比；`expSO3` 零向量返回单位四元数。 |
| 逐事件名义预测：\(\hat p=\bar p+\Delta t\,\bar v\)，\(\hat v=\bar v+\Delta t(\bar R u_f+\bar g)\)，\(\hat R=\bar R\operatorname{Exp}(u_\omega\Delta t)\) | `input` 取 \((u_\omega,u_f)=(\omega_m-b_g,a_m-b_a)\)；`output` 取状态量 \((\omega,f)\) | [lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp)、[ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) | `LioSlam::Impl::process`、`advance`、`imuAt`、`Ikfom::predict`、`UpdatePolicy::kPoint` | 按点 `offset_ns` 稳定排序后按不同时间戳分组推进；非 IMU 采样时刻由 `imuAt` 在相邻真实 IMU 间线性插值；`product.cpp` 中 `PointLio` 固定使用逐点策略 `kPoint`。 |
| 误差转移与协方差传播：\(\hat P=F\bar P F^\top+Q_{\mathrm{code}}\Delta t^2\)，\(\delta\theta^-=\operatorname{Exp}(-\phi)\delta\theta+\Delta t J_r(\phi)\delta u_\omega\)，\(\delta v^-=\delta v-\Delta t R_*[u_f]_\times\delta\theta+\Delta t R_*\delta u_f+\Delta t\,\delta g\) | \(\phi=u_\omega\Delta t\)，\(R_*=\bar R\operatorname{Exp}(\phi)\)，\(J_r(\phi)\) 为 \(SO(3)\) 右雅可比 | [ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp)、[state.hpp](../../../src/navigation/slam/Point-LIO-new/state.hpp) | `Ikfom::propagateCovariance`、`rightJacobian`、`Ikfom::noise_`、`Ikfom::covariance_` | 速度行线性化使用已推进姿态 \(R_*\)；`rightJacobian` 在 \(\lVert\phi\rVert<10^{-4}\) 用二阶泰勒展开；通过两次左乘行块算子 `(F(FP)ᵀ)ᵀ` 计算 \(FPF^\top\) 并保留全部互协方差。 |
| IMU 显式观测与饱和屏蔽：\(r_{I,j}=y_j-\hat x_j-\hat b_j\)，行雅可比 \(h_j=e_{\mathrm{motion}+j}+e_{\mathrm{bias}+j}\)，仅保留 \(\lvert y_j\rvert<0.99\cdot\mathrm{limit}\) | \(y_j\) 为陀螺/加计单轴读数；\(\mathrm{limit}\) 为饱和量程 | [ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp)、[filter.hpp](../../../src/navigation/slam/Point-LIO-new/filter.hpp) | `Ikfom::observeImu`、`Ikfom::correctImu`、`Ikfom::usable`、`OutputOptions` | 仅 `OutputState` 在真实 IMU 时刻同化未饱和轴，插值时刻不触发观测；`reset` 中若首样本某轴饱和，角速度保持 0、比力设为 \(-R^\top g\)；所有有效轴在同一切空间序贯更新后一次 `inject`。 |
| 局部体素索引与最近邻：\(c=\lfloor y/s_{\mathrm{index}}\rfloor\)，27 邻域内检索 \(\lVert q-y\rVert^2<r^2\) 的最近 5 点 | \(y=\hat R s+\hat p\) 为世界系预测点；\(s_{\mathrm{index}}\) 为 `index_resolution_m` | [voxel_index.cpp](../../../src/navigation/slam/Point-LIO-new/voxel_index.cpp) | `VoxelIndex`、`cellOf`、`nearest`、`NearestPoints::insert`、`CellHash`、`makeVoxelIndex` | `floor` 保证原点两侧格界一致；搜索仅遍历中心格及 26 邻域，增大 `max_distance_m` 不扩大搜索格数；`refinesPoints()` 为 `false`，已有公共地图格覆盖时不重复入索引。 |
| 平面拟合与点面残差：\(C=\sum(q_i-\bar q)(q_i-\bar q)^\top\)，\(e=n^\top y+d\)，\(z=-e\)，\(H=\begin{bmatrix}n^\top & -n^\top R[s]_\times & 0\end{bmatrix}\) | \(n,d\) 为单位法向与平面偏移；\(s=R_{IL}p^L+t_{IL}\) 为 I 系点 | [lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp) | `LioSlam::Impl::observe` | 校验 \(\lambda_1\ge 10^{-8}\) 且 \(\lambda_0\le\mathrm{ratio}\cdot\lambda_1\)；先 QR 解 \(A n_{\mathrm{raw}}=-\mathbf 1\)，退化时回退最小特征向量；要求 5 近邻均满足 \(\lvert n^\top q_i+d\rvert\le\mathrm{plane\_tolerance\_m}\) 且 \(\lVert s\rVert>81e^2\)；单时间组最低 1 点即可更新，整帧累计需 \(\ge\mathrm{min\_matches}\)。 |
| QR 正交压缩与序贯更新：\(H_6=Q\begin{bmatrix}T\\0\end{bmatrix}\)，\(s_i=h_i^\top P h_i+\sigma^2\)，\(\Delta\leftarrow\Delta+Ph_i(z_i-h_i^\top\Delta)/s_i\)，\(P\leftarrow P-Ph_i(Ph_i)^\top/s_i\) | \(T\) 为至多 6 行上三角矩阵；\(\sigma^2\) 为 `solver.measurement_variance` | [filter.cpp](../../../src/navigation/slam/Point-LIO-new/filter.cpp)、[ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) | `compressObservation`、`Ikfom::update`、`Ikfom::correct` | 同刻超过 6 点时用 Householder QR 压缩到 6 行；`correct` 在同一点扣除 \(h_i^\top\Delta\) 实现等价整组更新；最后 `inject` 后直接保留 `P`，未做第 6.4 节 \(J_r(\delta\theta^\star)\) 重投影。 |
| 运动补偿与帧末入图：\(s_i^e=R_e^\top(R_i s_i+p_i-p_e)\)，\(y_i^{\mathrm{out}}=R_e s_i^e+p_e\) | \((R_i,p_i)\) 为 \(t_i\) 插值位姿；\((R_e,p_e)\) 为扫描末位姿 | [lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp)、[product.cpp](../../../src/navigation/slam/Point-LIO-new/product.cpp) | `LioSlam::Impl::process`、`LioSlam::Impl::key`、`PointLio` | 地图融合统一推迟至扫描末，使用公共体素 `voxel_size_m` 去重与 `max_map_points` 限额；`kDegraded` 时不写地图且 `valid_until_ns` 止于帧末，已发生的单点滤波修正不回滚。 |

### 仓库实现与配置

- [模板滤波器](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp)
- [整组更新对照、微小转动与饱和测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)
- [产品装配](../../../src/navigation/slam/Point-LIO-new/product.cpp)和[参数解析](../../../src/navigation/slam/Point-LIO-new/parameters.cpp)
- [近邻与模型配置测试](../../../src/navigation/nav_common/test/slam/test_pointlio_product.cpp)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: pointlio`，实际参数见 [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml)。产品使用增量体素索引做逐点时间组匹配，默认选 `input`，支持切换 `output`。先验地图提供从初始位姿开始的局部匹配。

返回[算法目录](../learning/ALGORITHMS.md)。
