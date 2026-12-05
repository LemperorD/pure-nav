# RRT：在连续空间随机扩展可行树

> **实现状态：原理对比，未接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

RRT 用随机采样引导一棵从起点生长的树，适合难以枚举全部状态的连续或高维问题。难点常在状态距离、局部连接与碰撞检查。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 树的节点不是地图格

状态 q 可以是位置、位姿或更多自由度。给定状态空间 C、自由空间 C_free 与起点，算法重复：


$$
\begin{aligned}
\mathbf q_{\mathrm{rand}}&\leftarrow\operatorname{Sample}(\mathcal C),\\
\mathbf q_{\mathrm{near}}&\leftarrow\operatorname{Nearest}(\mathrm{tree},\mathbf q_{\mathrm{rand}}),\\
\mathbf q_{\mathrm{new}}&\leftarrow\operatorname{Steer}(\mathbf q_{\mathrm{near}},\mathbf q_{\mathrm{rand}}),\\
\operatorname{MotionValid}(\mathbf q_{\mathrm{near}},\mathbf q_{\mathrm{new}})&=1\quad\Longrightarrow\quad\text{加入节点与边}.
\end{aligned}
$$


`Steer` 是局部连接/推进，不一定直线；对有运动学约束的底盘，线性插值 x/y/yaw 可能不满足运动方程。所有新增边都要检查扫掠体与支撑。

## 2. 为什么会扩向未探索区域

随机点通常归最近树节点负责，覆盖范围大的前沿节点更有机会被选中，从而引导扩展。实际效果取决于采样分布与距离度量；角度与米制位置不能未经尺度处理直接相加。

## 3. 参数与例子

扩展步长大可快速走远，却更容易在细障碍附近失败；小步长提高局部分辨率但增加节点。目标偏置提高向目标扩展机会，过强则可能在障碍前反复失败。

窄门只占很小自由体积，均匀采样可能长期碰不到有效通道。未在有限时间找到路径不等于数学上不可达，应报告超时与预算。

## 4. 保证的范围

在适当空间、采样和连接等假设下讨论概率完备性；有限样本既不保证找到路径，也不保证最短。基本 RRT 不等同 RRT* 的渐近最优性。

三维地图可用于碰撞查询，但地面车不能像飞行器一样自由采样任意 z；需要把接触地表、层连接与姿态约束写进状态空间。

## 5. 验证

固定随机种子复现实验，再跨多个种子统计成功率、路径长度、首次解时间与内存；检查每条返回边，而非只看离散树节点。

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

没有 `rrt` 工厂产品；作为高维规划比较项。

## 论文与进一步阅读

- [S. M. LaValle, Rapidly-Exploring Random Trees: A New Tool for Path Planning (1998)](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)：作者机构托管技术报告。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
