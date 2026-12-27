# RRT：在连续空间随机扩展可行树

> **一句话看懂：** 栅格搜索在维度一高（位置+朝向+多关节）就会遭遇维数灾难；RRT 不画网格，而是在连续空间里**随机撒点，从当前搜索树最近的节点朝撒点迈一小步**，只要不撞墙就长出新枝，很快就能在复杂高维空间里探出一条可行路。

## 先读来源：论文与实现关系

- [S. M. LaValle, Rapidly-Exploring Random Trees: A New Tool for Path Planning (1998)](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)：作者机构托管技术报告。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：原理对比，未接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


本仓库尚无对应产品和经核验的作者代码参数映射，以下仅为数学设计量；不把教学符号伪装成上游 YAML 名称。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `η` | `设计给定` | Steer 最大扩展长度，受状态度量定义。 |
| `目标采样概率` | `[0,1]` | 偏向目标的比例，不等于成功概率。 |
| `碰撞采样步长` | `设计给定` | 边上检查间隔，要能覆盖最小障碍和完整足迹。 |
| `样本/时间预算` | `设计给定` | 决定搜索资源，需跨随机种子统计。 |

### 概括性的调参顺序

先验证完整局部边碰撞检测，再调扩展长度与目标偏置，最后增加样本/时间预算；多随机种子统计成功率。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 自由状态空间 X_free、起终点/目标区域、采样分布、距离度量和碰撞检查器。 |
| 输出 | 有限预算内找到的可行路径或未找到；未找到不是不可达证明，当前无产品配置。 |

<div class="equation">q_rand∼Sample(X)，q_near=argmin_q∈V d(q,q_rand)，q_new=Steer(q_near,q_rand,η)。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

η 是本文扩展长度符号，goal bias 是设计比例而非已实现 YAML 键。步长太大增加碰撞拒绝，太小增加树规模；度量中的角度缩放必须体现实际几何含义。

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

## 公式与代码逐项对应

> **实现定位说明：** 本页算法在仓库中仅作**理论与高维随机采样对比**，`src/navigation/nav_common/planner/factory.cpp` 的 `supported()` 列表与 `src/` 中均不存在 `rrt` 工厂后端。仓库全局与局部几何路径搜索采用确定性网格 JPS，局部随机采样思想仅体现在 `grid_esdf_mppi` 规划器中。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件（最接近等价实现） | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 状态空间随机采样 \(\mathbf{q}_{\mathrm{rand}} \leftarrow \operatorname{Sample}(\mathcal{C})\) | \(\mathcal{C}\) 为连续配置空间 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`src/navigation/planner/mppi/src/mppi.cpp` | `JPSAlgorithm::generatePath`、`sampleMppi`、`std::mt19937 rng(42)` | 全局/局部引导搜索不使用随机树采样，而是使用确定性二维栅格 JPS；局部层 `sampleMppi` 使用固定随机种子 `42` 对 20 步速度序列做高斯扰动（`noise` 与横向镜像 `mirror`）采样 |
| 最近邻与定长扩展 \(\mathbf{q}_{\mathrm{new}} \leftarrow \operatorname{Steer}(\mathbf{q}_{\mathrm{near}}, \mathbf{q}_{\mathrm{rand}}, \eta)\) | \(\eta\) 为最大单步扩展步长 | `src/navigation/planner/jps/src/detail/jps_jump.cpp`、`src/navigation/planner/mppi/src/mppi.cpp` | `JPSAlgorithm::jump`、`sampleMppi` (`rollout`, `speedLimit`) | 对应到 JPS 中沿自然/强制方向跳跃寻找跳点后继；在 `sampleMppi` 中则沿参考速度序列按 `kDt = 0.1` s 和 `speedLimit` 投影限幅前向推演 20 步 |
| 局部边碰撞检查 \(\operatorname{MotionValid}(\mathbf{q}_{\mathrm{near}}, \mathbf{q}_{\mathrm{new}}) = 1\) | 沿新边连续检验车体足迹与支撑可行性 | `src/navigation/nav_common/terrain_guard.hpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `TerrainGuard::segment`、`VolumeGuard::segment`、`safe` | 按最细地图分辨率的 `0.25` 倍沿线段插值检查 `point`（2D 地形支撑 + 3D 体素占据）与 `dynamicFreeAt`（分时动态障碍），满足连续安全复核要求 |

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

没有 `rrt` 工厂产品；作为高维规划比较项。

返回[算法目录](../learning/ALGORITHMS.md)。
