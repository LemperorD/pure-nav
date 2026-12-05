# 导航框架：工作模式与模块输入输出

## 1. 导航工作方式 {#navigation-modes}

在讲解导航的数学建模之前，我们先约定一下导航组一般的调试模式。根据本人的理解，大概可以按照两个维度来划分：一是按是否有可用的先验环境地图，分为建图模式和导航模式；二是按车辆运动指令由谁产生，分为纯遥控、半自主和自主三种方式。纯遥控时，人通过遥控器直接给出底盘速度；半自主时，人给导航点；自主时，由裁判系统数据与任务策略生成导航目标。

### 1.1 按先验地图区分建图与导航

#### 1.1.1 建图模式：建立后续任务所需的先验地图

没有可用先验地图时，先采集雷达与 IMU 数据，在估计机器人运动的同时建立环境地图。常见做法是由操作者遥控车辆覆盖场地，导航侧负责定位、点云配准与地图累积，结束后保存地图，供后续导航使用。

这一阶段的主要结果是可靠的位姿估计和环境几何地图，重点在于数据同步、安装外参、地图覆盖与几何质量，不要求导航系统自己决定车辆去哪里。

#### 1.1.2 导航模式：利用先验定位，在线更新局部环境

已有先验地图时，在地图坐标系中定位，并用实时观测更新局部环境 Map。先验保留场地历史结构，局部地图反映临时障碍与现场变化；规划与控制根据当前状态、目标和可用环境信息执行运动。

导航过程中更新局部地图，不等于持续覆盖保存的先验文件。全局环境与局部观测分别服务于远期通路和近期运动，具体 Map 类型在[感知模块](PERCEPTION.md)中介绍。

### 1.2 按运动指令来源区分纯遥控、半自主与自主

#### 1.2.1 纯遥控：人直接给速度，导航侧可同时建图

操作者通过遥控器直接控制底盘的前后、左右及旋转速度，由电控执行。导航系统不负责产生导航目标、规划路径或用导航控制器替代人的速度指令。

这种方式常用于**没有先验地图时的首次建图**：人负责车辆怎样移动，雷达和 IMU 持续采集，定位建图模块同时估计位姿并累积地图。车辆虽然在移动、导航程序也在运行，但运动来源仍然是纯遥控。

纯遥控也可以用于已有地图下的定位观察。是否建图与是否遥控属于不同维度；同一时刻应明确底盘速度由哪一路控制，避免遥控与导航指令同时争用。

#### 1.2.2 半自主：人给导航点，机器人完成导航

操作者通过 Web、调试工具等入口给出目标位置；导航系统负责局部环境更新、路径规划、轨迹跟踪与停车。人不需要持续给底盘速度。

这是调试导航算法时最常用的方式：目标可控、实验可重复，可以单独观察定位、感知、规划和控制各层是否正确。

#### 1.2.3 自主：裁判信息进入决策，哨兵生成导航点

上层决策主要读取裁判系统数据，结合任务策略与机器人自身状态，选择移动、保持、补给等任务并生成导航目标。环境 Map 主要服务于感知、规划与执行可行性，不作为这里任务决策的主要依据。规划与控制使用与半自主相同的目标接口完成运动。

裁判数据负责提供决策依据，不直接替代环境感知或底盘速度控制。场地坐标与地图坐标不同的时候，目标需要先转换到统一参考系。

### 1.3 地图方式与运动方式的组合

| 场景 | 地图工作方式 | 车辆运动由谁决定 | 导航侧承担什么 |
|---|---|---|---|
| 首次场地准备 | 无先验，建图 | 纯遥控：人直接给速度 | 估计位姿、配准点云、累积并保存地图 |
| 已有地图下观察定位 | 载入先验 | 纯遥控：人直接给速度 | 输出定位和环境信息，供观察 |
| 导航算法调试 | 先验定位，更新局部地图 | 半自主：人给目标，导航给速度 | 感知、规划、控制与反馈 |
| 实际比赛任务 | 先验定位，更新局部地图 | 自主：裁判决策给目标，导航给速度 | 执行任务并反馈运行状态 |

建图也可以基于已有先验继续累积新地图；这里的常用组合用于区分各方职责，不把地图工作方式与运动指令来源绑定成一个开关。

## 2. 坐标关系与模块职责 {#navigation-model}

先明确各参考系和模块负责什么。这里只列输入、功能与输出；状态方程、地图构造和控制推导在各模块章节展开。

### 2.1 坐标关系与维护边界

导航侧使用下列坐标链描述地图、连续运动、底盘与云台安装接口。箭头表示父坐标系到子坐标系的位姿变换关系。

<div class="frame-diagram">
<svg class="frame-tree" xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 600" role="img" aria-labelledby="frame-tree-title frame-tree-description">
<title id="frame-tree-title">哨兵结构与导航坐标系对照</title>
<desc id="frame-tree-description">左侧为带底盘和云台安装接口的哨兵简图，右侧为 map、odom、base_footprint、chassis、gimbal 坐标链。map 到 odom 当前为固定初始化变换。相同数字对应同一坐标参考点，yaw 轴转动以上由电控或视觉维护。</desc>
<defs>
<marker id="frame-arrow" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0 0L7 3.5L0 7" fill="#6473a6"/></marker>
<marker id="axis-x" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto"><path d="M0 0L6 3L0 6" fill="#c45757"/></marker>
<marker id="axis-z" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto"><path d="M0 0L6 3L0 6" fill="#4786ba"/></marker>
</defs>
<g font-family="system-ui,sans-serif" fill="currentColor">
<text x="210" y="33" text-anchor="middle" font-size="20" font-weight="600">哨兵简图 · 坐标参考点</text>
<text x="654" y="33" text-anchor="middle" font-size="20" font-weight="600">导航坐标链</text>
</g>
<path d="M420 52V521" stroke="var(--line, #d9dde8)" stroke-dasharray="5 5"/>
<!-- Vehicle: a schematic, not a mechanical drawing. -->
<g stroke="var(--muted, #676773)" stroke-width="2.5" fill="var(--sidebar, #f6f6f8)">
<path d="M65 355L298 355L355 316L121 316Z"/>
<path d="M65 355V393L298 393V355M298 393L355 354V316"/>
<rect x="83" y="375" width="48" height="39" rx="9"/><rect x="251" y="375" width="48" height="39" rx="9"/>
<path d="M189 319V231H229V319"/><ellipse cx="209" cy="231" rx="46" ry="15"/>
<path d="M163 231V208Q209 184 255 208V231"/>
</g>
<path d="M45 433H374" stroke="var(--muted, #676773)" stroke-width="1.5"/>
<ellipse cx="209" cy="432" rx="81" ry="12" fill="none" stroke="#6473a6" stroke-dasharray="5 4"/>
<path d="M209 234V432" stroke="#6473a6" stroke-dasharray="4 5"/>
<!-- Coordinate axes on the physical reference points. -->
<g fill="none" stroke-width="2.2">
<path d="M209 231H276M209 356H276M209 432H276M78 511H140" stroke="#c45757" marker-end="url(#axis-x)"/>
<path d="M209 231V173M209 356V298M209 432V404M78 511V461" stroke="#4786ba" marker-end="url(#axis-z)"/>
</g>
<g font-family="system-ui,sans-serif" font-size="17" fill="currentColor">
<text x="286" y="235">x</text><text x="217" y="171">z</text>
<text x="286" y="360">x</text><text x="286" y="436">x</text>
<text x="150" y="516">x</text><text x="87" y="463">z</text>
<text x="48" y="134">yaw 轴安装接口</text><text x="48" y="157">上部机构不展开</text>
<path d="M152 151L189 202" fill="none" stroke="var(--muted, #676773)"/>
<text x="48" y="549">① map / ② odom 的固定初始关系</text>
</g>
<g fill="var(--panel, #fff)" stroke="#6473a6" stroke-width="2">
<circle cx="186" cy="231" r="15"/><circle cx="186" cy="356" r="15"/><circle cx="186" cy="432" r="15"/>
</g>
<g fill="currentColor" font-family="system-ui,sans-serif" font-size="17" text-anchor="middle"><text x="186" y="237">5</text><text x="186" y="362">4</text><text x="186" y="438">3</text></g>
<!-- The frame hierarchy. -->
<g fill="none" stroke="#6473a6" stroke-width="2.2" marker-end="url(#frame-arrow)"><path d="M654 104V108M654 133V143"/><path d="M654 195V199M654 222V232"/><path d="M654 284V288M654 311V321"/><path d="M654 373V377M654 400V410"/></g>
<g fill="var(--sidebar, #f6f6f8)" stroke="var(--line, #d9dde8)" stroke-width="1.5">
<rect x="477" y="52" width="354" height="52" rx="7"/><rect x="477" y="143" width="354" height="52" rx="7"/>
<rect x="477" y="232" width="354" height="52" rx="7"/><rect x="477" y="321" width="354" height="52" rx="7"/>
<rect x="477" y="410" width="354" height="52" rx="7"/>
</g>
<g fill="currentColor" text-anchor="middle" font-family="system-ui,sans-serif">
<g font-size="21" font-weight="600"><text x="654" y="85">① map</text><text x="654" y="176">② odom</text><text x="654" y="265">③ base_footprint</text><text x="654" y="354">④ chassis</text><text x="654" y="443">⑤ gimbal</text></g>
<g font-size="16"><text x="654" y="125">固定变换 C₀ · 当前无重定位修正</text><text x="654" y="215">LIO + 安装变换 → 连续底盘里程计</text><text x="654" y="304">地面投影 → 刚体高度与姿态</text><text x="654" y="393">云台 yaw 安装标定</text></g>
</g>
<path d="M455 490H852" stroke="var(--muted, #676773)" stroke-dasharray="6 5"/>
<g fill="currentColor" font-family="system-ui,sans-serif" font-size="16" text-anchor="middle"><text x="654" y="516">yaw 轴转动及以上：电控 / 视觉维护</text><text x="654" y="541">雷达安装分支不固定，不插入这条主链</text></g>
<text x="450" y="583" text-anchor="middle" fill="var(--muted, #676773)" font-family="system-ui,sans-serif" font-size="16">结构与坐标位置仅作示意；左右相同编号表示同一参考系</text>
</svg>
</div>


| 坐标系 | 含义 | 关系中的作用 |
|---|---|---|
| `map` | 世界 / 先验地图参考系 | 表达地图、任务目标及全局位置 |
| `odom` | 连续局部里程计参考系 | 表达局部连续运动；当前与 map 保持固定的初始化变换 |
| `base_footprint` | 底盘在地面上的投影参考系 | 表达平面位置与航向，便于地面导航 |
| `chassis` | 底盘刚体参考系 | 描述实际底盘高度、倾斜姿态与速度命令的参考点 |
| `gimbal` | yaw 轴安装与交接接口 | 描述相对底盘的安装关系，作为导航侧坐标说明的终点 |

`base_footprint` 与 `chassis` 的差别包含投影到刚体的高度和姿态；在坡面上不能简单认为二者始终相同。图中的 `gimbal` 指 yaw 轴安装交接处，**yaw 轴转动及其上方机构由电控或视觉维护，导航框架不继续展开**。

**map → odom 当前是固定变换。** 由于没有独立的重定位 / 全局修正模块，本框架取 \(\mathbf T_{MO}=\mathbf C_0\)，在本次运行中保持不变；若两系按同一原点与方向初始化，可取单位变换。固定初始关系不会消除里程计漂移，也不应画成正在持续修正的全局定位链。

**为什么主链中没有雷达？** 雷达可能装在底盘，也可能装在云台等运动机构上，其机械父节点与相对底盘的变换不能统一画成主链中的一个固定位置。雷达与其刚性连接的 IMU 仍有各自明确的传感器坐标系；“安装分支不同”不等于传感器坐标可以随意变更。

LIO 首先输出它所跟踪的传感器 / IMU 参考点的里程计。必须使用**同一时刻的安装变换**，先恢复底盘刚体，再得到 `odom → base_footprint`。记 O 为 odom，S 为 LIO 跟踪系，B 为 chassis，F 为 base_footprint：

$$
\mathbf T_{OF}(t)=\mathbf T_{OS}(t)\mathbf T_{SB}(t)\mathbf T_{BF}(t).
$$

其中 \(\mathbf T_{SB}(t)\) 来自标定与所需机构反馈，\(\mathbf T_{BF}(t)\) 表达底盘刚体到地面投影的关系。底盘安装通常使用固定安装外参；运动机构安装则要使用对应时刻的动态变换。若 LIO 原始结果表达在 map 下，应先通过固定 \(\mathbf C_0^{-1}\) 转为 odom。主链最终使用的是底盘投影的里程计，不能把雷达 / IMU 原点直接贴成 base_footprint。速度也需要相应参考点与杆臂修正，见[定位模块](LOCALIZATION.md)。

各设备观测、位姿和控制命令还需使用统一时间基准。扫描时刻、规划时刻和控制时刻可以不同，但每份数据必须说明自己的采样时间与有效期。

### 2.2 IO：数据接入、同步与 TF 查询

| 项目 | 内容 |
|---|---|
| 输入 | 雷达点云、逐点时间、IMU，以及设备提供的必要状态反馈 |
| 功能 | 统一单位与时钟，组织同步观测；汇集导航所需的静态标定和动态变换，按时刻提供 TF 查询 |
| 输出 | 同步观测，以及具有时间覆盖、来源与有效性的变换快照 |

**这一层是否维护 TF？** 框架上，它负责导航所需 TF 的统一接入、组织与按时刻查询，但不是所有变换的估计者，也不独占整车 TF 的维护权。静态标定由配置提供，连续位姿由定位结果生成，机构动态变换由其负责模块提供；接入层汇合它们，供导航使用。

| 变换范围 | 产生 / 维护方 | 接入层负责什么 |
|---|---|---|
| map → odom | 初始化配置，当前为固定变换 | 保存本次运行的固定关系 |
| odom → base_footprint | LIO 结果与底盘参考点恢复 | 组合对应时刻的传感器与安装变换 |
| base_footprint → chassis | 底盘投影、姿态和高度定义 | 提供一致的刚体 / 投影关系 |
| chassis → gimbal 安装接口 | 安装标定 | 提供固定安装关系 |
| 雷达所属安装分支 | 标定及机构反馈的提供方 | 查询并组合成导航需要的传感器到底盘变换 |
| yaw 轴转动及以上机构 | 电控或视觉 | 导航只消费所需接口，不在此展开内部变换树 |

跨模块共享整车变换时，应约定每条变换的唯一来源、方向、时间和有效期。不能让数据接入、定位与电控各自产生互相冲突的同一段 TF。具体工程适配见[接入说明](NAVIGATION_INTEGRATION.md)。

### 2.3 SLAM：同步定位与建图

| 项目 | 内容 |
|---|---|
| 输入 | 同步雷达 / IMU 观测、安装标定；导航模式下还包括先验地图 |
| 功能 | 估计运动，恢复底盘状态，并将当前扫描配准到统一参考系；建图模式同时累积环境几何 |
| 输出 | 底盘位姿与速度、定位健康状态、当前配准扫描及雷达原点；建图时输出可保存的地图 |

详见[定位建模](LOCALIZATION.md)。

### 2.4 Perception：环境感知与 Map

| 项目 | 内容 |
|---|---|
| 输入 | 当前配准扫描、雷达原点、底盘状态、历史环境证据及所需传感器信息 |
| 功能 | 按任务需要处理观测，维护占据、高程、距离、通行性等 Map，并保留未知与时效信息 |
| 输出 | 供决策、规划和控制查询的环境 Map、地形信息与证据状态 |

不同任务需要不同处理结果；Map 的类别与查询合同见[感知模块](PERCEPTION.md)，空间表示见[地图维度](MAP_REPRESENTATIONS.md)。

### 2.5 Decision：任务决策与目标生成

| 项目 | 内容 |
|---|---|
| 输入 | 裁判系统数据、任务策略与必要的机器人自身状态；人工目标可替换该入口 |
| 功能 | 按比赛任务逻辑选择目标、保持或取消；任务决策与环境中的可行路径计算分工 |
| 输出 | 统一的导航目标与任务状态 |

纯遥控不需要经过这一路径来产生底盘速度；半自主与自主共用后续规划控制链路。

### 2.6 Planning：路径与轨迹规划

| 项目 | 内容 |
|---|---|
| 输入 | 当前底盘状态、导航目标、环境 Map 和车体能力参数 |
| 功能 | 选择可行通路，结合局部环境生成近期运动参考，并赋予时间、姿态与速度 |
| 输出 | 全局路径与带时间的局部轨迹 |

路径描述空间上怎样走，轨迹还说明何时到达各位置以及相应运动状态。详见[规划模块](PLANNING.md)。

### 2.7 Control：底盘控制与反馈

| 项目 | 内容 |
|---|---|
| 输入 | 当前底盘状态、参考轨迹、运动方式、相关环境证据与车体约束 |
| 功能 | 跟踪平移参考与底盘朝向策略，复核指令有效性，生成当前可执行速度 |
| 输出 | 底盘参考系的前向 / 侧向速度、角速度、有效期与执行状态 |

普通模式按约定的路径法线朝向跟随，小陀螺模式沿路径移动并持续旋转；它们独立于半自主 / 自主的目标来源。详见[底盘控制](MOTION_CONTROL.md)。底盘执行结果通过后续传感器与状态反馈进入下一轮闭环。

## 3. 数据建模、参数与完整输入输出链 {#navigation-data-flow}

前面说明模块做什么；这一节规定模块之间到底交换什么。M 表示 `map`，O 表示 `odom`，F 表示 `base_footprint`，B 表示 `chassis`，S 表示 LIO 跟踪的传感器 / IMU，L 表示雷达。为与各算法页保持一致，W 是环境查询的共同参考系，本文取 W=M；O 与 M 通过固定初始化变换关联。

坐标变换也采用明确的数据形状：

$$
\mathbf T_{AB}=\begin{bmatrix}\mathbf R_{AB}&\mathbf t_{AB}\\\mathbf 0^\mathsf T&1\end{bmatrix}
\in\mathbb R^{4\times4},\quad
\mathbf R_{AB}\in\mathbb R^{3\times3},\quad\mathbf t_{AB}\in\mathbb R^3.
$$

\(\mathbf T_{AB}\) 将 B 系的齐次点变到 A 系；旋转需满足 \(\mathbf R_{AB}^\mathsf T\mathbf R_{AB}=\mathbf I\)、\(\det\mathbf R_{AB}=1\)，平移以 m 表达。工程上可用单位四元数等价保存旋转，但必须给出相同的方向、参考点与时间约定。

### 3.1 输入输出数据的具体定义

先定义公共元信息：

$$
\mathcal H=(\mathrm{frame},\mathrm{session},\mathrm{sequence},t).
$$

`frame` 指明数值在哪个参考系表达；`session` 区分设备 / 算法重启后的数据批次；`sequence` 是本批次序号；t 是观测或结果所对应的物理时刻。下面的公式用秒进行时间计算，工程消息使用整数 ns 时须做显式换算。状态、Map、目标、轨迹与命令按各自需要另带有效期和健康状态，不能由一个新时间戳替旧观测续期。

#### 3.1.1 同步观测：扫描与 IMU 序列

一帧定位观测由一帧扫描和覆盖所需时间区间的 IMU 序列组成，而不是一个没有内部结构的“观测向量”：

$$
\begin{aligned}
\mathcal Z_k&=(\mathcal L_k,\mathcal I_k),\\
\mathcal L_k&=\left(\mathcal H_k^L,t_k^{\mathrm{start}},t_k^{\mathrm{end}},c_k,
\{(\mathbf p_{k,i}^L,I_{k,i},\delta t_{k,i})\}_{i=1}^{N_k}\right),\\
\mathcal I_k&=\left\{(\mathcal H_j^S,\mathbf a_{m,j}^S,\boldsymbol\omega_{m,j}^S)\right\}_{j=1}^{J_k}.
\end{aligned}
$$

| 成员 | 数学类型 / 单位 | 必须说明的含义 |
|---|---|---|
| \(\mathbf p_{k,i}^L=[x,y,z]^\mathsf T\) | 三维实向量，m | 第 i 个雷达回波在 L 系中的坐标 |
| \(I_{k,i}\) | 实标量，设备定义的强度单位 | 反射强度，不当作距离或概率 |
| \(\delta t_{k,i}\) | 非负时间偏移，s | 相对扫描开始时刻；点时刻为开始时刻加偏移 |
| \(c_k\) | 布尔量 | 是否确认本帧完整；不完整不自动等于可用 |
| \(N_k,J_k\) | 非负整数 | 当前帧点数与 IMU 样本数，两者通常不同 |
| \(\mathbf a_{m,j}^S\) | 三维实向量，m/s² | IMU 在 S 系测得的比力，不是直接的世界系加速度 |
| \(\boldsymbol\omega_{m,j}^S\) | 三维实向量，rad/s | 同一样本时刻的角速度 |
| \(\mathcal H_j^S.t\) | 时间，s | 每条 IMU 量测的真实时刻，序列严格递增 |

点时间需要位于扫描区间内；IMU 需要覆盖扫描及前次积分所需边界。点的偏移若来自 `offset_ns`，先乘 \(10^{-9}\) 再参与秒制计算。筛掉某些点不能改变剩余点的实际时间。该定义对应输入层的扫描和 IMU 数组，不要求强行把可变长度数据拼成一个固定维向量。

#### 3.1.2 先验几何地图

$$
\mathcal M_0=(\mathcal H_0^M,\{\mathbf m_a^M\}_{a=1}^{N_0},\mathcal A_0),
\qquad \mathbf m_a^M\in\mathbb R^3.
$$

\(\mathbf m_a^M\) 是地图系中的几何点，坐标单位 m；\(\mathcal A_0\) 表示随几何保存或加载的强度等可选属性。地图还需具有可识别的来源 / 版本及初始化关系。它表示建图保存的几何资料，不含“所有未采样位置都是空闲”的结论，也不天然包含坡度、通行代价或动态障碍预测。

#### 3.1.3 底盘状态与投影里程计

$$
\mathcal S_k=\left(\mathcal H_k^W,\mathbf T_{WB,k},
\mathbf v_{WB,k}^{W},\boldsymbol\omega_{WB,k}^{B},
\sigma_k,t_{\mathrm{expire},k},\mathrm{scan\_id}_k\right).
$$

| 成员 | 类型 / 单位 | 定义 |
|---|---|---|
| \(\mathbf T_{WB,k}\) | 三维刚体变换；平移 m、旋转无量纲 | B 在 W 中的完整位姿，保留 roll / pitch / yaw |
| \(\mathbf v_{WB,k}^{W}\) | 三维实向量，m/s | 底盘 B 原点相对 W 的线速度，在 W 表达 |
| \(\boldsymbol\omega_{WB,k}^{B}\) | 三维实向量，rad/s | 底盘相对 W 的角速度，在 B 表达 |
| \(\sigma_k\) | 枚举 | 初始化、跟踪、退化或丢失等定位状态 |
| \(t_{\mathrm{expire},k}\) | 时间，s | 该状态可被下游接受的截止时刻 |
| \(\mathrm{scan\_id}_k\) | 会话与扫描序号 | 标识产生此状态所关联的输入扫描 |

这里的底盘状态已经完成传感器参考点恢复。\(\mathbf T_{OF}\) 是供平面导航使用的投影里程计，\(\mathbf T_{OB}\) 保留底盘刚体姿态，二者通过 2.1 节定义的投影关系关联。若实现中某状态仍跟踪 IMU，应明确标记跟踪对象，完成转换后才能作为本表中的底盘状态使用。

#### 3.1.4 当前配准扫描与雷达原点

$$
\mathcal P_k^W=\left(\mathcal H_k^W,t_k^{\mathrm{start}},t_k^{\mathrm{end}},c_k,
\{(\mathbf p_{k,i}^W,I_{k,i},\delta t_{k,i})\}\right),
\qquad\mathbf o_k^W\in\mathbb R^3.
$$

\(\mathbf p_{k,i}^W\) 是已按运动进行补偿、并表达在 W 的当前帧点，单位 m；点身份、强度与采样时间继续对应原始扫描。\(\mathbf o_k^W\) 是这次观测使用的真实雷达原点，单位 m，须说明所对应的扫描时刻。常见帧级射线更新取扫描末原点；若采用逐点原点，须给出同样的逐点时序合同。

配准扫描是本次观测，先验或累计点云是多次历史观测的集合。二者不能混用来从同一个原点做射线清除。

#### 3.1.5 环境 Map、局部地图与地形视图

$$
\begin{aligned}
\mathfrak M_k&=\{\mathcal M_k^{(a)}\mid a\in\mathcal A_{\mathrm{task}}\},\\
\mathcal M_k^{(a)}&=(\mathcal H_k^{(a)},\Omega_k^{(a)},F_k^{(a)},E_k^{(a)},t_{\mathrm{expire},k}^{(a)}),\\
F_k^{(a)}&:\Omega_k^{(a)}\longrightarrow\mathcal V^{(a)}.
\end{aligned}
$$

\(\mathcal A_{\mathrm{task}}\) 是需要的 Map 类型集合；\(\Omega\) 是空间 / 图域，需说明覆盖范围及栅格原点、分辨率等索引参数；F 为查询，\(\mathcal V\) 为值类型；E 保留观测时刻、未知标记和相应置信度等证据。

| 具体量 | 域与值的例子 | 与后续量的关系 |
|---|---|---|
| \(\mathcal M_k^{\mathrm{loc}}\) | 当前局部窗口中的占据 / 自由 / 未知，或对应概率 | 表示在线局部证据，不是自动更新的全场先验 |
| \(\mathcal T_k\) | 地表单元到高程、法向、支撑、台阶、净空和观测时间的映射，可关联三维占据 | 将地面车所需环境信息组合为规划查询视图 |
| \(\chi_k(\mathbf q;\boldsymbol\rho)\) | 位姿与车体参数到允许 / 拒绝 / 未知的判定 | 由环境事实和本车能力共同产生，不是裸占据概率 |

高程和净空单位为 m，坡角为 rad，单位法向为三维无量纲向量；概率在 [0,1] 内，未知必须单独标识。不同 Map 的代价或类别数值不能无说明相加。完整类型说明见[感知 Map 分类](PERCEPTION.md)。

#### 3.1.6 裁判数据与策略状态

$$
\mathbf r_k=\left(\mathcal H_k^r,\{(\kappa_a,v_a,u_a,\nu_a)\}_{a\in\mathcal K}\right),
\qquad\boldsymbol\eta_k=(s_{\mathrm{task}},\mathrm{id}_{\mathrm{last}},\boldsymbol\tau_{\mathrm{task}}).
$$

\(\mathcal K\) 是实际裁判协议提供并被策略选用的字段集合；\(\kappa_a\) 为字段名，\(v_a\) 为有类型的字段值，\(u_a\) 为单位 / 枚举定义，\(\nu_a\) 为是否有效。例如可按实际协议选用比赛阶段、血量或弹量等信息，不能对不存在的字段假定有效默认值。这里不是裁判通信报文布局，报文解析应按所接入协议完成。

\(s_{\mathrm{task}}\) 是策略离散状态，\(\mathrm{id}_{\mathrm{last}}\) 是上次任务身份，\(\boldsymbol\tau_{\mathrm{task}}\) 为策略计时信息。**这一层主要根据裁判信息和任务规则确定去哪里；环境 Map 主要用于导航规划判断怎样到达。** 机器人自身位置可以作为任务执行状态输入，不要求把任务决策变成环境探索或感知驱动策略。

#### 3.1.7 导航目标

$$
\mathbf g_k=(\mathcal H_k^W,\mathrm{id}_{g},s_g,
\mathbf T_{WG},\varepsilon_p,\varepsilon_\psi,t_{\mathrm{expire},g}).
$$

\(\mathrm{id}_g\) 为任务身份，\(s_g\) 为前往 / 保持 / 补给等任务类型，\(\mathbf T_{WG}\) 为目标位姿；\(\varepsilon_p\ge0\) 是位置容差，单位 m，\(\varepsilon_\psi\ge0\) 是航向容差，单位 rad。目标在地图系表达；从裁判坐标产生时要先完成场地到地图的标定变换。保持、取消与过期需要明确状态，不能只靠某个特殊坐标值表达。

#### 3.1.8 全局路径

$$
\boldsymbol\Gamma_k=(\mathcal H_k^W,\mathrm{id}_g,\mathrm{map\_id},
\{\mathbf p_j^W\}_{j=0}^{N_\Gamma},\sigma_\Gamma,t_{\mathrm{expire},\Gamma}),
\qquad \mathbf p_j^W\in\mathbb R^3.
$$

有序路径点用 m 表达几何通路，可由地表补全高度。\(\sigma_\Gamma\) 区分可用、不可达等结果；`map_id` 说明所依据环境的会话与版本。路径的点索引不是执行时间，点间隔也不能直接当速度。工程上可用更丰富的轨迹结构存储全局结果，但其几何与时间含义仍需分别说明。

#### 3.1.9 局部轨迹

$$
\mathcal R_k=\left(\mathcal H_k^W,\mathrm{id}_g,\mathrm{map\_id},
\{(\tau_j,\mathbf T_{WB,j}^\star,\mathbf v_j^{W,\star},\omega_j^\star)\}_{j=0}^{N_R},
\sigma_R,t_{\mathrm{expire},R}\right).
$$

\(\tau_j\) 为相对轨迹起始时刻的秒数，非负且递增；实际参考时刻为 \(\mathcal H_k^W.t+\tau_j\)。位姿的平移单位为 m，参考线速度为 m/s，在 W 表达；\(\omega_j^\star\) 为航向参考角速度，单位 rad/s。星号表示期望值，不是新测量。

局部轨迹同时包含空间与时间信息，控制器按当前控制时刻取参考，不按“第几次循环”依次取点。它还必须关联当前目标与所依据的 Map 版本。

#### 3.1.10 底盘方式与控制命令

$$
\begin{aligned}
m_n&\in\{\mathrm{normal},\mathrm{spin}\},\qquad\Omega_{\mathrm{spin},n}\in\mathbb R,\\
\mathbf u_n^B&=[v_{x,n}^B,v_{y,n}^B,\omega_n]^\mathsf T,\\
\mathcal C_n&=(\mathcal H_n^B,\mathbf u_n^B,t_{\mathrm{expire},C},\sigma_C).
\end{aligned}
$$

\(m_n\) 选择普通或小陀螺朝向策略，\(\Omega_{\mathrm{spin},n}\) 为有符号自转角速度，单位 rad/s；它是生成旋转参考的策略量，不直接代替最终执行值。\(v_x^B,v_y^B\) 为实际底盘参考系中的速度，单位 m/s，\(\omega_n\) 为角速度，单位 rad/s；\(\mathcal C_n\) 是包含有效性和期限的完整命令。

纯遥控与导航控制可以产生物理意义相同的速度，但来源与控制权不同；需要明确的选择机制，不能把两路简单相加。坐标变换必须使用实际底盘状态，模式的详细模型见[底盘控制](MOTION_CONTROL.md)。

### 3.2 参数的具体定义

| 参数 | 组成与类型 / 单位 | 约束及作用 |
|---|---|---|
| \(\Theta_{\mathrm{frame}}\) | 固定 \(\mathbf C_0\)、安装刚体变换，以及动态变换的来源与采样约定 | 平移 m，旋转有效；动态值按查询时刻取，不能当常数 |
| \(\boldsymbol\rho_{\mathrm{shape}}\) | 长、宽、高与水平 / 高度安全余量，m | 尺寸大于零，余量非负；决定足迹与净空需求 |
| \(\boldsymbol\rho_{\mathrm{terrain}}\) | 上坡、下坡、横坡上限，rad；上台阶、落差等能力，m | 非负且由本车标定；决定地形可通过范围 |
| \(\boldsymbol\rho_{\mathrm{motion}}\) | 平移速度上限，m/s；角速度上限，rad/s；模型支持时的加速度约束 | 执行上限需与硬件一致，平移与旋转联合可行性另行验证 |
| \(\Theta_{\mathrm{map}}\) | Map 类型、分辨率 r（m）、原点（m）、覆盖范围、值域与证据寿命（s） | r 大于零；未知、过期与占据类别有明确语义 |
| \(\Theta_{\mathrm{plan}}\) | 边代价、权重、巡航速度、采样 / 平滑约定 | 代价尺度和距离 / 时间单位相容；这些量影响输出路径与轨迹 |
| \(\Theta_{\mathrm{control}}\) | 周期（s）、前视（m）、PID 增益或 MPC 权重与预测步长（s） | 增益单位取决于误差与输出；预测步长与执行周期分开定义 |

车体能力统一写作 \(\boldsymbol\rho=(\boldsymbol\rho_{\mathrm{shape}},\boldsymbol\rho_{\mathrm{terrain}},\boldsymbol\rho_{\mathrm{motion}})\)。参数由标定与配置提供，变量由本轮观测、估计或策略更新产生；某项约束未建模时，不能只在表中写一个上限便当作算法已执行了它。

### 3.3 完整自主导航链，再看各模式保留什么

先以比赛自主状态为完整链路：**裁判信息与任务策略主要确定去哪里，导航模块根据状态和环境 Map 计算怎样到达。** 决策分支与环境分支在规划输入处汇合。

| 环节 | 输入 → 输出 |
|---|---|
| 任务分支 | 裁判数据与策略状态、必要的自身状态 → Decision → 导航任务 \(\mathbf g_k\) |
| 定位分支 | 同步观测 \(\mathcal Z_k\)、先验 \(\mathcal M_0\)、坐标标定 → SLAM / 状态适配 → \(\mathcal S_k,\mathcal P_k^W,\mathbf o_k^W\) |
| 环境分支 | 当前配准扫描、原点、状态与历史证据 → Perception → 环境 Map \(\mathfrak M_k\) |
| 规划汇合 | 状态、目标、Map、车体参数 → Planning → 路径 \(\boldsymbol\Gamma_k\) 与轨迹 \(\mathcal R_k\) |
| 执行闭环 | 状态、轨迹、运动策略与约束 → Control → 命令 \(\mathcal C_n\) → 电控执行 → 下一轮观测与反馈 |

感知 Map 可以导致绕行、拒绝不可行运动或停止，但它与“根据裁判数据选择补给等任务”是不同层面的功能。框架不需要为了描述自主导航，再复制一条仅目标来源不同的半自主算法链。

| 运行模式 | 完整链中保留哪些部分 | 替换或不启用哪些部分 |
|---|---|---|
| 自主导航 | 定位、环境 Map、规划、控制和反馈 | 使用裁判系统与策略生成任务 |
| 半自主调试 | 保留同一定位、环境 Map、规划、控制与反馈 | 人工导航点替换任务生成入口；不启用裁判任务决策 |
| 纯遥控建图 | 传感器接入、TF 查询、SLAM、地图累积与保存 | 任务决策、导航规划和导航控制不产生运动命令；电控执行遥控速度 |
| 纯遥控观察定位 | 传感器接入、TF 查询与定位；所需环境结果用于观察 | 不启用导航目标与规划控制；可不保存新地图 |

模式差别在入口替换和模块启停，而不是为每个模式设计一套不同的定位、Map 或控制算法。普通 / 小陀螺是另一项底盘运动策略，不能与此处的任务来源模式混为一谈。

### 3.4 各层共同遵守的数据约定

每个输出都需要能在下游找到明确输入，同时保持参考系、时刻、身份与有效性一致。参考系、任务或 Map 版本改变后，旧结果不能只靠重新打时间戳继续使用。状态无效、任务取消和正常到达需要不同状态表达；具体停止与控制权切换由模式管理及设备接口共同落实。


## 4. 继续学习各模块

导航相关模块、独立算法与运行说明都归在左侧“导航”目录下。先理解模块的数据模型，再进入各算法的推导与论文。

| 模块 | 概念入口 | 独立算法与实践 |
|---|---|---|
| 定位 / LIO | [定位输出与边界](LOCALIZATION.md) | [Point-LIO](../slam-algorithms/POINT_LIO.md)、[Faster-LIO](../slam-algorithms/FASTER_LIO.md)、[Super-LIO](../slam-algorithms/SUPER_LIO.md) |
| 地图与环境感知 | [地图表示](MAP_REPRESENTATIONS.md)、[环境感知](PERCEPTION.md) | [历史体素](../perception-algorithms/PERSISTENT_VOXEL.md)、[高程图](../perception-algorithms/HEIGHT_MAP.md)、[ROG-Map](../perception-algorithms/ROG_MAP.md)、[M-detector](../perception-algorithms/M_DETECTOR.md)、[ESDF](../perception-algorithms/ESDF.md) |
| 路径与轨迹规划 | [规划模型与感知要求](PLANNING.md) | [Dijkstra](../planning-algorithms/DIJKSTRA.md)、[A*](../planning-algorithms/A_STAR.md)、[JPS](../planning-algorithms/JPS.md)、[B 样条](../planning-algorithms/BSPLINE.md)、[Hybrid A*](../planning-algorithms/HYBRID_A_STAR.md)、[RRT](../planning-algorithms/RRT.md)、[RRT*](../planning-algorithms/RRT_STAR.md) |
| 底盘控制 | [轨迹跟踪与底盘模型](MOTION_CONTROL.md) | [全向 PID](../control-algorithms/OMNI_PID.md)、[底盘 MPC](../control-algorithms/BASE_MPC.md) |
| 运行与接入 | [模式与消息接入对照](NAVIGATION_INTEGRATION.md)、[导航线程拓扑](../architecture/NAVIGATION_THREAD_TOPOLOGY.md) | [导航接口参考](../reference/NAVIGATION_API.md) |

实验入口见[仿真上手](../getting-started/SIMULATION_QUICK_START.md)与[实车上手](../getting-started/HARDWARE_QUICK_START.md)。
