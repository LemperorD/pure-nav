# 几何云台解算：三维位置到视线角度

> **一句话看懂：** 最直接的位置模式云台解算——把目标世界坐标转到底盘系并扣掉云台安装偏移后，直接用 `atan2` 算出指向目标的几何 `yaw` 和 `pitch` 角度，交给电控位置环去转。

## 先读来源：论文与实现关系

- [S. Hutchinson, G. D. Hager & P. I. Corke, A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972)：视觉几何到反馈闭环的背景；本页视线 atan2 是通用几何，未声称实现论文全部视觉伺服。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 gimbal 位置模式。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml` ](../../../src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `gimbal` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `gimbal_offset_m` | `[0, 0, 0]` | 云台原点相对 base 的三维平移 m；应标定而不是为降低误差随意微调。 |
| `validity_s` | `0.1` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |

### 概括性的调参顺序

先验证坐标轴正方向与零位，再标定安装偏移；用多个距离/方位靶点验证，不通过改控制增益掩盖外参误差。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 固定参考系目标/预测序列、当前车体/云台状态、安装偏移；反馈时间须有效且与控制时刻相容。 |
| 输出 | 位置模式 AimSolution：yaw_rad、pitch_rad、track_id 与期限，不是开火或弹道命令。 |

<div class="equation">d_B=R_BW(p_target,W−p_base,W)−gimbal_offset_m；yaw=atan2(d_y,d_x)，pitch=atan2(d_z,√(d_x²+d_y²))。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`gimbal_offset_m` 改变视线起点，近距离影响更显著。`validity_s` 限制命令生命周期；`frequency_hz` 仅是产品期望节拍。目标在竖直奇异方向或失效时应拒绝，而非返回任意角度。

几何解算只回答云台应指向哪里。能否实际到达、如何处理惯性和速度限制，还依赖设备位置环或额外控制器。

## 1. 先求同一时刻的相对位置

目标位置在固定参考系 W，底盘位姿 T_WB，则 p_B=R_WBᵀ(p_W−t_WB)。再扣除云台安装平移，得到用于视线计算的向量 d=[x,y,z]。

<div class="equation">ρ=√(x²+y²)<br>yaw=atan2(y,x)，pitch=atan2(z,ρ)</div>

这是本内核使用的几何正仰角表达。实际设备机械零位、轴符号及旋转链必须与产品约定核对；不能把相机 y 向下的像素/向量直接代入底盘视线公式。

## 2. 几何参考不是闭环控制

算法输出目标角，未使用 PID 积分或预测执行器动力学。设备若执行位置环，会自行用反馈闭环；没有位置环时，仅有角度数值不会让电机移动。

例如 d=[2,2,1] m，yaw=45°，pitch≈19.47°；若底盘原地转动，固定世界目标的车体系方向随之变化，需要重新做变换而非把旧角度一直下发。

## 3. 目标与观察者时间

当前目标通过预测器序列首点对齐控制时刻；几何产品只请求当前点，不需要 MPC 的整段未来网格。原始估计、观察者、反馈的期限与参考系仍需检查，生成预测不表示图像更新。

短时窗底盘位姿视为固定，没有未来底盘运动补偿。安装平移、相机偏置与目标距离有关，近距离忽略杆臂尤其明显。

## 4. 退化与有效性

零向量或水平距离太小会使方向/角度导数退化；非有限数据、失效目标和参考系错配应返回无效解。yaw 是周期角，设备应选相容最短路径并处理实际机械范围。

当前产品不含机械行程约束、弹道、飞行时间或发射控制；位置模式 `yaw_rate/pitch_rate` 为零，并非声明真实电机速度为零。

## 5. 验证

先用 x/y/z 轴已知点检查角度符号，再测试 180°边界、不同底盘姿态、安装平移与失效输入。设备位置环的跟随误差应单独测量，不能归给 atan2 解算本身。

## 公式与代码逐项对应

下表将几何云台的输入校验、参考系变换、视线角求解与有效期截断逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 预测点请求与输入校验 | 非弹道模式仅请求当前控制时刻单点 | `src/auto_aim/autoaim_common/solver/product.cpp` | `GimbalSolver::predictionRequest`, `GimbalSolver::solve` | 请求 `{now_ns, 10000000, 1}`；拒绝 `kLost`/`kAcquiring`、观察者无效、过期（`valid_until_ns <= now_ns`）、参考系不匹配或非单位四元数 |
| 参考系到底盘系及安装偏置：<br>\(d_B = R_{WB}^{-1}(p_W - t_{WB}) - \text{gimbal\_offset\_m}\) | \(p_W\) 为 `target.points.front().pose.position`；\(R_{WB},t_{WB}\) 为 `base_pose` | `src/auto_aim/autoaim_common/solver/product.cpp` | `GimbalSolver::solve`, `in_base`, `offset`, `delta` | 先用 `base_pose.orientation.inverse()` 转至底盘系，再减去 `options_.gimbal_offset_m` 得到相对云台中心的视线向量 `delta` |
| 视线角度解算：<br>\(\rho=\sqrt{x^2+y^2}\)，\(\psi=\operatorname{atan2}(y,x)\)，\(\theta=\operatorname{atan2}(z,\rho)\) | \(x,y,z\) 为 `delta` 分量；\(\psi\) 为 `yaw_rad`，\(\theta\) 为 `pitch_rad` | `src/auto_aim/gimbal/gimbal_solver.cpp` | `gimbal::solve` | 水平距离 `horizontal < 1e-9`（正上方/正下方奇异）或输出非有限时返回 `false`；不计算角速度，默认保持位置模式 |
| 有效期截断与状态发布：<br>\(t_{\text{valid}}=\min(t_{\text{target}}, t_{\text{now}}+T_{\text{validity}})\) | \(T_{\text{validity}}\) 为 `options_.validity_s` | `src/auto_aim/autoaim_common/solver/product.cpp` | `GimbalSolver::solve`, `solution.valid_until_ns` | 检查时间戳加法不溢出 `Timestamp` 上限后截断有效期，置 `solution.status = kValid` |

## 仓库实现与配置

- [src/auto_aim/gimbal/gimbal_solver.cpp](../../../src/auto_aim/gimbal/gimbal_solver.cpp)
- [src/auto_aim/autoaim_common/solver/product.cpp](../../../src/auto_aim/autoaim_common/solver/product.cpp)

选择 `algorithms.gimbal: gimbal`，配置见 [gimbal/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml)。输出 `kPosition`。

返回[算法目录](../learning/ALGORITHMS.md)。
