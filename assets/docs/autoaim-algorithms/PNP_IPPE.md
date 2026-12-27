# PnP / IPPE：平面关键点到三维位姿

> **一句话看懂：** 只要知道一块平面装甲板的真实长宽（一把物理尺子）和它在图像里四个角点的像素坐标，PnP/IPPE 就能反推出它离相机几米、歪了多少度；IPPE 专门针对平面目标直接给出两个候选朝向解，避免在正面附近陷入局部极值。

## 先读来源：论文与实现关系

- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：当前所用平面位姿算法的原始论文。
- [IPPE 作者实现](https://github.com/tobycollins/IPPE)：作者说明、书目及平面多解背景。
- [OpenCV PnP 官方说明](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)：核对变换方向、方法与输入要求。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已用于装甲板几何估计。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `intrinsics` | `3×3` | 相机内参 K，fx/fy/cx/cy 以 px 表示。 |
| `distortion` | `空或 4/5/8/12/14 项` | OpenCV 支持的畸变模型系数；数量与标定模型一致。 |
| `size_m` | `[w,h]` | 角点之间真实宽高 m，由所选目标类型给定。 |
| `max_reprojection_error_px` | `调用者给定` | 四点欧氏残差的 RMS 上限 px；不是单个角点坐标差。 |
| `corners` | `4×2` | 固定点序的原图像素坐标，须为有限凸四边形。 |

### 概括性的调参顺序

先标定 K/D 和真实尺寸，固定点序，再测静态多角度重投影分布，最后设 max_reprojection_error_px 并结合时序角门控。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 4 个凸四边形角点 [左上,左下,右下,右上]∈R^(4×2)，真实宽高 size_m，K∈R^(3×3)，D 与 RMS 门限。 |
| 输出 | `optional<ArmorPose>`：p_C∈R³、q_CO、reprojection_rmse_px；无有效解返回 nullopt。 |

<div class="equation">P_i=(±w/2,±h/2,0)，z_i=π_K,D(R_CO P_i+t_CO)；求平面候选姿态，拒绝负深度，再取 RMS 最小的合法解。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`intrinsics/distortion/size_m/max_reprojection_error_px` 是当前函数参数原名；它调用 OpenCV IPPE，不把这四个名称说成论文作者代码的全套配置。尺寸误差引起尺度偏差，调大 RMS 门限无法修正。

PnP 使用已知三维点及对应像素求相机相对物体的姿态。当前装甲板内核使用平面 IPPE 候选求解，并通过深度、朝向与重投影筛选。

## 1. 未知量与投影模型

已知板上点 Pᵢᴬ、像素 zᵢ、内参 K 与畸变 D，未知 R_CA,t_CA 把板系 A 变到相机系 C。

<div class="equation">pᵢᶜ=R_CA Pᵢᴬ+t_CA<br>ẑᵢ=π(K,D,pᵢᶜ)<br>J(R,t)=Σ‖zᵢ−ẑᵢ‖²</div>

忽略畸变时 u=fx X/Z+cx、v=fy Y/Z+cy。板尺寸用米，平移才是米；像素残差和三维位置残差单位不同。

## 2. 平面为什么可能有多解

板四角共面时，单应性把平面坐标映射到图像。某些视角下两个姿态在图像上很接近，噪声会使候选排序不稳定。IPPE 针对平面问题生成姿态候选，不能只取第一个而忽略物理检查。

本工程使用 `solvePnPGeneric(..., SOLVEPNP_IPPE)`；不是把任何四点传给通用迭代器。正深度、板法向与位置的相对关系、所有角点在相机前以及重投影 RMS 均参与筛选。

## 3. 角点顺序的具体合同

当前装甲板顺序为左上→左下→右下→右上，对应物点 [−w,−h,0]、[−w,h,0]、[w,h,0]、[w,−h,0]，w/h 为实际宽高的一半。重复、交叉和近零面积四边形拒绝。

同一组像素用错误点序可能仍能返回有限矩阵，但物理朝向已错。相机 x 右/y 下/z 前与装甲板、世界和云台坐标必须逐步变换。

## 4. 尺度与误差例子

目标像素宽度约满足 w_px≈fx W/Z；因此 |δZ|≈fx W|δw|/w_px²。远距离时相同 1 px 角点误差会带来更大深度误差。正面板的朝向也可能比位置敏感，不能用统一小方差表达所有姿态。

低重投影误差只说明图像拟合好；错误内参或尺寸可以被某些位姿吸收，仍产生明显三维误差。

## 5. 计算与验收

校验相机参数和点序 → 建立真实尺寸物点 → 求候选 → 筛物理条件 → 重投影算 RMS → 选通过者 → 用曝光时刻观察者变换到跟踪系。

验证应使用独立距离/姿态真值，按距离和倾角分组；再固定物体转云台，检查世界系位置是否稳定。符五点初始化有独立合同，不应直接套装甲板物点排列。

## 公式与代码逐项对应

下表将平面四点凸性校验、IPPE 候选求解、物理筛选与相机到世界系变换逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 内参、畸变与尺寸校验 | 验证 \(K\) 末行 `[0,0,1]` 及正定焦距 | `src/auto_aim/predictor/armor_pose.cpp` | `estimateArmorPose` | 要求 `fx, fy > 0`、`size_m` 正有限、`max_reprojection_error_px > 0`；`distortion` 仅允许空或 4/5/8/12/14 长度有限向量 |
| 凸四边形与固定点序校验：<br>\(\text{cross}_i=(c_{i+1}-c_i)\times(c_{i+2}-c_{i+1}) < 0\) | \(c_i\) 为像素角点（左上→左下→右下→右上） | `src/auto_aim/predictor/armor_pose.cpp` | `estimateArmorPose` 内 `cross`, `sign` | 拒绝 `\lvert cross \rvert < 1e-4`、符号翻转或 `sign >= 0`（在图像 y 轴向下约定下须为负有向面积） |
| 平面物点定义与 IPPE 求解：<br>\(P_i=(\pm w/2, \pm h/2, 0)^T\) | \(w,h\) 为 `size_m[0]/2`, `size_m[1]/2` | `src/auto_aim/predictor/armor_pose.cpp` | `object`, `cv::solvePnPGeneric(..., cv::SOLVEPNP_IPPE)` | 物点顺序严格对应 `[-w,-h,0], [-w,h,0], [w,h,0], [w,-h,0]`；调用 `solvePnPGeneric` 获取多组旋转/平移候选 |
| 物理合法性与法向筛选：<br>\(t_z > 0\)，\(r_z \cdot t > 0\)，\((R P_i + t)_z > 0\) | \(r_z = R_{:,2}\) 为板系 +z 轴（指向车内） | `src/auto_aim/predictor/armor_pose.cpp` | `cv::Rodrigues`, `r`, `t`, `positive_depth` | 拒绝相机后方解、法向背离光心解及任一物点深度非正的候选；异常捕获 `cv::Exception` 返回 `nullopt` |
| 重投影 RMS 择优：<br>\(e=\sqrt{\frac{1}{4}\sum_{j=0}^3 \lVert \hat{z}_j - z_j \rVert_2^2} \le e_{\max}\) | \(\hat{z}_j\) 为重投影像素；\(e_{\max}\) 为 `max_reprojection_error_px` | `src/auto_aim/predictor/armor_pose.cpp` | `cv::projectPoints`, `best_error`, `ArmorPose` | 遍历所有物理合法候选取最小 RMSE 者，构造 `ArmorPose{t, Quaterniond(r).normalized(), error}` |
| 整车/前哨板世界系变换 | 相机→云台→底盘→世界系及法向门限 | `vehicle_product.cpp`, `special_product.cpp` | `VehicleEkfTracker::observations`, `SpecialTracker::updateOutpost` | 依据 `large_class_ids` 选大小板尺寸；拒绝水平法向 `normal.head<2>().norm() < 0.2`，取 `yaw_rad = std::atan2(normal.y(), normal.x())` |
| 符五点独立 IPPE 初始化 | 五点菱形极点 + 共用 R 标与装甲板分离 | `src/auto_aim/autoaim_common/tracker/special_product.cpp` | `runePose`, `RunePose` | 使用 `rune_radius_m`, `rune_half_width_m`, `rune_half_height_m` 构造 5 个共面物点调用 `SOLVEPNP_IPPE`，不复用四点 `estimateArmorPose` |

## 仓库实现与配置

- [src/auto_aim/predictor/armor_pose.cpp](../../../src/auto_aim/predictor/armor_pose.cpp)
- [src/auto_aim/autoaim_common/tracker/vehicle_product.cpp](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.cpp)

`vehicle_ekf` / `outpost` 的板尺寸和 `max_reprojection_error_px` 在各跟踪后端配置；相机标定由输入设备提供。

返回[算法目录](../learning/ALGORITHMS.md)。
