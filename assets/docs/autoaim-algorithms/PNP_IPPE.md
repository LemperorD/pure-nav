# PnP / IPPE：平面关键点到三维位姿

> **实现状态：已用于装甲板几何估计。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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

## 仓库实现与配置

- [src/auto_aim/predictor/armor_pose.cpp](../../../src/auto_aim/predictor/armor_pose.cpp)
- [src/auto_aim/autoaim_common/tracker/vehicle_product.cpp](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.cpp)

`vehicle_ekf` / `outpost` 的板尺寸和 `max_reprojection_error_px` 在各跟踪后端配置；相机标定由输入设备提供。

## 论文与进一步阅读

- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：当前所用平面位姿算法的原始论文。
- [IPPE 作者实现](https://github.com/tobycollins/IPPE)：作者说明、书目及平面多解背景。
- [OpenCV PnP 官方说明](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)：核对变换方向、方法与输入要求。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
