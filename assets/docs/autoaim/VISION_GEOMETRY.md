# 视觉几何：相机、关键点与三维位姿

> **一句话看懂这一层在干什么：** 照片把三维世界拍扁成了二维像素，丢失了“远近（深度）”。我们之所以能从一张照片反推出装甲板离我们几米、朝哪歪，靠的是一把**已知的物理尺子**（小装甲板宽 135 mm、大装甲板宽 230 mm）和**标定好的相机透镜模型**——先算清板子相对相机的三维位姿，再叠加曝光时刻的底盘和云台姿态，还原出它在世界系里的真实位置。

## 本模块的输入、输出与数学边界

输入检测关键点、真实目标尺寸、相机内参 \(\mathbf K\)、畸变参数 \(\mathbf D\) 与曝光时刻观察者状态；输出相机系或固定世界系下的目标三维位姿及重投影误差（注意：**单帧 PnP 只给位置和朝向，不直接给目标速度**）。

$$
\begin{aligned}
\mathbf K &= \begin{bmatrix}f_x & 0 & c_x\\0 & f_y & c_y\\0 & 0 & 1\end{bmatrix},
\qquad
\begin{bmatrix}u\\v\end{bmatrix} = \pi_{\mathbf K,\mathbf D}(\mathbf R_{CO}\mathbf P_O+\mathbf t_{CO}),\\
(\mathbf R_{CO},\mathbf t_{CO}) &= \arg\min_{\mathbf R,\mathbf t}\sum_{i=1}^{N}\left\|\pi_{\mathbf K,\mathbf D}(\mathbf R\mathbf P_i+\mathbf t)-\mathbf k_i\right\|^2,\\
\mathrm{RMSE} &= \sqrt{\frac{1}{N}\sum_{i=1}^{N}\|\mathbf r_i\|^2}\quad(\text{单位：px}),\\
\mathbf T_{WO} &= \mathbf T_{WB}(t_{\mathrm{exp}})\,\mathbf T_{BG}(t_{\mathrm{exp}})\,\mathbf T_{GC}\,\mathbf T_{CO}.
\end{aligned}
$$

畸变模型 \(\mathbf D\) 作用在归一化成像平面坐标上，再用内参 \(\mathbf K\) 映射到像素，**不是**直接对三维米制坐标做多项式。内参焦距单位为像素（px），外参平移单位为米（m）。详见 [PnP / IPPE](../autoaim-algorithms/PNP_IPPE.md) 与[模块输入输出总表](../architecture/MODULE_CONTRACTS.md)。

## 1. 针孔相机模型：三维点怎么变成像素

相机光学系 \(\mathbf p_C=[X,Y,Z]^\mathsf T\) 遵循计算机视觉惯例：**\(x\) 向右、\(y\) 向下、\(z\) 沿光轴向前**。忽略镜头畸变时，相似三角形直接给出像素坐标：

$$
u = f_x\frac{X}{Z} + c_x, \qquad v = f_y\frac{Y}{Z} + c_y \qquad (Z>0).
$$

其中 \(f_x, f_y\) 是以像素计的等效焦距，\((c_x,c_y)\) 是图像主点（光心投影位置）。

> **最容易踩的工程坑：** 如果你改了相机分辨率、做了画面裁剪（ROI），或者给神经网络喂图时做了缩放和黑边填充（letterbox），像素坐标和主点位置全变了——**解码出来的检测框和关键点必须严格逆变换回标定时的原始图像坐标系**，再送进内参 \(\mathbf K\) 计算。

## 2. 为什么目标越远，测距抖得越厉害？

在简单的尺寸反投影原型里，假设装甲板正对相机，真实宽度为 \(W\)、图像里占了 \(w_{\mathrm{px}}\) 个像素，则近似深度为 \(Z \approx f_x W / w_{\mathrm{px}}\)。对它求一阶微分，立刻就能看清深度误差的放大规律：

$$
|\delta Z| \approx \frac{f_x W}{w_{\mathrm{px}}^2}\,|\delta w| = \frac{Z^2}{f_x W}\,|\delta w|.
$$

> **算一笔直觉账：** 注意分子上是 **\(Z^2\)**！这意味着目标距离翻一倍，画面里装甲板宽度缩一半，**哪怕检测关键点依然只抖动 1 个像素，算出来的距离误差也会直接暴涨 4 倍！** 并且装甲板一旦转斜，投影宽度会缩短，不能把检测框宽当成真实物宽。这就是为什么“画面里检测框看着很稳，三维测距却在前后乱跳”的根本原因。

## 3. PnP：用四个角点反推三维位置和朝向

已知装甲板上的三维角点 \(\mathbf P_i^A\)（以米为单位，按固定顺时针/逆时针编号）与图像里检测到的对应角点 \(\mathbf z_i\)，PnP 求解物体系 \(A\) 到相机系 \(C\) 的刚体变换 \((\mathbf R_{CA},\mathbf t_{CA})\)，让重投影像素误差平方和最小：

$$
\min_{\mathbf R_{CA},\mathbf t_{CA}} \sum_{i=1}^{N}\left\|\mathbf z_i - \pi(\mathbf K,\mathbf D,\mathbf R_{CA}\mathbf P_i^A + \mathbf t_{CA})\right\|^2.
$$

使用 PnP 时有三点必须牢记：
1. **点序错一个，姿态全飞**：左上、左下、右下、右上必须和模型定义一一对应；装甲板大小板物理尺寸选错，算出的距离会按比例整体缩放失真。
2. **平面四点天生有“镜像二义性”**：当一块平面板几乎正对相机且稍远时，“稍微向左偏 15°”和“稍微向右偏 15°”在照片上的投影极其相似（IPPE 正是为此给出两个候选解）。**重投影误差很小只说明图片对得上，不能单独证明朝向一定选对了**——必须结合物理朝向合理性和下游时序滤波一起把关。
3. **变换方向别搞反**：PnP 输出的 \(\mathbf T_{CA}\) 把物体坐标变到相机系；想要相机在物体系的位姿需要取逆。

当前 `vehicle_ekf` 按大小板真实尺寸采用四角点 PnP，能量机关使用独立五关键点契约及平面初始化。换网络权重或改物理尺寸时，务必同步核对几何定义。

## 4. 世界系变换与观察者运动补偿

从相机看到的装甲板位姿，一步步换算回固定世界系 \(W\)：

$$
\mathbf T_{WA}(t_{\mathrm{img}}) = \mathbf T_{WB}(t_{\mathrm{img}})\,\mathbf T_{BG}(t_{\mathrm{img}})\,\mathbf T_{GC}\,\mathbf T_{CA}(t_{\mathrm{img}}).
$$

其中 \(W\) 为世界系、\(B\) 为底盘、\(G\) 为云台、\(C\) 为相机、\(A\) 为装甲板；\(\mathbf T_{GC}\) 是标定外参，\(\mathbf T_{WB}\) 和 \(\mathbf T_{BG}\) 必须取**图像曝光时刻 \(t_{\mathrm{img}}\)** 的插值状态（且保留底盘 roll/pitch，不能只用平面 yaw）。

> **为什么要先补偿观察者运动，再去算目标速度？** 想象你坐在转椅上拿手机拍桌上静止的水杯——椅子一转，水杯在画面里飞快掠过。如果不先把椅子（底盘+云台）在曝光那一刻的转动扣掉，下游滤波器就会把水杯误判成高速飞驰的赛车！

当前代码中的 `CameraModel.camera_in_gimbal`、`ObserverState` 和 `gimbal_offset_m` 分别承载部分机械几何。上实车时，云台旋转顺序、正方向符号与支座平移必须按本车实测标定核对。

## 5. 最省心的三步验证法

1. **静态靶测距**：在 2 m、4 m、6 m 和不同斜角放一块已知尺寸的静止装甲板，对照卷尺/激光测距仪检查重投影误差、距离和朝向误差；
2. **转云台验外参**：保持目标和底盘静止，左右上下转动云台——如果 \(\mathbf T_{WA}\) 算对了，世界系里的目标位置应该几乎纹丝不动；
3. **动底盘验时延**：移动底盘观察世界系目标是否出现“跟着车动”的虚假速度，这是排查曝光时间戳和反馈延迟最灵敏的方法。

下一章：[目标状态估计：关联、滤波与运动模型](TARGET_ESTIMATION.md)。PnP 数学约定可参考 [OpenCV solvePnP 官方文档](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)。

## 逐个算法深入阅读

- [颜色连通域检测：从 RGB 到目标候选框](../autoaim-algorithms/COLOR_DETECTOR.md)：零模型原型 `color_detector`。
- [神经网络关键点检测：模型契约与 NMS](../autoaim-algorithms/ARMOR_NETWORK.md)：装甲板与能量机关网络检测产品。
- [PnP / IPPE：平面关键点到三维位姿](../autoaim-algorithms/PNP_IPPE.md)：装甲板平面位姿估计核心。
