# 2026-12-27 晚 · FAST-LIO2 学习对话

> 迁移后请从 [manifold_toolkit](include/ikfom/manifold_toolkit/) 进入。下文保留当时的发言和行号，链接已按本文件的位置和新目录调整。第一轮说到的编译错误是迁移前的状态。

## 第一轮 · 用户

今晚我想静下心来研究一下fastlio2,所以我把fastlio2的源码下载下来并尝试一步步复现，看一下我现在的复现情况如何，然后先帮我一步步理解ikfom内部的这些代码

## 助手 · 进度

我先读仓库的 SLAM 调试指南，再对照原版和你写的 `fastlio`，看看已经复现到哪一步。讲解会从你打开的 `vect.hpp` 入手，沿着实际调用关系往上走。

## 助手 · 回复

我把你下载的 `FAST_LIO` 和你自己写的 `fastlio` 对照看了一遍。今晚我们可以按照你手写复现的节奏来学，先把每一个底层类为什么存在、解决什么数学问题、用了什么 C++ 技巧弄明白，再逐渐进入滤波器。

我暂时没有修改你的代码，保留你自己动手实现的过程。

### 一、你现在复现到哪里了？

目前你的目录结构是这样的。

```text
fastlio/include/ikfom/
├── esekfom/
│   ├── esekfom.hpp           开始搭建
│   └── util.hpp              空文件
└── mtk/
    ├── manifold_type/
    │   ├── vect.hpp          已实现大部分内容
    │   └── SOn.hpp           开始搭建
    ├── src/
    │   ├── vect_view.hpp     主体已实现
    │   └── sub_manifold.hpp  部分实现
    └── start_index.hpp       开始搭建
```

对照原版，当前进度如下。

| 模块 | 作用 | 复现情况 |
|---|---|---|
| `vectview` | 向量内存映射 | 🟢 主体已完成 |
| `vect` | 欧氏空间状态量 | 🟡 主体已有，存在编译错误 |
| `SubManifold` | 子流形与索引管理 | 🟡 部分完成 |
| `startIdx` | 状态向量和协方差分块 | ⚪ 刚开始 |
| `mtkmath` | 李群相关数学运算 | ⚪ 未实现 |
| `SOn` | 旋转流形 | ⚪ 刚开始 |
| `S2` | 球面流形 | ⚪ 未实现 |
| `build_manifold` | 构建复合状态空间 | ⚪ 未实现 |
| `esekfom` | 迭代误差状态卡尔曼滤波器 | ⚪ 刚开始 |
| `use-ikfom` | FAST-LIO2 具体状态模型 | ⚪ 未实现 |

你现在处于 **IKFoM 的数学基础设施搭建阶段**，还没有进入滤波器本身。

我也实际做了独立头文件编译检查，发现几个需要注意的地方。

- [vect.hpp:22](include/ikfom/manifold_toolkit/manifold_type/vect.hpp) 的模板参数改成了 `Dim`，但是内部仍然大量使用原版的 `D`。
- `vect.hpp` 直接包含 Eigen 内部的 `Matrix.h`，独立编译会失败，建议使用 `<Eigen/Core>`。
- [sub_manifold.hpp:19](include/ikfom/manifold_toolkit/src/sub_manifold.hpp) 的枚举定义末尾缺少分号。
- 原版使用 `IDX`，你改成了 `INDEX`，后续宏和索引代码需要保持一致。
- `start_index.hpp` 中的包含路径还没有适配你重新命名后的文件。

你的 `vect_view.hpp` 已经可以独立编译，我还实际验证了通过它修改一个 23 维向量中的局部三维数据，结果正确。

这些问题我们可以随着学习逐个解决。

---

### 二、首先理解 IKFoM 到底在干什么

先暂时离开那些复杂的 C++ 模板。

IKFoM 的全称是 **Iterated Kalman Filter on Manifolds**，即流形上的迭代卡尔曼滤波。

它内部主要分成两个部分。

```text
                    IKFoM
                      │
         ┌────────────┴────────────┐
         │                         │
        MTK                    ESEKFOM
 Manifold Toolkit          误差状态滤波器
         │                         │
   定义状态怎么表示             IMU 预测
   定义状态怎么相加             协方差传播
   定义状态怎么相减             激光雷达更新
   定义状态如何组合             迭代求解
```

你现在写的基本都是左边。

那么问题来了。

**为什么一个卡尔曼滤波器，需要这么大一套数学工具？Eigen 不够用吗？**

我们从 FAST-LIO2 真正需要估计的状态开始理解。

#### 2.1 FAST-LIO2 的状态变量

打开原版的 [use-ikfom.hpp](../FAST_LIO/include/use-ikfom.hpp#L12)。

```cpp
MTK_BUILD_MANIFOLD(state_ikfom,
((vect3, pos))
((SO3, rot))
((SO3, offset_R_L_I))
((vect3, offset_T_L_I))
((vect3, vel))
((vect3, bg))
((vect3, ba))
((S2, grav))
);
```

这几行代码非常重要。整个 IKFoM 的很多复杂设计，最终都服务于这几行代码。

把它翻译成数学语言。

$$
\mathbf{x}=
\left(
\mathbf p,\mathbf R,
\mathbf R_{LI},\mathbf t_{LI},
\mathbf v,\mathbf b_g,\mathbf b_a,\mathbf g
\right)
$$

| 变量 | 物理意义 | 所属空间 | 自由度 |
|---|---|---|---:|
| `pos` | IMU 位置 | $\mathbb R^3$ | 3 |
| `rot` | IMU 姿态 | $SO(3)$ | 3 |
| `offset_R_L_I` | 雷达到 IMU 的旋转外参 | $SO(3)$ | 3 |
| `offset_T_L_I` | 雷达到 IMU 的平移外参 | $\mathbb R^3$ | 3 |
| `vel` | IMU 速度 | $\mathbb R^3$ | 3 |
| `bg` | 陀螺仪零偏 | $\mathbb R^3$ | 3 |
| `ba` | 加速度计零偏 | $\mathbb R^3$ | 3 |
| `grav` | 重力向量，模长固定 | $S^2$ | 2 |
| **合计** | | | **23** |

这里出现了三种不同的数学空间。

- 普通向量空间 $\mathbb R^3$
- 三维旋转群 $SO(3)$
- 二维球面 $S^2$

它们的加减法规则各不相同。

#### 2.2 普通向量可以直接相加

假设当前估计的位置为：

$$
\mathbf p=
\begin{bmatrix}1\\2\\3\end{bmatrix}
$$

通过激光雷达匹配，滤波器计算出位置修正量：

$$
\delta\mathbf p=
\begin{bmatrix}0.1\\0.2\\-0.1\end{bmatrix}
$$

那么直接相加就可以了。

$$
\mathbf p'=\mathbf p+\delta\mathbf p
=
\begin{bmatrix}1.1\\2.2\\2.9\end{bmatrix}
$$

对应 Eigen 代码。

```cpp
pos += delta_pos;
```

非常自然。

#### 2.3 旋转却不能这样做

假设当前姿态用旋转矩阵表示。

$$
\mathbf R\in SO(3)
$$

旋转矩阵必须满足：

$$
\mathbf R^T\mathbf R=\mathbf I
$$

$$
\det(\mathbf R)=1
$$

如果直接给旋转矩阵加一个普通矩阵，很容易破坏正交性。

因此 FAST-LIO2 中的姿态修正采用：

$$
\mathbf R'=
\mathbf R\operatorname{Exp}(\delta\boldsymbol\theta)
$$

这里的 $\delta\boldsymbol\theta$ 是一个三维旋转向量，`Exp` 将它转换为合法的旋转。

对应原版 [SOn.hpp:233](../FAST_LIO/include/IKFoM_toolkit/mtk/types/SOn.hpp#L233)。

```cpp
void boxplus(MTK::vectview<const scalar, DOF> vec,
             scalar scale = 1) {
  SO3 delta = exp(vec, scale);
  *this = *this * delta;
}
```

注意这里的乘法顺序，这是一个右扰动模型。

#### 2.4 重力又是另一种情况

重力向量有三个分量。

$$
\mathbf g=
\begin{bmatrix}
g_x\\g_y\\g_z
\end{bmatrix}
$$

但是重力大小是固定的。

$$
\|\mathbf g\|=9.809
$$

这是你下载的 FAST-LIO2 中 `S2<double, 98090, 10000, 1>` 使用的模长。

我们真正需要估计的是重力方向。

一个位于固定半径球面上的点，只需要两个独立参数就能描述它的局部变化。

因此：

```text
重力向量的分量数    3
重力向量的自由度    2
```

这也是为什么 FAST-LIO2 的误差状态是 23 维。

---

### 三、IKFoM 最核心的设计思想

既然每种状态的加减法都不一样，那能不能给它们定义一套统一的接口？

这就是你在 `vect.hpp` 中看到的：

```cpp
boxplus()
boxminus()
oplus()
```

先理解前两个。

#### 3.1 Boxplus —— 给状态施加修正量

数学符号：

$$
\mathbf x'=\mathbf x\boxplus\delta\mathbf x
$$

不同的状态类型，实现各自的运算规则。

| 数据类型 | `boxplus` 的数学运算 |
|---|---|
| `vect` | $\mathbf p+\delta\mathbf p$ |
| `SO3` | $\mathbf R\operatorname{Exp}(\delta\boldsymbol\theta)$ |
| `S2` | 将二维局部扰动转换为球面上的旋转 |

将来滤波器只需要写：

```cpp
x_.boxplus(dx_);
```

就可以一次性完成位置、姿态、速度、零偏、重力等所有状态的修正。

原版滤波器中确实就是这么写的。

[esekfom.hpp:1817](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1817)

```cpp
x_.boxplus(dx_);
```

#### 3.2 Boxminus —— 求两个状态之间的局部误差

数学符号：

$$
\delta\mathbf x=\mathbf x_1\boxminus\mathbf x_2
$$

对于普通向量：

$$
\delta\mathbf p=\mathbf p_1-\mathbf p_2
$$

对于旋转：

$$
\delta\boldsymbol\theta=
\operatorname{Log}(\mathbf R_2^T\mathbf R_1)
$$

对应原版代码。

```cpp
void boxminus(MTK::vectview<scalar, DOF> res,
              const SO3<scalar>& other) const {
  res = SO3::log(other.conjugate() * *this);
}
```

滤波器同样只需要调用：

```cpp
x_.boxminus(dx, x_propagated);
```

这行代码位于 [esekfom.hpp:1652](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1652)。

它计算当前迭代状态相对于 IMU 预测状态的局部误差。

**这就是 MTK 存在的核心价值。滤波器可以统一处理误差向量，具体状态类负责维护各自的几何约束。**

---

### 四、正式开始读你的 vect.hpp

现在回到你正在写的文件。

[vect.hpp](include/ikfom/manifold_toolkit/manifold_type/vect.hpp)

#### 4.1 模板定义

你写的是：

```cpp
template<int Dim = 3,
         class _scalar = double,
         int _Options = Eigen::AutoAlign>
struct vect
    : public Eigen::Matrix<_scalar, Dim, 1, _Options>
```

拆开来看。

| 模板参数 | 含义 | 默认值 |
|---|---|---|
| `Dim` | 向量维度 | 3 |
| `_scalar` | 元素类型 | double |
| `_Options` | Eigen 存储选项 | AutoAlign |

例如：

```cpp
MTK::vect<3, double> pos;
MTK::vect<3, double> vel;
MTK::vect<6, double> noise;
```

其中：

```cpp
MTK::vect<3, double>
```

继承自：

```cpp
Eigen::Matrix<double, 3, 1>
```

也就是我们熟悉的：

```cpp
Eigen::Vector3d
```

因此你仍然可以使用 Eigen 原本提供的向量运算。

```cpp
MTK::vect<3> a;
MTK::vect<3> b;

a << 1, 2, 3;
b << 4, 5, 6;

double length = a.norm();
double product = a.dot(b);
```

同时，它又额外获得了 MTK 定义的流形操作接口。

```text
Eigen::Vector3d
       │
       │ 继承
       ▼
   MTK::vect<3>
       ├── Eigen 原有运算
       ├── DOF
       ├── DIM
       ├── TYP
       ├── boxplus()
       ├── boxminus()
       └── oplus()
```

这里采用的是模板和静态多态，后面不需要依赖虚函数就可以统一调用不同流形的接口。

#### 4.2 typedef 到底干了什么

你的代码这里有一个小错误。

```cpp
typedef Eigen::Matrix<_scalar, D, 1, _Options> base;
```

应该与你自己的模板参数保持一致。

```cpp
typedef Eigen::Matrix<_scalar, Dim, 1, _Options> base;
typedef _scalar scalar;
```

现代 C++ 可以写成：

```cpp
using base = Eigen::Matrix<_scalar, Dim, 1, _Options>;
using scalar = _scalar;
```

这只是给类型起别名。

假设我们实例化：

```cpp
using Vec3 = MTK::vect<3, double>;
```

那么：

```cpp
Vec3::base
```

代表：

```cpp
Eigen::Matrix<double, 3, 1>
```

而：

```cpp
Vec3::scalar
```

代表：

```cpp
double
```

这样后续滤波器就可以通过状态类型自动获取它所使用的数值类型。

```cpp
template<typename State>
class Filter {
  using Scalar = typename State::scalar;
};
```

这也是你以后会在 IKFoM 中大量看到 `typename` 的原因。

#### 4.3 DOF、DIM、TYP 是什么？

这是整个 IKFoM 中非常值得理解的一行。

```cpp
enum {
  DOF = Dim,
  DIM = Dim,
  TYP = 0
};
```

这里使用匿名枚举定义编译期整数常量。

用现代 C++ 表达就是：

```cpp
static constexpr int DOF = Dim;
static constexpr int DIM = Dim;
static constexpr int TYP = 0;
```

三个常量分别表示：

| 常量 | 含义 |
|---|---|
| `DOF` | 局部误差状态的自由度 |
| `DIM` | IKFoM 在过程传播时使用的增量维度 |
| `TYP` | 流形类型编号 |

结合原版代码看。

| 类型 | DOF | DIM | TYP |
|---|---:|---:|---:|
| `vect<3>` | 3 | 3 | 0 |
| `SO3` | 3 | 3 | 2 |
| `S2` | 2 | 3 | 1 |

这里特别容易产生一个误解。

**`DIM` 并不等于对象实际占用的标量数量。**

例如 `SO3` 内部继承的是 Eigen 四元数，需要四个标量存储。

但是它的：

```cpp
DOF = 3;
DIM = 3;
```

因为姿态误差和角速度传播都使用三维向量。

对于整个 FAST-LIO2 状态，可以得到：

```cpp
state_ikfom::DOF == 23;
state_ikfom::DIM == 24;
```

所以你在原版代码中会看到这些矩阵。

```cpp
Eigen::Matrix<double, 24, 1> get_f(...);

Eigen::Matrix<double, 24, 23> df_dx(...);

Eigen::Matrix<double, 24, 12> df_dw(...);
```

以及一个 $23\times23$ 的状态误差协方差矩阵。

这些数字都有明确的数学来源。

#### 4.4 构造函数

你的第一个构造函数：

```cpp
vect(const base& src = base::Zero()) : base(src) {}
```

分两种情况。

第一种，默认构造。

```cpp
MTK::vect<3> pos;
```

相当于使用：

```cpp
Eigen::Vector3d::Zero()
```

初始化父类，得到一个零向量。

第二种，使用已有的 Eigen 向量构造。

```cpp
Eigen::Vector3d p(1, 2, 3);

MTK::vect<3> pos(p);
```

这里：

```cpp
: base(src)
```

是构造函数初始化列表，调用父类的构造函数。

---

第二个构造函数：

```cpp
template<typename OtherDerived>
EIGEN_STRONG_INLINE
vect(const Eigen::DenseBase<OtherDerived>& other)
    : base(other) {}
```

你给它写的注释是：

```cpp
// 复制构造
```

更准确地说，这是一个**接受 Eigen 稠密表达式的模板转换构造函数**。

它主要支持这样的操作：

```cpp
Eigen::Vector3d a;
Eigen::Vector3d b;

MTK::vect<3> c(a + b);
```

Eigen 中的 `a + b` 通常是一个表达式对象，具体类型可能是：

```cpp
Eigen::CwiseBinaryOp<...>
```

通过 `DenseBase` 模板接口，可以接受多种 Eigen 表达式。

例如：

```cpp
MTK::vect<3> c(a + b);
MTK::vect<3> d(a * 2.0);
MTK::vect<3> e(a - b);
```

`EIGEN_STRONG_INLINE` 是 Eigen 提供的内联提示宏。

---

第三个构造函数：

```cpp
vect(const scalar* src, int size = DOF)
    : base(base::Map(src, size)) {}
```

用于从连续内存中构造向量。

```cpp
double data[3] = {1.0, 2.0, 3.0};

MTK::vect<3> pos(data);
```

这里要注意，虽然调用了 `Map`，但是最终父类 `Matrix` 会将数据复制到自己拥有的存储空间中。

这恰好引出了你前面写好的 `vectview`。

---

### 五、为什么还需要 vectview？

这是我觉得你目前最应该彻底吃透的一部分。

打开你的 [vect_view.hpp](include/ikfom/manifold_toolkit/src/vect_view.hpp)。

先考虑 FAST-LIO2 中完整的 23 维误差状态向量。

```cpp
Eigen::Matrix<double, 23, 1> dx;
```

它在内存中可以按下面的方式划分。

```text
dx
┌─────────────────────────────┐
│  0   1   2   │ δpos         │
├─────────────────────────────┤
│  3   4   5   │ δrot         │
├─────────────────────────────┤
│  6   7   8   │ δoffset_R    │
├─────────────────────────────┤
│  9  10  11   │ δoffset_T    │
├─────────────────────────────┤
│ 12  13  14   │ δvel         │
├─────────────────────────────┤
│ 15  16  17   │ δbg          │
├─────────────────────────────┤
│ 18  19  20   │ δba          │
├─────────────────────────────┤
│ 21  22       │ δgrav        │
└─────────────────────────────┘
```

现在我们希望单独操作其中的速度误差。

普通写法：

```cpp
Eigen::Vector3d dv = dx.segment<3>(12);
```

这里产生了一个新向量。

如果随后：

```cpp
dv.setZero();
```

原来的 `dx` 不会改变。

但如果使用：

```cpp
MTK::vectview<double, 3> dv(dx.segment<3>(12));

dv.setZero();
```

此时 `dx` 中的第 12、13、14 号元素就会直接被修改。

因为它们共享同一块内存。

```text
原始内存 dx

 ... │ 11 │ 12 │ 13 │ 14 │ 15 │ ...
            ▲         ▲
            └────┬────┘
                 │
           vectview<3>
```

这就是 `vectview` 的作用。

它本质上封装了 Eigen 的 `Map`。

#### 5.1 读懂 VectviewBase

你写的是：

```cpp
template<class scalar, int dim>
struct VectviewBase {
  typedef Eigen::Matrix<scalar, dim, 1> matrix_type;
  typedef typename matrix_type::MapType Type;
  typedef typename matrix_type::ConstMapType ConstType;
};
```

假设：

```cpp
scalar = double;
dim = 3;
```

那么可以近似展开为：

```cpp
struct VectviewBase {
  using matrix_type = Eigen::Vector3d;

  using Type = Eigen::Map<Eigen::Vector3d>;

  using ConstType = Eigen::Map<const Eigen::Vector3d>;
};
```

理解到这里，后面就简单了。

```cpp
template<class scalar, int dim>
class vectview
    : public internal::VectviewBase<scalar, dim>::Type
```

对于 `vectview<double, 3>`，可以理解为：

```cpp
class vectview
    : public Eigen::Map<Eigen::Vector3d>
```

而下面这个：

```cpp
template<class scalar, int dim>
class vectview<const scalar, dim>
    : public internal::VectviewBase<scalar, dim>::ConstType
```

使用了 C++ 的**模板偏特化**。

它专门处理只读数据。

| 类型 | 是否拥有数据 | 是否能修改原始数据 |
|---|---|---|
| `vect<3>` | 是 | 拥有独立副本 |
| `vectview<double, 3>` | 否 | 可以 |
| `vectview<const double, 3>` | 否 | 不可以 |

由于 `vectview` 不拥有内存，必须保证原始数据的生命周期覆盖它的使用过程。

#### 5.2 我用你写的代码做了一个实际实验

下面这个小实验直接使用了你的 `vect_view.hpp`，已经在本机编译运行通过。

```cpp
void write(MTK::vectview<double, 3> r) {
  r << 1, 2, 3;
}

int main() {
  Eigen::Matrix<double, 23, 1> dx;
  dx.setZero();

  write(dx.segment<3>(12));

  std::cout << dx.transpose() << std::endl;
}
```

实际输出：

```text
0 0 0 0 0 0 0 0 0 0 0 0 1 2 3 0 0 0 0 0 0 0 0
                        └───┘
                         vel
```

这里甚至没有使用引用参数 `&`。

```cpp
void write(MTK::vectview<double, 3> r)
```

依然成功修改了原始向量。

因为按值传递复制的是视图对象，视图仍然指向相同的数据。

现在再看你的 `boxminus`，应该就很容易理解了。

---

### 六、回到 vect 的三个核心函数

#### 6.1 boxplus

```cpp
void boxplus(MTK::vectview<const scalar, Dim> vec,
             scalar scale = 1) {
  *this += scale * vec;
}
```

数学表达：

$$
\mathbf x\leftarrow\mathbf x+s\delta\mathbf x
$$

例如：

```cpp
MTK::vect<3> pos;
pos << 1, 2, 3;

Eigen::Vector3d delta(0.1, 0.2, 0.3);

pos.boxplus(delta);
```

最终结果：

```text
pos = [1.1, 2.2, 3.3]
```

这里的参数：

```cpp
vectview<const scalar, Dim>
```

说明只需要读取误差向量，不允许修改它。

#### 6.2 boxminus

```cpp
void boxminus(MTK::vectview<scalar, Dim> res,
              const vect<Dim, scalar>& other) const {
  res = *this - other;
}
```

数学表达：

$$
\mathbf{res}=\mathbf x-\mathbf{other}
$$

使用方式：

```cpp
MTK::vect<3> a;
MTK::vect<3> b;

a << 5, 6, 7;
b << 1, 2, 3;

Eigen::Vector3d result;

a.boxminus(result, b);
```

得到：

```text
result = [4, 4, 4]
```

结合 `vectview` 的知识，还可以直接写：

```cpp
a.boxminus(dx.segment<3>(12), b);
```

这样计算结果就直接写入完整误差状态向量对应的位置。

这也是为什么原版将结果设计为 `vectview` 输出参数。

#### 6.3 oplus

你应该已经注意到了：

```cpp
void oplus(MTK::vectview<const scalar, Dim> vec,
           scalar scale = 1) {
  *this += scale * vec;
}
```

它和 `boxplus` 的实现一模一样。

那为什么要写两个函数？

因为它们在滤波器中承担不同的职责。

| 函数 | 用途 | 输入维度 |
|---|---|---|
| `boxplus` | 测量更新时施加状态修正 | DOF |
| `boxminus` | 计算两个状态之间的误差 | 输出 DOF |
| `oplus` | 过程模型中的状态传播 | DIM |

看原版 [esekfom.hpp:287](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L287)。

```cpp
x_.oplus(f_, dt);
```

对应 IMU 预测：

$$
\mathbf x_{k+1}
=
\mathbf x_k\oplus
\left(\mathbf f(\mathbf x_k,\mathbf u_k)\Delta t\right)
$$

例如位置传播：

$$
\mathbf p_{k+1}
=
\mathbf p_k+\mathbf v_k\Delta t
$$

此时：

```cpp
pos.oplus(vel, dt);
```

而观测更新时：

```cpp
pos.boxplus(delta_pos);
```

对于普通向量，这两种运算恰好相同。

对于 `S2` 就出现了区别。

原版 [S2.hpp:129](../FAST_LIO/include/IKFoM_toolkit/mtk/types/S2.hpp#L129) 中：

```cpp
void oplus(MTK::vectview<const scalar, 3> delta,
           scalar scale = 1);

void boxplus(MTK::vectview<const scalar, 2> delta,
             scalar scale = 1);
```

一个接受三维旋转增量，一个接受二维局部误差。

现在就能串起来了。

```text
IMU 预测
    │
    ▼
24 维过程模型 f(x, u)
    │
    ▼
  oplus
    │
    ▼
预测状态
    │
    ▼
激光雷达观测更新
    │
    ▼
23 维误差修正量 δx
    │
    ▼
 boxplus
    │
    ▼
修正后的状态
```

这就是为什么 IKFoM 同时需要 `DIM` 和 `DOF`。

---

### 七、顺便解答你写在 SubManifold 里的疑问

我看到了你在 [sub_manifold.hpp](include/ikfom/manifold_toolkit/src/sub_manifold.hpp) 中留下的几个注释。

```cpp
// 导数？
template<class X>
explicit
SubManifold(const X& t) : Type(t) {};

// 不懂
//explicit
SubManifold(const Type& t) : Type(t) {};

// 继承？
using Type::operator=;
```

这几个地方都是 C++ 语法问题，我们先简单拆一下。

##### 第一个，模板构造函数

```cpp
template<class X>
explicit SubManifold(const X& t) : Type(t) {}
```

这里与求导无关。

`X` 是任意能够用于构造父类 `Type` 的类型。

假设：

```cpp
using Position = SubManifold<MTK::vect<3>, 0, 0>;
```

那么就可以：

```cpp
Eigen::Vector3d p(1, 2, 3);

Position pos(p);
```

`explicit` 用于禁止这种构造函数被用于隐式类型转换。

##### 第二个，接受父类对象的构造函数

```cpp
SubManifold(const Type& t) : Type(t) {}
```

允许直接使用原来的流形对象构造子流形。

```cpp
MTK::vect<3> p;

Position pos = p;
```

原版这里没有启用 `explicit`，因此允许这种隐式转换。

##### 第三个，using Type::operator=

```cpp
using Type::operator=;
```

你的理解方向是对的。

派生类自身生成的赋值运算符会隐藏父类的同名运算符。

这一行将父类的赋值运算符引入当前作用域。

例如：

```cpp
Position pos;
MTK::vect<3> value;

pos = value;
```

就可以直接利用父类提供的相应赋值能力。

不过 `SubManifold` 真正有意思的地方是：

```cpp
template<class Type, int index, int dim>
```

它如何让一个状态变量在编译期就知道自己应该操作整个误差向量的哪一段。

这部分值得单独讲一节。

---

### 八、接下来建议按这个顺序复现

如果以彻底理解 FAST-LIO2 为目标，我建议我们的学习路线如下。

```text
第一阶段  MTK 数学基础
│
├── 01  vectview.hpp          内存映射       ← 已讲
├── 02  vect.hpp              欧氏流形       ← 已讲
├── 03  SubManifold.hpp       子流形索引     ← 下一步
├── 04  startIdx.hpp          自动分块
├── 05  mtkmath.hpp           Exp、Log、雅可比
├── 06  SOn.hpp               SO(3) 旋转
├── 07  S2.hpp                重力球面
└── 08  build_manifold.hpp    复合流形与宏

第二阶段  ESEKFOM 滤波器
│
├── 09  状态与协方差定义
├── 10  predict()             IMU 状态预测
├── 11  协方差传播与流形雅可比
└── 12  update_iterated_dyn_share_modified()

第三阶段  FAST-LIO2 算法
│
├── 13  use-ikfom.hpp         过程模型推导
├── 14  IMU 初始化与积分
├── 15  点云运动畸变补偿
├── 16  ikd-Tree 增量地图
├── 17  点到平面残差与雅可比
└── 18  完整建图流程
```

还有一点，你目前 `vect.hpp` 后半部分的 `matrix`、`Scalar`、`PositiveScalar`、`Complex` 等通用类型，对于复现 FAST-LIO2 的核心状态模型可以暂时跳过。优先把 `vect`、`SO3`、`S2` 这三个类型理解透彻。

**今晚第一步，我建议你先确认自己能独立回答下面三个问题。**

1. 为什么 `vectview` 按值传递也能修改外部的向量？
2. 为什么 `vect` 的 `boxplus` 和 `oplus` 实现完全相同，却要保留两个接口？
3. 为什么 FAST-LIO2 的 `get_f()` 返回 24 维向量，协方差矩阵却是 $23\times23$？

这三个问题弄明白了，你就已经抓住了 MTK 最基础的设计思想。

接下来我们可以专门研究 **`SubManifold` 和 `startIdx` 是如何利用 C++ 模板，在编译期自动确定每一个状态量在 23 维误差向量中的位置的**。这部分是 IKFoM 里面非常精妙的一段设计。

> 后补勘误：上面的 `Position pos;` 缺少构造参数，单独练习请写 `Position pos{MTK::vect<3>{}};`。Eigen 表达式示例中的 `a` 和 `b` 也要先赋值再相加。

## 第二轮 · 用户

先帮我把mtk这部分的代码迁移到我的manifold toolkti里面，然后今晚的学习过程咱俩的所有聊天记录都保存在learning.md

## 助手 · 进度

我会把原版 MTK 迁到你现有的 `fastlio/include/ikfom/mtk`，保留你的文件命名和学习注释。聊天记录会按发言顺序写进你打开的 `learning.md`，从今晚第一轮开始补。

看到你已经把目录改成了 `manifold_toolkit`，我会直接迁到这里。原版共有 9 个头文件，其中 OpenCV 适配器用了旧版头文件路径，我会一并适配，并用 FAST-LIO2 的 23 维误差和 24 维传播模型做验证。

## 用户 · 补充

注释一定要写中文注释，我要一点一点看

## 助手 · 进度

我会用中文写讲解，重点标清模板参数、内存归属、索引和公式对应的代码。你在 `SubManifold` 里写的三个疑问也会就地解答。原版版权和许可声明保留原文。

9 个头文件已经迁入，单独编译都通过了。我还加了一个测试，用同一个状态分别跑 `boxplus`、`boxminus` 和 `oplus`。接下来会把这几处调用和对应的中文注释对齐。

中文注释已经写进源码，完整构建和测试正在运行。我现在把第一轮的原文、公式、代码块和这轮对话补进 `learning.md`，并给旧路径加迁移说明，方便你对照新文件。

加载 ROS Humble 环境后，默认完整构建通过了。测试构建发现新目录里找不到 `Eigen3::Eigen`，我已在该目录显式声明 Eigen 依赖，正在重跑两种构建。

默认构建、测试构建和 `fastlio_mtk` 都通过了。测试确认了 23 维修正量能从状态差中恢复，也验证了 24 维传播时位置和重力的变化。我会再核对一遍，确保翻译注释和格式化没有改动原版计算逻辑。

## 助手 · 回复

MTK 的 **9 个头文件**已迁到 [manifold_toolkit](include/ikfom/manifold_toolkit/)。讲解注释用了中文，原版版权和许可声明保留原文。你在 [sub_manifold.hpp](include/ikfom/manifold_toolkit/src/sub_manifold.hpp#L94) 里写的三个疑问，我也在对应代码旁回答了。

今晚的对话、公式和代码示例已按顺序写入 [learning.md](learning.md)。今晚在这个会话里继续学时，我会逐轮追加。

加载 ROS Humble 环境后，`bash scripts/autoBuild.sh project`、`bash scripts/autoBuild.sh project --tests` 和 `ctest --test-dir build -R '^fastlio_mtk$' --output-on-failure` 均通过。验证范围是 MTK 的状态运算，尚未接入完整滤波器或做实车验证。

建议下一步看 `SubManifold` 的第一个枚举。先分清 **`T::DIM` 是长度，`SubManifold::DIM` 是起点**，再读 `start_index.hpp` 里的分段代码。

## 第三轮 · 用户

误差维度和传播维度有什么区别

## 助手 · 进度

我会对照你打开的 `vect_view.hpp` 和 `S2.hpp`，用重力这个例子讲清楚为什么同一个状态需要两套维度，再把这轮问答追加到 `learning.md`。

## 助手 · 回复

**误差维度 DOF** 问的是「要描述当前估计偏了多少，需要几个独立的数？」

**传播维度 DIM** 问的是「在这套 IKFoM 实现里，过程模型要给 `oplus` 传几个数，才能把状态往前推一步？」

### 先看重力为什么是 2 和 3

假设重力竖直向下。把它想成一根长度固定的箭头。

- 绕 X 轴转一点，箭头会倾斜。
- 绕 Y 轴转一点，箭头也会倾斜。
- 绕 Z 轴转一点，箭头仍然竖直向下。

所以，虽然可以用三维旋转向量去转它，真正能独立改变它方向的只有两个分量。换个朝向后，那个不起作用的转轴也会跟着变，它始终沿着箭头自身。

看 [S2.hpp](include/ikfom/manifold_toolkit/manifold_type/S2.hpp#L139) 就能对上这两条路径。

```text
boxplus   二维修正量  →  Bx（3×2）  →  三维旋转向量  →  旋转重力
oplus     三维传播量  ──────────────→  三维旋转向量  →  旋转重力
```

`Bx` 的两列是与当前重力方向垂直的两个单位向量。`Bx * delta` 用二维坐标组合出三维旋转向量。两条路径都保持重力长度不变。**传播用三维是这个接口的设计选择，重力方向始终只有两个自由度。**

### 再看你打开的 vect_view.hpp

前七个字段各占 3 维，合计 21 维。差别全在最后的重力字段。

| 模板 | 整体矩阵 | 速度行、重力列的块 |
|---|---|---|
| [CovBlock](include/ikfom/manifold_toolkit/src/vect_view.hpp#L17) 按 DOF | 23×23 | 3×2 |
| [CovBlock_](include/ikfom/manifold_toolkit/src/vect_view.hpp#L32) 按 DIM | 24×24 | 3×3 |

这里的下划线只是在切换分块规则。FAST-LIO2 的误差协方差 P 在预测和更新时都保持 **23×23**。

还有一个容易忽略的细节。原版 [get_f()](../FAST_LIO/include/use-ikfom.hpp#L47) 虽然给重力留了最后三个位置，但它们一直是零。模型假设世界系里的重力方向恒定，所以预测时不用转动它。重力本身仍参与速度预测。

想把两套维度连起来，可以看 [df_dx() 第 74 行](../FAST_LIO/include/use-ikfom.hpp#L74)。

```cpp
cov.template block<3, 2>(12, 21) = grav_matrix;
```

这里的 `cov` 是过程模型的雅可比。行对应三维速度变化率，列对应二维重力误差。这个 **3×2** 的块回答的就是「重力方向估偏了一点，会让预测的三个加速度分量分别偏多少？」

## 第四轮 · 用户

也就是说imu前向传播使用误差传播的24维度，lidar观测修正残差使用23维度

## 助手 · 进度

我会对照原版 `predict()` 和激光雷达更新代码，把 24 维、23 维和观测残差各自对应的变量标出来，也把这轮问答记进 `learning.md`。

## 助手 · 回复

差一点。**24 维是 IMU 预测时的过程模型输出，23 维是预测和更新共用的误差状态。LiDAR 残差有多少维，取决于这一轮有多少个有效点面匹配。**

**IMU 预测时，同时做两件事。**

- 推进状态估计。[`x_.oplus(f_, dt)`](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L287) 接收 24 维的 `f_`。它描述状态怎么随时间变化。
- 传播估计的不确定性。误差状态仍是 23 维，协方差 P 是 23×23。看[第 365 行](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L365)，球面部分正好把雅可比的 3 行转换成 2 行。

**LiDAR 更新时，先算残差，再求修正量。**

假设这一轮有 500 个有效点面匹配。每个点贡献一个带符号的点到平面距离，因此有 **500 个残差**。滤波器综合这 500 个残差和预测的不确定性，求出 **23 个状态修正分量**，最后调用 [`x_.boxplus(dx_)`](../FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1817)。

最直接的证据在 [laserMapping.cpp 第 721 行](../FAST_LIO/src/laserMapping.cpp#L721)。

```cpp
ekfom_data.h.resize(effct_feat_num);
```

如果下一轮只剩 300 个有效匹配，残差就变成 300 维，状态修正量依然是 23 维。

## 第五轮 · 用户

好我现在大概理解了ikfom内部的代码，但我发现中文注释的覆盖不完全，再检查一下，然后把include其他的部分也迁移过来我再好好看看准备进入sec部分的学习

## 助手 · 进度

我先对照原版 `include` 和你现在的学习目录，检查哪些代码还没迁、哪些关键分支缺中文说明。你最近手写的修改会保留，`src` 部分先留到下一阶段。

原版 `include` 还包含滤波器、状态模型、ikd-Tree 和绘图工具。`common_lib.h` 依赖 ROS 1 消息，我会保留原接口的可选入口，并给本地学习版提供不依赖 ROS 1 的数据结构。你改过的 MTK 文件会在现有内容上补注释。

滤波器和状态模型已经迁入。我按刚才讨论的维度关系写了测试，用 1 个和 32 个点面残差分别走两条求解分支，检查它们算出的状态修正和协方差。接下来补点云、去畸变和地图搜索相关的代码。

三项测试已经通过，覆盖了 MTK、滤波器和近邻搜索到平面拟合的流程。复查时还发现，格式化把状态定义挤在了一起，原版部分循环也反复使用同名变量。我会把状态字段逐行排开，标出索引，并区分外层迭代和内层矩阵下标，方便你跟读。

我发现原版有三处 `scalar(1 / 2)`，C++ 会先做整数除法，传给四元数指数映射的比例就成了零。静止测试看不出这个问题。我会用非零转角和球面数值求导验证，再把学习版与原版的差异写清楚。原版可选的稀疏分支也有未声明变量，学习版已修正并通过独立测试。

非零转角测试复现了问题。修正半角后，姿态误差的 Y 轴方差从 0 变为理论值 0.229849，重力雅可比与数值差分的差值范数从 2.19 降到约 1.13×10⁻¹⁰。四项测试都通过了。我会把复现方法写进调试指南，并在 `learning.md` 留下从 `include` 读到 `src` 的入口。

## 助手 · 回复

已补查 MTK 的中文注释，并把原版 `include` 剩余代码迁入学习版。你手写的改动保留在工作区，原版 `FAST_LIO` 和 `src` 都没改。

建议先读 [use-ikfom.hpp](include/use-ikfom.hpp#L19)。状态字段已经逐行标出索引和单位。接着沿这三处看一帧数据如何流动。

1. [get_f、df_dx、df_dw](include/use-ikfom.hpp#L73) 给出 24 维传播量、24×23 状态雅可比和 24×12 噪声雅可比。
2. [predict](include/ikfom/esekfom/esekfom.hpp#L311) 示范如何把 24 行映射到 23 维误差空间。
3. [点面迭代更新](include/ikfom/esekfom/esekfom.hpp#L1796) 示范如何用 N 个残差和 12 列直接观测量修正 23 维状态。再回到原版 [IMU_Processing.hpp](../FAST_LIO/src/IMU_Processing.hpp#L284) 看调用方。

学习版修了原版三处半角整数除法和稀疏更新的编译问题。默认构建和测试构建均通过，4 项相关测试全部通过。测试用的是合成数据，未验证 ROS 1 消息、绘图窗口或实车轨迹。

### 对照原版时容易混淆的地方

- [common_lib.h](include/common_lib.h) 中 `StatesGroup` 是旧的 18 维状态。原版建图程序实际实例化的是 [state_ikfom](../FAST_LIO/src/laserMapping.cpp#L131)。学习版默认使用本地 IMU 和 Pose6D 结构；若在带生成消息的 ROS 1 工程中定义 `FASTLIO_USE_ROS1`，可换回原消息。原版 `header.stamp.toSec()` 与离线样本的 `timestamp_sec` 需要在迁移调用方时衔接。
- [Exp_mat.h](include/Exp_mat.h) 复用 [so3_math.h](include/so3_math.h)，避免两个头重复定义 Exp 和 Log。这里的 RotMtoEuler 输出弧度，use-ikfom.hpp 的 SO3ToEuler 输出近似角度值。
- [ikd-Tree](include/ikd-Tree/ikd_Tree.h#L435) 最近邻输出距离平方，[esti_plane](include/common_lib.h#L295) 检查的是点到平面的距离，比较阈值时注意单位。
- [matplotlibcpp.h](include/matplotlibcpp.h) 只用于可选绘图，首次阅读滤波流程可以跳过。
- 如果这里的 sec 指时间单位，原版 [preprocess.cpp 的 SEC 分支](../FAST_LIO/src/preprocess.cpp#L54) 将秒乘 1000 换为毫秒。对照 [去畸变循环](../FAST_LIO/src/IMU_Processing.hpp#L323)，点的 curvature 除以 1000 后，才与以秒计的 offset_time 比较。

### 从原版 src 追踪一帧

[同步点云和 IMU](../FAST_LIO/src/laserMapping.cpp#L368) → [判断是否需要初始化](../FAST_LIO/src/IMU_Processing.hpp#L348) → [前向积分和反向去畸变](../FAST_LIO/src/IMU_Processing.hpp#L216) → [构造点面残差](../FAST_LIO/src/laserMapping.cpp#L638) → [迭代修正](../FAST_LIO/src/laserMapping.cpp#L960) → [增量更新地图](../FAST_LIO/src/laserMapping.cpp#L427)。

### 本地验证

```bash
source /opt/ros/humble/setup.bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R '^fastlio_' -V
```

[流形测试](test/manifold_test.cpp)检查切片与加减互逆，[滤波测试](test/filter_test.cpp)分别用稠密与稀疏矩阵检查两种观测规模、旋转协方差和球面雅可比，[地图测试](test/map_test.cpp)检查近邻、平面拟合与旋转存储。详见[调试记录](../../../../assets/docs/guides/SLAM_DEBUGGING.md)。
