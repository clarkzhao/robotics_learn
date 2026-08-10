# Module 1 FAQ：自由度、变量与独立约束

> 参考：Q1 对应 Lynch & Park, *Modern Robotics*, Chapter 2, §2.1，印刷页 13–15；Q2 扩展参考 MR 官网配套的 [linear algebra refresher appendix](https://hades.mech.northwestern.edu/index.php/Modern_Robotics)（秩-零度定理）。
>
> 本地书籍：[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)。

---

## Q1. 为什么自由度等于变量数减去独立约束数？

### 问题

如何理解 *Modern Robotics* 第二章中的下面这段话？能否给出一些例子？

> We have been applying the following general rule for determining the number
> of degrees of freedom of a system:
>
> \[
> \text{degrees of freedom}
> =
> \text{sum of freedoms of the points}
> -
> \text{number of independent constraints}.
> \tag{2.1}
> \]
>
> This rule can also be expressed in terms of the number of variables and
> independent equations that describe the system:
>
> \[
> \text{degrees of freedom}
> =
> \text{number of variables}
> -
> \text{number of independent equations}.
> \tag{2.2}
> \]

### 一句话理解

**自由度（degrees of freedom, DOF）是描述系统构型所需的最少独立连续参数个数，也就是构型空间的维数。**

假设使用

\[
q=(q_1,\ldots,q_n)\in\mathbb{R}^n
\]

描述一个系统，并且系统必须满足 \(m\) 个相互独立的等式约束

\[
f_1(q)=0,\quad \ldots,\quad f_m(q)=0,
\]

那么在普通的非奇异构型附近，

\[
\boxed{\operatorname{DOF}=n-m}.
\]

这里：

- \(n\) 是描述系统时引入的变量数；
- \(m\) 是真正提供新信息的独立约束数；
- 每个独立标量等式通常将允许运动的维数减少 1。

式 (2.1) 和式 (2.2) 说的是同一件事。一个平面点贡献
2 个坐标变量，一个空间点贡献 3 个坐标变量，因此“所有点的自由度之和”
就是使用这些点的坐标描述系统时的变量总数。

### 几何图像

以下过程展示了约束如何逐步降低构型空间的维数：

```mermaid
flowchart LR
    A["平面 R²<br/>变量：x, y<br/>DOF = 2"]
    B["圆 S¹<br/>约束：x² + y² = r²<br/>DOF = 1"]
    C["两个离散点<br/>再约束：y = 0<br/>DOF = 0"]

    A -->|"加入 1 个独立方程"| B
    B -->|"再加入 1 个独立方程"| C
```

对于平面点 \(P=(x,y)\)：

1. 没有约束时，\(P\) 可以在整个平面运动，需要 \(x,y\) 两个参数：

   \[
   \operatorname{DOF}=2.
   \]

2. 加入圆约束

   \[
   x^2+y^2=r^2
   \]

   后，两个坐标不能独立选择。只需一个角度

   \[
   x=r\cos\theta,\qquad y=r\sin\theta
   \]

   就能描述点的位置，因此

   \[
   \operatorname{DOF}=2-1=1.
   \]

3. 再加入 \(y=0\)，通常只剩

   \[
   (x,y)=(r,0)\quad\text{或}\quad(-r,0).
   \]

   这是两个离散构型，不存在连续运动参数，所以

   \[
   \operatorname{DOF}=2-2=0.
   \]

离散选择不会增加连续自由度。书中硬币的 “heads or tails” 也是离散选择，
不应额外计为一个自由度。

---

### 例 1：平面中的刚性杆

设杆的两个端点为

\[
A=(x_A,y_A),\qquad B=(x_B,y_B).
\]

一共引入 4 个变量：

\[
q=(x_A,y_A,x_B,y_B).
\]

杆长 \(L\) 固定，因此必须满足

\[
(x_B-x_A)^2+(y_B-y_A)^2=L^2.
\]

这是一个独立约束，所以

\[
\operatorname{DOF}=4-1=3.
\]

这三个自由度可以选择为

\[
q_{\min}=(x_A,y_A,\theta),
\]

其中 \(x_A,y_A\) 描述平移，\(\theta\) 描述杆的方向。另一个端点由

\[
x_B=x_A+L\cos\theta,\qquad
y_B=y_A+L\sin\theta
\]

唯一确定。

---

### 例 2：平面上的硬币

在硬币上选择三个不共线的点 \(A,B,C\)。每个点在平面中有两个坐标，
因此共有

\[
n=3\times 2=6
\]

个变量。

硬币是刚体，所以点之间的距离必须保持不变：

\[
\begin{aligned}
d(A,B)&=d_{AB},\\
d(A,C)&=d_{AC},\\
d(B,C)&=d_{BC}.
\end{aligned}
\]

对于三个不共线的点，这三个距离约束通常相互独立。因此

\[
\operatorname{DOF}=6-3=3.
\]

可以使用最小坐标

\[
q_{\min}=(x,y,\theta)
\]

描述硬币，其中 \(x,y\) 是平移，\(\theta\) 是平面旋转角。

如果再选择硬币上的点 \(D=(x_D,y_D)\)，变量数增加 2。虽然可以写出

\[
d(A,D)=d_{AD},\qquad
d(B,D)=d_{BD},\qquad
d(C,D)=d_{CD},
\]

但这三个新方程中只有两个是独立的：一旦 \(D\) 到其中两个已知点的距离
确定，第三个距离不会再提供一个连续方向上的新限制。因此

\[
\Delta\operatorname{DOF}=2-2=0,
\]

硬币仍然只有 3 个自由度。

---

### 例 3：三维空间中的刚体

选择刚体上三个不共线的点 \(A,B,C\)。每个点有三个坐标，所以共有

\[
n=3\times 3=9
\]

个变量。

刚体条件要求三对距离固定：

\[
d(A,B)=d_{AB},\qquad
d(A,C)=d_{AC},\qquad
d(B,C)=d_{BC}.
\]

这提供 3 个独立约束，因此

\[
\operatorname{DOF}=9-3=6.
\]

这 6 个自由度可以解释为

\[
\underbrace{3}_{\text{平移}}
+
\underbrace{3}_{\text{旋转}}
=6.
\]

三个点必须不共线。如果三点共线，它们无法完整确定刚体绕该直线的姿态，
约束的独立性和描述的有效性都会发生变化。

---

### 例 4：安装在铰链上的门

一扇尚未安装的门是三维自由刚体，因此有 6 个自由度：

\[
(x,y,z,\phi,\theta,\psi).
\]

固定铰链使门不能进行三个方向的平移，也不能绕另外两个方向旋转，相当于
施加 5 个独立约束。只剩绕铰链轴的旋转：

\[
\operatorname{DOF}=6-5=1.
\]

门的构型可以用一个关节角表示：

\[
q=\theta.
\]

---

### 例 5：平面 2R 机械臂

把两根运动连杆分别看作平面刚体。每个平面刚体有 3 个自由度，所以在
尚未用关节连接时，

\[
n=2\times 3=6.
\]

平面转动关节要求两个连接点的位置重合。位置重合包含 \(x\) 和 \(y\)
两个独立标量约束，但不限制关节的相对旋转角：

- 基座与第一根连杆之间的转动关节提供 2 个约束；
- 第一根和第二根连杆之间的转动关节再提供 2 个约束。

因此

\[
\operatorname{DOF}=6-2-2=2.
\]

最小构型变量正是两个关节角：

\[
q=
\begin{bmatrix}
\theta_1\\
\theta_2
\end{bmatrix}.
\]

---

### 为什么必须强调“独立约束”？

考虑下面两个方程：

\[
x^2+y^2=1,
\]

\[
2x^2+2y^2=2.
\]

第二个方程只是第一个方程乘以 2，没有提供任何新信息。因此它们只代表
一个独立约束，而不是两个：

\[
\operatorname{DOF}=2-1=1.
\]

更严格地，将所有约束写成

\[
f(q)=
\begin{bmatrix}
f_1(q)\\
\vdots\\
f_k(q)
\end{bmatrix}
=0,
\]

并定义约束雅可比矩阵

\[
J_c(q)=\frac{\partial f}{\partial q}.
\]

在正则构型附近，独立约束数等于 \(J_c(q)\) 的秩：

\[
\boxed{
\operatorname{DOF}
=
n-\operatorname{rank}\!\left(J_c(q)\right)
}.
\]

因此，正确的计算流程是：

```mermaid
flowchart TD
    A["选择描述变量<br/>q ∈ Rⁿ"]
    B["写出等式约束<br/>f(q) = 0"]
    C["计算或判断约束独立性<br/>r = rank(J_c)"]
    D["计算局部自由度<br/>DOF = n - r"]
    E["选择最小构型坐标<br/>q_min ∈ R^(DOF)"]

    A --> B --> C --> D --> E
```

---

### 同一个系统可以有不同描述

自由度是系统本身的性质，不取决于选用哪种坐标描述。

以门为例：

| 描述方法 | 变量数 | 独立约束数 | 自由度 |
| --- | --: | --: | --: |
| 三维刚体位姿 | 6 | 5 | \(6-5=1\) |
| 最小关节坐标 \(\theta\) | 1 | 0 | \(1-0=1\) |

冗余坐标通常容易表达几何关系，但需要额外约束；最小坐标变量少，但有时
会带来角度周期、坐标奇异或多分支等问题。无论选择哪一种描述，最终得到的
物理自由度必须一致。

---

### 使用公式时的三个注意点

1. **只计算独立约束。** 重复方程或由其他方程推导出的方程不能重复扣除自由度。
2. **离散选择不是连续自由度。** 两个、三个甚至有限多个孤立构型的自由度仍然可以是 0。
3. **公式是局部、正则的结论。** 在机器人奇异位形附近，
   \(\operatorname{rank}(J_c)\) 可能变化，必须检查约束雅可比的秩，不能只数纸面上的方程数量。

最终可以把这一节压缩为：

\[
\boxed{
\text{自由度}
=
\text{描述系统时允许独立变化的方向数}
=
\text{变量数}
-
\text{独立约束数}
}
\]

---

## Q2. 自由度定义之 Jacobian 视角

### 问题

Jacobian 矩阵的秩与自由度公式

\[
\operatorname{DOF}
=
\text{变量数}
-
\text{独立约束数}
\]

之间有什么关系？

### 核心结论

设系统由 \(n\) 个构型变量

\[
q=
\begin{bmatrix}
q_1 & \cdots & q_n
\end{bmatrix}^{T}
\in\mathbb{R}^n
\]

描述，并满足等式约束

\[
f(q)=0,
\qquad
f:\mathbb{R}^n\rightarrow\mathbb{R}^m.
\]

定义约束 Jacobian

\[
J_c(q)
=
\frac{\partial f}{\partial q}
\in\mathbb{R}^{m\times n}.
\]

在正则构型附近，自由度等于约束 Jacobian 的零空间维数：

\[
\boxed{
\operatorname{DOF}
=
\dim\ker J_c(q)
}.
\]

再根据秩-零度定理

\[
\dim\ker J_c(q)
+
\operatorname{rank}J_c(q)
=n,
\]

得到

\[
\boxed{
\operatorname{DOF}
=
n-\operatorname{rank}J_c(q)
}.
\]

因此，“独立约束数”在局部、正则的意义下，就是约束 Jacobian 的秩。

---

### 1. 从约束方程推导允许的瞬时运动

系统在运动过程中必须始终满足

\[
f(q(t))=0.
\]

对时间求导：

\[
\frac{d}{dt}f(q(t))
=
\frac{\partial f}{\partial q}\dot q
=
J_c(q)\dot q
=0.
\]

所以所有可行的构型速度都必须满足

\[
\dot q\in\ker J_c(q).
\]

也可以从小位移的线性化得到相同结论：

\[
f(q+\delta q)
\approx
f(q)+J_c(q)\delta q.
\]

因为当前构型和运动后的构型都满足约束，

\[
f(q)=0,
\qquad
f(q+\delta q)=0,
\]

所以一阶近似下

\[
J_c(q)\delta q=0.
\]

因此，约束 Jacobian 的零空间就是系统在当前构型处所有允许的瞬时运动方向。
零空间有多少个线性无关的基向量，系统局部就有多少个自由度。

---

### 2. Row space、nullspace 与构型空间

约束集合定义了构型空间

\[
\mathcal C
=
\left\{
q\in\mathbb{R}^n
\mid
f(q)=0
\right\}.
\]

在正则点 \(q\) 附近，\(\mathcal C\) 是一个光滑流形。它在 \(q\) 点的切空间为

\[
T_q\mathcal C
=
\ker J_c(q).
\]

因此：

\[
\operatorname{DOF}
=
\dim T_q\mathcal C
=
\dim\ker J_c(q).
\]

约束 Jacobian 的行空间和零空间具有互补的几何意义：

| 线性子空间 | 几何意义 |
| --- | --- |
| \(\operatorname{Row}(J_c)\) | 约束曲面的法向方向，即不允许运动的方向 |
| \(\ker(J_c)\) | 约束曲面的切向方向，即允许运动的方向 |
| \(\operatorname{rank}(J_c)\) | 线性无关的局部约束方向数 |
| \(\dim\ker(J_c)\) | 局部允许运动的独立方向数，即自由度 |

---

### 3. 例子：圆上的点

平面点

\[
q=
\begin{bmatrix}
x\\
y
\end{bmatrix}
\]

受到圆约束

\[
f(x,y)=x^2+y^2-r^2=0.
\]

约束 Jacobian 为

\[
J_c(x,y)
=
\begin{bmatrix}
2x & 2y
\end{bmatrix}.
\]

当 \(r>0\) 时，圆上任意一点都满足 \((x,y)\neq(0,0)\)，所以

\[
\operatorname{rank}J_c=1.
\]

因此

\[
\operatorname{DOF}
=
2-1
=1.
\]

允许的速度必须满足

\[
\begin{bmatrix}
2x & 2y
\end{bmatrix}
\begin{bmatrix}
\dot x\\
\dot y
\end{bmatrix}
=0,
\]

即

\[
x\dot x+y\dot y=0.
\]

其零空间可由下面的向量张成：

\[
\ker J_c
=
\operatorname{span}
\left\{
\begin{bmatrix}
-y\\
x
\end{bmatrix}
\right\}.
\]

向量 \((x,y)^T\) 是圆的径向法向量，而 \((-y,x)^T\) 是圆的切向量。
这说明 Jacobian 的零空间确实给出了点沿圆运动的唯一瞬时方向。

---

### 4. 例子：点 \(D\) 的三个距离约束

假设点 \(A,B,C\) 的位置已经确定，并令

\[
D=
\begin{bmatrix}
x_D\\
y_D
\end{bmatrix}.
\]

使用平方距离定义三个约束：

\[
\begin{aligned}
f_A(D)
&=
\frac{1}{2}
\left(
\lVert D-A\rVert^2-d_{AD}^2
\right)
=0,\\
f_B(D)
&=
\frac{1}{2}
\left(
\lVert D-B\rVert^2-d_{BD}^2
\right)
=0,\\
f_C(D)
&=
\frac{1}{2}
\left(
\lVert D-C\rVert^2-d_{CD}^2
\right)
=0.
\end{aligned}
\]

约束 Jacobian 为

\[
J_D
=
\begin{bmatrix}
(D-A)^T\\
(D-B)^T\\
(D-C)^T
\end{bmatrix}
\in\mathbb{R}^{3\times2}.
\]

因为 \(J_D\) 只有两列，

\[
\operatorname{rank}J_D\leq2.
\]

在 \(A,B,D\) 不共线的普通构型中，前两行已经线性无关，因此

\[
\operatorname{rank}
\begin{bmatrix}
(D-A)^T\\
(D-B)^T
\end{bmatrix}
=2.
\]

加入第三行后，矩阵的秩不可能继续增加：

\[
\operatorname{rank}J_D=2.
\]

所以

\[
\operatorname{DOF}(D)
=
2-\operatorname{rank}J_D
=
2-2
=0.
\]

第三个距离约束可能排除由前两个圆产生的另一个镜像交点，但它不会减少新的
连续运动方向。因此，它可能包含离散分支信息，却不是新的局部独立约束。

---

### 5. 四个平面点与 rigidity matrix

如果 \(A,B,C,D\) 全部作为变量，则

\[
q=
\begin{bmatrix}
x_A&y_A&
x_B&y_B&
x_C&y_C&
x_D&y_D
\end{bmatrix}^{T}
\in\mathbb{R}^{8}.
\]

四个点之间一共有

\[
\binom{4}{2}=6
\]

对距离，因此可以写出 6 个距离约束。由这些距离约束组成的 Jacobian
在刚性理论中称为 **rigidity matrix（刚性矩阵）**。

对于普通的非退化平面构型，

\[
\operatorname{rank}J_c=5,
\]

而不是 6。因此

\[
\operatorname{DOF}
=
8-5
=3.
\]

其零空间的三个独立方向对应整个刚体的：

\[
\begin{aligned}
&\text{沿 }x\text{ 方向平移},\\
&\text{沿 }y\text{ 方向平移},\\
&\text{在平面内旋转}.
\end{aligned}
\]

例如，两个平移方向可以写成

\[
t_x=
\begin{bmatrix}
1&0&1&0&1&0&1&0
\end{bmatrix}^{T},
\]

\[
t_y=
\begin{bmatrix}
0&1&0&1&0&1&0&1
\end{bmatrix}^{T}.
\]

绕坐标原点的瞬时旋转方向为

\[
t_\theta=
\begin{bmatrix}
-y_A&x_A&
-y_B&x_B&
-y_C&x_C&
-y_D&x_D
\end{bmatrix}^{T}.
\]

这三个向量都满足

\[
J_c t_x=0,
\qquad
J_c t_y=0,
\qquad
J_c t_\theta=0,
\]

因为整体平移和整体旋转都不会改变任意两点之间的距离。

---

### 6. 约束 Jacobian 与机械臂 Jacobian

机器人学中常见的 Jacobian 有两种用途，需要区分。

#### 约束 Jacobian

\[
J_c(q)\dot q=0.
\]

它描述“哪些构型速度不会破坏约束”。因此

\[
\ker J_c
=
\text{系统允许的瞬时运动},
\]

\[
\operatorname{DOF}
=
\dim\ker J_c
=
n-\operatorname{rank}J_c.
\]

#### 机械臂运动学 Jacobian

\[
\dot x=J(q)\dot q.
\]

它描述关节速度如何映射为末端任务速度。因此

\[
\operatorname{rank}J
=
\text{末端瞬时可实现的独立速度方向数},
\]

而

\[
\dim\ker J
=
n-\operatorname{rank}J
\]

表示不改变末端任务变量的内部运动自由度，也称为 self-motion 或
nullspace motion。

| Jacobian | 方程 | 秩的含义 | 零空间的含义 |
| --- | --- | --- | --- |
| 约束 Jacobian \(J_c\) | \(J_c\dot q=0\) | 独立约束方向数 | 系统允许的运动 |
| 运动学 Jacobian \(J\) | \(\dot x=J\dot q\) | 可实现的任务速度方向数 | 不改变任务变量的关节运动 |

两者使用的是同一个秩-零度定理，但回答的是不同问题。

---

### 7. 正则性与奇异构型

公式

\[
\operatorname{DOF}
=
n-\operatorname{rank}J_c(q)
\]

是局部的一阶结论。要把它解释为构型空间的真实维数，通常还要求
\(J_c(q)\) 在该点附近保持相同的秩，即约束是正则的。

例如

\[
f(x,y)=x^2+y^2=0
\]

的可行集合只有原点，所以真实自由度为 0。但在原点

\[
J_c(0,0)
=
\begin{bmatrix}
0&0
\end{bmatrix},
\]

其秩为 0。直接使用线性化会得到

\[
2-\operatorname{rank}J_c=2,
\]

这是错误的，因为该约束在原点的一阶导数完全消失，必须考察更高阶项。

因此，在奇异构型处应区分：

- Jacobian 零空间给出的**一阶瞬时运动方向**；
- 是否真的存在满足精确约束的**有限连续运动**。

对于一般位置下的刚体距离约束，约束通常是正则的；在点重合、点共线或
机器人奇异位形等退化情况附近，则必须额外检查。

---

### 总结

自由度公式可以沿下面的逻辑链理解：

\[
\boxed{
\begin{aligned}
f(q)&=0
&&\text{构型必须满足约束},\\
J_c(q)\dot q&=0
&&\text{可行速度属于约束 Jacobian 的零空间},\\
T_q\mathcal C&=\ker J_c(q)
&&\text{零空间是构型空间的局部切空间},\\
\operatorname{DOF}
&=\dim\ker J_c(q)
&&\text{自由度是允许运动方向数},\\
&=n-\operatorname{rank}J_c(q)
&&\text{由秩-零度定理}.
\end{aligned}
}
\]

所以：

\[
\boxed{
\text{独立约束数}
=
\operatorname{rank}J_c,
\qquad
\text{自由度}
=
\dim\ker J_c
}.
\]

---

### 延伸：与后续模块的三个接口

**1. Workspace 边界 = 奇异位形的像。**

对机械臂正运动学 \(f\)，奇异位形是 \(\operatorname{rank} J\) 下降的临界点，而临界点的像（critical values）构成末端可达集的边界。所以 Q1 中 workspace 内外边界（\(q_2=0,\pi\)）与 exam Q6 中奇异位形（\(q_2=0,\pi\)）答案相同并非巧合——自由度计数的世界观与秩的世界观，正是在"能力边界"上汇合。

**2. 力对偶：\(\ker J^T\)。**

静力映射 \(\tau=J^TF\) 中 \(\operatorname{rank}J^T=\operatorname{rank}J\)。奇异位形下，落在 \(\ker J^T\) 的力方向不需要任何关节力矩即可抵抗——这就是全伸直时径向"无限硬"的线性代数解释（对应 O5 与 exam Q6 第 4 问），也是 Module 2 力椭圆的入口。

**3. 有效秩：从整数到连续度量。**

\(\operatorname{rank}\) 是整数且对扰动不连续，工程上用奇异值刻画"离掉秩还有多远"：\(\sigma_{\min}\)、条件数 \(\sigma_{\max}/\sigma_{\min}\)、manipulability \(w=\prod_i\sigma_i\)。DLS 的逐方向增益

\[
g_i=\frac{\sigma_i}{\sigma_i^2+\lambda^2}
\]

正是按"有效秩"自动衰减病态方向（对应 O6 与 exam Q7，Module 2 将全面展开）。
