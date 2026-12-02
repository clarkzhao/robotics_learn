# MS01 参考讲义与核心公式速查：C-Space 流形、POE/几何正逆运动学与 MJCF 坐标架

> 配套里程碑主页：[README.md](README.md) ｜ 配套考题：[exam.md](exam.md) ｜ 参考答案：[sol.md](sol.md)

---

## 1. 配置空间（C-Space）流形拓扑 vs 工作空间（Workspace）

### 1.1 二维环面 $T^2$ vs 有限行程闭区间：角度回绕（Angle Wrapping）的适用边界
1. **无滑环限制的连续旋转关节（配置流形 $S^1 \times S^1 = T^2 \not\cong \mathbb{R}^2$）**：
   对于无机械硬限位与线束缠绕限制的理想旋转关节，物理位形由单位圆流形 $S^1 \cong \mathbb{R} / 2\pi\mathbb{Z}$ 唯一确定。在 $S^1$ 上，$q = \pi - 0.01\text{ rad}$ 与 $q_d = -\pi + 0.01\text{ rad}$ 在物理圆周上的最短测地弧仅为 $+0.02\text{ rad}$；若直接按欧氏减法算 $q_d - q = -2\pi + 0.02 \approx -6.26\text{ rad}$，控制器会驱使电机反向空转整整一圈。因此在**无机械限位连续旋转关节**（或将数学逆运动学公式输出规范化到主值区间 $(-\pi, \pi]$ 时），使用 $S^1$ 测地包裹：
   $$
   \operatorname{wrap\_to\_pi}(\Delta\theta) = \operatorname{atan2}\!\big(\sin\Delta\theta,\ \cos\Delta\theta\big) \in (-\pi, \pi]
   $$
2. **带机械硬限位或线束约束的有限行程关节（配置空间退化为可缩闭区间，严禁盲用 `wrap_to_pi`！）**：
   真实机械臂（如桌面 `DM-J4310` 台架在 `MS04` 第 7 步安装的 $\pm 150^\circ$ 橡胶硬限位柱，防止扯断 `XT30(2+2)` 电源/CAN 线束）限制 $q_i \in [q_{i,\min}, q_{i,\max}] \subsetneq (-\pi, \pi]$。此时圆周在禁区 $(\pm 150^\circ, \pm 180^\circ]$ 被物理切断，自由配置空间 $\mathcal{Q}_{\text{free}} = [q_{1,\min}, q_{1,\max}] \times [q_{2,\min}, q_{2,\max}]$ 拓扑上同胚于**紧致欧氏矩形**而非环面 $T^2$！
   - **致命反例**：设有效行程为 $[-150^\circ, +150^\circ]$，当前角 $q = +145^\circ$，目标角 $q_d = -145^\circ$。若控制环盲目调用 `wrap_to_pi(q_d - q)`，会算得最短圆弧 $+70^\circ > 0$，指挥电机向 $+180^\circ$ 方向猛冲并**一头撞死在 $+150^\circ$ 硬限位柱上**！
   - **工程正确契约**：① IK 输出先用 `wrap_to_pi` 规范化并筛选落在 $[q_{i,\min}, q_{i,\max}]$ 内的合法解；② 在有限行程关节的位置控制/轨迹插值中，对已处于 $[q_{i,\min}, q_{i,\max}]$ 内的 $(q, q_d)$ **必须直接采用区间差 $e_q = q_d - q$（上例为 $-290^\circ$，沿安全侧绕经 $0^\circ$）**，绝不能跨越物理禁区回绕！

### 1.2 Grübler 自由度公式与两类工作空间
- **平面/空间机构 Grübler 公式**：设共有 $N$ 个刚体构件（**含固定基座 Ground**）、$J$ 个运动副，第 $i$ 个运动副提供自由度 $f_i$，刚体环境自由度为 $m$（平面机构 $m = 3$，三维空间机构 $m = 6$），当约束相互独立时机构自由度为：
  $$
  \text{DoF} = m(N - 1 - J) + \sum_{i=1}^{J} f_i
  $$
  平面开链 `2R` 臂：$m = 3,\ N = 3$（基座 + 两连杆）$,\ J = 2,\ f_1 = f_2 = 1 \implies \text{DoF} = 3(3 - 1 - 2) + 2 = 2$。
- **可达工作空间（Reachable Workspace）vs 灵巧工作空间（Dexterous Workspace）**：
  - **可达工作空间 $\mathcal{W}_R$**：至少存在一组 $q \in \mathcal{Q}$ 能使末端到达的位置集合。对无关节限位平面 `2R` 臂（连杆长 $l_1, l_2 > 0$）：
    $$
    \mathcal{W}_R = \left\{ (x, y) \in \mathbb{R}^2 \;\middle|\; |l_1 - l_2| \le \sqrt{x^2 + y^2} \le l_1 + l_2 \right\}
    $$
    - 当 $l_1 \neq l_2$ 时，$\mathcal{W}_R$ 为**闭圆环（Annulus）**：外圆边界 $r = l_1 + l_2$ 对应两杆共线全伸直（$q_2 = 0$）；内圆边界 $r = |l_1 - l_2|$ 对应小臂完全回折（$q_2 = \pi$），内部 $r < |l_1 - l_2|$ 为不可达死区空洞。此时雅可比奇异集 $\Sigma = \{q_2 \in \{0, \pi\}\}$ 的像恰好等于拓扑边界 $\partial\mathcal{W}_R$。
    - 当 $l_1 = l_2 = l$ 时，令 $l_2 \to l_1$ 的内圆半径极限趋于 $0$，原死区空洞闭合，$\mathcal{W}_R$ 成为半径 $2l$ 的**实心闭圆盘**（其唯一拓扑边界为外圆 $r = 2l$，而全折叠奇异位形 $q_2 = \pi$ 的像 $(0,0)$ 落在圆盘**内部**成为内部临界值点，满足更一般的淹没定理逆否包含关系 $\partial\mathcal{W}_R \subseteq f(\Sigma)$）；在圆心原点 $(0,0)$ 处 $q_2 = \pi$ 且 $q_1 \in S^1$ 任意，存在**无穷多组逆运动学解**（一维自运动退化流形）。
  - **灵巧工作空间 $\mathcal{W}_D$**：末端能以**任意平面姿态 $\phi \in S^1$** 到达的位置集合。`2R` 臂只有 2 个自由度，不足以独立控制 $(x, y, \phi) \in SE(2)$ 的 3 个自由度，因此一般点处 $\mathcal{W}_D = \varnothing$（唯一例外：当 $l_1 = l_2$ 时，仅在原点 $(0,0)$ 处通过保持 $q_2 = \pi$ 并旋转 $q_1$ 可遍历全部末端朝向 $\phi = q_1 + \pi$，故 $\mathcal{W}_D = \{(0,0)\}$）。

---

## 2. 刚体位姿群：$SO(3)$、$SE(3)$ 与平面嵌入 $SE(2)$

### 2.1 特殊正交群 $SO(3)$ 的充要条件
三维旋转矩阵构成李群：
$$
SO(3) = \left\{ R \in \mathbb{R}^{3\times 3} \;\middle|\; R^T R = I_3,\ \det R = +1 \right\}
$$
1. **维数核算**：9 个实数元素减去对称矩阵 $R^T R = I_3$ 给出的 **6 个独立标量约束**（3 个列单位模长约束 + 3 个列两两正交约束），剩余 $9 - 6 = 3$ 个独立自由度。
2. **为什么正交性 $R^T R = I_3$ 单独不够？** $R^T R = I_3 \implies (\det R)^2 = 1 \implies \det R = \pm 1$，这定义的是包含非正常旋转的**正交群 $O(3)$**。若 $\det R = -1$（如 $B = \operatorname{diag}(1, -1, 1)$），该变换包含奇数次镜像反射，会把右手正交系翻转成左手系，刚体在不被压扁穿越第四维的前提下**物理上绝无可能连续运动到该姿态**（因为单位阵 $\det I_3 = +1$，连续轨迹上行列式不能跨过 $0$ 跳变到 $-1$）。
3. **群结构封闭性**：
   - 乘法封闭：$(R_1 R_2)^T (R_1 R_2) = R_2^T (R_1^T R_1) R_2 = I_3$，且 $\det(R_1 R_2) = \det R_1 \det R_2 = (+1)(+1) = +1$；
   - 求逆即转置：$R^{-1} = R^T \in SO(3)$（零矩阵求逆开销，数值绝对正交稳定）。

### 2.2 特殊欧氏群 $SE(3)$ 与平面特例 $SE(2)$
刚体空间位姿由旋转 $R \in SO(3)$ 与平移 $p \in \mathbb{R}^3$ 组合成 $4\times 4$ 齐次变换矩阵：
$$
T = \begin{bmatrix} R & p \\ 0_{1\times 3} & 1 \end{bmatrix} \in SE(3),
\qquad
T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0_{1\times 3} & 1 \end{bmatrix}
$$
> **工程红线**：在高频控制环（`1 kHz`）里求坐标变换逆矩阵，**永远手写分块转置 $R^T$ 与 $-R^T p$**，禁止调用通用 LU 分解 `np.linalg.inv(T)`（既慢一个数量级，又会引入浮点漂移破坏底行 $[0, 0, 0, 1]$ 结构）。

**本项目竖直平面臂全局坐标约定（对齐 `AGENTS.md`）**：
- 空间固定基座系 $\{s\}$ 原点位于关节 1 转轴中心：**$+x$ 水平向右，$+y$ 竖直向上（重力加速度 $\vec g = [0, -9.81, 0]^T\text{ m/s}^2$），$+z = \hat{x} \times \hat{y}$ 垂直工作平面向外**。
- 此时平面位姿 $(x, y, \phi) \in SE(2)$ 自然嵌入 $SE(3)$ 为绕 $+z$ 轴的纯平面变换：
  $$
  T_{\text{planar}}(x, y, \phi) = \begin{bmatrix} \cos\phi & -\sin\phi & 0 & x \\ \sin\phi & \cos\phi & 0 & y \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
  $$

---

## 3. 平面 2R 正运动学双法推导与严格等价证明

记 $c_1 = \cos q_1,\ s_1 = \sin q_1,\ c_{12} = \cos(q_1 + q_2),\ s_{12} = \sin(q_1 + q_2)$。零位（$q_1 = q_2 = 0$）定义为两连杆沿 $+x$ 轴水平向右伸直。

### 3.1 法一：平面几何投影法
连杆 1 肘部位置为 $p_{\text{elbow}} = (l_1 c_1,\ l_1 s_1)^T$；连杆 2 相对水平 $+x$ 轴的绝对倾角为累计角 $\theta_{12} = q_1 + q_2$，矢量叠加立得末端位置与姿态：
$$
p(q) = \begin{bmatrix} x(q) \\ y(q) \end{bmatrix} = \begin{bmatrix} l_1\cos q_1 + l_2\cos(q_1 + q_2) \\ l_1\sin q_1 + l_2\sin(q_1 + q_2) \end{bmatrix},
\qquad
R(q) = R_z(q_1 + q_2)
$$

### 3.2 法二：空间旋量指数积（POE in Space Form，MR Ch.4 §4.1）
对任意 $n$ 自由度串联开链，空间形式指数积公式为：
$$
T_{sb}(q) = e^{[S_1]q_1} e^{[S_2]q_2} \cdots e^{[S_n]q_n} M
$$
全部参数**仅在零位 $q = 0$ 观察一次即可写出**：
1. **零位末端位姿 $M \in SE(3)$**：当 $q = (0,0)$ 时，末端系 $\{b\}$ 与基座系 $\{s\}$ 各轴同向，原点位于 $(l_1 + l_2, 0, 0)^T$：
   $$
   M = \begin{bmatrix} I_3 & \begin{bmatrix} l_1 + l_2 \\ 0 \\ 0 \end{bmatrix} \\ 0_{1\times 3} & 1 \end{bmatrix}
   $$
2. **零位空间螺旋轴 $S_i = (\omega_i, v_i) \in \mathbb{R}^6$**：对纯旋转关节（螺距 $h = 0$），$\omega_i \in \mathbb{R}^3$ 为零位时关节转轴在 $\{s\}$ 下的单位方向向量，$a_i \in \mathbb{R}^3$ 为该转轴上任意一点在 $\{s\}$ 下的坐标，线速度分量由刚体绕轴转动在原点诱发的线速度给出：
   $$
   v_i = -\omega_i \times a_i = a_i \times \omega_i
   $$
   - **关节 1**：$\omega_1 = (0, 0, 1)^T$，轴过原点 $a_1 = (0, 0, 0)^T \implies v_1 = (0, 0, 0)^T$，故 $S_1 = (0, 0, 1,\ 0, 0, 0)^T$。
   - **关节 2**：$\omega_2 = (0, 0, 1)^T$，零位轴过肘部 $a_2 = (l_1, 0, 0)^T \implies v_2 = -(0,0,1)^T \times (l_1,0,0)^T = -(0, l_1, 0)^T = (0, -l_1, 0)^T$，故 $S_2 = (0, 0, 1,\ 0, -l_1, 0)^T$。
   > **物理直觉检验 $v_2$ 的符号**：假想整个空间刚体绕位于 $(l_1, 0, 0)$ 的 $+z$ 轴逆时针（$+q_2$）转动，位于肘部左侧距离 $l_1$ 处的**基座原点 $(0,0,0)$** 会向**下方（$-y$ 方向）**运动，线速度恰为 $-l_1 \dot q_2 \hat{y}$，因此 $v_2 = (0, -l_1, 0)^T$ 绝不会背反符号！

3. **刚体螺旋矩阵指数展开（MR Eq. 3.88）**：当 $\|\omega\|_2 = 1$ 时，对反对称矩阵 $[\omega] \in \mathfrak{so}(3)$：
   $$
   e^{[S]\theta} = \begin{bmatrix} e^{[\omega]\theta} & G(\theta)v \\ 0_{1\times 3} & 1 \end{bmatrix},
   \quad
   \text{其中 }\begin{cases}
   e^{[\omega]\theta} = I_3 + \sin\theta[\omega] + (1 - \cos\theta)[\omega]^2 \\
   G(\theta) = I_3 \theta + (1 - \cos\theta)[\omega] + (\theta - \sin\theta)[\omega]^2
   \end{cases}
   $$
   对 $\omega = \hat{z} = (0,0,1)^T$ 且 $v \perp \omega$（即 $v_z = 0$），注意到 $[\hat{z}]^3 = -[\hat{z}]$，在 $xy$ 子空间上 $[\hat{z}]^2 v = -v$，故 $G(\theta)v$ 极度简化为：
   $$
   G(\theta)v = \theta v + (1 - \cos\theta)[\hat{z}]v + (\theta - \sin\theta)(-v) = \sin\theta\, v + (1 - \cos\theta)(\hat{z} \times v)
   $$
   - 对关节 2（$\theta = q_2,\ v_2 = (0, -l_1, 0)^T,\ \hat{z}\times v_2 = (l_1, 0, 0)^T$）：
     $$
     G(q_2)v_2 = \begin{bmatrix} l_1(1 - c_2) \\ -l_1 s_2 \\ 0 \end{bmatrix}
     \implies
     e^{[S_2]q_2} = \begin{bmatrix} R_z(q_2) & \begin{bmatrix} l_1(1 - c_2) \\ -l_1 s_2 \\ 0 \end{bmatrix} \\ 0 & 1 \end{bmatrix}
     $$
   - 右乘 $M$：位置部分变为 $R_z(q_2)\begin{bmatrix} l_1 + l_2 \\ 0 \\ 0 \end{bmatrix} + \begin{bmatrix} l_1(1 - c_2) \\ -l_1 s_2 \\ 0 \end{bmatrix} = \begin{bmatrix} (l_1+l_2)c_2 + l_1 - l_1 c_2 \\ (l_1+l_2)s_2 - l_1 s_2 \\ 0 \end{bmatrix} = \begin{bmatrix} l_1 + l_2 c_2 \\ l_2 s_2 \\ 0 \end{bmatrix}$。
   - 再左乘 $e^{[S_1]q_1} = \begin{bmatrix} R_z(q_1) & 0 \\ 0 & 1 \end{bmatrix}$：
     $$
     R_{sb}(q) = R_z(q_1)R_z(q_2) = R_z(q_1 + q_2), \quad
     p_{sb}(q) = R_z(q_1)\begin{bmatrix} l_1 + l_2 c_2 \\ l_2 s_2 \\ 0 \end{bmatrix} = \begin{bmatrix} l_1 c_1 + l_2(c_1 c_2 - s_1 s_2) \\ l_1 s_1 + l_2(s_1 c_2 + c_1 s_2) \\ 0 \end{bmatrix} = \begin{bmatrix} l_1 c_1 + l_2 c_{12} \\ l_1 s_1 + l_2 s_{12} \\ 0 \end{bmatrix}
     $$
   两法在位置与姿态上**解析恒等**。

---

## 4. 闭式逆运动学（Closed-Form IK）、双分支几何与防御契约

### 4.1 余弦定理与双 `atan2` 精确解算
给定目标笛卡尔坐标 $p = (x, y)^T$，记径向距离平方 $r^2 = x^2 + y^2$。将正运动学平方相加消去 $q_1$：
$$
x^2 + y^2 = (l_1 c_1 + l_2 c_{12})^2 + (l_1 s_1 + l_2 s_{12})^2 = l_1^2 + l_2^2 + 2 l_1 l_2 (c_1 c_{12} + s_1 s_{12}) = l_1^2 + l_2^2 + 2 l_1 l_2 \cos q_2
$$
从而得到肘关节余弦不变量：
$$
c_2 \triangleq \cos q_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2}
$$
手算一般内部点时，可直接由 $s_2 = \pm\sqrt{1 - c_2^2}$ 与 $q_2 = \operatorname{atan2}(s_2, c_2)$ 求出肘角。

> [!WARNING]
> **IEEE-754 双精度灾难性相消陷阱（等长臂近原点 $r \ll l$ 精度跌穿 `1e-8 m`！）**
> 取等长连杆 $l_1 = l_2 = 1\text{ m}$ 及合法可达点 $p = (1.25\times 10^{-8},\ 0)\text{ m}$：$r^2 = 1.5625\times 10^{-16}$，小于 `-2.0` 处半个末位步长 $\frac{1}{2}\operatorname{ulp}(2.0) = 2^{-52} \approx 2.22\times 10^{-16}$！朴素公式计算 `r² - l1² - l2²` 时，`1.5625e-16` 被直接吞没舍入为精确 `-2.0`，给出 $c_2 = -1.0 \implies q = (0, \pi) \implies f_{\text{fk}}(q) = (0, 0)$，回代位置误差高达 **$1.25\times 10^{-8}\text{ m} > 10^{-8}\text{ m}$**（由于在 $l_1=l_2, q_2=\pi$ 处 $r = 2l\cos(q_2/2) \approx l(\pi - |q_2|)$ 对肘角变化是一阶线性的，丢失半数有效位直接导致 $O(\sqrt{\epsilon_{\text{mach}}})\,l$ 级位置误差）！
> **工业级消相消半角写法（Kahan / Heron 因式分解，通杀任意 $l_1, l_2 > 0$）**：
> 利用 $1 - \cos q_2 = \frac{(l_1+l_2-r)(l_1+l_2+r)}{2l_1 l_2}$ 与 $1 + \cos q_2 = \frac{(r - |l_1-l_2|)(r + |l_1-l_2|)}{2l_1 l_2}$（当 $l_1 = l_2 = l$ 时 $|l_1 - l_2| = 0$，第二项开方精确等于 $r$，自动退化为等腰三角形精确半角公式 $\cos(q_2/2) = \frac{r}{2l}$！）：
> $$
> |q_2| = 2\operatorname{atan2}\!\Big(\sqrt{\max\big(0,\ (l_1 + l_2 - r)(l_1 + l_2 + r)\big)},\ \sqrt{\max\big(0,\ (r - |l_1 - l_2|)(r + |l_1 - l_2|)\big)}\Big), \qquad q_2 = \pm |q_2|
> $$
> 该式在整个闭圆环/闭圆盘上全程无大数相减，上述 $p = (1.25\times 10^{-8}, 0)$ 的回代误差从 `1.25e-8 m` 直降至 **`1.76e-16 m`**！

接着求肩关节角 $q_1$：将目标向量 $(x, y)^T$ 展开在以大臂方向 $(\cos q_1, \sin q_1)$ 和正交方向 $(-\sin q_1, \cos q_1)$ 构成的旋转系下：
$$
\begin{bmatrix} x \\ y \end{bmatrix} = R_z(q_1) \begin{bmatrix} l_1 + l_2 \cos q_2 \\ l_2 \sin q_2 \end{bmatrix}
$$
设目标点极角为 $\gamma = \operatorname{atan2}(y, x)$，基座-肘-末端三角形在基座处的内偏角为 $\beta = \operatorname{atan2}(l_2 \sin q_2,\ l_1 + l_2 \cos q_2)$（注意 $l_1 + l_2 \cos q_2$ 在 $l_1 < l_2$ 且钝角折叠时可为负，**绝对禁止写 $\arctan(\frac{l_2 \sin q_2}{l_1 + l_2 \cos q_2})$**，必须用二元 `atan2` 保留分母符号！），两边取极角并规范化到主值区间 $(-\pi, \pi]$ 即得：
$$
q_1 = \operatorname{wrap\_to\_pi}\!\Big(\operatorname{atan2}(y, x) - \operatorname{atan2}(l_2 \sin q_2,\ l_1 + l_2 \cos q_2)\Big)
$$
*(注：若机构带有限机械行程 $[q_{i,\min}, q_{i,\max}]$，求得 $(q_1, q_2)$ 后还须过滤超限分支。)*

### 4.2 `elbow-down` 与 `elbow-up` 分支约定
在竖直 $xy$ 右手系（$+x$ 向右，$+y$ 向上）中，沿基座指向目标点 $p$ 的有向直线观察：
- **`branch="down"`（约定对应 $q_2 \ge 0$，$\sin q_2 \ge 0$）**：当目标在第一象限（如 $p=(1,1)$）时，大臂偏向目标连线下方/右侧，小臂逆时针向上折回（例如 $l_1=l_2=1, p=(1,1) \implies q = (0, +\pi/2)$，肘点在 $(1, 0)$，位于连线下方）。
- **`branch="up"`（约定对应 $q_2 \le 0$，$\sin q_2 \le 0$）**：大臂偏向目标连线上方/左侧，小臂顺时针向下折回（同例 $q = (+\pi/2, -\pi/2)$，肘点在 $(0, 1)$；对 $l_1=0.20, l_2=0.15, p=(0.15, 0.20)$ 则还原基准折角态 $q = (+\pi/2, -\pi/2)$）。
> **注意**：文献中当基座悬吊安装或目标位于负半平面（$x < 0$）时，“视觉上下”会随象限翻转，因此**工程代码与接口文档必须以代数不变量 $q_2 \ge 0$（$\sin q_2 \ge 0$）vs $q_2 \le 0$（$\sin q_2 \le 0$）作为分支唯一判据**。在连续轨迹跟踪中，若从 $q_2 > 0$ 跳变到 $q_2 < 0$ 必须跨越奇异流形 $q_2 = 0$ 或 $\pm\pi$，非奇异内部严禁切分支！

### 4.3 三级定义域边界与退化点防御契约

```mermaid
flowchart TD
    In["输入 p = (x, y), r = hypot(x, y), tol = 1e-12"] --> RBounds["R_max = l1 + l2, R_min = abs(l1 - l2)"]
    RBounds --> Origin{"r == 0 且 R_min <= tol ?"}
    Origin -->|"是 (等长精确折叠回原点)"| InfSol["无穷多解退化: 固定 q1 = q1_ref (默认 0), q2 = ±π"]
    Origin -->|"否"| OutCheck{"r > R_max + tol 或 r < R_min - tol ?"}
    OutCheck -->|"是 (真越界: 外超界或内空洞)"| Fail["显式返回失败 (None / UnreachableError)，绝不吐 NaN"]
    OutCheck -->|"否"| HalfAngle["窄容差钳位: u² = max(0, R_max² - r²), v² = max(0, r² - R_min²)"]
    HalfAngle --> Solve["半角消相消求 q2 = ±2·atan2(u, v)，再由双 atan2 求 q1"]
```

- **为什么要区分真越界拒绝与窄容差带（$\epsilon_{\text{tol}} \approx 10^{-12}$）钳位？**
  当测试或轨迹恰好落在外圆边界 $p = ((l_1+l_2)\cos\theta, (l_1+l_2)\sin\theta)$ 时，IEEE-754 浮点运算完全可能算出 $r = (l_1+l_2) + 2\times 10^{-16}$（或余弦定理 $c_2 = 1 + 2.2\times 10^{-16}$）。无容差钳位会导致合法边界点崩溃；而无上限盲目做 `clip` 又会把距离机械臂 10 米远的非法目标静默吸附到边界上掩盖上层规划 bug！**窄容差带钳位 + 超带显式失败**是工业级运动学求解器的唯一正确写法（若确实需要边界投影，单独暴露 `ik_project_to_workspace(p)` 接口）。

---

## 5. MuJoCo MJCF 坐标架约定与最小黄金模板

### 5.1 对齐解析公式的 25 行标准 `arm2r.xml`
为了使 MuJoCo 三维世界系与我们的二维竖直平面 $(x, y)$ 做到**零坐标重排、零符号翻转**，首行显式声明 `<compiler angle="radian" coordinate="local"/>`，在 `<option>` 中设重力沿 $-y$，连杆沿局部 $+x$ 延伸并通过 `<geom ... mass="..."/>` 赋予正质量，铰链轴沿 $+z$：

```xml
<mujoco model="planar_2r_vertical">
  <compiler angle="radian" coordinate="local"/>
  <option timestep="0.001" gravity="0 -9.81 0"/>

  <worldbody>
    <!-- 关节 1 位于世界系原点 (0, 0, 0)，绕 +z 轴右手螺旋旋转 -->
    <body name="link1" pos="0 0 0">
      <joint name="joint1" type="hinge" pos="0 0 0" axis="0 0 1"/>
      <geom name="link1_geom" type="capsule" fromto="0 0 0 0.20 0 0" size="0.012" mass="0.15"/>

      <!-- 关键：link2 的 pos 是相对于父刚体 link1 局部系的偏移 (l1, 0, 0)！ -->
      <body name="link2" pos="0.20 0 0">
        <joint name="joint2" type="hinge" pos="0 0 0" axis="0 0 1"/>
        <geom name="link2_geom" type="capsule" fromto="0 0 0 0.15 0 0" size="0.010" mass="0.10"/>
        <!-- 关键：末端观测点 ee 是相对于 link2 局部系的偏移 (l2, 0, 0)，不是 (l1+l2, 0, 0)！ -->
        <site name="ee" pos="0.15 0 0" size="0.015" rgba="1 0 0 1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
```

三维全分量对账代码仅需 5 行（**切记：① 写入 `data.qpos` 后必须调用 `mujoco.mj_kinematics(model, data)` 刷新缓存；② 必须用命名访问器 `data.site("ee").xpos` 取三维坐标并与 `[x, y, 0.0]` 比对，切勿误写 `data.site_xpos[:2]`——后者切的是前两个 site 而非前两个坐标分量！**）：
```python
data.qpos[:] = [q1, q2]
mujoco.mj_kinematics(model, data)
p_mj_3d = data.site("ee").xpos.copy()  # shape (3,); 与 [*arm.fk([q1, q2]), 0.0] 误差 < 1e-15!
```

### 5.2 两大 MJCF / URDF 致命坐标陷阱剖析
1. **局部相对树（`coordinate="local"`）vs POE 全局零位坐标混淆**：
   MR 的 POE 中 $M$ 写的是世界系全局坐标 $(l_1 + l_2, 0, 0)$；而 MJCF（默认 `coordinate="local"`）和 URDF 中每个子 `<body>` 与 `<site>` 的 `pos` 都是**在直接父刚体坐标系下的相对平移**。若在 `link2` 内把 `<site name="ee">` 误写为 `pos="0.35 0 0"`，等效小臂长会变成 $0.35\text{ m}$ 而非 $0.15\text{ m}$！
2. **$xz$ 竖直平面下的右手螺旋反号灾难（`axis="0 1 0"` 陷阱）**：
   若保留 MuJoCo 默认 `gravity="0 0 -9.81"`（以 $xz$ 平面为竖直面，$+z$ 向上），并随手将转轴设为 `<joint axis="0 1 0"/>`，根据三维叉乘右手定则：
   $$
   \hat{y} \times \hat{x} = (0, 1, 0)^T \times (1, 0, 0)^T = (0, 0, -1)^T = -\hat{z}
   $$
   绕 $+y$ 轴正向旋转 $\theta > 0$ 会把 $(l, 0, 0)$ 旋向**地板下方** $(l\cos\theta,\ 0,\ -l\sin\theta)$！若坚持使用 $xz$ 竖直平面且希望 $+q$ 向上抬臂，转轴必须设为指向屏幕外观察者的负 $y$ 轴 **`axis="0 -1 0"`**。统一采用上文 $xy$ 平面（`gravity="0 -9.81 0"`, `axis="0 0 1"`）则天然满足 $\hat{z} \times \hat{x} = +\hat{y}$，从根源消灭该隐患。

---

## 6. 工程防坑速查表（Engineering Pitfalls）

| 编号 | 高频坑点 | 外在报错或物理灾难现象 | 数学/底层根因 | 标准工程解法 |
| :---: | :--- | :--- | :--- | :--- |
| **P1** | 用 `atan(y/x)` 或 `acos` 求方位角 $q_1$ | 左半平面（$x < 0$）逆解全部跳变 $180^\circ$，或除零崩溃 | $\arctan$ 值域仅 $(-\pi/2, \pi/2)$，丢失分子分母独立符号 | 全程强制使用 `math.atan2(y, x)` / `np.arctan2(y, x)` |
| **P2** | 裸调 `acos(c2)` 不设边界容差带 | 目标点刚好落在外圆 $r = l_1 + l_2$ 上时偶发吐 `NaN` | 双精度浮点算得 `c2 = 1.0000000000000002 > 1` | 超出 $[R_{\min}-10^{-12}, R_{\max}+10^{-12}]$ 显式报错；带内微扰钳位至 $0$ |
| **P3** | 无条件 `clip(c2, -1, 1)` 吞掉越界异常 | 视觉给错单位（毫米当米传进 `(200, 150)`）机械臂毫无告警直接伸直猛冲 | 静默投影篡改了调用方语义，掩盖坐标系/量纲 bug | 默认 `ik()` 严格失败；需要投影时显式调 `ik_projected()` |
| **P4** | $l_1 = l_2$ 时近原点用余弦定理或漏判精确原点 | $p=(1.25\times 10^{-8},0)$ 回代误差超 `1e-8 m`；$p=(0,0)$ 触发 `atan2(0,0)` | $r^2 - 2l^2$ 发生灾难性有效数字抵消舍入为 `-2.0`；原点处 $q_1$ 无穷多解 | 精确 $r=0$ 特判返回 $(q_{\text{ref}}, \pm\pi)$；其余统一用半角因式分解公式 |
| **P5** | MJCF 忘设 `<compiler angle="radian"/>` | 写 `range="-3.14 3.14"` 结果关节只能动 $\pm 3.14^\circ$！ | **MuJoCo 各版本（含 3.x/4.x）XML 解析默认均为 `angle="degree"`**，仅编译后运行时 `MjModel/MjData` 数组统一存弧度 | 所有手写 MJCF 首行显式写死 `<compiler angle="radian"/>` |
| **P6** | 改了 `data.qpos` 直接读 `site_xpos` 或切片写成 `data.site_xpos[:2]` | 读出旧坐标/全零，或单 site 模型切出形状 `(1, 3)` 无法与二维向量相减 | 惰性缓存需显式刷算；`data.site_xpos` 形状为 `(nsite, 3)`，第 0 维是 site 索引 | 先调 `mujoco.mj_kinematics(model, data)`，再用 `data.site("ee").xpos` 与 `[x, y, 0.0]` 三维比对 |
| **P7** | POE 中把 $v_i$ 写成 $+\omega_i \times a_i$ | `fk_poe` 算出的肘部以后连杆平移方向全部反号 | 刚体绕过 $a_i$ 的轴转动，空间原点速度为 $\dot p_0 = \omega_i \times (0 - a_i) = -\omega_i \times a_i$ | 牢记公式 $v_i = -\omega_i \times a_i$，并用零位微转物理直觉口算核验符号 |
| **P8** | 纯运动学测试 MJCF 漏写刚体质量/惯量 | `from_xml_string` 直接抛 `mass and inertia of moving bodies must be larger than mjMINVAL` | MuJoCo 模型编译器要求所有含 `<joint>` 的活动刚体具备正质量与惯量，未进 `mj_kinematics` 前即拦截 | 即使只测几何 FK，也必须给每个活动 `<body>` 配带质量的 `<geom>` 或 `<inertial>` |
| **P9** | 对带硬限位关节的位置控制盲调 `wrap_to_pi` | 行程 $[-150^\circ, 150^\circ]$ 内从 $+145^\circ$ 去 $-145^\circ$ 时一头撞死在 $+150^\circ$ 限位柱上 | 物理限位切断了圆周分支割线，自由空间同胚于闭区间而非 $S^1$ | 有限行程关节先校验目标在 $[q_{\min}, q_{\max}]$ 内，再用非回绕区间差 $e = q_d - q$ |
