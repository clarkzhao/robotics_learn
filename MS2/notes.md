# MS02 参考讲义与核心公式速查：Jacobian 谱分解、虚功静力学、椭圆对偶与误差传播

> 配套里程碑主页：[README.md](README.md) ｜ 配套考题：[exam.md](exam.md) ｜ 参考答案：[sol.md](sol.md)

---

## 1. 微分运动学：解析点雅可比 $J(q)$ vs 空间旋量雅可比 $J_s(q)$

### 1.1 解析偏导与叉乘几何秒写法
对平面 `2R` 正运动学 $p(q) = [l_1 c_1 + l_2 c_{12},\ l_1 s_1 + l_2 s_{12}]^T$ 关于时间求一阶导数，由链式法则得 $\dot p = \frac{\partial p}{\partial q}\dot q = J(q)\dot q$，其中 $2\times 2$ 位置雅可比矩阵为：
$$
J(q) = \frac{\partial p(q)}{\partial q} =
\begin{bmatrix}
-l_1\sin q_1 - l_2\sin(q_1 + q_2) & -l_2\sin(q_1 + q_2) \\
\phantom{-}l_1\cos q_1 + l_2\cos(q_1 + q_2) & \phantom{-}l_2\cos(q_1 + q_2)
\end{bmatrix}
$$
- **刚体运动学几何秒写法（免求导直觉）**：将 $J(q) = [j_1(q)\ \ j_2(q)]$ 按列拆开，第 $i$ 列 $j_i(q)$ 的物理定义是**其余关节全部锁死，唯独第 $i$ 个关节以单位角速度 $\dot q_i = 1\text{ rad/s}$ 绕转轴 $\hat{\omega}_i = \hat{z}$ 旋转时，末端点 $p_{\text{ee}}$ 的瞬时线速度**：
  $$
  j_i(q) = \Big[\hat{z} \times \big(p_{\text{ee}}(q) - p_{\text{joint}, i}(q)\big)\Big]_{xy}
  $$
  - 关节 1 位于原点 $p_{\text{joint}, 1} = (0,0)^T$，力臂矢量恰为 $p_{\text{ee}} = (x, y)^T$，左乘平面 $90^\circ$ 旋转 $\hat{z}\times (x, y, 0)^T = (-y, x, 0)^T$，故第 1 列永远是 $(-y(q),\ x(q))^T$！
  - 关节 2 位于肘点 $p_{\text{joint}, 2} = (l_1 c_1, l_1 s_1)^T$，力臂矢量为小臂向量 $p_{\text{ee}} - p_{\text{joint},2} = (l_2 c_{12}, l_2 s_{12})^T$，左乘 $\hat{z}\times$ 立得第 2 列 $(-l_2 s_{12},\ l_2 c_{12})^T$！
  这一几何公式可直接推广至三维任意 $n$ 轴串联臂的位置雅可比（即 MuJoCo `mj_jacSite` 计算 `jacp` 的底层物理法则）：$j_{p, i} = \omega_i(q) \times (p_{\text{ee}}(q) - p_{\text{joint}, i}(q))$。

### 1.2 史诗级防坑：MR 空间雅可比 $J_s(q)$ 与点速度雅可比 $\frac{\partial p}{\partial q}$ 的转换关系
在 Lynch & Park《Modern Robotics》与 `Pinocchio`（`ReferenceFrame.WORLD`）中，空间雅可比 $J_s(q) \in \mathbb{R}^{6\times n}$ 将 $\dot q$ 映射为空间运动旋量（Spatial Twist）$\mathcal{V}_s = (\omega_s, v_s)^T = J_s(q)\dot q$：
$$
J_s(q) = \begin{bmatrix} S_1 & \operatorname{Ad}_{e^{[S_1]q_1}}(S_2) & \cdots \end{bmatrix}
$$
对平面 `2R` 臂，关节 1 当前轴过 $(0,0,0)$，关节 2 当前轴过肘点 $a_2'(q) = (l_1 c_1, l_1 s_1, 0)^T$，由 $v_i' = -\hat{z}\times a_i'$ 直接写出：
$$
J_s(q) = \begin{bmatrix}
0 & 0 \\
0 & 0 \\
1 & 1 \\
0 & l_1\sin q_1 \\
0 & -l_1\cos q_1 \\
0 & 0
\end{bmatrix}
$$
> **核心警告**：千万不要把 $J_s(q)$ 的第 4、5 行 $\begin{bmatrix} 0 & l_1 s_1 \\ 0 & -l_1 c_1 \end{bmatrix}$ 当作末端速度雅可比 $\frac{\partial p}{\partial q}$！
> **原因**：空间旋量中的 $v_s$ 是**假想将末端刚体无限延伸，当前恰好流经世界系原点 $(0,0,0)$ 的那个刚体物质点的线速度**，而不是末端点 $p_{\text{ee}}$ 的线速度！
> 由刚体速度场公式，末端点真实线速度（即 MuJoCo `mj_jacSite` 返回的 `jacp`，或 Pinocchio 的 `LOCAL_WORLD_ALIGNED` 线速度）必须补上绕原点旋转的牵连项：
> $$
> \dot p_{\text{ee}} = v_s + \omega_s \times p_{\text{ee}} = \big(J_{s,v}(q) - [p_{\text{ee}}(q)]\, J_{s,\omega}(q)\big)\dot q
> $$
> 代入核验：第 2 列为 $(l_1 s_1, -l_1 c_1, 0)^T + \hat{z} \times (l_1 c_1 + l_2 c_{12},\ l_1 s_1 + l_2 s_{12},\ 0)^T = (l_1 s_1 - l_1 s_1 - l_2 s_{12},\ -l_1 c_1 + l_1 c_1 + l_2 c_{12},\ 0)^T = (-l_2 s_{12},\ l_2 c_{12},\ 0)^T$，与 $\frac{\partial p}{\partial q}$ 严丝合缝！

### 1.3 中心有限差分（Central Difference）最优步长权衡
用于单元测试校验解析雅可比的二阶中心差分为：
$$
J_{\text{fd}, :, j}(q) = \frac{f(q + \epsilon e_j) - f(q - \epsilon e_j)}{2\epsilon}
$$
对光滑函数 Taylor 展开：$f(q \pm \epsilon e_j) = f(q) \pm \epsilon \frac{\partial f}{\partial q_j} + \frac{\epsilon^2}{2}\frac{\partial^2 f}{\partial q_j^2} \pm \frac{\epsilon^3}{6}\frac{\partial^3 f}{\partial q_j^3} + O(\epsilon^4)$。偶次项相消后：
- **截断误差（Truncation Error）**：$E_{\text{trunc}} \approx \frac{\epsilon^2}{6}\left\|\frac{\partial^3 f}{\partial q_j^3}\right\|$（比前向差分的 $O(\epsilon)$ 高一阶）；
- **浮点相消舍入误差（Round-off Error）**：分子相减损失有效数字，误差上界为 $E_{\text{round}} \approx \frac{\|f\|\,\epsilon_{\text{mach}}}{\epsilon}$（IEEE-754 float64 下 $\epsilon_{\text{mach}} \approx 2.22\times 10^{-16}$）。
对总误差上界 $E(\epsilon) = C_1 \epsilon^2 + C_2 \epsilon_{\text{mach}}/\epsilon$ 关于 $\epsilon$ 求导令为零：$2 C_1 \epsilon - C_2 \epsilon_{\text{mach}}/\epsilon^2 = 0$，得**理论最优步长与极限精度**：
$$
\epsilon^* \sim \epsilon_{\text{mach}}^{1/3} \approx (2.22\times 10^{-16})^{1/3} \approx 6 \times 10^{-6},
\qquad
E_{\min} \sim \epsilon_{\text{mach}}^{2/3} \approx 3.7 \times 10^{-11}
$$
因此工程单测中取 $\epsilon = 10^{-6}$、容差阈值设为 `< 1e-8`（或宽裕的 `< 1e-6`）最稳健；若误取“越小越准”的 $\epsilon = 10^{-14}$，舍入误差将放大至 $10^{-2}$ 导致正确代码测试挂掉！

---

## 2. 奇异性代数与四个基本子空间物理映射

### 2.1 行列式与基座旋转不变性
直接展开 $2\times 2$ 行列式：
$$
\begin{aligned}
\det J(q) &= (-l_1 s_1 - l_2 s_{12})(l_2 c_{12}) - (-l_2 s_{12})(l_1 c_1 + l_2 c_{12}) \\
&= l_1 l_2 (s_{12} c_1 - c_{12} s_1) = l_1 l_2 \sin(q_1 + q_2 - q_1) = l_1 l_2 \sin q_2
\end{aligned}
$$
**为什么 $\det J(q)$ 以及所有奇异值都与肩关节角 $q_1$ 无关？**
因为改变 $q_1$ 只是将整条机械臂绕基座刚体旋转了 $q_1$ 角：$J(q_1, q_2) = R_z(q_1) J(0, q_2)$。正交矩阵 $R_z(q_1) \in SO(2)$ 保长保面积（$\det R_z(q_1) = +1$），只旋转任务空间椭圆的朝向，绝不改变椭圆的半轴长度（奇异值）与行列式！

当且仅当 $\sin q_2 = 0 \iff q_2 \in \{0, \pi\} \pmod{2\pi}$（全伸直或全折叠共线）时，$J(q)$ 降秩发生**运动学奇异（Kinematic Singularity）**。

### 2.2 $J(q)$ 的四个基本子空间物理字典（以全伸直 $q_2 = 0$ 为例）
当 $q_2 = 0$ 时，定义径向单位向量 $\hat{e}_r = (\cos q_1, \sin q_1)^T$ 与切向单位向量 $\hat{e}_t = (-\sin q_1, \cos q_1)^T$，此时：
$$
J(q_1, 0) = \begin{bmatrix} -(l_1 + l_2)\sin q_1 & -l_2\sin q_1 \\ \phantom{-}(l_1 + l_2)\cos q_1 & \phantom{-}l_2\cos q_1 \end{bmatrix}
= \hat{e}_t \begin{bmatrix} l_1 + l_2 & l_2 \end{bmatrix}
$$
秩 $\operatorname{rank} J = 1$，四个正交互补子空间的物理含义一目了然：

| 基本子空间 | 所属空间 | $q_2 = 0$ 时的基向量 | 机器人学物理图景 |
| :--- | :---: | :--- | :--- |
| **列空间 $\operatorname{Im}(J)$** | 任务速度空间 $\mathbb{R}^2$ | $\operatorname{span}\{\hat{e}_t\}$ | **瞬时可达速度方向**：末端只能沿圆周切线运动，径向 $\hat{e}_r$ 速度恒为零（一阶不可达） |
| **零空间 $\ker(J)$** | 关节速度空间 $\mathbb{R}^2$ | $\operatorname{span}\{(-l_2,\ l_1+l_2)^T\}$ | **瞬时自运动（Self-motion）方向**：两关节按该比例反向微动时，末端瞬时线速度一阶为零 |
| **行空间 $\operatorname{Im}(J^T)$** | 关节力矩空间 $\mathbb{R}^2$ | $\operatorname{span}\{(l_1+l_2,\ l_2)^T\}$ | **主动接触力耦合力矩方向**：切向末端外力在两关节上始终按杠杆比 $(l_1+l_2):l_2$ 分配力矩 |
| **左零空间 $\ker(J^T) = \operatorname{Im}(J)^\perp$** | 任务力空间 $\mathbb{R}^2$ | $\operatorname{span}\{\hat{e}_r\}$ | **骨骼结构死点承力方向**：外力沿径向 $\hat{e}_r$ 拉压时 $\tau = J^T F = 0$，载荷 100% 由连杆刚体与轴承硬吃，电机零出力！ |

---

## 3. 虚功原理（Principle of Virtual Work）与静力对偶 $\tau = J(q)^T F$

### 3.1 严格变分推导与正负号契约
考虑处于准静态平衡（$\dot q = 0,\ \ddot q = 0$）、忽略关节摩擦与重力的理想无源机构（重力在控制器中单独由势能梯度 $\tau_g(q) = \frac{\partial V}{\partial q}$ 补偿）：
- **约定一（主动任务出力语义，对齐 `MS07` OSC 控制律）**：设关节执行器输出广义力矩 $\tau \in \mathbb{R}^n$，机械臂末端**向外部环境施加**广义操作力 $F \in \mathbb{R}^m$（根据牛顿第三定律，环境对机械臂末端的反作用力为 $-F$）。对任意相容虚位移 $\delta q$ 与 $\delta x = J(q)\delta q$，系统净虚功为零：
  $$
  \delta W = \tau^T \delta q - F^T \delta x = \left(\tau^T - F^T J(q)\right)\delta q = 0, \quad \forall\,\delta q \in \mathbb{R}^n
  $$
  由变分基本引理（$\delta q$ 各分量独立任意），括号项恒为零，转置即得静力学核心对偶定律：
  $$
  \tau = J(q)^T F
  $$
- **约定二（外部扰动力静平衡语义）**：若已知**外部环境向机械臂末端施加**外力 $F_{\text{ext}}$，则外力做虚功为 $+F_{\text{ext}}^T \delta x$。为维持静力平衡，$\delta W = \tau_{\text{hold}}^T \delta q + F_{\text{ext}}^T \delta x = 0 \implies \mathbf{\tau_{\text{hold}} = -J(q)^T F_{\text{ext}}}$（即电机必须输出与外力诱发力矩 $\tau_{\text{ext}} = J^T F_{\text{ext}}$ 大小相等、方向相反的抗衡力矩）。
> **自检口诀**：当 `2R` 臂在 $q=(0,0)$ 水平伸直，希望末端**向上（$+y$）顶起**物体（$F = [0, +F_y]^T,\ F_y > 0$）时，$\tau = J(0,0)^T F = [(l_1+l_2)F_y,\ l_2 F_y]^T > 0$（逆时针正力矩向上抬臂），符号 100% 物理自洽！

---

## 4. SVD 谱分解、「速度椭圆 ↔ 力椭圆」对偶与各向同性设计

### 4.1 奇异值分解下的双椭圆精确方程
对 $J(q) \in \mathbb{R}^{m\times n}$（此处以非奇异 $2\times 2$ 为主，可无缝推广至行满秩冗余臂）做奇异值分解：
$$
J = U \Sigma V^T = \sum_{i=1}^{2} \sigma_i u_i v_i^T, \qquad \sigma_1 \ge \sigma_2 > 0
$$
其中 $U = [u_1, u_2] \in O(2)$ 为任务空间标准正交主轴基，$V = [v_1, v_2] \in O(2)$ 为关节空间标准正交主轴基。

1. **速度可操作度椭圆（Velocity Manipulability Ellipsoid）**：
   约束关节速度范数在单位圆内 $\|\dot q\|_2^2 = \dot q^T \dot q \le 1$。因 $V$ 正交，$\|V^T \dot q\|_2^2 \le 1$；代入 $\dot x = U\Sigma V^T \dot q \iff V^T \dot q = \Sigma^{-1} U^T \dot x$：
   $$
   \dot x^T U \Sigma^{-2} U^T \dot x = \dot x^T (J J^T)^{-1} \dot x \le 1
   \iff
   \left(\frac{u_1^T \dot x}{\sigma_1}\right)^2 + \left(\frac{u_2^T \dot x}{\sigma_2}\right)^2 \le 1
   $$
   - **主轴方向**：$u_1, u_2$（即 $J J^T$ 的特征向量）；
   - **半轴长度**：沿 $u_1$ 为 **$\sigma_1$**（长轴，最敏捷运动方向），沿 $u_2$ 为 **$\sigma_2$**（短轴，最迟钝运动方向）。

2. **静力可操作度椭圆（Force Ellipsoid）**：
   约束关节电机力矩范数在单位圆内 $\|\tau\|_2^2 = \tau^T \tau \le 1$。代入 $\tau = J^T F = V \Sigma U^T F$，利用 $V^T V = I$：
   $$
   F^T U \Sigma^2 U^T F = F^T (J J^T) F \le 1
   \iff
   \left(\frac{u_1^T F}{1/\sigma_1}\right)^2 + \left(\frac{u_2^T F}{1/\sigma_2}\right)^2 \le 1
   $$
   - **主轴方向**：同样是 $u_1, u_2$（与速度椭圆**严格共主轴**！）；
   - **半轴长度**：沿 $u_1$ 为 **$1/\sigma_1$**（**短轴**，最费力/最难出力方向！），沿 $u_2$ 为 **$1/\sigma_2$**（**长轴**，最省力/机械放大倍数最大方向！）。

> **机械传动比本质**：每一个奇异通道 $(v_i \mapsto u_i)$ 就像一组虚拟独立齿轮——奇异值 $\sigma_i$ 就是该方向的“速度放大比（力臂长度）”，而 $1/\sigma_i$ 就是“力放大比（机械利益 Mechanical Advantage）”。力臂越长，挥动越快但顶重物越费劲；当趋近奇异 $\sigma_2 \to 0$ 时，速度椭圆压扁成线段，力椭圆沿 $u_2$ 拉伸为两条无穷远平行线（退化带），对应曲柄滑块过死点时的无穷大顶推力！

### 4.2 条件数 $\kappa(J)$ 与各向同性构型设计（Isotropic Configuration）
定义雅可比 2-范数条件数为：
$$
\kappa(J) = \|J\|_2 \|J^{-1}\|_2 = \frac{\sigma_1}{\sigma_2} \in [1, \infty]
$$
- $\kappa(J)$ 衡量速度/力传递的**方向均匀性**与数值逆解的良态程度。当 $\kappa(J) = 1 \iff \sigma_1 = \sigma_2 = \sigma > 0$ 时，速度椭圆与力椭圆同时变成**正圆**，机械臂在所有平面方向上拥有完全一致的速度灵敏度与出力能力，称为**各向同性构型（Isotropic Configuration）**。
- **平面 `2R` 严格各向同性定理**：
  $\sigma_1 = \sigma_2 = \sigma \iff J^T J = \sigma^2 I_2$。先算出一般平面 `2R` 的关节空间黎曼度量矩阵 $G(q) = J(q)^T J(q)$（利用 $s_1 s_{12} + c_1 c_{12} = \cos q_2$ 一步化简，完全不含 $q_1$！）：
  $$
  J(q)^T J(q) = \begin{bmatrix} l_1^2 + l_2^2 + 2 l_1 l_2 \cos q_2 & l_2^2 + l_1 l_2 \cos q_2 \\ l_2^2 + l_1 l_2 \cos q_2 & l_2^2 \end{bmatrix}
  $$
  令其等于 $\sigma^2 I_2$，得到两个代数方程：
  1. 非对角元归零（两列正交）：$l_2^2 + l_1 l_2 \cos q_2 = 0 \implies \cos q_2 = -\frac{l_2}{l_1}$；
  2. 对角元相等（两列等模长）：$l_1^2 + l_2^2 + 2 l_1 l_2 \cos q_2 = l_2^2 \implies l_1^2 + 2 l_1 l_2\left(-\frac{l_2}{l_1}\right) = 0 \implies l_1^2 = 2 l_2^2$。
  解得唯一几何设计黄金律：
  $$
  \frac{l_1}{l_2} = \sqrt{2} \approx 1.4142, \qquad q_2 = \pm\frac{3\pi}{4}\ (\pm 135^\circ), \qquad \sigma_1 = \sigma_2 = l_2 = \frac{l_1}{\sqrt{2}}
  $$
  **物理直觉**：为什么不能是 $l_1 = l_2,\ q_2 = \pi/2$？因为关节 1 驱动的是**整条折臂的末端**（到原点距离为 $\sqrt{l_1^2 + l_2^2 + 2l_1 l_2 c_2}$），而关节 2 只驱动**小臂 $l_2$**！为了让两列雅可比不仅相互垂直（肘角必须钝角回折使末端到原点连线垂直于小臂，构成以 $l_1$ 为斜边、$l_2$ 与末端径向距为两直角边的等腰直角三角形！），还要模长相等（末端到原点距离等于 $l_2$），斜边大臂 $l_1$ 就必须等于 $\sqrt{l_2^2 + l_2^2} = \sqrt{2} l_2$！

---

## 5. Yoshikawa 可操作度 $w(q)$ 与编码器噪声/量化传播

### 5.1 Yoshikawa 可操作度及其三大工程盲区
Yoshikawa (1985) 定义无奇异可操作度指标为：
$$
w(q) = \sqrt{\det\big(J(q) J(q)^T\big)} = \prod_{i=1}^{m} \sigma_i(q)
$$
- 对平面 `2R` 方阵，$w(q) = |\det J(q)| = l_1 l_2 |\sin q_2|$，正比于单位速度椭圆的面积 $\pi \sigma_1 \sigma_2 = \pi w(q)$，在正交态 $q_2 = \pm\pi/2$ 处达到全局最大值 $w_{\max} = l_1 l_2$。
- **三大工程局限（面试与论文设计高频考点）**：
  1. **面积掩盖长短轴畸变（不等价于低条件数）**：$\sigma_1 = 100,\ \sigma_2 = 0.01$ 时乘积 $w = 1$ 看似健康，实则 $\kappa = 10^4$ 某方向已濒临瘫痪；即便在 $w(q)$ 取最大值的等长臂 $q_2 = \pi/2$ 处，$\kappa = \phi^2 \approx 2.618 > 1$ 也并非各向同性。
  2. **$\ell_2$ 欧氏球假设失配电机独立盒式转矩约束**：真实双电机受各自驱动器峰值电流限制 $|\tau_1| \le \tau_{1,\max},\ |\tau_2| \le \tau_{2,\max}$（超立方体 $\|\tau\|_\infty \le \tau_{\max}$），真实可行末端力集合是由 $(J^T)^{-1}$ 映射出的**中心对称平行多边形（Force Polytope / Zonotope）**，2-范数力椭圆只是其光滑近似。
  3. **三维 $SE(3)$ 空间 6D 雅可比量纲不自洽**：当 $J \in \mathbb{R}^{6\times n}$ 同时包含线速度（$\text{m/s}$）与角速度（$\text{rad/s}$）时，把长度单位从 $\text{m}$ 换成 $\text{mm}$ 会让前 3 行乘以 $1000$，导致 $w(q)$ 数值与最优位形随人为单位选择而剧烈漂移（必须引入特征长度 $L_{\text{char}}$ 归一化或拆分为平移/旋转双指标）。

### 5.2 编码器量化误差与随机噪声传播规律
设双关节配有 $B\text{-bit}$ 绝对值磁编码器（如达妙 `DM-J4310` 内置双 `14-bit` 编码器，$2^{14} = 16384$），单步分辨率（LSB）与均匀舍入噪声方差为：
$$
\Delta q = \frac{2\pi}{2^B}\ \text{rad}, \qquad |\delta q_i| \le \frac{\Delta q}{2}, \qquad \sigma_q^2 = \operatorname{Var}(\delta q_i) = \frac{(\Delta q)^2}{12}
$$
在一阶线性化 $\delta x \approx J(q)\delta q$ 下：
1. **统计误差协方差椭圆**：若两关节量化误差独立同分布 $\Sigma_q = \sigma_q^2 I_2$，则末端笛卡尔位置协方差矩阵为：
   $$
   \Sigma_x(q) = \mathbb{E}[\delta x\,\delta x^T] = J(q) \Sigma_q J(q)^T = \sigma_q^2 J(q) J(q)^T = \sigma_q^2 U \Sigma^2 U^T
   $$
   **惊人结论**：末端位置随机误差椭圆的主轴标准差为 $\sigma_{x, i} = \sigma_q \sigma_i(q)$——**编码器正向误差椭圆与速度椭圆完全同形同向！**
2. **确定性最坏误差上界（区分 $\ell_2$ 谱范数界与 $\ell_\infty$ 盒式角点界）**：
   - 若限定关节扰动欧氏范数 $\|\delta q\|_2 \le \epsilon_q$，则紧上界由最大奇异值决定：$\max \|\delta x\|_2 = \|J(q)\|_2 \epsilon_q = \sigma_1(q) \epsilon_q$；
   - 若限定各关节独立半 LSB 盒约束 $|\delta q_i| \le \Delta q / 2$（即 $\|\delta q\|_\infty \le \Delta q / 2$），凸范数在方形四个角点 $s \in \{\pm 1\}^2$ 处取最大值：$\max_{\|\delta q\|_\infty \le \Delta q/2} \|J(q)\delta q\|_2 = \frac{\Delta q}{2} \max\big(\|j_1 + j_2\|_2,\ \|j_1 - j_2\|_2\big)$。
3. **破除“近奇异正向误差爆炸”迷思**：
   当手臂从 $q_A = (0, \pi/2)$ 伸直趋向奇异位形 $q_B = (0, 0.05)$ 时：
   - **正向位置误差 $\delta x = J\delta q$ 绝不会发散**！因为 $\|J\|_2 = \sigma_1$ 有严格几何上界 $\sqrt{(l_1+l_2)^2 + l_2^2}$（等长臂下从 $\phi l \approx 1.618 l$ 温和增至 $\sqrt{5} l \approx 2.236 l$，仅增大约 $1.38$ 倍），同时径向误差 $\sigma_2 \sigma_q \to 0$ 反而趋于一阶归零！
   - **真正爆炸的是逆向映射 $\delta q = J(q)^{-1} \delta x$ 与椭圆扁率 $\kappa(J) = \sigma_1/\sigma_2$**：若控制环用视觉/外部末端测量值做逆运动学修正，径向微小的传感器噪声 $\delta x_r$ 会乘上 $1/\sigma_2 \propto \frac{1}{\sin q_2}$ 被放大成数十倍乃至无穷大的关节角速度跳变！

---

## 6. 工程防坑速查表（Engineering Pitfalls）

| 编号 | 高频坑点 | 外在报错或物理异常现象 | 数学/底层根因 | 标准工程解法 |
| :---: | :--- | :--- | :--- | :--- |
| **P1** | 把 MR 的 $J_s(q)$ 线速度行直接当 $\partial p/\partial q$ | 关节 1 列算出全零 `(0, 0)`，与有限差分对账彻底失败 | $v_s$ 是过空间系原点的刚体点速度，少了牵连项 $\omega_s \times p_{\text{ee}}$ | 用 $J_p = J_{s,v} - [p_{\text{ee}}]J_{s,\omega}$ 转换，或直接调 `mj_jacSite` |
| **P2** | 调 `mj_jacSite` 前未刷 `mj_kinematics` | 改了 `data.qpos` 但读出的 `jacp` 纹丝不动 | `mj_jacSite` 依赖 `data.xpos` / `data.xmat` 等正向派生缓存 | 改 `qpos` 后先调 `mujoco.mj_kinematics(model, data)`（或 `mj_forward`） |
| **P3** | 有限差分取极小步长 $\epsilon = 10^{-14}$ | 解析雅可比完全正确，但单测报 `1e-2` 级巨大误差 | 浮点减法灾难性有效数字抵消 $O(\epsilon_{\text{mach}}/\epsilon)$ 压倒截断误差 | float64 中心差分固定选 $\epsilon \in [10^{-7}, 10^{-6}]$ |
| **P4** | 力椭圆绘制把半轴画成 $\sigma_i$ 或方向不转置 | 伸直奇异时画出力椭圆坍缩为零，与物理硬顶直觉完全相反 | 混淆了 $\dot x = J\dot q$（协变，$\sigma_i$）与 $\tau = J^T F$（逆变，$1/\sigma_i$） | 牢记速度椭圆半轴 $\sigma_i$、力椭圆同主轴 $u_i$ 但半轴取倒数 $1/\sigma_i$ |
| **P5** | 静力平衡漏判外力与主动出力正负号 | 外力传感器反馈接入柔顺环后变成正反馈顺着外力疯跑 | 混淆了电机主动施力 $\tau = +J^T F_{\text{cmd}}$ 与抵抗外力 $\tau_{\text{hold}} = -J^T F_{\text{ext}}$ | 上机前必用水平伸直臂 $+y$ 抬升算例口算校验力矩正负号 |
| **P6** | 用 $\hat F = (J^T)^{-1}\tau$ 在全伸直附近做无传感器测力 | 手臂刚伸直，估计出的径向接触力瞬间飙到几千牛顿乱跳 | 径向落入 $\ker(J^T)$，$\sigma_2 \to 0$ 导致电流采样底噪被 $1/\sigma_2$ 无限放大 | 无传感器外力观测必须采用阻尼伪逆 $(J J^T + \lambda_f^2 I)^{-1} J \Delta\tau$ 并监控 $\sigma_{\min}$ |
