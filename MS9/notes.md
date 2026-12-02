# Milestone 9 核心讲义与公式速查：操作空间动力学、动力学一致零空间与三维 6D 姿态阻抗

> 配套导读见 [README.md](README.md)；闭卷自测题见 [exam.md](exam.md)，手算解答见 [sol.md](sol.md)。
> **记号铁律**：全篇沿用《Modern Robotics》（MR）旋量顺序——六维运动旋量 $\mathcal{V} = [\omega;\ v] \in \mathbb{R}^6$（角速度在前，线速度在后），六维力旋量 $\mathcal{F} = [m;\ f] \in \mathbb{R}^6$（力矩在前，线力在后）；三维向量反对称算子记作 $[a] \in \mathfrak{so}(3)$ 满足 $[a]b = a \times b$，其逆算子记作 $\operatorname{vee}(\cdot): \mathfrak{so}(3) \to \mathbb{R}^3$。

---

## 1. 多刚体动力学方程与黎曼度量结构

对于具有 $n$ 个旋转关节的串联开链机械臂（如 $n=7$ 的 `OpenArm`），配置空间坐标 $q \in \mathbb{R}^n$ 下的二阶拉格朗日动力学方程为：

$$
M(q)\ddot q + c(q, \dot q) + g(q) = \tau + J(q)^T \mathcal{F}_{\text{ext}}
$$

其中各项的物理含义与结构不变量如下：

1. **关节空间质量/惯量矩阵 $M(q) \in \mathbb{R}^{n \times n}$**：
   - 系统总动能为二次型 $\mathcal{K}(q, \dot q) = \frac{1}{2}\dot q^T M(q)\dot q$。由各连杆空间惯量矩阵 $\mathcal{G}_i \succ 0$ 及各自体雅可比 $J_{b,i}(q)$ 叠加而成，并包含关节电机转子的**反射惯量对角项**：
     $$
     M(q) = \sum_{i=1}^n J_{b,i}(q)^T \mathcal{G}_i J_{b,i}(q) + \operatorname{diag}\!\big(N_1^2 I_{m,1},\ \dots,\ N_n^2 I_{m,n}\big)
     $$
   - **核心代数性质**：对任意位形 $q$，严格满足对称正定性 **$M(q) = M(q)^T \succ 0$**，且存在一致正上下界 $\underline{\mu} I \preceq M(q) \preceq \overline{\mu} I$（因此 $M(q)^{-1}$ 处处存在且对称正定）。
   - **机电物理直觉（衔接 `MS04`）**：在 `OpenArm` 采用的准直驱（QDD，$N \approx 10$）方案中，$N_i^2 I_{m,i}$ 与连杆惯量同量级，$M(q)$ 既不会因末端小连杆过轻而严重病态，又保留了随位形变化的真实多体耦合与高反向可驱性（Backdrivability）。

2. **科氏力与离心力项 $c(q, \dot q) \in \mathbb{R}^n$ 与无源性（Passivity）**：
   - 由第一类 Christoffel 符号 $\Gamma_{ijk}(q) = \frac{1}{2}\left(\frac{\partial M_{ij}}{\partial q_k} + \frac{\partial M_{ik}}{\partial q_j} - \frac{\partial M_{jk}}{\partial q_i}\right)$ 构造科氏矩阵 $C_{ij}(q, \dot q) = \sum_{k=1}^n \Gamma_{ijk}(q)\dot q_k$，使得 $c(q, \dot q) = C(q, \dot q)\dot q$。
   - **斜对称恒等式**：矩阵 $\dot M(q) - 2C(q, \dot q)$ 反对称，故对任意向量 $z \in \mathbb{R}^n$ 有 $z^T(\dot M - 2C)z = 0$。对其取 $z = \dot q$ 即得自由机械系统的功率守恒 $\frac{d}{dt}\left(\frac{1}{2}\dot q^T M \dot q\right) = \dot q^T (\tau - g(q) + J^T \mathcal{F}_{\text{ext}})$——科氏/离心内力永远不做净机械功！

3. **重力矩 $g(q) = \frac{\partial V(q)}{\partial q} \in \mathbb{R}^n$ 与外力旋量 $\mathcal{F}_{\text{ext}} \in \mathbb{R}^6$**：
   - **正负号铁律**：本式右端 $+J(q)^T \mathcal{F}_{\text{ext}}$ 中的 $\mathcal{F}_{\text{ext}}$ 定义为**外部环境施加在机械臂末端上的外力旋量**（与 `MuJoCo` 的 `xfrc_applied` 极性一致）。若记机械臂主动向环境输出的接触力旋量为 $\mathcal{F}_{\text{ee}} = -\mathcal{F}_{\text{ext}}$，则方程写为 $M\ddot q + c + g + J^T \mathcal{F}_{\text{ee}} = \tau$。

4. **数值计算复杂度分工**：
   - **逆动力学偏置项 $h(q, \dot q) \triangleq c(q, \dot q) + g(q)$**：令 $\ddot q = 0$ 调用一次 **RNEA** 即可在 $O(n)$ 时间内精确算出，绝不显式构造三维张量 $\Gamma_{ijk}$。
   - **质量矩阵 $M(q)$**：调用一次 **CRBA** 在 $O(n^2)$ 时间内算出；对于 $n=7$，在 Apple M4 单核上 `Pinocchio` 计算一次 CRBA + RNEA 仅耗时约 `2–4 μs`，跑 `1 kHz`（`1000 μs` 预算）绰绰有余。

---

## 2. 操作空间动力学与有效惯量矩阵 $\Lambda(q)$（Khatib 1987）

设任务空间速度（例如 6D 末端旋量 $\mathcal{V} \in \mathbb{R}^m$，$m \le n$）与关节速度满足微分映射：

$$
v = J(q)\dot q, \qquad J(q) \in \mathbb{R}^{m \times n}
$$

对时间求导得加速度运动学关系：

$$
\ddot x \triangleq \dot v = J(q)\ddot q + \dot J(q, \dot q)\dot q
$$

由无外力多刚体方程解出 $\ddot q = M(q)^{-1}\big(\tau - c(q,\dot q) - g(q)\big)$ 并代入上式：

$$
\ddot x = J M^{-1}\tau - J M^{-1}(c + g) + \dot J \dot q
$$

假设纯任务空间控制力旋量 $\mathcal{F}_{\text{task}} \in \mathbb{R}^m$ 通过虚功映射 $\tau = J^T \mathcal{F}_{\text{task}}$ 驱动机械臂，则上式变为：

$$
\big(J(q) M(q)^{-1} J(q)^T\big) \mathcal{F}_{\text{task}} = \ddot x + J M^{-1} c - \dot J \dot q + J M^{-1} g
$$

### 2.1 $\Lambda(q)$ 的存在性、正定性与物理几何意义

当机械臂处于非奇异位形（$\operatorname{rank}(J(q)) = m$）时，由于 $M(q)^{-1} \succ 0$ 且 $J(q)^T$ 列满秩，对任意非零 $z \in \mathbb{R}^m$，令 $w = J^T z \neq 0$，必有 $z^T (J M^{-1} J^T) z = w^T M^{-1} w > 0$。因此 $J M^{-1} J^T$ 对称正定且可逆，定义其逆矩阵为**操作空间惯量矩阵（Operational Space Inertia Matrix）**：

$$
\Lambda(q) \triangleq \Big(J(q) M(q)^{-1} J(q)^T\Big)^{-1} \in \mathbb{R}^{m \times m}, \qquad \Lambda(q) = \Lambda(q)^T \succ 0
$$

将前式左乘 $\Lambda(q)$，即得与牛顿第二定律同构的**操作空间动力学方程**：

$$
\Lambda(q)\ddot x + \underbrace{\Lambda(q)\big(J M^{-1} c(q,\dot q) - \dot J(q,\dot q)\dot q\big)}_{\mu(q, \dot q)\text{：任务空间科氏/离心旋量}} + \underbrace{\Lambda(q) J M^{-1} g(q)}_{p_g(q)\text{：任务空间等效重力旋量}} = \bar J(q)^T \tau
$$

> [!IMPORTANT]
> **物理触感解读（Beltanov/Khatib 惯量椭球）**：在静止无驱动瞬态下，末端受到环境冲量 $\delta \mathcal{P}_{\text{ext}}$ 撞击时，产生的瞬时末端速度跳变为 $\delta v = J M^{-1} J^T \delta \mathcal{P}_{\text{ext}} = \Lambda(q)^{-1} \delta \mathcal{P}_{\text{ext}}$。因此，$\Lambda(q)$ 就是外部世界在末端真实感知到的六维等效惯量张量！沿单位方向 $\hat u \in \mathbb{R}^3$ 的表观平动有效质量为：
> $$m_{\text{eff}}(\hat u) = \frac{1}{\hat u^T \big(J_v M^{-1} J_v^T\big) \hat u}$$
> 当手臂完全伸直、沿连杆径向 $\hat u_r$ 满足 $J_v^T \hat u_r = 0$ 时，分母归零，$m_{\text{eff}}(\hat u_r) \to +\infty$——因为刚体连杆无法轴向压缩，径向撞击直接把冲量传给大地底座！

### 2.2 近奇异阻尼正则化 $\Lambda_\lambda(q)$

在数值代码中，当最小奇异值 $\sigma_{\min}(J) \to 0$ 时，$J M^{-1} J^T$ 存在趋零特征值，直接求逆会导致 $\Lambda(q)$ 数值爆炸。工程实现统一加入各向同性（或按奇异度自适应开启的）阻尼项 $\lambda^2 I_m$：

$$
\Lambda_\lambda(q) \triangleq \Big(J(q) M(q)^{-1} J(q)^T + \lambda^2 I_m\Big)^{-1}
$$

对应的阻尼版动力学广义逆为 $\bar J_\lambda(q) = M(q)^{-1} J(q)^T \Lambda_\lambda(q)$。在远离奇异区（$\sigma_{\min} \gg \lambda$）可取 $\lambda = 0$ 或分段平滑激活（如仅当可操作度指标进入阈值区间时平滑升起 $\lambda$），以免在正常工区损失动力学解耦精度。

---

## 3. 动力学一致广义逆 $\bar J(q)$ 与零空间力矩无扰动定理

对于冗余机械臂（如 $n=7 > m=6$ 的 `OpenArm`），定义 Khatib **动力学一致广义逆（Dynamically Consistent Generalized Inverse）**：

$$
\bar J(q) \triangleq M(q)^{-1} J(q)^T \Lambda(q) = M(q)^{-1} J(q)^T \big(J(q) M(q)^{-1} J(q)^T\big)^{-1} \in \mathbb{R}^{n \times m}
$$

下面严格证明 $\bar J(q)$ 的三大黄金定理（考试必考）：

### 定理 3.1：右逆性质与最小动能最优性

1. **精确右逆**：当 $\operatorname{rank}(J) = m$ 时，直接相乘立得：
   $$
   J(q)\bar J(q) = \big(J(q) M(q)^{-1} J(q)^T\big) \big(J(q) M(q)^{-1} J(q)^T\big)^{-1} = I_m
   $$
2. **最小瞬时动能解**：考虑带等式约束的严格凸二次规划（QP）：
   $$
   \min_{\dot q \in \mathbb{R}^n} \frac{1}{2}\dot q^T M(q)\dot q \qquad \text{s.t.} \qquad J(q)\dot q = v
   $$
   构造拉格朗日函数 $\mathcal{L}(\dot q, \nu) = \frac{1}{2}\dot q^T M \dot q + \nu^T(v - J\dot q)$。因 $M \succ 0$ 且线性等式行满秩，KKT 条件既是必要条件也是唯一全局最优充要条件：
   - 一阶平稳性：$\nabla_{\dot q}\mathcal{L} = M\dot q - J^T \nu = 0 \implies \dot q^* = M^{-1} J^T \nu$；
   - 原始可行性：$J\dot q^* = (J M^{-1} J^T)\nu = v \implies \nu^* = \Lambda(q) v$。
   代回即得唯一全局最优解 $\dot q^* = M^{-1} J^T \Lambda v = \bar J(q) v$，且对应的最小动能恰为 $\mathcal{K}^* = \frac{1}{2} v^T \Lambda(q) v$！

### 定理 3.2：力矩零空间投影零加速度泄漏定理（vs 运动学伪逆泄漏）

在力矩控制层，我们将总控制力矩分解为主任务力矩与次级零空间力矩：

$$
\tau = J(q)^T \mathcal{F}_{\text{task}} + N_\tau(q)\,\tau_0, \qquad N_\tau(q) \triangleq I_n - J(q)^T \bar J(q)^T
$$

**证明 $N_\tau(q)\tau_0$ 产生严格为零的瞬时任务空间加速度**：
在任意位形与速度下，$\tau_{\text{null}} = N_\tau(q)\tau_0$ 叠加进动力学方程后产生的附加关节加速度为 $\Delta\ddot q = M^{-1}\tau_{\text{null}}$，映射到任务空间的附加瞬时加速度为：

$$
\ddot x_{\text{null}} = J(q) M(q)^{-1} \big(I_n - J(q)^T \bar J(q)^T\big)\tau_0
= \Big(J M^{-1} - \underbrace{(J M^{-1} J^T)}_{\Lambda^{-1}} \underbrace{\Lambda J M^{-1}}_{\bar J^T}\Big)\tau_0
= \big(J M^{-1} - J M^{-1}\big)\tau_0 \equiv 0 \quad (\forall \tau_0 \in \mathbb{R}^n)
$$

同时容易验证幂等性：$N_\tau^2 = (I - J^T\bar J^T)(I - J^T\bar J^T) = I - 2J^T\bar J^T + J^T(\bar J^T J^T)\bar J^T = I - J^T\bar J^T = N_\tau$（因为 $\bar J^T J^T = (J\bar J)^T = I_m$）。

> [!WARNING]
> **两大高频致命陷阱（写代码前必看）**：
> 1. **误用运动学伪逆 $J^\dagger = J^T(JJ^T)^{-1}$ 投力矩**：若错写 $\tau_{\text{kin}} = (I - J^T J^{\dagger T})\tau_0 = (I - J^\dagger J)\tau_0$，则附加任务加速度为：
>    $$\ddot x_{\text{leak}} = J M^{-1} (I - J^\dagger J)\tau_0$$
>    除非 $M(q) = c I_n$（所有关节惯量完全相等且零耦合——现实机械臂绝不可能！），否则 $M^{-1}$ 会改变向量方向，使其离开 $\ker(J)$，导致 $\ddot x_{\text{leak}} \neq 0$！结果是零空间避障力矩每次发力都会猛踹末端位姿。
> 2. **混淆速度零空间算子与力矩零空间算子的转置顺序**：
>    - **速度级投影**作用在 $\dot q_0$ 上：$N_v = I - \bar J J$（满足 $J N_v = J - (J\bar J)J = 0$）；
>    - **力矩级投影**作用在 $\tau_0$ 上：$N_\tau = N_v^T = I - J^T \bar J^T$（注意由于 $M \neq I$，$\bar J J$ **不是对称矩阵**，故 $I - \bar J J \neq I - J^T \bar J^T$！把 $I - \bar J J$ 直接乘在 $\tau_0$ 上连量纲与行空间都全错！）。

---

## 4. 三维 6D `SE(3)` 位姿柔顺阻抗控制律与坐标架铁律

设世界/基座固定系为 $\{s\}$，末端工具固连系为 $\{b\}$，当前正运动学位姿为 $T_{sb}(q) = (R(q), p(q)) \in SE(3)$，期望光滑位姿参考为 $T_{sd}(t) = (R_d(t), p_d(t))$。

### 4.1 三种雅可比参考系的精确转换关系

这是连接 `MS08`、`Pinocchio` 与 `MuJoCo` 的枢纽，务必分清三个参考系：

| 参考系名称 | 原点位置 | 坐标轴朝向 | 对应速度旋量 $\mathcal{V} = [\omega; v]$ | 与 $J_b(q)$ 的换算公式 | 工程库对应接口 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **体坐标系 $\{b\}$** | 末端 $p(q)$ | 随工具旋转 $R(q)$ | $\mathcal{V}_b = [\omega_b;\ R^T\dot p]$ | $J_b(q)$ | `MR BodyJacobian` / `pin.LOCAL` |
| **世界对齐末端系 $\{a\}$** | **末端 $p(q)$** | **平行世界系 $\{s\}$** | $\mathcal{V}_a = [\omega_w;\ \dot p]$ | $J_a(q) = \begin{bmatrix} R & 0 \\ 0 & R \end{bmatrix} J_b(q)$ | `pin.LOCAL_WORLD_ALIGNED` / `MuJoCo mj_jac(site_xpos)` |
| **基座空间系 $\{s\}$** | 基座原点 $0$ | 世界系 $\{s\}$ | $\mathcal{V}_s = [\omega_w;\ \dot p + [p]\omega_w]$ | $J_s(q) = \begin{bmatrix} I & 0 \\ [p] & I \end{bmatrix} J_a(q) = \operatorname{Ad}_{T_{sb}} J_b(q)$ | `MR SpaceJacobian` / `pin.WORLD` |

### 4.2 6D 几何阻抗控制律（`LOCAL_WORLD_ALIGNED` 形式 vs Body 形式）

在 `{a}` 系（原点在末端 $p$、轴平行于世界系 $\{s\}$）下编写笛卡尔阻抗最为直观，因为人类给定的空间刚度（如“桌面法向 $+Z_s$ 硬、水平 $XY$ 软”）直接定义在世界方向上：

1. **平移弹簧阻尼力（作用在末端点 $p$，沿世界轴表达）**：
   $$
   f_{\text{cmd}} = K_p (p_d - p) + D_p (\dot p_d - \dot p), \qquad K_p, D_p \in \mathbb{R}^{3 \times 3} \succ 0
   $$

2. **基于李代数对数映射的旋转弹簧阻尼力矩（绕末端点 $p$，沿世界轴表达）**：
   在体坐标系 $\{b\}$ 中，从当前姿态 $R$ 转到目标姿态 $R_d$ 的相对旋转矩阵为 $R_{bd} = R^T R_d \in SO(3)$，其指数坐标（轴角误差向量，体坐标系分量）为：
   $$
   e_{R,b} \triangleq \operatorname{vee}\!\big(\log(R^T R_d)\big) = \hat\omega_b \theta \in \mathbb{R}^3, \qquad \theta \in [0, \pi]
   $$
   将其左乘当前旋转矩阵 $R$ 变换至世界坐标轴向：
   $$
   e_{R,w} \triangleq R \operatorname{vee}\!\big(\log(R^T R_d)\big) = \operatorname{vee}\!\big(R \log(R^T R_d) R^T\big) = \operatorname{vee}\!\big(\log(R_d R^T)\big) \in \mathbb{R}^3
   $$
   *(证明：对矩阵指数幂级数逐项共轭 $R \exp([\xi]) R^T = \exp(R[\xi]R^T) = \exp([R\xi])$，取逆映射即得 $R\operatorname{vee}(\log(R^T R_d)) = \operatorname{vee}(\log(R_d R^T))$。)*
   由此写出绕末端原点的三维恢复力矩：
   $$
   m_{\text{cmd}} = K_o \, R \operatorname{vee}\!\big(\log(R^T R_d)\big) + D_o (\omega_d - \omega_w), \qquad \omega_w = J_{\omega}(q)\dot q
   $$

3. **完整 7 轴控制律合成**：
   将 $\mathcal{F}_a = \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}$ 通过 $J_a(q)^T$ 映射回关节力矩，并叠加非线性偏置前馈与动力学一致零空间姿态阻尼项：
   $$
   \tau = J_a(q)^T \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix} + \hat c(q, \dot q) + \hat g(q) + \Big(I_n - J_a(q)^T \bar J_a(q)^T\Big) \Big(-K_{\text{null}}(q - q_{\text{home}}) - D_{\text{null}}\dot q\Big)
   $$
   *(注：若期望刚度定义在工具自身坐标系 $\{b\}$ 中，如“沿钻头轴向 $Z_b$ 软、侧向硬”，只需令 $K_p = R K_{p,b} R^T, K_o = R K_{o,b} R^T$，或等价地直接写体坐标形式 $\tau = J_b^T \begin{bmatrix} K_{o,b} \operatorname{vee}(\log(R^T R_d)) + D_{o,b}(\omega_{b,d} - \omega_b) \\ R^T K_p(p_d - p) + R^T D_p(\dot p_d - \dot p) \end{bmatrix} + \dots$，利用 $J_a = \operatorname{diag}(R,R)J_b$ 易证两者逐比特恒等！)*

> [!CAUTION]
> **严禁将 $\mathcal{F}_a = [m_{\text{cmd}}; f_{\text{cmd}}]$ 直接喂给空间雅可比转置 $J_s(q)^T$！**
> 因为 $J_s = \begin{bmatrix} I & 0 \\ [p] & I \end{bmatrix} J_a$，转置后 $J_s^T \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix} = J_a^T \begin{bmatrix} I & -[p] \\ 0 & I \end{bmatrix} \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix} = J_a^T \begin{bmatrix} m_{\text{cmd}} - p \times f_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}$！这意味着只要末端偏离基座原点（$p \neq 0$），平移弹簧力 $f_{\text{cmd}}$ 就会凭空产生一个巨大的寄生倾覆力矩 $-p \times f_{\text{cmd}}$ 疯狂掰歪手腕！

### 4.3 工程架构抉择：无惯量重塑刚度型 OSC vs 全动力学解耦型 OSC

Khatib (1987) 原始全解耦控制律写为 $\mathcal{F}_a = \hat\Lambda(q)\big(\ddot x_d + K_p e_p + D_p \dot e_p\big) + \hat\mu(q, \dot q) + \hat p_g(q)$。但**在真实接触作业与现代 VLA 具身底层（如 Franka Panda `cartesian_impedance`、`OpenArm`、Diffusion Policy 底座）中，几乎清一色采用 4.2 节的「无 $\Lambda(q)$ 重塑直接刚度映射 + 关节重力/科氏补偿 + $\bar J$ 零空间投影」**：
- 若强行左乘 $\hat\Lambda(q)$ 重塑表观惯量，一旦末端撞上未知刚性桌面产生真实接触外力 $\mathcal{F}_{\text{ext}} \neq 0$，动力学闭环要想真正消去自然惯量耦合，必须在手腕安装昂贵易碎的六维力传感器实时测量 $\mathcal{F}_{\text{ext}}$ 并乘上 $(I - \hat\Lambda \Lambda^{-1})$ 反馈——否则参数失配 $\hat M \neq M$ 与未建模接触会破坏系统**无源性（Passivity）**，极易在接触面激起高频接触失稳（Contact Instability）！
- 反之，4.2 节直接将虚拟弹性势能 $V_{\text{task}}(q)$ 对 $q$ 求负梯度导出 $\tau = J_a^T \mathcal{F}_a + \hat g(q)$，天然保持物理弹簧-阻尼器的无源耗散结构，对任意无源环境（海绵、桌面、猫砂盆、人手碰撞）**无条件接触稳定**，同时在冗余零空间内依然保留 $\bar J(q)$ 实现完美的无扰动肘部避障！

---

## 5. 偏心末端负载 6D 静力旋量前馈补偿

当机械臂夹爪抓取一个质量为 $m_{\text{load}}$ 的偏心物体（如装满水的水壶、带长柄的猫砂铲），设负载质心相对于手腕末端参考系 $\{b\}$ 原点的固定位置矢量为 $r_b \in \mathbb{R}^3$。

1. 旋转至世界坐标轴向（即 `{a}` 系矢量）：
   $$
   \vec r = R(q)\, r_b \in \mathbb{R}^3
   $$
2. 重力加速度矢量在世界系下为 $\vec g = [0,\ 0,\ -g]^T$（$g \approx 9.81\text{ m/s}^2$）。负载重力作用在手腕参考点 $p$ 上产生的**外加载荷静力旋量**（MR 顺序 `[力矩; 线力]`，在 `{a}` 系表达）为：
   $$
   \mathcal{F}_{\text{load}} = \begin{bmatrix} \vec r \times (m_{\text{load}}\vec g) \\ m_{\text{load}}\vec g \end{bmatrix} \in \mathbb{R}^6
   $$
3. 为完全平衡该偏心重物使机械臂零下垂，各关节需额外叠加的**静态重力补偿力矩**为（抵消外力旋量，故取负号）：
   $$
   \tau_{\text{load}}(q) = -J_a(q)^T \mathcal{F}_{\text{load}} = J_a(q)^T \begin{bmatrix} -\vec r \times (m_{\text{load}}\vec g) \\ -m_{\text{load}}\vec g \end{bmatrix}
   $$
   *(物理验算直觉：上式把“向上托起 $+m_{\text{load}}g$ 的力”与“反向拧住偏心力臂 $-\vec r \times m_{\text{load}}\vec g$ 的抗倾覆力矩”一次性精确分摊到全部 7 个关节——即便手腕处于竖直奇异或任意三维斜置姿态，一行矩阵乘法自动搞定全部三维力臂三角投影！)*

---

## 6. `MuJoCo` 动力学接口避坑速查表（Python 原生实现）

在 `clarkmac-mini` 上编写 `mujoco` 控制循环时，严格对照以下三段范式代码：

```python
import mujoco
import numpy as np

def compute_mujoco_osc_quantities(model: mujoco.MjModel, data: mujoco.MjData, site_id: int):
    nv = model.nv

    # 1. [防坑一] 还原稠密对称正定质量矩阵 M(q)
    # data.qM 是长度为 model.nM 的稀疏下三角压缩数组，严禁 data.qM.reshape(nv, nv)！
    M = np.zeros((nv, nv), dtype=np.float64)
    mujoco.mj_fullM(model, M, data.qM)

    # 2. [防坑二] 提取 LOCAL_WORLD_ALIGNED 雅可比 J_a(q) 并对齐 MR 旋量顺序 [omega; v]
    # mj_jac_site 分别写入 3xnv 线速度雅可比 jacp 与 3xnv 角速度雅可比 jacr
    jacp = np.zeros((3, nv), dtype=np.float64)
    jacr = np.zeros((3, nv), dtype=np.float64)
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    J_a = np.vstack([jacr, jacp])  # 前3行角速度 omega_w，后3行线速度 p_dot（严格匹配 [m_cmd; f_cmd]！）

    # 3. [防坑三] qfrc_bias 的符号！
    # MuJoCo 内部方程为：M(q) * qacc + data.qfrc_bias = data.qfrc_applied + tau_ctrl + ...
    # 其中 data.qfrc_bias = c(q, qvel) + g(q)（不含关节被动阻尼/摩擦 data.qfrc_passive）。
    # 因此前馈抵消重力与科氏力时，必须直接取 +data.qfrc_bias，绝不可加负号！
    h_bias = data.qfrc_bias.copy()

    return M, J_a, h_bias
```

- **与 `Pinocchio` 换序对账公式**：`Pinocchio` 的 `pin.getFrameJacobian(model, data, frame_id, pin.LOCAL_WORLD_ALIGNED)` 默认输出顺序为 **`[v; \omega]`**（线速度在前、角速度在后）。定义置换对合矩阵 $P_{\text{swap}} = \begin{bmatrix} 0_{3\times 3} & I_3 \\ I_3 & 0_{3\times 3} \end{bmatrix}$（满足 $P_{\text{swap}}^T = P_{\text{swap}} = P_{\text{swap}}^{-1}$），则有：
  $$
  J_a^{\text{MR}} = P_{\text{swap}} \, J_a^{\text{Pinocchio}}, \qquad \Lambda^{\text{MR}} = P_{\text{swap}} \, \Lambda^{\text{Pinocchio}} \, P_{\text{swap}}
  $$
  在单元测试 `test_ms09_osc.py` 中加上这行显式置换，即可实现 `MuJoCo`、`Pinocchio` 与手写 `spatial.py` 三方机器精度（`< 1e-7`）严丝合缝对账。
