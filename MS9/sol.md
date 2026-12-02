# Milestone 9 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md)（题目与出题意图）；核心讲义：[notes.md](notes.md)。
> **请先限时 90 分钟闭卷自测，再对照本文件逐项批改。**达标线解读在文末。

---

## Q1. 操作空间惯量 $\Lambda(q)$ 与动力学一致广义逆 $\bar J(q)$ 的变分证明（12 分，O1+O2）

**参考答案**

1. **对称正定性与右逆验证**：
   - 对称性：因 $M = M^T \succ 0$，故 $(M^{-1})^T = M^{-1} \succ 0$。于是 $(J M^{-1} J^T)^T = (J^T)^T (M^{-1})^T J^T = J M^{-1} J^T$，对称性得证。
   - 正定性：任取非零向量 $z \in \mathbb{R}^m \setminus \{0\}$。因 $\operatorname{rank}(J) = m$，故 $J^T \in \mathbb{R}^{n\times m}$ 列满秩，从而 $w \triangleq J^T z \neq 0$。由 $M^{-1} \succ 0$ 得：
     $$
     z^T \big(J M^{-1} J^T\big) z = w^T M^{-1} w > 0 \quad (\forall z \neq 0)
     $$
     因此 $J M^{-1} J^T$ 严格对称正定，必可逆，其逆矩阵 $\Lambda(q) = (J M^{-1} J^T)^{-1}$ 亦对称正定。
   - 右逆恒等式：
     $$
     J(q)\bar J(q) = J(q) M(q)^{-1} J(q)^T \big(J(q) M(q)^{-1} J(q)^T\big)^{-1} = \Lambda(q)^{-1} \Lambda(q) = I_m
     $$

2. **KKT 最小瞬时动能证明**：
   目标函数 $\frac{1}{2}\dot q^T M \dot q$（$M \succ 0$）为严格凸二次函数，可行集 $\{ \dot q \mid J\dot q = v \}$（$\operatorname{rank}(J) = m$）为非空仿射子空间，故必存在唯一全局最优解，且一阶 KKT 条件充要。引入拉格朗日乘子 $\nu \in \mathbb{R}^m$：
   $$
   \mathcal{L}(\dot q, \nu) = \frac{1}{2}\dot q^T M \dot q + \nu^T (v - J\dot q)
   $$
   对 $\dot q$ 求梯度并令其为零：
   $$
   \nabla_{\dot q}\mathcal{L} = M\dot q - J^T \nu = 0 \implies \dot q^* = M^{-1} J^T \nu
   $$
   代入等式约束 $J\dot q^* = v$：
   $$
   \big(J M^{-1} J^T\big)\nu = v \implies \nu^* = \big(J M^{-1} J^T\big)^{-1} v = \Lambda(q) v
   $$
   回代即得唯一最优解：
   $$
   \dot q^* = M(q)^{-1} J(q)^T \Lambda(q) v = \bar J(q) v
   $$
   对应的最小瞬时动能为：
   $$
   \mathcal{K}^*(v) = \frac{1}{2} (\bar J v)^T M (\bar J v)
   = \frac{1}{2} v^T \Lambda J M^{-1} M M^{-1} J^T \Lambda v
   = \frac{1}{2} v^T \Lambda \underbrace{(J M^{-1} J^T)}_{\Lambda^{-1}} \Lambda v
   = \frac{1}{2} v^T \Lambda(q) v
   $$
   **物理意义**：$\Lambda(q)$ 正是任务空间运动对应的**最小等效动能度量张量**（末端在笛卡尔各方向表现出的真实表观质量/转动惯量矩阵），而 $\bar J(q)$ 按关节惯量的逆权重分配速度，天然倾向于多调用低惯量远端关节、少加速高惯量基座/大臂关节。

**评分要点**：第 1 问正定性证明 4 分（必须写出 $J^T z \neq 0$ 利用行满秩条件，漏此步扣 1.5 分）、$J\bar J = I_m$ 验证 1 分；第 2 问 KKT 推导 $\dot q^* = \bar J v$ 4 分，算出 $\mathcal{K}^* = \frac{1}{2}v^T\Lambda v$ 及物理解释 3 分。

---

## Q2. 力矩零空间无扰动定理证明：$\bar J(q)$ vs 运动学伪逆 $J^\dagger(q)$（14 分，O2）

**参考答案**

1. **幂等性与零加速度证明**：
   - 先注意 $(J\bar J)^T = \bar J^T J^T = I_m$。展开 $N_\tau^2$：
     $$
     N_\tau^2 = (I_n - J^T \bar J^T)(I_n - J^T \bar J^T)
     = I_n - 2 J^T \bar J^T + J^T \underbrace{(\bar J^T J^T)}_{I_m} \bar J^T
     = I_n - J^T \bar J^T = N_\tau
     $$
     故 $N_\tau$ 幂等。
   - 计算任务空间瞬时加速度（将 $\bar J^T = \Lambda J M^{-1}$ 代入）：
     $$
     \ddot x_{\text{null}} = J M^{-1} \big(I_n - J^T \bar J^T\big)\tau_0
     = \Big(J M^{-1} - \underbrace{(J M^{-1} J^T)}_{\Lambda^{-1}} \Lambda J M^{-1}\Big)\tau_0
     = \big(J M^{-1} - I_m J M^{-1}\big)\tau_0 = 0
     $$
     对任意 $\tau_0 \in \mathbb{R}^n$ 恒成立。

2. **两种错误写法的代数诊断**：
   - **错误写法 A（未转置 $I_n - \bar J J$）**：
     算子 $N_v = I_n - \bar J J$ 满足 $J N_v = J - (J\bar J)J = 0$，它是**速度零空间投影算子**（值域在 $\ker(J)$ 中）。由于一般 $M(q) \neq cI$，$\bar J J = M^{-1} J^T \Lambda J$ **不是对称矩阵**（$N_v^T = I_n - J^T\bar J^T \neq N_v$）。若把未转置的 $N_v$ 直接乘在力矩 $\tau_0$ 上，产生的末端加速度为：
     $$
     \ddot x_{\text{wrong,A}} = J M^{-1} (I_n - \bar J J)\tau_0 = J M^{-1} \tau_0 - (J M^{-1} \bar J) J \tau_0 \neq 0
     $$
     甚至对本身已在 $\ker(J)$ 内的向量也会激发非零末端加速度，子空间对偶关系完全颠倒（速度是逆变向量用 $N_v$，力矩是协变余向量必须用伴随转置 $N_v^T = N_\tau$）。
   - **错误写法 B（运动学伪逆 $I_n - J^T J^{\dagger T}$）**：
     注意 $J^\dagger J = J^T(JJ^T)^{-1}J$ 是欧氏对称正交投影，故 $I_n - J^T J^{\dagger T} = I_n - J^\dagger J$。其激发的任务空间寄生加速度为：
     $$
     \ddot x_{\text{leak}} = J(q) M(q)^{-1} \big(I_n - J^\dagger(q) J(q)\big)\tau_0
     $$
     **不泄漏的极端条件**：仅当 $M(q)^{-1}$ 保持 $\ker(J)$ 不变（最典型充分条件为各向同性标量矩阵 **$M(q) = c\, I_n,\ c > 0$**，此时 $\bar J = J^\dagger$）时，才有 $J M^{-1}(I - J^\dagger J) = \frac{1}{c} J(I - J^\dagger J) = 0$。
     **真机不成立的原因**：真实 7 轴臂的近端肩关节要带动整条手臂，等效惯量比远端手腕关节大 **10～100 倍**，且连杆间存在强烈随位形变化的非对角耦合项 $M_{ij}(q) \neq 0$，绝不可能满足 $M(q) = cI_n$。

**评分要点**：第 1 问幂等性 3 分、$\ddot x_{\text{null}} = 0$ 严格推导 4 分；第 2 问指出 $N_v \neq N_v^T$ 非对称与协变/逆变错位 3 分，写出 $\ddot x_{\text{leak}}$ 表达式、给出 $M=cI$ 条件及真机惯量悬殊解释 4 分。

---

## Q3. 冗余系统 $\Lambda(q)$、$\bar J(q)$ 与零空间加速度泄漏精确数值手算（16 分，O2）

**参考答案**

1. **计算 $\Lambda(q)$ 与 $\bar J(q)$**：
   先求 $M^{-1} = \operatorname{diag}(0.5,\ 0.5,\ 1.0)$。计算 $J M^{-1} J^T$：
   $$
   J M^{-1} = \begin{bmatrix} 0.5 & 0 & 1 \\ 0 & 0.5 & 1 \end{bmatrix}, \qquad
   J M^{-1} J^T = \begin{bmatrix} 0.5 + 0 + 1 & 0 + 0 + 1 \\ 0 + 0 + 1 & 0 + 0.5 + 1 \end{bmatrix}
   = \begin{bmatrix} 1.5 & 1.0 \\ 1.0 & 1.5 \end{bmatrix}
   $$
   行列式 $\det(J M^{-1} J^T) = 1.5^2 - 1.0^2 = 1.25 = \frac{5}{4}$，求 $2\times 2$ 逆矩阵得操作空间惯量矩阵：
   $$
   \Lambda = \frac{1}{1.25}\begin{bmatrix} 1.5 & -1.0 \\ -1.0 & 1.5 \end{bmatrix}
   = \begin{bmatrix} 1.2 & -0.8 \\ -0.8 & 1.2 \end{bmatrix} = \frac{1}{5}\begin{bmatrix} 6 & -4 \\ -4 & 6 \end{bmatrix}\ \text{kg}
   $$
   计算 $\bar J = M^{-1} J^T \Lambda$：
   $$
   M^{-1} J^T = \begin{bmatrix} 0.5 & 0 \\ 0 & 0.5 \\ 1.0 & 1.0 \end{bmatrix}, \qquad
   \bar J = \begin{bmatrix} 0.5 & 0 \\ 0 & 0.5 \\ 1.0 & 1.0 \end{bmatrix}
   \begin{bmatrix} 1.2 & -0.8 \\ -0.8 & 1.2 \end{bmatrix}
   = \begin{bmatrix} 0.6 & -0.4 \\ -0.4 & 0.6 \\ 0.4 & 0.4 \end{bmatrix} = \frac{1}{5}\begin{bmatrix} 3 & -2 \\ -2 & 3 \\ 2 & 2 \end{bmatrix}
   $$
   验证 $J\bar J$：
   $$
   J\bar J = \begin{bmatrix} 1 & 0 & 1 \\ 0 & 1 & 1 \end{bmatrix}
   \begin{bmatrix} 0.6 & -0.4 \\ -0.4 & 0.6 \\ 0.4 & 0.4 \end{bmatrix}
   = \begin{bmatrix} 0.6+0.4 & -0.4+0.4 \\ -0.4+0.4 & 0.6+0.4 \end{bmatrix}
   = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} = I_2 \ \checkmark
   $$

2. **对比运动学伪逆 $J^\dagger$ 与瞬时动能**：
   $$
   J J^T = \begin{bmatrix} 2 & 1 \\ 1 & 2 \end{bmatrix}, \quad
   (J J^T)^{-1} = \frac{1}{3}\begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix}, \quad
   J^\dagger = J^T (J J^T)^{-1} = \frac{1}{3}\begin{bmatrix} 2 & -1 \\ -1 & 2 \\ 1 & 1 \end{bmatrix}
   $$
   对 $v = (1, 1)^T\text{ m/s}$：
   - **动力学一致解**：$\dot q_{\text{dyn}} = \bar J v = (0.2,\ 0.2,\ 0.8)^T\text{ rad/s}$，瞬时动能：
     $$
     \mathcal{K}_{\text{dyn}} = \frac{1}{2}\big(2\times 0.2^2 + 2\times 0.2^2 + 1\times 0.8^2\big) = \frac{1}{2}(0.08 + 0.08 + 0.64) = 0.4000\ \text{J}
     $$
     （核对 $\frac{1}{2}v^T \Lambda v = \frac{1}{2}(1.2 - 0.8 - 0.8 + 1.2) = 0.4000\text{ J}$ ✓）
   - **运动学最小欧氏范数解**：$\dot q_{\text{kin}} = J^\dagger v = \left(\frac{1}{3},\ \frac{1}{3},\ \frac{2}{3}\right)^T \approx (0.3333,\ 0.3333,\ 0.6667)^T\text{ rad/s}$，瞬时动能：
     $$
     \mathcal{K}_{\text{kin}} = \frac{1}{2}\left(2\times\frac{1}{9} + 2\times\frac{1}{9} + 1\times\frac{4}{9}\right) = \frac{4}{9} \approx 0.4444\ \text{J} > \mathcal{K}_{\text{dyn}}
     $$
   - **物理解读**：$J^\dagger$ 对惯量盲目，强行推高了笨重近端关节 $q_1, q_2$ 的速度；而 $\bar J$ 自动把更多运动份额分给轻巧的第 3 关节（$0.8$ vs $0.6667$），省去约 $10\%$ 动能。

3. **零空间力矩投影与泄漏加速度对决**（$\tau_0 = (0, 0, 3)^T\text{ N}\cdot\text{m}$）：
   - **运动学零空间投影**：$\ker(J)$ 的单位基向量为 $n = \frac{1}{\sqrt{3}}(1, 1, -1)^T$，正交投影 $I_3 - J^T J^{\dagger T} = n n^T$：
     $$
     \tau_{\text{kin}} = \frac{1}{3}\begin{bmatrix} 1 & 1 & -1 \\ 1 & 1 & -1 \\ -1 & -1 & 1 \end{bmatrix}
     \begin{bmatrix} 0 \\ 0 \\ 3 \end{bmatrix}
     = \begin{bmatrix} -1.0 \\ -1.0 \\ +1.0 \end{bmatrix}\ \text{N}\cdot\text{m}
     $$
     产生关节加速度 $\ddot q_{\text{kin}} = M^{-1}\tau_{\text{kin}} = (-0.5,\ -0.5,\ +1.0)^T\text{ rad/s}^2$，**末端寄生泄漏加速度**：
     $$
     \ddot x_{\text{leak}} = J \ddot q_{\text{kin}} = \begin{bmatrix} -0.5 + 1.0 \\ -0.5 + 1.0 \end{bmatrix} = \begin{bmatrix} +0.5 \\ +0.5 \end{bmatrix}\ \text{m/s}^2 \neq 0\quad (\|\ddot x_{\text{leak}}\|_2 = \frac{\sqrt{2}}{2} \approx 0.7071\ \text{m/s}^2)
     $$
   - **动力学一致零空间投影**：先求 $J^T \bar J^T$ 与 $N_{\text{dyn}}^T = I_3 - J^T \bar J^T$：
     $$
     J^T \bar J^T = \begin{bmatrix} 1 & 0 \\ 0 & 1 \\ 1 & 1 \end{bmatrix}
     \begin{bmatrix} 0.6 & -0.4 & 0.4 \\ -0.4 & 0.6 & 0.4 \end{bmatrix}
     = \begin{bmatrix} 0.6 & -0.4 & 0.4 \\ -0.4 & 0.6 & 0.4 \\ 0.2 & 0.2 & 0.8 \end{bmatrix}
     \implies
     N_{\text{dyn}}^T = \begin{bmatrix} 0.4 & 0.4 & -0.4 \\ 0.4 & 0.4 & -0.4 \\ -0.2 & -0.2 & 0.2 \end{bmatrix}
     $$
     作用在 $\tau_0 = (0, 0, 3)^T$ 上：
     $$
     \tau_{\text{dyn}} = N_{\text{dyn}}^T \tau_0 = \begin{bmatrix} -1.2 \\ -1.2 \\ +0.6 \end{bmatrix}\ \text{N}\cdot\text{m}
     $$
     注意 $\tau_{\text{dyn}}$ 按 $2:2:1$ 的惯量比精确配平反作用力矩！产生的关节加速度为 $\ddot q_{\text{dyn}} = M^{-1}\tau_{\text{dyn}} = (-0.6,\ -0.6,\ +0.6)^T\text{ rad/s}^2 \in \ker(J)$，故**末端瞬时加速度严格清零**：
     $$
     \ddot x_{\text{dyn}} = J \ddot q_{\text{dyn}} = \begin{bmatrix} -0.6 + 0.6 \\ -0.6 + 0.6 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix}\ \text{m/s}^2 \ \checkmark
     $$

**评分要点**：第 1 问 $\Lambda$（2.5 分）、$\bar J$（2.5 分）、$J\bar J=I_2$（1 分）；第 2 问 $J^\dagger$（1.5 分）、两个速度与动能（2.5 分）、物理解读（1 分）；第 3 问 $\tau_{\text{kin}}$ 与 $\ddot x_{\text{leak}} = (0.5, 0.5)^T$（2.5 分），$\tau_{\text{dyn}} = (-1.2, -1.2, 0.6)^T$ 与 $\ddot x_{\text{dyn}} = (0, 0)^T$（2.5 分）。

---

## Q4. 三维 `SE(3)` 6D 位姿阻抗计算与空间雅可比 $J_s^T$ 错配陷阱（14 分，O3）

**参考答案**

1. **旋转对数映射伴随恒等式证明**：
   设 $\log(R^T R_d) = [\xi] \in \mathfrak{so}(3)$，其中 $\xi = \operatorname{vee}(\log(R^T R_d)) \in \mathbb{R}^3$，故 $\exp([\xi]) = R^T R_d$。利用矩阵指数的相似共轭性质与 $SO(3)$ 反对称伴随恒等式 $R[\xi]R^T = [R\xi]$：
   $$
   R_d R^T = R (R^T R_d) R^T = R \exp([\xi]) R^T = \exp(R[\xi]R^T) = \exp([R\xi])
   $$
   两边同时取矩阵主值对数与 $\operatorname{vee}(\cdot)$ 映射（因 $\|R\xi\|_2 = \|\xi\|_2 < \pi$，位于单值双射域内），立得：
   $$
   \operatorname{vee}\!\big(\log(R_d R^T)\big) = R\xi = R\operatorname{vee}\!\big(\log(R^T R_d)\big) \quad \blacksquare
   $$

2. **6D 阻抗指令旋量计算**：
   - 位置误差与平移弹簧力：
     $$
     e_p = p_d - p = \begin{bmatrix} 0.45 - 0.40 \\ 0.15 - 0.20 \\ 0.32 - 0.30 \end{bmatrix} = \begin{bmatrix} 0.05 \\ -0.05 \\ 0.02 \end{bmatrix}\ \text{m}
     \implies
     f_{\text{cmd}} = K_p e_p = \begin{bmatrix} 400 \times 0.05 \\ 400 \times (-0.05) \\ 800 \times 0.02 \end{bmatrix} = \begin{bmatrix} 20.0000 \\ -20.0000 \\ 16.0000 \end{bmatrix}\ \text{N}
     $$
   - 姿态误差与旋转弹簧力矩：
     因 $R = R_z(\pi/2)$，$R_d = R_z(\pi/2) R_x(\pi/3)$，故相对旋转矩阵直接化简为：
     $$
     R^T R_d = R_z(\pi/2)^T R_z(\pi/2) R_x(\pi/3) = R_x(\pi/3)
     $$
     绕体坐标系 $X_b$ 轴纯旋转 $+\pi/3$，故体坐标对数误差与世界轴向姿态误差分别为：
     $$
     e_{R,b} = \operatorname{vee}\!\big(\log(R_x(\pi/3))\big) = \begin{bmatrix} \pi/3 \\ 0 \\ 0 \end{bmatrix} \approx \begin{bmatrix} 1.0472 \\ 0 \\ 0 \end{bmatrix}\ \text{rad}
     $$
     $$
     e_{R,w} = R\, e_{R,b} = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} \pi/3 \\ 0 \\ 0 \end{bmatrix}
     = \begin{bmatrix} 0 \\ \pi/3 \\ 0 \end{bmatrix} \approx \begin{bmatrix} 0.0000 \\ 1.0472 \\ 0.0000 \end{bmatrix}\ \text{rad}
     $$
     于是旋转指令力矩为：
     $$
     m_{\text{cmd}} = K_o e_{R,w} = \begin{bmatrix} 0 \\ 30 \times (\pi/3) \\ 0 \end{bmatrix} = \begin{bmatrix} 0 \\ 10\pi \\ 0 \end{bmatrix} \approx \begin{bmatrix} 0.0000 \\ 31.4159 \\ 0.0000 \end{bmatrix}\ \text{N}\cdot\text{m}
     $$
     合并 `{a}` 系指令旋量：$\mathcal{F}_a = \begin{bmatrix} 0.0000,\ 31.4159,\ 0.0000,\ 20.0000,\ -20.0000,\ 16.0000 \end{bmatrix}^T$。

3. **误乘 $J_s(q)^T$ 的寄生力矩推导与数值计算**：
   利用反对称矩阵转置性质 $[p]^T = -[p]$，对 $J_s = \begin{bmatrix} I & 0 \\ [p] & I \end{bmatrix} J_a$ 两边取转置：
   $$
   \tau_{\text{bug}} = J_s^T \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}
   = J_a^T \begin{bmatrix} I & [p]^T \\ 0 & I \end{bmatrix} \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}
   = J_a^T \begin{bmatrix} I & -[p] \\ 0 & I \end{bmatrix} \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}
   = J_a^T \begin{bmatrix} m_{\text{cmd}} - p \times f_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}
   $$
   即末端点 $p$ 实际承受的等效三维力矩变为 $m_{\text{eff}} = m_{\text{cmd}} - p \times f_{\text{cmd}}$，凭空多出**寄生力矩 $\Delta m_{\text{parasitic}} = -p \times f_{\text{cmd}}$**！
   代入 $p = (0.40, 0.20, 0.30)^T$ 与 $f_{\text{cmd}} = (20, -20, 16)^T$ 计算叉乘：
   $$
   p \times f_{\text{cmd}} = \begin{bmatrix}
   0.20\times 16 - 0.30\times(-20) \\
   0.30\times 20 - 0.40\times 16 \\
   0.40\times(-20) - 0.20\times 20
   \end{bmatrix}
   = \begin{bmatrix} 3.2 + 6.0 \\ 6.0 - 6.4 \\ -8.0 - 4.0 \end{bmatrix}
   = \begin{bmatrix} 9.20 \\ -0.40 \\ -12.00 \end{bmatrix}\ \text{N}\cdot\text{m}
   $$
   故多出来的寄生力矩向量为 **$\Delta m_{\text{parasitic}} = -p \times f_{\text{cmd}} = (-9.20,\ +0.40,\ +12.00)^T\text{ N}\cdot\text{m}$**（此时实际等效力矩变成 $(-9.20,\ 31.82,\ 12.00)^T\text{ N}\cdot\text{m}$，在原本零误差的 $X, Z$ 轴平白施加了约 `10 N·m` 的巨大扭转干扰！）。

**评分要点**：第 1 问证明 3 分；第 2 问 $f_{\text{cmd}}$（2 分）、$e_{R,b}$ 与 $e_{R,w}$（2 分）、$m_{\text{cmd}}$（2 分）；第 3 问推导出 $m_{\text{eff}} = m_{\text{cmd}} - p\times f_{\text{cmd}}$（3 分，符号反扣 1.5 分）、算出叉乘数值（2 分）。

---

## Q5. 7 轴机械臂抓取偏心水壶的 6D 静力旋量与关节补偿力矩（14 分，O4）

**参考答案**

1. **世界轴向偏心矢量与水平力臂**：
   $$
   \vec r = R_{sb} r_b = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix} \begin{bmatrix} 0.12 \\ -0.09 \\ 0.10 \end{bmatrix}
   = \begin{bmatrix} 0.12 \\ +0.09 \\ -0.10 \end{bmatrix}\ \text{m}
   $$
   水平偏心力臂长度：$\ell_{\text{horiz}} = \sqrt{0.12^2 + 0.09^2} = \sqrt{0.0144 + 0.0081} = \sqrt{0.0225} = 0.150\text{ m}$（恰好 `15 cm`）。

2. **6D 静力旋量 $\mathcal{F}_{\text{load}}$ 与补偿旋量 $\mathcal{F}_{\text{comp}}$**：
   水壶重力矢量为 $f_g = m_{\text{load}}\vec g = (0,\ 0,\ -1.5 \times 9.8)^T = (0,\ 0,\ -14.700)^T\text{ N}$。
   重力对腕部原点产生的倾覆力矩 $m_g = \vec r \times f_g$：
   $$
   m_g = \begin{bmatrix} 0.12 \\ 0.09 \\ -0.10 \end{bmatrix} \times \begin{bmatrix} 0 \\ 0 \\ -14.7 \end{bmatrix}
   = \begin{bmatrix} 0.09 \times (-14.7) - (-0.10)\times 0 \\ (-0.10)\times 0 - 0.12 \times (-14.7) \\ 0 \end{bmatrix}
   = \begin{bmatrix} -1.323 \\ +1.764 \\ 0.000 \end{bmatrix}\ \text{N}\cdot\text{m}
   $$
   因此按 MR 顺序 `[力矩; 线力]`：
   $$
   \mathcal{F}_{\text{load}} = \begin{bmatrix} -1.323 \\ +1.764 \\ 0.000 \\ 0.000 \\ 0.000 \\ -14.700 \end{bmatrix}, \qquad
   \mathcal{F}_{\text{comp}} = -\mathcal{F}_{\text{load}} = \begin{bmatrix} +1.323 \\ -1.764 \\ 0.000 \\ 0.000 \\ 0.000 \\ +14.700 \end{bmatrix}\ \text{(单位：前 3 元 N}\cdot\text{m，后 3 元 N)}
   $$

3. **三关节补偿力矩计算与初等力臂独立复核**：
   由 $\Delta\tau_i = J_{a,i}^T \mathcal{F}_{\text{comp}}$：
   - **第 2 关节（肩俯仰）**：
     $$\Delta\tau_2 = 1 \times (-1.764) + (-0.45) \times (+14.700) = -1.764 - 6.615 = -8.379\ \text{N}\cdot\text{m}$$
     *力臂复核*：水壶质心在肩关节前方总水平距离为 $0.45 + 0.12 = 0.57\text{ m}$；绕 $+Y_s$ 轴正转使前端向下俯（$-Z_s$），故向上托起 $14.7\text{ N}$ 需负向仰起力矩 $-0.57 \times 14.7 = -8.379\text{ N}\cdot\text{m}$ ✓。
   - **第 4 关节（肘俯仰）**：
     $$\Delta\tau_4 = 1 \times (-1.764) + (-0.25) \times (+14.700) = -1.764 - 3.675 = -5.439\ \text{N}\cdot\text{m}$$
     *力臂复核*：水壶质心在肘关节前方总距离 $0.25 + 0.12 = 0.37\text{ m}$，$-0.37 \times 14.7 = -5.439\text{ N}\cdot\text{m}$ ✓。
   - **第 6 关节（腕横滚）**：
     $$\Delta\tau_6 = 1 \times (+1.323) + 0 = +1.323\ \text{N}\cdot\text{m}$$
     *力臂复核*：水壶质心偏向 $+Y_s$ 侧 $0.09\text{ m}$，重力沿 $-Z_s$ 产生绕 $-X_s$ 的下坠滚转矩，故腕横滚轴（$+X_s$）需施加正向抗滚力矩 $+0.09 \times 14.7 = +1.323\text{ N}\cdot\text{m}$ ✓。

**评分要点**：第 1 问 $\vec r$ 与 $0.15\text{ m}$（3 分）；第 2 问叉乘符号与 $\mathcal{F}_{\text{load}}, \mathcal{F}_{\text{comp}}$ 数值（5 分）；第 3 问三个关节力矩各 1.5 分、总力臂几何复核 1.5 分（共 6 分）。

---

## Q6. 近奇异位形下 $\Lambda(q)$ 的退化极限与阻尼正则化 $\Lambda_\lambda(q)$（10 分，O2）

**参考答案**

1. **解析表达式与物理/数值双重解读**：
   $M^{-1} = \operatorname{diag}(0.5,\ 2.0)$，故：
   $$
   J(\epsilon) M^{-1} J(\epsilon)^T = \begin{bmatrix} 1 & 0 \\ 0 & \epsilon \end{bmatrix} \begin{bmatrix} 0.5 & 0 \\ 0 & 2.0 \end{bmatrix} \begin{bmatrix} 1 & 0 \\ 0 & \epsilon \end{bmatrix}
   = \begin{bmatrix} 0.5 & 0 \\ 0 & 2\epsilon^2 \end{bmatrix}
   \implies
   \Lambda(\epsilon) = \begin{bmatrix} 2.0 & 0 \\ 0 & \frac{1}{2\epsilon^2} \end{bmatrix}\ \text{kg}
   $$
   当 $\epsilon \to 0^+$ 时，$\Lambda_{11} \to 2.0\text{ kg}$，而奇异方向有效质量 **$\Lambda_{22}(\epsilon) = \frac{1}{2\epsilon^2} \to +\infty$**。
   - **物理合理性**：奇异方向对应手臂完全伸直的连杆轴线方向，电机转角对该方向的线性位移没有一阶贡献（刚体骨架结构承压），外部沿该方向推撞末端时无法推动关节转动，感受到的表观惯性自然趋于无穷大。
   - **控制数值灾难**：若在全动力学解耦控制律中直接计算 $\mathcal{F}_{\text{cmd}} = \Lambda(\epsilon)(\ddot x_d + K_p e_p + D_p \dot e_p)$，微小的传感器噪声或无法实现的奇异方向位置误差 $e_{p,2} \neq 0$ 会被 $\frac{1}{2\epsilon^2}$ 放大成趋于无穷大的虚拟力指令，再乘以 $J(\epsilon)^T$（量级 $\epsilon$）后，关节力矩 $\tau_2 \propto \epsilon \cdot \frac{1}{2\epsilon^2} = \frac{1}{2\epsilon} \to \infty$ 依然发散爆顶！

2. **代入 $\epsilon = 0.02,\ \lambda = 0.10$ 定量对比**：
   此时 $2\epsilon^2 = 2 \times 0.0004 = 0.0008$，$\lambda^2 = 0.01$：
   - **无阻尼 $\Lambda(0.02)$**：
     $$
     \Lambda(0.02) = \operatorname{diag}\!\left(2.00,\ \frac{1}{0.0008}\right) = \operatorname{diag}(2.00,\ 1250.00)\ \text{kg}, \qquad
     \kappa(\Lambda) = \frac{1250.00}{2.00} = 625.00
     $$
   - **阻尼正则化 $\Lambda_\lambda(0.02)$**：
     $$
     \Lambda_\lambda(0.02) = \operatorname{diag}\!\left(\frac{1}{0.5 + 0.01},\ \frac{1}{0.0008 + 0.01}\right)
     = \operatorname{diag}\!\left(\frac{1}{0.51},\ \frac{1}{0.0108}\right)
     \approx \operatorname{diag}(1.96,\ 92.59)\ \text{kg}
     $$
     条件数降至 $\kappa(\Lambda_\lambda) = \frac{0.51}{0.0108} \approx 47.22$（压缩超过 **13 倍**；若 $\epsilon \to 0$，无阻尼条件数 $\to \infty$，而阻尼版条件数严格有上界 $\frac{0.5 + \lambda^2}{\lambda^2} = 51$），正常方向有效质量仅损失约 $2\%$（$2.00 \to 1.96\text{ kg}$）。

**评分要点**：第 1 问 $\Lambda(\epsilon)$ 解析式与极限 3 分、物理合理性与 $\frac{1}{2\epsilon}$ 力矩发散分析 3 分；第 2 问两个矩阵数值与两个条件数各 2 分（共 4 分）。

---

## Q7. `MuJoCo` 7 轴 OSC 控制器代码排错与首帧动力学预测（10 分，O4）

**参考答案**

1. **三处严重 Bug 诊断与修复代码**：
   - **Bug 1（`Line A`：稀疏压缩质量矩阵误做 `reshape`）**：
     `data.qM` 是 `MuJoCo` 按运动学树稀疏格局存储的一维数组（长度为 `model.nM`，对 7 轴串联臂 `nM = 28 != 49`），调用 `.reshape(7, 7)` 直接抛 `ValueError`（即便自由度凑巧可整除，元素内存布局也完全错乱）。
     **修复**：
     ```python
     M = np.zeros((model.nv, model.nv), dtype=np.float64)
     mujoco.mj_fullM(model, M, data.qM)
     ```
   - **Bug 2（`Line B` vs `Line C`：平移/旋转雅可比与旋量分块顺序颠倒）**：
     `Line B` 用 `np.vstack([jacp, jacr])` 把线速度放在前 3 行、角速度放在后 3 行，而 `Line C` 按 MR 顺序组装了 `[m_cmd, f_cmd]`（力矩在前、线力在后）！相乘时 `jacp.T @ m_cmd + jacr.T @ f_cmd` 把力矩当线力、把线力当力矩，量纲与物理方向彻底错乱。
     **修复**：将 `Line B` 改为 `J = np.vstack([jacr, jacp])`（或保持 `J` 不变而把 `Line C` 改为 `np.concatenate([f_cmd, m_cmd])`）。
   - **Bug 3（`Line D`：`data.qfrc_bias` 正负号写反！）**：
     `MuJoCo` 动力学方程为 $M(q)\ddot q + \texttt{data.qfrc\_bias} = \tau$，其中静态时 $\texttt{data.qfrc\_bias} = +g(q)$。写成 `- data.qfrc_bias` 不仅没有抵消重力，反而顺着重力往下猛推一倍重力矩！
     **修复**：`tau = J.T @ wrench_mr + data.qfrc_bias`。

2. **首帧失控加速度定量计算**：
   在 $\dot q = 0,\ \mathcal{F}_{\text{cmd}} = 0$ 时，`data.qfrc_bias` $= g(q)$，错误控制律输出 $\tau(0) = -g(q)$。代入前向动力学：
   $$
   M(q)\ddot q(0) + g(q) = -g(q) \implies \ddot q(0) = -2\, M(q)^{-1} g(q)
   $$
   对比自由落体（$\tau = 0 \implies \ddot q_{\text{free}} = -M(q)^{-1} g(q)$），该 Bug 产生恰为自由落体 **2 倍** 的关节角加速度！因此在第一帧（$\dot q = 0 \implies \dot J \dot q = 0$），若机械臂无被动关节阻尼且重力仅由竖直平动势能主导，末端在竖直方向的瞬时向下加速度高达 **$-2g = -19.62\text{ m/s}^2$**（比自由落体还快一倍砸向桌面）。

**评分要点**：找出并修对三处 Bug 各 2 分（共 6 分）；推导出 $\ddot q(0) = -2 M^{-1} g(q)$（2 分）并指出双倍重力落体加速度 $-2g \approx -19.62\text{ m/s}^2$（2 分）。

---

## Q8. 具身控制架构辨析：无惯量重塑刚度型 OSC vs 全反馈线性化计算力矩法（10 分，O3+O5）

**参考答案**

1. **未知刚性接触、模型失配与无源性（Passivity）**：
   - **方案 I** 试图通过左乘 $\hat\Lambda(q)$ 强行抵消自然惯量并解耦闭环动力学。但当外部存在真实接触旋量 $\mathcal{F}_{\text{ext}} \neq 0$ 时，真实闭环方程会残留未抵消项 $\big(I - \Lambda(q)\hat\Lambda(q)^{-1}\big)\mathcal{F}_{\text{ext}}$。要想在无源意义下精确重塑惯量，**必须在手腕配置高频六维力/力矩传感器直接反馈 $\mathcal{F}_{\text{ext}}$**；在无外部力传感器且 $\hat M(q)$ 存在 $\pm 20\%$ 辨识误差时，乘上非恒定矩阵 $\hat\Lambda(q)$ 会破坏端口哈密顿无源结构，一旦撞上高刚度桌面极易诱发高频接触震颤（Contact Chattering / Instability）。
   - **方案 II** 中主任务项 $J_a^T K_x e_x$ 严格等于任务空间弹性势能 $V_x(q)$ 的负梯度，阻尼项 $-J_a^T D_x J_a \dot q$ 为半负定能量耗散项。即使完全不装外部六维力传感器、即使真实质量矩阵 $M(q)$ 未知，只要重力前馈有界，系统与任意无源环境接触时天然满足**能量无源性**，物理上等价于在指尖挂了一组真实弹簧阻尼器，绝对不会因接触变硬而失稳。

2. **对上层 VLA / Diffusion Policy 离散动作块的容忍度**：
   上层视觉策略运行在 `20–50 Hz`，每次推理更新动作块时，参考目标 $x_d(t)$ 往往存在一阶导跳变或二阶加速度脉冲（$\ddot x_d$ 不连续甚至无定义）。方案 I 直接前馈 $\hat\Lambda(q)\ddot x_d$ 会把高频目标跳变放大为剧烈电机电流冲击；方案 II 不依赖 $\ddot x_d$，直接把 $x_d$ 当作虚拟弹簧平衡点移动，天然充当**物理二阶低通柔顺滤波器**，顺滑吸收神经网络输出抖动。

3. **为什么方案 II 在零空间仍值得保留 $\bar J_a(q)$**：
   零空间力矩 $(I - J_a^T \bar J_a^T)\tau_0$ 仅作用于机械臂**内部冗余自由度**（如肘部高度调节与关节限位规避），并不改变主任务虚拟弹簧对外部环境的无源刚度接口；同时使用 $\bar J_a(q)$（这里可直接使用 URDF 标称 $\hat M(q)$ 计算）能够消除肘部自运动对指尖产生的一阶惯性耦合踢动，远优于纯几何投影 $I - J_a^T J_a^{\dagger T}$，实现了“对外无源柔顺抗撞、对内动力学解耦摆肘”的工程最优折中。

**评分要点**：接触无源性与免六维力传感器分析 4 分；`20–50 Hz` 离散动作块无 $\ddot x_d$ 平滑滤波分析 3 分；零空间保留 $\bar J_a$ 的内外解耦折中分析 3 分。

---

## 附：达标线解读

| 分数段 | 含义与下一步行动 |
| :--- | :--- |
| **≥ 85 分** | 操作空间动力学与三维 `SE(3)` 柔顺阻抗底座已达研究生/资深控制工程师水准，直接进入 `MS10` 打通真机 `LeRobot` 具身闭环 |
| **75–84 分** | 具备进入 `MS10` 的条件；请针对扣分项（常见于 Q4 空间雅可比叉乘符号或 Q3 零空间转置顺序）在 `test_ms09_osc.py` 中补写一条对应单元测试固化记忆 |
| **< 75 分** | **暂停进入 `MS10`**：回到 [notes.md](notes.md) §2–§4 重新手推一遍 $\bar J$ 的 KKT 推导与 `{b}`/`{a}`/`{s}` 三系雅可比变换表，再重做错题 |
