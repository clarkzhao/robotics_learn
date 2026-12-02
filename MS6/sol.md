# MS06 考题参考答案与评分要点

> 配套试卷见 [exam.md](exam.md)（题目与出题意图），公式讲义见 [notes.md](notes.md)。
> **请先限时 75 分钟闭卷独立完成后，再对照本文件逐题批改。** 文末附达标线解读。

---

## Q1. 竖直 `2R` 重力势能推导与多姿态重力矩评估（14 分，O1 + O2）

**参考答案**

1. **总重力势能与耦合重力力矩推导**：
   - 各质量块质心竖直高度（沿 $+y$）：
     - 大臂等效质心：$y_{c1} = r_1\sin q_1$；
     - 小臂质心：$y_{c2} = l_1\sin q_1 + r_2\sin(q_1 + q_2)$；
     - 末端负载点质量：$y_p = l_1\sin q_1 + l_2\sin(q_1 + q_2)$。
   - 总重力势能 $V(q_1, q_2) = m_1 g y_{c1} + m_2 g y_{c2} + m_p g y_p$：
     $$V(q_1, q_2) = \big(m_1 r_1 + m_2 l_1 + m_p l_1\big)g\sin q_1 + \big(m_2 r_2 + m_p l_2\big)g\sin(q_1 + q_2)$$
   - 对 $q_1, q_2$ 逐元求偏导得 $\tau_g(q) = \nabla_q V(q)$：
     $$\tau_{g1}(q_1, q_2) = \big(m_1 r_1 + (m_2 + m_p)l_1\big)g\cos q_1 + \big(m_2 r_2 + m_p l_2\big)g\cos(q_1 + q_2)$$
     $$\tau_{g2}(q_1, q_2) = \big(m_2 r_2 + m_p l_2\big)g\cos(q_1 + q_2)$$

2. **三组位形数值计算与物理解释**：
   先算两个集总静力矩系数：
   $$G_1 = \big(0.50\times 0.16 + (0.15 + 0.20)\times 0.20\big)\times 9.81 = (0.080 + 0.070)\times 9.81 = 0.150\times 9.81 = 1.4715\text{ N·m}$$
   $$G_2 = \big(0.15\times 0.10 + 0.20\times 0.20\big)\times 9.81 = (0.015 + 0.040)\times 9.81 = 0.055\times 9.81 = 0.53955\text{ N·m} \approx 0.5396\text{ N·m}$$

   - **位形 A** $q = (0, 0)$（$\cos q_1 = 1,\ \cos(q_1+q_2) = 1$）：
     $$\tau_g(0, 0) = \begin{bmatrix} 1.4715 + 0.53955 \\ 0.53955 \end{bmatrix} = \begin{bmatrix} 2.01105 \\ 0.53955 \end{bmatrix} \approx \begin{bmatrix} 2.0111 \\ 0.5396 \end{bmatrix}\text{ N·m}$$
   - **位形 B** $q = (0, +\pi/2)$（$\cos 0 = 1,\ \cos(\pi/2) = 0$）：
     $$\tau_g(0, \pi/2) = \begin{bmatrix} 1.4715 \\ 0.0000 \end{bmatrix}\text{ N·m}$$
   - **位形 C** $q = (+\pi/2, -\pi/2)$（$\cos(\pi/2) = 0,\ q_1 + q_2 = 0 \implies \cos 0 = 1$）：
     $$\tau_g(\pi/2, -\pi/2) = \begin{bmatrix} 0 + 0.53955 \\ 0.53955 \end{bmatrix} \approx \begin{bmatrix} 0.5396 \\ 0.5396 \end{bmatrix}\text{ N·m}$$
   - **位形 C 物理解释**：虽然大臂与肘关节质心位于基座正上方（对肩轴力臂为 $0$），但水平前伸的小臂与末端砝码质心位于 $x > 0$ 处，肘电机 `J2` 定子为了托住小臂对其转子施加 $+0.5396\text{ N·m}$ 逆时针电磁力矩，根据牛顿第三定律，转子对固连在大臂上的 `J2` 定子壳体施加 $-0.5396\text{ N·m}$ 顺时针反作用纯力偶矩！由于关节 1 是自由旋转铰链，若肩电机 `J1` 不输出等大反向的 $+0.5396\text{ N·m}$ 力矩平衡该内力偶，大臂会立即被小臂拽着向右侧顺时针倾倒（从整体外力矩看，小臂与负载对肩轴原点的水平力臂同样是 $r_2$ 和 $l_2$）。

**评分要点**：第 1 问势能 2 分、$\tau_{g1}, \tau_{g2}$ 各 2 分；第 2 问算出 $G_1=1.4715, G_2=0.53955$ 2 分，A/B/C 三组数值各 1.5 分（共 4.5 分），位形 C 反作用力偶/整体力臂物理解释清晰 1.5 分。

---

## Q2. `2R` 广义惯量矩阵 $M(q)$ 推导与构型惯量坍缩计算（14 分，O1）

**参考答案**

1. **质心速度平方、总动能与显式 $M(q)$**：
   - 大臂质心坐标 $(r_1 c_1,\ r_1 s_1)^T \implies v_{c1}^2 = r_1^2\dot q_1^2$；
   - 小臂质心坐标 $(l_1 c_1 + r_2 c_{12},\ l_1 s_1 + r_2 s_{12})^T$，求导平方并利用 $c_1 c_{12} + s_1 s_{12} = \cos q_2$：
     $$v_{c2}^2 = \big(-l_1 s_1\dot q_1 - r_2 s_{12}(\dot q_1+\dot q_2)\big)^2 + \big(l_1 c_1\dot q_1 + r_2 c_{12}(\dot q_1+\dot q_2)\big)^2 = l_1^2\dot q_1^2 + r_2^2(\dot q_1+\dot q_2)^2 + 2 l_1 r_2\cos q_2\,\dot q_1(\dot q_1+\dot q_2)$$
   - 总动能（含对角反射转子动能 $\frac{1}{2}I_{a1}\dot q_1^2 + \frac{1}{2}I_{a2}\dot q_2^2$）：
     $$T = \frac{1}{2}(m_1 r_1^2 + I_{c1} + m_2 l_1^2 + I_{a1})\dot q_1^2 + \frac{1}{2}(m_2 r_2^2 + I_{c2})(\dot q_1+\dot q_2)^2 + m_2 l_1 r_2\cos q_2(\dot q_1^2 + \dot q_1\dot q_2) + \frac{1}{2}I_{a2}\dot q_2^2$$
   - 用 $\delta_0 = I_{c2} + m_2 r_2^2$、$\alpha_0 = I_{c1} + m_1 r_1^2 + m_2 l_1^2 + \delta_0$、$\beta = m_2 l_1 r_2$ 整理成二次型 $\frac{1}{2}\dot q^T M(q)\dot q$：
     $$M(q) = \begin{bmatrix} \alpha_0 + I_{a1} + 2\beta\cos q_2 & \delta_0 + \beta\cos q_2 \\ \delta_0 + \beta\cos q_2 & \delta_0 + I_{a2} \end{bmatrix}$$
     *（关键核对：$I_{a2}$ 仅出现在右下角 $M_{22}$ 中，不出现在 $M_{11}$ 和 $M_{12}$ 中。）*

2. **桌面 `2R` 真机数值计算**：
   - 基础参数：
     - $\delta_0 = 0.0015 + 0.35 \times 0.15^2 = 0.0015 + 0.007875 = 0.009375\text{ kg·m}^2$；
     - $\alpha_0 = 0.0020 + 0.50 \times 0.16^2 + 0.35 \times 0.20^2 + 0.009375 = 0.0020 + 0.0128 + 0.0140 + 0.009375 = 0.038175\text{ kg·m}^2$；
     - $\beta = 0.35 \times 0.20 \times 0.15 = 0.010500\text{ kg·m}^2$。
   - 全伸直位 $q_2 = 0$（$\cos 0 = +1$）：
     $$M(0) = \begin{bmatrix} 0.038175 + 0.0035 + 0.0210 & 0.009375 + 0.0105 \\ 0.009375 + 0.0105 & 0.009375 + 0.0035 \end{bmatrix} = \begin{bmatrix} 0.062675 & 0.019875 \\ 0.019875 & 0.012875 \end{bmatrix}\text{ kg·m}^2$$
   - 全折叠位 $q_2 = \pi$（$\cos\pi = -1$）：
     $$M(\pi) = \begin{bmatrix} 0.041675 - 0.0210 & 0.009375 - 0.0105 \\ 0.009375 - 0.0105 & 0.012875 \end{bmatrix} = \begin{bmatrix} 0.020675 & -0.001125 \\ -0.001125 & 0.012875 \end{bmatrix}\text{ kg·m}^2$$
   - 肩关节惯量变化倍数：
     $$\frac{M_{11}(0)}{M_{11}(\pi)} = \frac{0.062675}{0.020675} \approx 3.03\quad (3.0314\text{ 倍})$$
   - $M(0)$ 特征值与谱条件数：
     - 迹 $\operatorname{tr}(M(0)) = 0.062675 + 0.012875 = 0.075550$；
     - 行列式 $\det(M(0)) = 0.062675\times 0.012875 - 0.019875^2 = 0.000806940625 - 0.000395015625 = 0.000411925$；
     - $\lambda_{\max,\min} = \frac{0.075550 \pm \sqrt{0.075550^2 - 4\times 0.000411925}}{2} = \frac{0.075550 \pm 0.063719}{2} \implies \lambda_{\max} \approx 0.069634,\ \lambda_{\min} \approx 0.005916$；
     - 谱条件数：$\kappa_2(M(0)) = \frac{\lambda_{\max}}{\lambda_{\min}} \approx 11.77$。

**评分要点**：第 1 问 $v_{c2}^2$ 2 分，$M(q)$ 显式表达式正确 4 分（若误把 $I_{a2}$ 加进 $M_{12}$ 或 $M_{11}$ 扣 1.5 分）；第 2 问 $(\delta_0, \alpha_0, \beta)$ 2 分，$M(0)$ 与 $M(\pi)$ 各 2 分，比值 $3.03$ 与条件数 $11.77$ 各 1 分。

---

## Q3. Christoffel 科氏矩阵、$\dot M - 2C$ 斜对称陷阱与 LaSalle 证明（12 分，O1 + O3）

**参考答案**

1. **Christoffel 推导与反对称检验**：
   - 因 $\frac{\partial M}{\partial q_1} \equiv 0$ 且 $M_{22}$ 为常数，非零偏导仅有 $\frac{\partial M_{11}}{\partial q_2} = -2\beta\sin q_2$ 与 $\frac{\partial M_{12}}{\partial q_2} = \frac{\partial M_{21}}{\partial q_2} = -\beta\sin q_2$。逐项计算 $c_{ijk}$：
     - $c_{111} = 0$，$c_{112} = c_{121} = \frac{1}{2}\frac{\partial M_{11}}{\partial q_2} = -\beta\sin q_2$；
     - $c_{122} = \frac{1}{2}\left(\frac{\partial M_{12}}{\partial q_2} + \frac{\partial M_{12}}{\partial q_2} - 0\right) = -\beta\sin q_2$；
     - $c_{211} = \frac{1}{2}\left(0 + 0 - \frac{\partial M_{11}}{\partial q_2}\right) = +\beta\sin q_2$，$c_{212} = c_{221} = c_{222} = 0$。
   - 故 $C_{ij} = \sum_k c_{ijk}\dot q_k$ 给出：
     $$C(q, \dot q) = \begin{bmatrix} -\beta\sin q_2\,\dot q_2 & -\beta\sin q_2(\dot q_1 + \dot q_2) \\ \beta\sin q_2\,\dot q_1 & 0 \end{bmatrix}$$
   - 时间导数 $\dot M(q) = \begin{bmatrix} -2\beta\sin q_2\,\dot q_2 & -\beta\sin q_2\,\dot q_2 \\ -\beta\sin q_2\,\dot q_2 & 0 \end{bmatrix}$，计算：
     $$\dot M(q) - 2C(q, \dot q) = \begin{bmatrix} 0 & \beta\sin q_2(2\dot q_1 + \dot q_2) \\ -\beta\sin q_2(2\dot q_1 + \dot q_2) & 0 \end{bmatrix} = -\big(\dot M(q) - 2C(q, \dot q)\big)^T$$
     主对角元全零、非对角元反号，严格反对称证毕。

2. **非标准分解 $\tilde C(q,\dot q)$ 的合法性辨析**：
   - 乘以 $\dot q = [\dot q_1, \dot q_2]^T$：
     $$\tilde C(q,\dot q)\dot q = \begin{bmatrix} 0\cdot\dot q_1 - \beta\sin q_2(2\dot q_1 + \dot q_2)\dot q_2 \\ (\beta\sin q_2\,\dot q_1)\dot q_1 + 0\cdot\dot q_2 \end{bmatrix} = \begin{bmatrix} -\beta\sin q_2(2\dot q_1\dot q_2 + \dot q_2^2) \\ \beta\sin q_2\,\dot q_1^2 \end{bmatrix} \equiv C(q,\dot q)\dot q$$
     两者乘积向量**完全恒等**。
   - 但计算 $\dot M - 2\tilde C$：
     $$\dot M - 2\tilde C = \begin{bmatrix} -2\beta\sin q_2\,\dot q_2 & \beta\sin q_2(4\dot q_1 + \dot q_2) \\ -\beta\sin q_2(2\dot q_1 + \dot q_2) & 0 \end{bmatrix}$$
     其 $(1,1)$ 主对角元为 $-2\beta\sin q_2\,\dot q_2 \neq 0$ 且非对角元不互为相反数，**不再是反对称矩阵**！（有趣的是，对特殊向量 $\dot q$ 展开仍有 $\dot q^T(\dot M - 2\tilde C)\dot q \equiv 0$，但对任意一般向量 $\boldsymbol{\xi} \neq \dot q$ 二次型不再为零）。
   - **工程结论**：
     - （a）在**纯正向动力学仿真** $\ddot q = M^{-1}(\tau - \tilde C\dot q - \tau_g)$ 或逆动力学前馈中**完全合法**，因为运动微分方程只依赖乘积向量 $\tilde C\dot q$；
     - （b）在 **Slotine–Li 自适应控制 / 轨迹跟踪无源滑模证明**中**绝对非法**！因为这类证明需要令复合误差向量 $s = \dot e + \Lambda e$（$s \neq \dot q$）满足 $s^T(\dot M - 2C)s = 0$ 以消去 $\frac{1}{2}s^T\dot M s$，用 $\tilde C$ 构造前馈回归器 $\tilde C(q,\dot q)\dot q_r$ 会直接破坏闭环无源性导致发散。

3. **定点阻抗控制 LaSalle 全局渐近稳定证明**：
   - 令 $e = q - q_d$（$\dot e = \dot q$），闭环方程为 $M(q)\ddot q + C(q,\dot q)\dot q + K_d\dot q + K_p e = 0$。
   - 选取正定径向无界 Lyapunov 函数 $\mathcal{V}(e, \dot q) = \frac{1}{2}\dot q^T M(q)\dot q + \frac{1}{2}e^T K_p e$。
   - 求导并利用 $\dot q^T(\dot M - 2C)\dot q = 0$：
     $$\dot{\mathcal{V}} = \dot q^T(-C\dot q - K_d\dot q - K_p e) + \frac{1}{2}\dot q^T\dot M\dot q + \dot q^T K_p e = -\dot q^T K_d \dot q \le 0$$
   - **为何必须用 LaSalle 原理**：$\dot{\mathcal{V}} = -\dot q^T K_d\dot q$ 对状态 $(e, \dot q)$ 仅是**半负定**而非严格负定（在一切 $e \neq 0,\ \dot q = 0$ 的非平衡静止点上均有 $\dot{\mathcal{V}} = 0$），单靠 Lyapunov 直接法只能证得有界稳定，不能排除系统卡死在某个 $e \neq 0$ 处的可能。
   - 考察集合 $\{\dot{\mathcal{V}} = 0\} = \{(e, \dot q) \mid \dot q = 0\}$：若闭环解恒留在其内（$\dot q(t) \equiv 0 \implies \ddot q(t) \equiv 0$），代入闭环动力学得 $K_p e \equiv 0$；因 $K_p \succ 0$ 满秩，必有 $e \equiv 0$。故最大正不变集仅含原点 $\{(0,0)\}$，由 LaSalle 不变集原理证得 $(q, \dot q) \to (q_d, 0)$ 全局渐近稳定。

**评分要点**：第 1 问推导 $C$ 2.5 分、证反对称 1.5 分；第 2 问验证相等 1 分、指出 $\dot M-2\tilde C$ 非反对称 1 分、仿真合法但 $s=\dot e+\Lambda e$ 控制非法 2 分；第 3 问构造 $\mathcal{V}$ 并算出 $\dot{\mathcal{V}} = -\dot q^T K_d\dot q$ 2 分，完整叙述半负定原因及 LaSalle 不变集推导 2 分。

---

## Q4. ZOH 采样下纯数字弹簧发散定理与数字 PD 精确 Jury 稳定边界（14 分，O4）

**参考答案**

1. **ZOH 精确脉冲传递函数与纯弹簧必发散证明**：
   - 对状态差分方程取 Z 变换（零初值）：
     $$(z - 1)Q(z) = T V(z) + \frac{T^2}{2I}U(z), \qquad (z - 1)V(z) = \frac{T}{I}U(z)$$
     将 $V(z) = \frac{T}{I(z-1)}U(z)$ 代入第一式：
     $$(z - 1)Q(z) = \left[\frac{T^2}{I(z-1)} + \frac{T^2}{2I}\right]U(z) = \frac{T^2(2 + z - 1)}{2I(z-1)}U(z) \implies \frac{Q(z)}{U(z)} = \frac{T^2}{2I}\frac{z + 1}{(z - 1)^2}$$
   - 代入纯弹簧反馈 $U(z) = -K Q(z)$，闭环特征方程为：
     $$(z - 1)^2 + \frac{K T^2}{2I}(z + 1) = z^2 + \left(\frac{KT^2}{2I} - 2\right)z + \left(1 + \frac{KT^2}{2I}\right) = 0$$
     由韦达定理，两特征根之积为 $z_1 z_2 = 1 + \frac{KT^2}{2I}$。因为 $K > 0, T > 0, I > 0$，恒有 $|z_1 z_2| > 1$，故至少存在一个极点模长严格大于 $1$（事实上当 $\frac{KT^2}{2I} < 4$ 时为一对模长为 $\sqrt{1 + \frac{KT^2}{2I}} > 1$ 的共轭复根螺旋发散），系统 100% 不稳定！

2. **后向差分数字 PD 的三次特征多项式与 Jury 充要条件推导**：
   - 控制律 Z 变换为 $U(z) = -\left(K + \frac{K_d}{T}\frac{z - 1}{z}\right)Q(z) = -\frac{(K + K_d/T)z - K_d/T}{z}Q(z)$。
   - 代入 $1 - G_{\text{ZOH}}(z)\frac{U(z)}{Q(z)} = 0$，同乘 $z(z-1)^2$ 并用 $\alpha = \frac{KT^2}{I}, \beta = \frac{K_d T}{I}$ 化简：
     $$z(z - 1)^2 + \frac{1}{2}(z + 1)\big[(\alpha + \beta)z - \beta\big] = 0$$
     展开 $z(z^2 - 2z + 1) + \frac{1}{2}\big[(\alpha+\beta)z^2 + \alpha z - \beta\big] = 0$，合并同类项即得：
     $$P(z) = z^3 + \underbrace{\left(\frac{\alpha + \beta}{2} - 2\right)}_{a_2}z^2 + \underbrace{\left(1 + \frac{\alpha}{2}\right)}_{a_1}z + \underbrace{\left(-\frac{\beta}{2}\right)}_{a_0} = 0$$
   - 逐条检验 Jury 四项充要条件（已知 $\alpha > 0, \beta > 0$）：
     - ① $P(1) = 1 + \left(\frac{\alpha+\beta}{2} - 2\right) + \left(1 + \frac{\alpha}{2}\right) - \frac{\beta}{2} = \alpha > 0$（自动满足）；
     - ② $-P(-1) = -\left[-1 + \left(\frac{\alpha+\beta}{2} - 2\right) - \left(1 + \frac{\alpha}{2}\right) - \frac{\beta}{2}\right] = -(-4) = 4 > 0$（自动满足）；
     - ③ $|a_0| < 1 \iff \frac{\beta}{2} < 1 \iff 0 < \beta < 2$；
     - ④ 计算 $a_0 a_2 - a_1 = -\frac{\beta}{2}\left(\frac{\alpha+\beta}{2} - 2\right) - 1 - \frac{\alpha}{2} = -\left(1 - \frac{\beta}{2}\right)^2 - \frac{\alpha(2+\beta)}{4} < 0$，故其绝对值为 $|a_0 a_2 - a_1| = \left(1 - \frac{\beta}{2}\right)^2 + \frac{\alpha(2+\beta)}{4}$。代入 $1 - a_0^2 > |a_0 a_2 - a_1|$：
       $$1 - \frac{\beta^2}{4} > 1 - \beta + \frac{\beta^2}{4} + \frac{\alpha(2 + \beta)}{4} \iff \beta - \frac{\beta^2}{2} > \frac{\alpha(2 + \beta)}{4} \iff \alpha < \frac{2\beta(2 - \beta)}{2 + \beta}$$
     综上，渐近稳定充要条件为 $0 < \beta < 2$ 且 $0 < \alpha < \frac{2\beta(2-\beta)}{2+\beta}$。∎

3. **快采样极限与全局最大刚度极值**：
   - 当 $\beta \ll 1$ 时，$\frac{2\beta(2-\beta)}{2+\beta} = 2\beta \cdot \frac{2 - O(\beta)}{2 + O(\beta)} \to 2\beta$，故 $\alpha < 2\beta \iff \frac{KT^2}{I} < \frac{2 K_d T}{I} \iff K_d > \frac{1}{2} K T$；
   - 对 $f(\beta) = \frac{2\beta(2-\beta)}{2+\beta}$ 在 $(0, 2)$ 上求导：
     $$f'(\beta) = 2\cdot\frac{(2 - 2\beta)(2 + \beta) - (2\beta - \beta^2)}{(2 + \beta)^2} = \frac{2(4 - 4\beta - \beta^2)}{(2 + \beta)^2} = 0 \implies \beta^* = 2(\sqrt{2} - 1) \approx 0.8284$$
   - 代入 $\beta^*$ 得全局最大无量纲刚度：
     $$\alpha_{\max}^* = f(\beta^*) = \frac{4(\sqrt{2}-1)\cdot 2(2-\sqrt{2})}{2\sqrt{2}} = 4(\sqrt{2} - 1)^2 = 4(3 - 2\sqrt{2}) \approx 0.6863$$
     对应物理刚度绝对上限为 $K_{\max}^* = 4(3 - 2\sqrt{2})\frac{I}{T^2} \approx 0.6863\frac{I}{T^2}$。
   - 当采样频率降至原来的 $1/5$（即采样周期 $T \to 5T$）时，分母 $T^2$ 增大 $25$ 倍，**最大可实现刚度 $K_{\max}^*$ 直接缩水至原来的 $1/25$（暴跌 25 倍）**！

**评分要点**：第 1 问脉冲传递函数 2 分、极点乘积 $>1$ 证明 2 分；第 2 问推出 $P(z)$ 2 分、完整正确化简 Jury 条件 ③④ 4 分；第 3 问极限退化 1 分、算出 $\beta^*=2(\sqrt{2}-1)$ 与 $\alpha_{\max}^*=4(3-2\sqrt{2})\approx 0.6863$ 2 分、缩水 25 倍 1 分。

---

## Q5. 连续时滞弹簧阻尼特征根边界与延迟注入实验预测（12 分，O4）

**参考答案**

1. **时滞无关稳定充分条件证明**：
   - 在 $\tau_d = 0$ 时，$I s^2 + b s + K = 0$（$I,b,K>0$）两根严格位于左半开平面，且 $s=0$ 永不是根（因 $K>0$）。根据滞后型泛函微分方程（Retarded DDE）根关于 $\tau_d$ 的连续性，失稳只能通过特征根穿越虚轴 $s = j\omega_c\ (\omega_c > 0)$ 发生。
   - 将 $s = j\omega_c$ 与 $e^{-j\omega_c\tau_d} = \cos(\omega_c\tau_d) - j\sin(\omega_c\tau_d)$ 代入特征方程并分离实虚部：
     $$\begin{cases} \text{实部：}-I\omega_c^2 + K\cos(\omega_c\tau_d) = 0 \implies K\cos(\omega_c\tau_d) = I\omega_c^2 \\ \text{虚部：}b\omega_c - K\sin(\omega_c\tau_d) = 0 \implies K\sin(\omega_c\tau_d) = b\omega_c \end{cases}$$
   - 将虚部方程改写为（令 $u = \omega_c\tau_d > 0$）：
     $$\frac{\sin u}{u} = \frac{b}{K\tau_d}$$
     因对一切 $u > 0$ 严格有 $\frac{\sin u}{u} < 1$，故当 $K \le \frac{b}{\tau_d}$（即右端 $\frac{b}{K\tau_d} \ge 1$）时，上式无正实数解 $\omega_c > 0$，虚轴零穿越不可能发生，系统对任意 $I > 0$ 恒保持渐近稳定！

2. **精确穿越角频率 $\omega_c$ 与临界时滞 $\tau_{d,\max}(K)$ 推导**：
   - 将实部与虚部两式平方相加消去 $\tau_d$：
     $$K^2(\cos^2(\omega_c\tau_d) + \sin^2(\omega_c\tau_d)) = K^2 = I^2\omega_c^4 + b^2\omega_c^2 \implies I^2\omega_c^4 + b^2\omega_c^2 - K^2 = 0$$
     关于 $\omega_c^2 > 0$ 解唯一正根并开方：
     $$\omega_c = \sqrt{\frac{-b^2 + \sqrt{b^4 + 4 I^2 K^2}}{2 I^2}}$$
   - 当 $K > b/\tau_d$ 时，在首次穿越虚轴的最小正时滞处，$\cos(\omega_c\tau_d) = \frac{I\omega_c^2}{K} > 0$ 且 $\sin(\omega_c\tau_d) = \frac{b\omega_c}{K} > 0$，故主相角 $\omega_c\tau_{d,\max} \in (0, \pi/2)$。两式相除得 $\tan(\omega_c\tau_{d,\max}) = \frac{b}{I\omega_c}$，即：
     $$\tau_{d,\max}(K) = \frac{1}{\omega_c}\arctan\!\left(\frac{b}{I\omega_c}\right)$$

3. **两档刚度数值预测（$I = 0.015\text{ kg·m}^2,\ b = 0.30\text{ N·m·s/rad}$）**：
   这里 $b^2 = 0.09$，$2I^2 = 0.00045$，$4I^2 = 0.0009$：
   - **档位一（$K_1 = 25.0\text{ N·m/rad}$）**：
     - $\omega_{c1} = \sqrt{\frac{-0.09 + \sqrt{0.0081 + 0.0009\times 625}}{0.00045}} = \sqrt{\frac{-0.09 + \sqrt{0.5706}}{0.00045}} \approx \sqrt{1478.627} \approx 38.4529\text{ rad/s}$；
     - 自激嗡鸣频率：$f_{c1} = \frac{38.4529}{2\pi} \approx 6.12\text{ Hz}$；
     - 临界最大时滞：$\tau_{d,\max}(25) = \frac{1}{38.4529}\arctan\!\left(\frac{0.30}{0.015\times 38.4529}\right) = \frac{\arctan(0.52012)}{38.4529} \approx \frac{0.47961}{38.4529} \approx 0.01247\text{ s} = 12.47\text{ ms}$（对比时滞无关保守界 $b/K_1 = 12.00\text{ ms}$）；
     - **实验预测**：在 `1.5 ms` 与 `5.0 ms` 下均**稳定收敛**；切到 `15.0 ms`（$> 12.47\text{ ms}$）时发生约 **`6.1 Hz` 低频摆动发散**。
   - **档位二（$K_2 = 100.0\text{ N·m/rad}$）**：
     - $\omega_{c2} = \sqrt{\frac{-0.09 + \sqrt{0.0081 + 0.0009\times 10000}}{0.00045}} = \sqrt{\frac{-0.09 + \sqrt{9.0081}}{0.00045}} \approx \sqrt{6469.664} \approx 80.4342\text{ rad/s}$；
     - 自激嗡鸣频率：$f_{c2} = \frac{80.4342}{2\pi} \approx 12.80\text{ Hz}$；
     - 临界最大时滞：$\tau_{d,\max}(100) = \frac{1}{80.4342}\arctan\!\left(\frac{0.30}{0.015\times 80.4342}\right) = \frac{\arctan(0.24865)}{80.4342} \approx \frac{0.24371}{80.4342} \approx 0.00303\text{ s} = 3.03\text{ ms}$（对比 $b/K_2 = 3.00\text{ ms}$）；
     - **实验预测**：仅在 `1.5 ms` 下**稳定**；一旦切入 `5.0 ms` 或 `15.0 ms`（$> 3.03\text{ ms}$）立即爆发 **`12.8 Hz` 及以下剧烈自激震颤**！

**评分要点**：第 1 问分离实虚部并利用 $\sin u / u < 1$ 证毕 4 分；第 2 问推出 $\omega_c$ 与 $\tau_{d,\max}$ 各 2 分；第 3 问两档 $(f_c, \tau_{d,\max})$ 数值与三档延迟稳定性判断各 2 分（共 4 分）。

---

## Q6. 编码器位置量化经 $K_d / \Delta t$ 放大引发的高频啸叫（12 分，O4）

**参考答案**

1. **角度与速度最小量化步长**：
   - 位置 1 LSB 步长：
     $$\Delta q_{\text{LSB}} = \frac{2\pi}{2^{14}} = \frac{2\pi}{16384} \approx 3.835\times 10^{-4}\text{ rad}$$
     换算为弧分（$1\text{ rad} = \frac{180\times 60}{\pi}\text{ arcmin}$）：$\Delta q_{\text{LSB}} = \frac{360\times 60}{16384} = \frac{21600}{16384} \approx 1.32\text{ arcmin}$（`1.318 arcmin`）。
   - 在 $\Delta t = 1.0\times 10^{-3}\text{ s}$ 下无滤波后向差分最小速度台阶：
     $$\Delta\dot q_{\text{LSB}} = \frac{\Delta q_{\text{LSB}}}{\Delta t} \approx 0.3835\text{ rad/s} \approx 21.97^\circ/\text{s}$$

2. **`500 Hz` 静止抖动力矩峰峰值与额定占比**：
   - 相邻拍 $+1\text{ LSB}$ 与 $-1\text{ LSB}$ 交替翻转时，$\hat{\dot q}_k$ 在 $+\Delta\dot q_{\text{LSB}}$ 与 $-\Delta\dot q_{\text{LSB}}$ 间以奈奎斯特频率 $f_N = \frac{1}{2\Delta t} = 500\text{ Hz}$ 方波跳变；
   - 单侧力矩幅值为 $\tau_{\text{amp}} = K_d \Delta\dot q_{\text{LSB}} = 2.5 \times 0.38350 \approx 0.9587\text{ N·m}$；
   - **峰峰值抖动力矩**：
     $$\Delta\tau_{\text{pp}} = 2 K_d \Delta\dot q_{\text{LSB}} \approx 1.9175\text{ N·m}\quad (\approx 1.92\text{ N·m})$$
   - 占额定连续力矩 $3.5\text{ N·m}$ 的比例：
     $$\frac{1.9175}{3.5} \times 100\% \approx 54.79\%\quad (\text{超过额定连续转矩的一半！})$$

3. **两种降噪手段定量对比**：
   - **方案（b）转子侧编码器优势**：转子侧每转一圈对应输出轴 $1/N = 1/10$ 圈，等效输出端角度量化步长缩小为 $\frac{\Delta q_{\text{LSB}}}{10}$，故速度量化台阶与高频转矩纹波直接降低 **$10$ 倍（即 $20\log_{10} 10 = 20\text{ dB}$）**，且若在驱动器 `20 kHz` 内环执行几乎不引入通信延迟；
   - **方案（a）因果低通滤波器的负面代价**：$20\text{ Hz}$（$\omega_{\text{lpf}} \approx 125.7\text{ rad/s}$）的一阶因果低通滤波器引入等效群延迟 $\tau_{\text{lpf}} \approx \frac{1}{\omega_{\text{lpf}}} \approx 8.0\text{ ms}$ 的相位滞后！这相当于把有效阻尼项相位推迟了 `8 ms`，在中高频（`10–30 Hz`）使数字阻尼丧失耗能能力甚至反转为负阻尼，由 Q4/Q5 可知会导致最大可调稳定刚度 $K_{\max}$ 大幅腰斩。

**评分要点**：第 1 问 $\Delta q_{\text{LSB}}$（`rad` 与 `arcmin`）2 分、$\Delta\dot q_{\text{LSB}}$ 2 分；第 2 问峰峰值 $1.92\text{ N·m}$ 2.5 分（若漏乘 2 算成单峰值 $0.96\text{ N·m}$ 扣 1 分）、占比 $54.8\%$ 1.5 分；第 3 问答出降低 $10$ 倍（`20 dB`）2 分、指出低通滤波引入群延迟/相位滞后削弱 $K_{\max}$ 2 分。

---

## Q7. 未建模末端负载下的阻抗静差下垂与在线单参数补偿（10 分，O3）

**参考答案**

1. **关节稳态静差计算**：
   - 在 $q \approx (0, 0)$ 处，空载重力已抵消，未建模末端砝码 $m_p = 0.20\text{ kg}$ 产生的额外重力力矩为：
     $$\delta\tau_g = \begin{bmatrix} m_p g(l_1 + l_2) \\ m_p g l_2 \end{bmatrix} = \begin{bmatrix} 0.20 \times 9.81 \times 0.40 \\ 0.20 \times 9.81 \times 0.20 \end{bmatrix} = \begin{bmatrix} 0.7848 \\ 0.3924 \end{bmatrix}\text{ N·m}$$
   - 稳态静止（$\dot q = \ddot q = 0$）时弹簧恢复力矩平衡外负载重力：$K_p(q_d - q_{\text{eq}}) = \delta\tau_g \implies \Delta q = q_{\text{eq}} - q_d = -K_p^{-1}\delta\tau_g$：
     $$\Delta q_1 = -\frac{0.7848}{15.0} = -0.05232\text{ rad} \approx -3.00^\circ\ (-2.998^\circ)$$
     $$\Delta q_2 = -\frac{0.3924}{8.0} = -0.04905\text{ rad} \approx -2.81^\circ\ (-2.810^\circ)$$

2. **末端笛卡尔下垂量 $\Delta y$ 与在线负载质量辨识**：
   - 在 $q = (0, 0)$ 处，平面 `2R` 雅可比为：
     $$J(0, 0) = \begin{bmatrix} 0 & 0 \\ l_1 + l_2 & l_2 \end{bmatrix} = \begin{bmatrix} 0 & 0 \\ 0.40 & 0.20 \end{bmatrix}\text{ m}$$
   - 一阶竖直下垂位移：
     $$\Delta y \approx J_y(0, 0)\Delta q = 0.40\times(-0.05232) + 0.20\times(-0.04905) = -0.020928 - 0.009810 = -0.030738\text{ m} = -30.74\text{ mm}$$
     （末端足足下坠了 `3.07 cm`！）
   - **单参数最小二乘在线负载补偿**：对任意准静态姿态 $q = (q_1, q_2)$，末端质点负载产生的重力矩关于标量 $m_p$ 严格线性：
     $$\delta\tau = \tau_{\text{meas}} - \hat\tau_g(q) = \underbrace{\begin{bmatrix} g\big(l_1\cos q_1 + l_2\cos(q_1+q_2)\big) \\ g l_2\cos(q_1+q_2) \end{bmatrix}}_{Y_p(q) \in \mathbb{R}^{2\times 1}} m_p$$
     当 $\|Y_p(q)\|_2$ 不接近零（非全竖直奇异平衡点）时，标量最小二乘估计（可加一阶低通平滑或遗忘因子 RLS）直接给出：
     $$\hat m_p = \frac{Y_p(q)^T \big(\tau_{\text{meas}} - \hat\tau_g(q)\big)}{\|Y_p(q)\|_2^2}$$
     再将 $+Y_p(q)\hat m_p$ 叠加进前馈力矩即可在不提高刚度 $K_p$、不破坏柔顺接触无源性的前提下将静态下垂彻底归零（同时免费获得一台精度达克级的无传感器末端电子秤！）。

**评分要点**：第 1 问算出 $\delta\tau_g = [0.7848, 0.3924]^T$ 2 分、$\Delta q_1, \Delta q_2$ 弧度与角度 3 分；第 2 问算出 $\Delta y = -30.74\text{ mm}$ 2.5 分，写出参数化重力基向量 $Y_p(q)$ 与标量投影估计式 2.5 分。

---

## Q8. 双电机 `2R` 真机联调四大经典故障现场排障（12 分，O2 + O4）

**参考答案**

1. **故障 A（CAN 终端匹配与拓扑反射）**：
   - 三颗 `120 Ω` 并联时，断电测得差分等效电阻为 $R_{\text{eq}} = \frac{120\,\Omega}{3} = 40\,\Omega$（过重负载）；而“Y”型 `1.5 m` 长支线星型接法仅接一颗终端电阻时读数为 $120\,\Omega$，且两个未端接的长开路支线产生全反射驻波振铃，在大电流开关噪声叠加下破坏差分采样点造成 CRC 掉线。
   - **修复规范**：改用无分叉串联菊花链 `USB-CANFD (120Ω ON) → J1 (120Ω OFF) → J2 (120Ω ON)`，上电前万用表实测 `CAN_H`–`CAN_L` 电阻必须为 **$60\,\Omega$**。

2. **故障 B（镜像反装导致重力与位置正反馈飞车）**：
   - `J2` 翻转 $180^\circ$ 后，其内部编码器与力矩正方向沿 $-z$ 轴，与数学模型定义的 $+z$ 右手螺旋**完全反号**！使能瞬间，重力前馈输出了助推下坠的同向力矩，甚至若只转换了角度符号而漏转力矩符号，虚拟弹簧变成负刚度 $+K_p(q_2 - q_{2d})$ 正反馈，导致小臂以最大加速度猛砸向硬限位。
   - **首电防呆规程**：新装任何关节，第一步**不发使能帧（只读模式）**，用手沿模型规定的 $+q_2$ 逆时针方向慢拨小臂，确认上位机打印的 $q_2, \dot q_2$ 单调递增；第二步锁低稳压电源限流 `OCP = 1.0 A` 并给极小纯阻尼 `(kp=0, kd=0.3, tau=0)` 验证粘滞阻力方向正确，最后才允许挂小幅重力前馈。

3. **故障 C（USB-CDC 微帧轮询延迟叠加）**：
   - 串行写两次 `write+read` 迫使操作系统 USB 协议栈在一拍控制循环内发起**两轮独立的 USB 批量传输往返事务**，每次往返跨越 USB 帧/微帧边界与系统调用唤醒延迟，将周期拉长并注入毫秒级随机抖动，由 Q4/Q5 知周期翻 3–4 倍会使稳定刚度上限暴跌至 $1/10$ 以下。
   - **修复方案**：采用批量拼包流水线（Burst Coalescing）——将两电机发送帧合并为单次系统调用 `ser.write(frame_j1 + frame_j2)` 一次性下发至 CAN 桥硬件 FIFO，随后一次性读取双帧回包，恢复稳定 `< 0.45 ms` 的 `1 kHz` 节拍。

4. **故障 D（折叠肘部引发肩惯量坍缩越过 $\beta = 2$ 稳定壁垒）**：
   - 代入 $T = 0.005\text{ s},\ K_{d1} = 10.0\text{ N·m·s/rad}$ 计算两个位形下肩关节的无量纲数字阻尼 $\beta(q_2) = \frac{K_{d1} T}{M_{11}(q_2)}$：
     - **全伸直位（$q_2 = 0$）**：$\beta(0) = \frac{10.0 \times 0.005}{0.062675} \approx 0.7978$（非常接近 Q4 求出的最优阻尼点 $\beta^* \approx 0.8284$，且 $\alpha(0) = \frac{20\times 2.5\times 10^{-5}}{0.062675} \approx 0.0080 \ll 0.68$，故极度平稳！）；
     - **全折叠位（$q_2 = \pi$）**：因小臂缩回使肩惯量暴降 $3.03$ 倍，$\beta(\pi) = \frac{10.0 \times 0.005}{0.020675} \approx 2.4184 > 2.0$！
   - **失稳机理与对策**：$\beta(\pi) > 2.0$ 直接击穿了 Q4 Jury 判据的硬性数字阻尼红线 $\beta < 2$（即 $K_{d1} < \frac{2 M_{11}(q_2)}{T}$），一对共轭复极点从 $z = \pm j$ 附近冲出单位圆（实算特征根 $z \approx -0.106 \pm 1.100j$，模长 $|z| \approx 1.105 > 1$，相角 $\theta \approx 0.531\pi$），产生频率为 $f = \frac{\theta}{2\pi T} \approx 53.1\text{ Hz}$（约四分之一采样率 $\frac{1}{4T}$）的剧烈自激震颤！对策：① 将控制频率提回 `1 kHz`（$T=0.001\text{ s}$，使 $\beta(\pi)$ 降至 $0.48 < 2$）；② 按最小惯量位形 $M_{11,\min} = M_{11}(\pi)$ 保守整定固定增益，或按实时构型惯量 $M_{11}(q_2)$ 自适应缩放增益，或将 `kd` 下放至电机 `20 kHz` 内环执行。

**评分要点**：四小问各 3 分；故障 A 需算出 `40 Ω` 与标准 `60 Ω`；故障 B 需答出右手螺旋反号正反馈与只读拨杆核验；故障 C 需答出双次 USB 往返延迟与合并 `ser.write`；故障 D 必须准确算出 $\beta(0)\approx 0.80 < 2$ 与 $\beta(\pi)\approx 2.42 > 2$ 并指出击穿 Q4 的 $\beta < 2$ 数字阻尼稳定上限。

---

## 附：达标线解读

| 分数段 | 评估结论与后续动作 |
| :--- | :--- |
| **≥ 90 分** | 多刚体拉格朗日动力学与离散采样力控稳定性已融会贯通，可直接进入 `MS07` 实现二维操作空间控制（OSC）虚拟弹性墙！ |
| **80 – 89 分** | 达标通过；针对失分题（重点留意 Q2 对角 `armature` 位置、Q4 Jury 钟形曲线与 Q6 量化放大）复盘后即可推进 `MS07`。 |
| **< 80 分** | **严禁在真机上盲目拉高笛卡尔刚度 $K_x$**！`MS07` 的等效关节刚度为 $J(q)^T K_x J(q)$，随位形剧烈跳变，若未掌握 `MS06` 的离散延迟与构型稳定边界，在真机造虚拟墙极易激起猛烈高频弹跳；请回到 [notes.md](notes.md) §1、§4 补齐推导并重测实验二。 |
