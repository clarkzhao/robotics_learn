# Milestone 7 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md)（题目与出题意图）。**请先限时 90 分钟独立闭卷完成试卷，再对照本文件逐项批改。**文末附达标线解读与回炉指南。

---

## Q1. 斜面虚拟滑槽刚度合成与非对角耦合力分析（12 分，O1）

**参考答案**

1. 当 $\phi = 30^\circ$ 时，$\cos\phi = \frac{\sqrt{3}}{2}$，$\sin\phi = \frac{1}{2}$。任务系到世界系的旋转矩阵为：

$$
R_\phi = \begin{bmatrix} \cos 30^\circ & -\sin 30^\circ \\ \sin 30^\circ & \cos 30^\circ \end{bmatrix}
= \begin{bmatrix} \frac{\sqrt{3}}{2} & -\frac{1}{2} \\ \frac{1}{2} & \frac{\sqrt{3}}{2} \end{bmatrix}
$$

代入 $K_{\text{cart}} = R_\phi \operatorname{diag}(20, 620) R_\phi^T$：
- $K_{xx} = 20\cos^2 30^\circ + 620\sin^2 30^\circ = 20\times\frac{3}{4} + 620\times\frac{1}{4} = 15 + 155 = 170\text{ N/m}$
- $K_{yy} = 20\sin^2 30^\circ + 620\cos^2 30^\circ = 20\times\frac{1}{4} + 620\times\frac{3}{4} = 5 + 465 = 470\text{ N/m}$
- $K_{xy} = K_{yx} = (20 - 620)\sin 30^\circ\cos 30^\circ = -600 \times \frac{\sqrt{3}}{4} = -150\sqrt{3} \approx -259.81\text{ N/m}$

即：

$$
K_{\text{cart}} = \begin{bmatrix} 170 & -150\sqrt{3} \\ -150\sqrt{3} & 470 \end{bmatrix}
\approx \begin{bmatrix} 170.00 & -259.81 \\ -259.81 & 470.00 \end{bmatrix}\ \text{N/m}
$$

2. 迹与行列式验证：
- $\operatorname{tr}(K_{\text{cart}}) = 170 + 470 = 640 = 20 + 620 = k_t + k_n$；
- $\det(K_{\text{cart}}) = 170 \times 470 - (-150\sqrt{3})^2 = 79900 - 67500 = 12400 = 20 \times 620 = k_t k_n > 0$。
由于 $R_\phi$ 是正交矩阵（$R_\phi^{-1} = R_\phi^T$），$K_{\text{cart}}$ 是对称正定对角阵 $\operatorname{diag}(20, 620)$ 的正交相似合同变换，必保持对称性且特征值严格不变（仍为 $\lambda_1 = 620 > 0,\ \lambda_2 = 20 > 0$），故严格对称正定。

3. 当 $\delta p = x - x_d = (0.01, 0)^T\text{ m}$ 时，恢复力为：

$$
F = -K_{\text{cart}}\delta p = -\begin{bmatrix} 170 & -150\sqrt{3} \\ -150\sqrt{3} & 470 \end{bmatrix}\begin{bmatrix} 0.01 \\ 0 \end{bmatrix}
= \begin{bmatrix} -1.70 \\ +1.5\sqrt{3} \end{bmatrix} \approx \begin{bmatrix} -1.70 \\ +2.60 \end{bmatrix}\ \text{N}
$$

**几何解释**：倾斜角为 $+30^\circ$ 的滑槽位于第一、三象限斜线上。纯水平向右拉动末端（$+x$）使其落到了 $30^\circ$ 斜坡的**右下方**（法向负侧 $\delta n = \hat n^T \delta p = -\sin 30^\circ \cdot 0.01 = -0.005\text{ m}$）。高刚度法向虚拟墙（$k_n = 620\text{ N/m}$）会沿法向 $\hat n = (-\frac{1}{2}, \frac{\sqrt{3}}{2})^T$（左上方）强力把末端推回轨道，从而分解出**竖直向上顶手**的正分力 $F_y \approx +2.60\text{ N}$，引导手指顺着 $30^\circ$ 滑槽向斜上方滑行。

**评分要点**：$R_\phi$ 与 $K_{\text{cart}}$ 解析/数值 5 分（非对角元符号错扣 2 分）；迹/行列式与正定性说明 3 分；恢复力计算 2 分 + 向上顶手的法向分解几何解释 2 分。

---

## Q2. 诱导关节刚度精确线性化与外载几何刚度项（14 分，O2）

**参考答案**

1. 将 $\tau(q) = J(q)^T F(x(q))$ 写成分量求和：$\tau_i(q) = \sum_{k=1}^{m} J_{ki}(q) F_k(x(q))$，其中 $J_{ki}(q) = \frac{\partial x_k}{\partial q_i}$。对 $q_j$ 求偏导：

$$
\frac{\partial \tau_i}{\partial q_j} = \sum_{k=1}^{m} J_{ki}(q) \sum_{l=1}^{m} \frac{\partial F_k}{\partial x_l}\frac{\partial x_l}{\partial q_j} + \sum_{k=1}^{m} \frac{\partial J_{ki}(q)}{\partial q_j} F_k(x(q))
$$

因 $F(x) = K_x(x_d - x)$，有 $\frac{\partial F}{\partial x} = -K_x$。在 $q = q_0$ 处记常向量 $F_0 = F(x(q_0))$，代入 $K_q(q_0) = -\left.\frac{\partial \tau}{\partial q}\right|_{q_0}$ 即得：

$$
K_q(q_0) = J(q_0)^T K_x J(q_0) - \left.\frac{\partial \big(J(q)^T F_0\big)}{\partial q}\right|_{q=q_0}
$$

**对称性证明**：第二项的第 $(i,j)$ 元为 $\sum_{k=1}^{m} \frac{\partial J_{ki}}{\partial q_j} F_{0,k} = \sum_{k=1}^{m} \frac{\partial^2 x_k}{\partial q_j \partial q_i} F_{0,k}$。因正运动学 $x_k(q) \in C^\infty$，由 Clairaut 二阶混合偏导交换定理 $\frac{\partial^2 x_k}{\partial q_i \partial q_j} = \frac{\partial^2 x_k}{\partial q_j \partial q_i}$，它是对称 Hessian 矩阵的线性组合，故严格对称；加上 $J^T K_x J$ 对称，整个 $K_q(q_0)$ 必为对称矩阵。∎

2. 在 $q_0 = (0, \pi/2)^T$ 处，$s_1 = 0, c_1 = 1, s_{12} = 1, c_{12} = 0$，$l_1 = l_2 = 0.20\text{ m}$：

$$
J(q_0) = \begin{bmatrix} -l_1 s_1 - l_2 s_{12} & -l_2 s_{12} \\ l_1 c_1 + l_2 c_{12} & l_2 c_{12} \end{bmatrix}
= \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}\ \text{m}
$$

- **零外载运动学映射刚度**：

$$
K_{q,\text{kin}} = \begin{bmatrix} -0.20 & 0.20 \\ -0.20 & 0.00 \end{bmatrix} \begin{bmatrix} 15 & 0 \\ 0 & 600 \end{bmatrix} \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}
= \begin{bmatrix} -3 & 120 \\ -3 & 0 \end{bmatrix} \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}
= \begin{bmatrix} 24.6 & 0.6 \\ 0.6 & 0.6 \end{bmatrix}\ \text{N·m/rad}
$$

- **含恒定外出力 $F_0 = (0, 20)^T\text{ N}$ 的完整刚度**：
  固定 $F_0 = (0, F_{0y})^T$（$F_{0y} = 20\text{ N}$），写出 $J(q)^T F_0 = \begin{bmatrix} (l_1\cos q_1 + l_2\cos(q_1+q_2)) F_{0y} \\ l_2\cos(q_1+q_2) F_{0y} \end{bmatrix}$。对 $q_1, q_2$ 求偏导并代入 $q_0 = (0, \pi/2)$（$s_1 = 0, s_{12} = 1$）：

$$
\left.\frac{\partial (J(q)^T F_0)}{\partial q}\right|_{q_0}
= \begin{bmatrix} -(l_1 s_1 + l_2 s_{12}) F_{0y} & -l_2 s_{12} F_{0y} \\ -l_2 s_{12} F_{0y} & -l_2 s_{12} F_{0y} \end{bmatrix}
= \begin{bmatrix} -0.20\times 20 & -0.20\times 20 \\ -0.20\times 20 & -0.20\times 20 \end{bmatrix}
= \begin{bmatrix} -4.0 & -4.0 \\ -4.0 & -4.0 \end{bmatrix}\ \text{N·m/rad}
$$

相减得完整关节刚度：

$$
K_q(q_0) = \begin{bmatrix} 24.6 & 0.6 \\ 0.6 & 0.6 \end{bmatrix} - \begin{bmatrix} -4.0 & -4.0 \\ -4.0 & -4.0 \end{bmatrix}
= \begin{bmatrix} 28.6 & 4.6 \\ 4.6 & 4.6 \end{bmatrix}\ \text{N·m/rad}
$$

3. 在 $q_0 = (0, 0)^T$ 且 $F_0 = (-25, 0)^T\text{ N}$（沿 $-x$ 轴向内受压指令）时，$\tau_1(q_1, 0) = -(l_1+l_2)\sin q_1 \cdot F_{0x} = +0.40 \times 25 \sin q_1 = +10\sin q_1$。故 $K_{q,11} = -\left.\frac{\partial \tau_1}{\partial q_1}\right|_0 = -10.0\text{ N·m/rad} < 0$（**负刚度**！微小侧偏 $\delta q_1 > 0$ 会产生同向正力矩 $+10\delta q_1$ 把连杆进一步推弯），对应材料力学中的**欧拉细长受压柱屈曲失稳（Euler Column Buckling）**。

**评分要点**：全导数证明 + Hessian 对称性 5 分；$K_{q,\text{kin}}$ 3 分；几何刚度矩阵与 $K_q(q_0)$ 4 分（加减号搞反扣 2 分）；负刚度符号与欧拉屈曲失稳解读 2 分。

---

## Q3. 奇异位形下运动学 OSC 自然有界性证明 vs 速度逆解爆炸（12 分，O2）

**参考答案**

1. 由 $J = U\Sigma V^T = \sigma_1 u_1 v_1^T + \sigma_2 u_2 v_2^T$（$U, V$ 正交，列向量标准正交）：
- **速度逆解**：$J^{-1} = V\Sigma^{-1}U^T = \frac{1}{\sigma_1}v_1 u_1^T + \frac{1}{\sigma_2}v_2 u_2^T$。由于 $V$ 保范数：

$$
\|\dot q_{\text{IK}}\|_2 = k_v \sqrt{\frac{(u_1^T e_x)^2}{\sigma_1^2} + \frac{(u_2^T e_x)^2}{\sigma_2^2}} \ge \frac{k_v |u_2^T e_x|}{\sigma_2} \ge \frac{k_v \epsilon}{\sigma_2} \xrightarrow{\sigma_2 \to 0^+} +\infty
$$

- **运动学 OSC**：$J^T = V\Sigma U^T = \sigma_1 v_1 u_1^T + \sigma_2 v_2 u_2^T$。对任意 $\sigma_2 \ge 0$：

$$
\|\tau_{\text{OSC}}\|_2 = \|V\Sigma U^T K_x e_x\|_2 = \sqrt{\sigma_1^2 (u_1^T K_x e_x)^2 + \sigma_2^2 (u_2^T K_x e_x)^2} \le \sigma_1 \|K_x\|_2 \|e_x\|_2 \le \sigma_1 k_{\max} E < +\infty
$$

（对 `2R` 机械臂，$\sigma_1 \le \|J\|_F = \sqrt{l_1^2 + 2l_2^2 + 2l_1 l_2 \cos q_2} \le \sqrt{(l_1+l_2)^2 + l_2^2}$，全局有上界！）∎

2. 在 $q = (0, 0)^T$ 处，当前末端位置 $x(0,0) = (0.40, 0)^T\text{ m}$，雅可比矩阵为：

$$
J(0,0) = \begin{bmatrix} 0 & 0 \\ 0.40 & 0.20 \end{bmatrix}, \qquad J(0,0)^T = \begin{bmatrix} 0 & 0.40 \\ 0 & 0.20 \end{bmatrix}
$$

- 当 $x_d = (0.45, 0)^T\text{ m}$ 时：$e_x = (0.05, 0)^T\text{ m}$，$F_d = K_x e_x = (10, 0)^T\text{ N}$，故
  $$
  \tau_{\text{OSC}} = \begin{bmatrix} 0 & 0.40 \\ 0 & 0.20 \end{bmatrix}\begin{bmatrix} 10 \\ 0 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix}\ \text{N·m}
  $$
- 当 $x_d = (0.40, 0.05)^T\text{ m}$ 时：$e_x = (0, 0.05)^T\text{ m}$，$F_d = (0, 10)^T\text{ N}$，故
  $$
  \tau_{\text{OSC}} = \begin{bmatrix} 0 & 0.40 \\ 0 & 0.20 \end{bmatrix}\begin{bmatrix} 0 \\ 10 \end{bmatrix} = \begin{bmatrix} 4.00 \\ 2.00 \end{bmatrix}\ \text{N·m}
  $$

3. **物理解释**：全伸直时两连杆与径向 $+x$ 共线，径向力完全穿过两个旋转关节轴心（力臂严格为零，即 $\hat e_r \in \ker J^T$），任何轴向拉力/压力均由连杆骨骼结构直接承受，电机既不需要也无法产生径向分力。**“死点”尴尬**：若手臂精确卡在 $q_2 = 0$ 而目标突然沿径向缩回 $(0.30, 0)^T$，由于 $e_x = (-0.10, 0)^T \in \ker J^T$，电机输出力矩仍为 $(0, 0)^T$，无法自行决定向 `elbow-up` 还是 `elbow-down` 折弯（工程上只需软件关节软限位令 $|q_2| \ge 0.03\text{ rad}$ 或叠加微小零空间/肘部偏置即可轻松破除对称死点）。

**评分要点**：SVD 双向证明与显式上界 5 分；两组数值各 2 分（共 4 分）；轴心零力臂解释 + 内缩死点说明 3 分。

---

## Q4. 无传感器外力估计、库仑摩擦死区传播与悬垂近奇异病态放大（14 分，O3）

**参考答案**

1. **良态位形 $q^{(A)} = (0, -\pi/2)^T$**：此时 $s_1 = 0, c_1 = 1, s_{12} = -1, c_{12} = 0$：

$$
J(q^{(A)}) = \begin{bmatrix} 0.20 & 0.20 \\ 0.20 & 0.00 \end{bmatrix}, \qquad
J(q^{(A)})^T = \begin{bmatrix} 0.20 & 0.20 \\ 0.20 & 0.00 \end{bmatrix}, \qquad \det(J^T) = -0.04\ \text{m}^2
$$

求逆得：

$$
J(q^{(A)})^{-T} = \frac{1}{-0.04}\begin{bmatrix} 0.00 & -0.20 \\ -0.20 & 0.20 \end{bmatrix} = \begin{bmatrix} 0.0 & 5.0 \\ 5.0 & -5.0 \end{bmatrix}\ \text{m}^{-1}
$$

竖直外力估计误差为 $\Delta \hat F_y = -\big(5.0\Delta\tau_1 - 5.0\Delta\tau_2\big)$。当 $\Delta\tau_1, \Delta\tau_2$ 取反号极值时达到最坏上界 $|\Delta \hat F_y|_{\max} = (|5.0| + |-5.0|)\tau_e = 10.0\,\tau_e$：
- ① 未补偿库仑摩擦 $\tau_e = 0.08\text{ N·m}$：$|\Delta \hat F_y|_{\max} = 10 \times 0.08 = \mathbf{0.80\text{ N}}$，折合质量 $\frac{0.80}{9.81} \times 1000 \approx \mathbf{81.5\text{ g}}$；
- ② `MS05` 摩擦补偿后 $\tau_e = 0.01\text{ N·m}$：$|\Delta \hat F_y|_{\max} = 10 \times 0.01 = \mathbf{0.10\text{ N}}$，折合质量 $\frac{0.10}{9.81} \times 1000 \approx \mathbf{10.2\text{ g}}$（正好达成 `±10 g` 空中电子秤精度！）。

2. **下垂近奇异位形 $q^{(B)} = (-\pi/2, 0.10)^T$**：此时 $s_1 = -1, c_1 = 0$，$q_1 + q_2 = -\frac{\pi}{2} + 0.10 \implies s_{12} = -\cos(0.10) \approx -0.995004,\ c_{12} = \sin(0.10) \approx 0.099833$：

$$
J(q^{(B)}) = \begin{bmatrix} 0.20(1 + \cos 0.10) & 0.20\cos 0.10 \\ 0.20\sin 0.10 & 0.20\sin 0.10 \end{bmatrix}, \qquad
\det J(q^{(B)}) = 0.04\sin(0.10) \approx 0.0039933\ \text{m}^2
$$

逆转置矩阵 $J(q^{(B)})^{-T} = \frac{1}{\det J}\begin{bmatrix} J_{22} & -J_{21} \\ -J_{12} & J_{11} \end{bmatrix}$ 的第 2 行（对应 $\hat F_y$）为：

$$
\big(J(q^{(B)})^{-T}\big)_{2,:} = \left[ -\frac{0.20\cos 0.10}{0.04\sin 0.10},\ \ \frac{0.20(1 + \cos 0.10)}{0.04\sin 0.10} \right]
\approx \begin{bmatrix} -49.83 & +99.92 \end{bmatrix}\ \text{m}^{-1}
$$

当 $\tau_e = 0.08\text{ N·m}$ 时，最坏情况竖直称重误差飙升至：

$$
|\Delta \hat F_y|_{\max} = (49.83 + 99.92) \times 0.08 = 149.75 \times 0.08 \approx \mathbf{11.98\text{ N}} \quad \Big(\text{折合 } \mathbf{1,221\text{ g} \approx 1.22\text{ kg}!!}\Big)
$$

3. **物理解释与工程对策**：手臂竖直挂直时，重物的竖直拉力几乎 100% 沿连杆轴向通过轴承骨骼直接传给底座（力臂 $\approx l_2\sin 0.10 \approx 2\text{ cm}$ 极短），相电流几乎感知不到负载重力；反过来，做逆映射除以极小力臂（$1/\sigma_{\min} \approx 111.9\text{ m}^{-1}$）会把微小的齿轮静摩擦死区放大上百倍，变成超过 1 公斤的幽灵读数！
**工程对策**：① 称重动作规划必须主动选取高可操作度且使重力方向对齐最大奇异向量的弯肘位形（如 $q_2 \approx \pm\pi/2$ 且小臂水平）；② 代码中一律使用 DLS 阻尼转置伪逆 $\hat F_{\text{ext}} = -(J J^T + \lambda_F^2 I)^{-1} J \tau_{\text{res}}$（如 $\lambda_F = 0.03\text{ m}$）封顶奇异放大倍数。

**评分要点**：$q^{(A)}$ 矩阵与两组误差（`81.5 g` vs `10.2 g`）5 分；$q^{(B)}$ 第 2 行与 `11.98 N / 1221 g` 计算 5 分；骨骼承重失明机理 + 选弯肘位形/DLS 对策 4 分。

---

## Q5. 零角加速度广义动量外力观测器推导与整定（12 分，O3）

**参考答案**

1. 对广义动量 $p(t) = M(q)\dot q$ 求时间导数，代入动力学方程 $M\ddot q = \tau + \tau_{\text{ext}} - C\dot q - g$ 与斜对称恒等式 $\dot M = C + C^T$：

$$
\dot p = \dot M(q)\dot q + M(q)\ddot q = (C + C^T)\dot q + \tau + \tau_{\text{ext}} - C\dot q - g = \tau + C(q,\dot q)^T\dot q - g(q) + \tau_{\text{ext}}
$$

再对观测器积分定义式两边关于 $t$ 求导（由微积分基本定理消去积分号）：

$$
\dot{\hat r}(t) = K_O \Big[ \dot p(t) - \big(\tau(t) + C(q,\dot q)^T\dot q(t) - g(q) + \hat r(t)\big) \Big]
= K_O \big( \tau_{\text{ext}}(t) - \hat r(t) \big) \quad \blacksquare
$$

2. **两大工程优势**：
   - **彻底免除数值角加速度 $\ddot q_{\text{diff}}$**：编码器离散位置经两次差分后高频量化噪声按 $1/\Delta t^2$（`1 kHz` 下放大 $10^6$ 倍！）淹没真实信号，而动量观测器最高只用到一阶速度 $\dot q$；
   - **免除惯量矩阵求逆 $M(q)^{-1}$**：只需正向矩阵乘法 $M(q)\dot q$ 与 $C^T\dot q$，计算开销 $O(n)$–$O(n^2)$ 极低且绝无病态求逆风险。

3. **参数整定**：
   - 截止频率 $f_c = 15\text{ Hz}$ 对应角频率增益：
     $$
     \omega_o = 2\pi f_c = 30\pi \approx \mathbf{94.25\text{ rad/s}}
     $$
   - 一阶低通系统单位阶跃响应为 $1 - e^{-\omega_o t}$。令 $1 - e^{-\omega_o t_{95\%}} = 0.95 \implies e^{-\omega_o t_{95\%}} = 0.05$：
     $$
     t_{95\%} = \frac{\ln 20}{\omega_o} = \frac{2.9957}{94.2478} \approx 0.03179\text{ s} \approx \mathbf{31.8\text{ ms}}
     $$
     （仅约 32 个控制周期即可锁定 95% 碰撞力矩！）

**评分要点**：求导消项证明（必须显式写出 $\dot M = C + C^T$ 抵消 $-C\dot q$）5 分；两大优势 3 分；$\omega_o \approx 94.25\text{ rad/s}$ 与 $t_{95\%} \approx 31.8\text{ ms}$ 各 2 分。

---

## Q6. 间接力控：串联环境刚度、虚拟穿透目标设计与高度误差鲁棒性（12 分，O5）

**参考答案**

1. 设接触稳态末端高度为 $y^*$（$y_d < y^* < y_{\text{surf}}$）。控制器向上/向下弹性力大小与海绵压缩反力平衡：

$$
F_n = k_n (y^* - y_d) = k_{\text{env}} (y_{\text{surf}} - y^*)
$$

由 $y^* - y_d = F_n / k_n$ 与 $y_{\text{surf}} - y^* = F_n / k_{\text{env}}$ 两式相加消去 $y^*$：

$$
\Delta y_d = y_{\text{surf}} - y_d = F_n \left(\frac{1}{k_n} + \frac{1}{k_{\text{env}}}\right)
\;\Longrightarrow\;
F_n = k_{\text{eq}}\,\Delta y_d, \qquad k_{\text{eq}} = \frac{k_n k_{\text{env}}}{k_n + k_{\text{env}}}
$$

2. 代入 $k_n = 600\text{ N/m}, k_{\text{env}} = 1800\text{ N/m}$，串联等效刚度刚好为精确整数：

$$
k_{\text{eq}} = \frac{600 \times 1800}{600 + 1800} = \mathbf{450\text{ N/m}}
$$

- **忽略海绵形变（刚体近似）**：设 $\Delta y_d = \frac{3.0}{600} = 0.005\text{ m} = 5.00\text{ mm}$，实际稳态正压力仅 $F_n = 450 \times 0.005 = \mathbf{2.25\text{ N}}$，产生 **$-25\%$（偏小 $0.75\text{ N}$）** 的稳态欠压偏差！
- **计入海绵刚度精确补偿**：所需虚拟穿透深度 $\Delta y_d^* = \frac{3.0}{450} = \frac{1}{150}\text{ m} \approx \mathbf{6.67\text{ mm}}$，目标坐标 $y_d^* = 0.050 - 0.00667 = \mathbf{0.04333\text{ m}}$（此时海绵下陷 $1.67\text{ mm}$，虚拟弹簧拉伸 $5.00\text{ mm}$）。

3. 台面高度波动 $|\delta y_{\text{surf}}| = 0.6\text{ mm} = 0.0006\text{ m}$ 时，$|\delta F_n| = k_{\text{eq}}|\delta y_{\text{surf}}|$：
   - **工况 A（$k_n = 600$ 擦海绵）**：$|\delta F_n| = 450 \times 0.0006 = \mathbf{0.27\text{ N}}$（完美落在 `±0.4 N` 指标内！）；
   - **工况 B（$k_n = 4000$ 擦海绵）**：$k_{\text{eq}} = \frac{4000 \times 1800}{5800} \approx 1241.38\text{ N/m}$，$|\delta F_n| \approx \mathbf{0.74\text{ N}}$（已超标近一倍）；
   - **工况 C（$k_n = 4000$ 擦刚性秤面）**：$k_{\text{eq}} \approx 4000\text{ N/m}$，$|\delta F_n| = 4000 \times 0.0006 = \mathbf{2.40\text{ N}}$（压力在 `0.6 N ~ 5.4 N` 之间剧烈跳变，直接脱开或过载震颤！）。
   **结论**：间接力控本质是“以位置偏差换恒力”，降低 $k_n$ 能从物理根源上衰减几何高度不确定性向力误差的增益增益比 $\partial F_n / \partial y_{\text{surf}} = k_{\text{eq}}$，这就是柔顺控制容忍廉价视觉/标定误差的秘密。

**评分要点**：串联推导 3 分；$k_{\text{eq}}=450$、`2.25 N (-25%)` 与 `6.67 mm` 4 分；三种工况数值（`0.27 N / 0.74 N / 2.40 N`）+ 物理解释 5 分。

---

## Q7. 竖直 2R 真机完整 OSC 单拍手算与 MIT 帧防坑契约（12 分，O1+O4）

**参考答案**

1. 在 $q = (0, \pi/2)^T$ 处，$c_1 = 1, s_1 = 0, c_{12} = 0, s_{12} = 1$：
   - 当前末端位置：$x(q) = (0.20\times 1 + 0,\ 0 + 0.20\times 1)^T = \mathbf{(0.20,\ 0.20)^T\text{ m}}$；
   - 雅可比矩阵：$J(q) = \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}\text{ m}$；
   - 当前末端线速度：
     $$
     \dot x = J(q)\dot q = \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}\begin{bmatrix} 0.5 \\ -1.0 \end{bmatrix} = \begin{bmatrix} -0.10 + 0.20 \\ 0.10 + 0.00 \end{bmatrix} = \mathbf{\begin{bmatrix} 0.10 \\ 0.10 \end{bmatrix}\text{ m/s}}
     $$

2. 笛卡尔力与关节指令力矩计算：
   - 位置误差 $e_x = x_d - x = (0.22 - 0.20,\ 0.195 - 0.20)^T = (0.02,\ -0.005)^T\text{ m}$；速度误差 $\dot e_x = 0 - \dot x = (-0.10,\ -0.10)^T\text{ m/s}$；
   - 弹簧力 $F_{\text{spring}} = (15\times 0.02,\ 600\times(-0.005))^T = (0.30,\ -3.00)^T\text{ N}$；
   - 阻尼力 $F_{\text{damp}} = (2\times(-0.10),\ 25\times(-0.10))^T = (-0.20,\ -2.50)^T\text{ N}$；
   - 总任务力 $F_{\text{task}} = (0.30 - 0.20,\ -3.00 - 2.50)^T = \mathbf{(0.10,\ -5.50)^T\text{ N}}$；
   - 映射关节力矩：$J(q)^T F_{\text{task}} = \begin{bmatrix} -0.20 & 0.20 \\ -0.20 & 0.00 \end{bmatrix}\begin{bmatrix} 0.10 \\ -5.50 \end{bmatrix} = \begin{bmatrix} -0.02 - 1.10 \\ -0.02 \end{bmatrix} = (-1.12,\ -0.02)^T\text{ N·m}$；
   - 重力补偿力矩：$\tau_g(0, \pi/2) = (1.20\cos 0 + 0.30\cos\frac{\pi}{2},\ 0.30\cos\frac{\pi}{2})^T = \mathbf{(1.20,\ 0.00)^T\text{ N·m}}$；
   - 最终总指令力矩：
     $$
     \tau_{\text{cmd}} = \begin{bmatrix} -1.12 \\ -0.02 \end{bmatrix} + \begin{bmatrix} 1.20 \\ 0.00 \end{bmatrix} = \mathbf{\begin{bmatrix} +0.08 \\ -0.02 \end{bmatrix}\text{ N·m}}
     $$

3. **MIT 帧严重事故与正确契约**：
   - 若漏改 `kp = 25.0, q_des = 0.0`，关节 2 当前在 $q_2 = \pi/2 \approx 1.57\text{ rad}$，驱动器底层将瞬间叠加一个高达 $25.0 \times (0 - 1.57) \approx -39.3\text{ N·m}$（直接顶满 `DM-J4310` 峰值力矩饱和上限 `-12.5 N·m`！）的狂暴回零力矩，小臂像捕兽夹一样猛烈甩向零位砸台面！
   - **正确赋值规范**：必须强制锁死 `kp = 0.0`（`q_des = q_now` 占位防呆）；若纯上位机阻尼则 `kd = 0.0, dq_des = 0.0`（或加底层高频增稳阻尼 `kd = 0.05, dq_des = 0.0`）；将限幅后的 `clip(tau_cmd, -tau_limit, +tau_limit)` 填入 `tau_ff`。

**评分要点**：$x, J, \dot x$ 4 分；$F_{\text{task}}, \tau_g, \tau_{\text{cmd}} = (0.08, -0.02)^T$ 5 分；MIT 捕兽夹事故定量解释 + `kp=0` 规范 3 分。

---

## Q8. 跨工作空间无源性刚度越界与安全测试矩阵（12 分，O4+O5）

**参考答案**

1. **弯肘位形 $q^{(1)} = (0, \pi/2)^T$**：$J = \begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}$。代入 $K_x = \operatorname{diag}(0, k_{\max})$：

$$
J^T K_x J = \begin{bmatrix} -0.20 & 0.20 \\ -0.20 & 0.00 \end{bmatrix}\begin{bmatrix} 0 & 0 \\ 0 & k_{\max} \end{bmatrix}\begin{bmatrix} -0.20 & -0.20 \\ 0.20 & 0.00 \end{bmatrix}
= \begin{bmatrix} 0.04\,k_{\max} & 0 \\ 0 & 0 \end{bmatrix}
$$

最大特征值为 $\lambda_{\max} = 0.04\,k_{\max} \le 45.0 \implies k_{\max}^{(1)} = \frac{45.0}{0.04} = \mathbf{1125.0\text{ N/m}}$。

2. **全展悬臂位形 $q^{(2)} = (\pi/2, 0)^T$**：此时 $s_1 = 1, c_1 = 0, s_{12} = 1, c_{12} = 0$，$J = \begin{bmatrix} -0.40 & -0.20 \\ 0.00 & 0.00 \end{bmatrix}$。代入 $K_x = \operatorname{diag}(k_{\max}, 0)$：

$$
J^T K_x J = k_{\max}\begin{bmatrix} -0.40 \\ -0.20 \end{bmatrix}\begin{bmatrix} -0.40 & -0.20 \end{bmatrix}
= k_{\max}\begin{bmatrix} 0.16 & 0.08 \\ 0.08 & 0.04 \end{bmatrix}
$$

该秩 1 对称矩阵的行列式为 $0$，因此两个特征值分别为 $\lambda_2 = 0$ 与 $\lambda_1 = \operatorname{tr}(J^T K_x J) = (0.16 + 0.04)k_{\max} = 0.20\,k_{\max}$。由 $0.20\,k_{\max} \le 45.0$ 反推得：

$$
k_{\max}^{(2)} = \frac{45.0}{0.20} = \mathbf{225.0\text{ N/m}}
$$

3. **5 倍差距的无源性陷阱解释**：$k_{\max}^{(1)} / k_{\max}^{(2)} = 1125 / 225 = \mathbf{5.0}$！因为关节等效刚度按雅可比力臂的**平方**（$\|J\|_2^2$）放大：在近端弯肘时仅大臂 $0.20\text{ m}$ 参与（$0.2^2 = 0.04\text{ m}^2$），而全展时肩关节力臂翻倍至 $0.40\text{ m}$ 且肘关节 $0.20\text{ m}$ 协同叠加（$0.4^2 + 0.2^2 = 0.20\text{ m}^2$）。在近端设 `600 N/m` 时 $\lambda_{\max}(K_q) = 24 < 45$ 稳如泰山；一伸远 $\lambda_{\max}(K_q) = 0.20 \times 600 = 120\text{ N·m/rad} \gg 45$，瞬间冲破采样延迟无源性上限引发剧烈电机自激！

4. **必过单测与实时看门狗断言表（示例）**：

| # | 检查项 | 触发条件 / 测试输入 | 预期动作 / 硬断言 |
| :---: | :--- | :--- | :--- |
| 1 | 旋转刚度对称正定测试 | 随机 $\phi \in [-\pi, \pi],\ k_t,k_n > 0$ | $\|K_{\text{cart}} - K_{\text{cart}}^T\|_F < 10^{-14}$ 且特征值等于 $\{k_t, k_n\}$ |
| 2 | 奇异点越界零爆炸测试 | $q=(0,0),\ x_d=(10.0, 0)$ | $\|\tau_{\text{OSC}}\|_\infty < 10^{-12}$，无 `NaN/Inf` |
| 3 | MIT 帧双重刚度防呆锁 | 调用 OSC 发帧接口但传入 `kp != 0` | 直接抛出 `ValueError` 拒绝下发 CAN 帧 |
| 4 | 在线无源刚度谱裁剪 | 任意位形若 $\lambda_{\max}(J^T K_{\text{cart}} J) > 0.85 K_{q,\text{crit}}$ | 自动按比例缩放 $K_{\text{cart}}$ 并打高亮告警日志 |
| 5 | 速度与通信超时看门狗 | $\|\dot q_i\| > 10\text{ rad/s}$ 或 CAN 回包超时 `> 5 ms` | 立即发送 `0xFD` 失能帧并锁死软件急停态 |
| 6 | 力估计器奇异阻尼回归 | $q_2 \in [-10^{-4}, 10^{-4}]$ 下调用 `WrenchObserver2D` | $\|\hat F_{\text{ext}}\|_2$ 平滑有界收敛，不随 $1/\sin q_2$ 发散 |

**评分要点**：$1125\text{ N/m}$ 2 分；特征值 $\{0.20 k_{\max}, 0\}$ 与 $225\text{ N/m}$ 4 分；5 倍力臂平方放大解释 2 分；6 条具体可判定单测/看门狗契约 4 分。

---

## 附：达标线解读与回炉指南

| 分数段 | 评估结论与下一步行动 |
| :--- | :--- |
| **≥ 85 分** | 二维操作空间力控与硬件边界直觉已臻纯熟！可直接跨入第三幕 [MS8](../MS8/README.md) 攻克三维 $SO(3)/SE(3)$ 姿态几何。 |
| **75 – 84 分** | 达标通过；请针对失分题对照 [notes.md](notes.md) 补齐手推细节（最常见漏点：Q2 几何刚度符号、Q4 下垂位形行向量顺序、Q8 秩 1 矩阵迹求特征值）。 |
| **< 75 分** | **严禁带病进入三维 7 轴力控！** 三维 6D OSC 的数学复杂度是二维的 3 倍以上，请先在桌面 `2R` 台架重做未吃透的 Predict-Then-Poke 实验后再重测。 |
