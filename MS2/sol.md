# MS02 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md) ｜ 核心讲义：[notes.md](notes.md) ｜ 里程碑主页：[README.md](README.md)
> **使用约定**：请先独立限时 75–90 分钟完成全卷，再逐项对照本文件严格判分。文末附达标线诊断指南。

---

## Q1. 2R 解析雅可比、行列式与奇异子空间物理图景（12 分，O1+O2）

**参考答案**

1. **解析雅可比与行列式推导**：
   记 $s_1 = \sin q_1, c_1 = \cos q_1, s_{12} = \sin(q_1+q_2), c_{12} = \cos(q_1+q_2)$。对 $p(q) = [l_1 c_1 + l_2 c_{12},\ l_1 s_1 + l_2 s_{12}]^T$ 逐分量求偏导：
   $$
   J(q) = \frac{\partial p}{\partial q} =
   \begin{bmatrix}
   -l_1 s_1 - l_2 s_{12} & -l_2 s_{12} \\
   \phantom{-}l_1 c_1 + l_2 c_{12} & \phantom{-}l_2 c_{12}
   \end{bmatrix}
   $$
   计算行列式并消去 $-l_2^2 s_{12} c_{12}$ 项：
   $$
   \begin{aligned}
   \det J(q) &= (-l_1 s_1 - l_2 s_{12})(l_2 c_{12}) - (-l_2 s_{12})(l_1 c_1 + l_2 c_{12}) \\
   &= l_1 l_2 (s_{12} c_1 - c_{12} s_1) = l_1 l_2 \sin(q_1 + q_2 - q_1) = l_1 l_2 \sin q_2
   \end{aligned}
   $$
   **与 $q_1$ 无关的几何原因**：改变肩关节角 $q_1$ 等价于将整条机械臂绕基座原点做平面刚体旋转 $R_z(q_1) \in SO(2)$，即 $J(q_1, q_2) = R_z(q_1) J(0, q_2)$。由于正交旋转矩阵保面积且 $\det R_z(q_1) = +1$，故 $\det J(q_1, q_2) = \det J(0, q_2)$ 仅取决于两连杆相对夹角 $q_2$。

2. **奇异位形与 $q_2 = 0$ 时的子空间基**：
   - 令 $\det J(q) = 0$（因 $l_1, l_2 > 0$），全部奇异位形为 $q_2 = 0$（全伸直）或 $q_2 = \pi$（全折叠），即 $q_2 = k\pi\ (k \in \mathbb{Z})$，$q_1$ 任意。
   - 当 $q_2 = 0$ 时，$s_{12} = s_1,\ c_{12} = c_1$：
     $$
     J(q_1, 0) = \begin{bmatrix} -(l_1 + l_2)s_1 & -l_2 s_1 \\ \phantom{-}(l_1 + l_2)c_1 & \phantom{-}l_2 c_1 \end{bmatrix}
     $$
     两列非零且严格共线，故 $\operatorname{rank} J = 1$。
   - **列空间 $\operatorname{Im}(J)$** 的单位基向量为切向单位矢量：
     $$
     \hat{e}_t = \begin{bmatrix} -\sin q_1 \\ \phantom{-}\cos q_1 \end{bmatrix}, \qquad \operatorname{Im}(J) = \operatorname{span}\{\hat{e}_t\}
     $$
   - **左零空间 $\ker(J^T) = \operatorname{Im}(J)^\perp$**：解 $J^T F = 0$ 得 $-s_1 F_x + c_1 F_y = 0$，单位基向量为径向单位矢量：
     $$
     \hat{e}_r = \begin{bmatrix} \cos q_1 \\ \sin q_1 \end{bmatrix}, \qquad \ker(J^T) = \operatorname{span}\{\hat{e}_r\}
     $$

3. **物理意义解读**：
   - **运动学速度盲区**：末端瞬时线速度只能落在列空间 $\operatorname{Im}(J)$（圆周切线方向 $\pm\hat{e}_t$）内，**沿连杆指向的径向 $\pm\hat{e}_r$ 瞬时线速度恒为零（一阶不可达）**——全伸直的刚性连杆无法沿自身轴线瞬时伸缩。
   - **静力学结构自锁承力**：当外部载荷或输出力 $F \in \ker(J^T)$（纯径向拉压 $F = \alpha \hat{e}_r$）时，关节力矩 $\tau = J^T F = (0, 0)^T$。这意味着径向力完全穿过两个旋转关节轴心（力臂为零），**100% 由金属连杆的拉压刚度与关节轴承径向支撑力硬抗，电机无需消耗任何电磁转矩**。

**评分要点（共 12 分）**：
- 第 1 问 **4 分**：写出正确 $J(q)$（1.5 分）；证出 $\det J = l_1 l_2 \sin q_2$（1.5 分）；用刚体旋转 $R_z(q_1)$ 解释与 $q_1$ 无关（1 分）。
- 第 2 问 **4 分**：完整给出 $q_2 = 0, \pi\pmod{2\pi}$（1 分）；答出 $\operatorname{rank} J = 1$ 及 $\operatorname{Im}(J)$、$\ker(J^T)$ 的基向量（3 分）。
- 第 3 问 **4 分**：准确指出径向速度不可达（2 分）；说清 $\ker(J^T)$ 对应零关节力矩/连杆轴承结构承力（2 分）。

---

## Q2. 虚功原理推导 $\tau = J(q)^T F$ 与桌面真机近奇异力矩反差（12 分，O3）

**参考答案**

1. **虚功原理推导与正负号辨析**：
   - **主动输出力语义**：设关节执行器力矩为 $\tau$，机械臂末端向外部环境主动施力 $F$（故环境对末端的反作用外力为 $-F$）。在准静态、无摩擦且不计重力的理想约束下，对任意无穷小关节虚位移 $\delta q \in \mathbb{R}^2$，由微分运动学知相容末端虚位移为 $\delta x = J(q)\delta q$。根据虚功原理，系统净虚功为零：
     $$
     \delta W = \tau^T \delta q + (-F)^T \delta x = \tau^T \delta q - F^T J(q)\delta q = \left(\tau - J(q)^T F\right)^T \delta q = 0
     $$
     因 $\delta q$ 任意独立，必有 $\tau - J(q)^T F = 0 \implies \mathbf{\tau = J(q)^T F}$。
   - **抗衡外部扰动力语义**：若已知外部环境对末端施加力 $F_{\text{ext}}$，则外力直接对机械臂做功 $+F_{\text{ext}}^T \delta x$，静平衡虚功方程为 $\tau_{\text{hold}}^T \delta q + F_{\text{ext}}^T \delta x = 0 \implies \mathbf{\tau_{\text{hold}} = -J(q)^T F_{\text{ext}}}$。

2. **桌面真机近伸直态（$l_1=0.20,\ l_2=0.15,\ q_1=0,\ q_2=0.02\text{ rad}$）数值计算**：
   由 $\sin 0 = 0, \cos 0 = 1, \sin 0.02 \approx 0.0200, \cos 0.02 \approx 0.9998$（精确值 $\sin 0.02 = 0.01999867,\ \cos 0.02 = 0.99980001$）：
   $$
   J(0, 0.02) = \begin{bmatrix} -0.15\sin 0.02 & -0.15\sin 0.02 \\ 0.20 + 0.15\cos 0.02 & 0.15\cos 0.02 \end{bmatrix}
   \approx \begin{bmatrix} -0.003000 & -0.003000 \\ \phantom{-}0.349970 & \phantom{-}0.149970 \end{bmatrix}\ \text{m/rad}
   $$
   转置后乘以两个工况力向量：
   - **工况 A（径向 $F^{(x)} = [20, 0]^T\text{ N}$）**：
     $$
     \tau^{(x)} = J^T \begin{bmatrix} 20 \\ 0 \end{bmatrix} \approx \begin{bmatrix} -0.003000 \times 20 \\ -0.003000 \times 20 \end{bmatrix} = \begin{bmatrix} -0.0600 \\ -0.0600 \end{bmatrix}\ \text{N·m}
     $$
     （精确值 $(-0.0600, -0.0600)\text{ N·m}$。）
   - **工况 B（切向 $F^{(y)} = [0, 20]^T\text{ N}$）**：
     $$
     \tau^{(y)} = J^T \begin{bmatrix} 0 \\ 20 \end{bmatrix} \approx \begin{bmatrix} 0.349970 \times 20 \\ 0.149970 \times 20 \end{bmatrix} = \begin{bmatrix} 6.9994 \\ 2.9994 \end{bmatrix}\ \text{N·m}
     $$
     （用四位小角近似算得 $(6.9994, 2.9994)\text{ N·m}$ 或 $(7.000, 3.000)\text{ N·m}$ 均给满分。）

3. **过载判定与物理根源**：
   - 肩关节力矩幅值比：
     $$
     \frac{|\tau_1^{(y)}|}{|\tau_1^{(x)}|} = \frac{6.9994}{0.0600} \approx \mathbf{116.7\text{ 倍}}
     $$
   - **连续运行判定**：工况 A 下 $|\tau_1| = |\tau_2| = 0.06\text{ N·m} \ll 3.5\text{ N·m}$（仅占额定转矩 $1.7\%$），可无限期冷态保持；工况 B 下虽然肘关节 $\tau_2 \approx 3.00\text{ N·m} < 3.5\text{ N·m}$ 勉强未超，但**肩关节 $\tau_1 \approx 7.00\text{ N·m}$ 高达额定连续转矩 $3.5\text{ N·m}$ 的 $200\%$**！虽未超过瞬时峰值 $12.5\text{ N·m}$，但持续数秒至数十秒即会导致 `DM-J4310` 定子绕组 $I^2 R$ 铜损（为额定发热的 $4$ 倍！）急剧升温触发过温保护。
   - **物理根源**：近伸直时径向力作用线距两转轴垂直偏距仅为 $l_2\sin 0.02 \approx 3\text{ mm}$，绝大部分力由铝合金连杆轴向承受；而切向力垂直于全臂长 $l_1 + l_2 \approx 350\text{ mm}$ 形成最长杠杆臂，全部弯矩必须由电机电磁转矩硬扛。

**评分要点（共 12 分）**：
- 第 1 问 **4 分**：虚功变分推导完整（2.5 分，漏写“对任意 $\delta q$ 成立”扣 0.5 分）；准确给出 $\tau_{\text{hold}} = -J^T F_{\text{ext}}$（1.5 分）。
- 第 2 问 **5 分**：写出 $J(0, 0.02)$（1 分）；$\tau^{(x)}$ 与 $\tau^{(y)}$ 计算正确各 2 分（容差 $\pm 0.002$）。
- 第 3 问 **3 分**：算出比值 $\approx 116.7$ 并明确指出肩关节超额定 $3.5\text{ N·m}$ 不可连续保持（2 分）；力臂长度物理对比清晰（1 分）。

---

## Q3. 正交位形 SVD 谱分解与「速度椭圆 ↔ 力椭圆」手算（15 分，O4）

**参考答案**

1. **计算 $J$、$J J^T$、奇异值 $\sigma_1, \sigma_2$ 与条件数 $\kappa(J)$**：
   在 $l_1 = l_2 = 1,\ q_1 = 0,\ q_2 = \pi/2$ 处，$s_1 = 0, c_1 = 1, s_{12} = 1, c_{12} = 0$：
   $$
   J = \begin{bmatrix} -1 & -1 \\ \phantom{-}1 & \phantom{-}0 \end{bmatrix}, \qquad
   J J^T = \begin{bmatrix} -1 & -1 \\ \phantom{-}1 & \phantom{-}0 \end{bmatrix} \begin{bmatrix} -1 & 1 \\ -1 & 0 \end{bmatrix} = \begin{bmatrix} 2 & -1 \\ -1 & 1 \end{bmatrix}
   $$
   求 $J J^T$ 的特征值：$\det(J J^T - \lambda I) = (2 - \lambda)(1 - \lambda) - 1 = \lambda^2 - 3\lambda + 1 = 0$，解得：
   $$
   \lambda_1 = \frac{3 + \sqrt{5}}{2}, \qquad \lambda_2 = \frac{3 - \sqrt{5}}{2}
   $$
   注意到黄金分割常数 $\phi = \frac{\sqrt{5} + 1}{2} \approx 1.6180$ 恰满足 $\phi^2 = \frac{6 + 2\sqrt{5}}{4} = \frac{3 + \sqrt{5}}{2}$ 且 $\phi^{-2} = \frac{3 - \sqrt{5}}{2}$，开方立得精确奇异值与条件数：
   $$
   \sigma_1 = \sqrt{\lambda_1} = \frac{\sqrt{5} + 1}{2} = \phi \approx 1.6180, \qquad
   \sigma_2 = \sqrt{\lambda_2} = \frac{\sqrt{5} - 1}{2} = \phi^{-1} \approx 0.6180
   $$
   $$
   \kappa(J) = \frac{\sigma_1}{\sigma_2} = \phi^2 = \frac{3 + \sqrt{5}}{2} \approx 2.6180
   $$

2. **速度椭圆与力椭圆半轴及正交反转关系**：
   - **速度椭圆**（$\|\dot q\|_2 \le 1 \implies \dot x^T (JJ^T)^{-1}\dot x \le 1$）：
     - 长半轴：$a_v = \sigma_1 = \phi \approx 1.6180\text{ m/s}$（沿主轴 $u_1$）；
     - 短半轴：$b_v = \sigma_2 = \phi^{-1} \approx 0.6180\text{ m/s}$（沿主轴 $u_2$）。
   - **力椭圆**（$\|\tau\|_2 \le 1 \implies F^T (JJ^T) F \le 1$）：
     - 长半轴：$a_f = \frac{1}{\sigma_2} = \phi \approx 1.6180\text{ N}$（**沿主轴 $u_2$**！）；
     - 短半轴：$b_f = \frac{1}{\sigma_1} = \phi^{-1} \approx 0.6180\text{ N}$（**沿主轴 $u_1$**！）。
   - **几何对应关系**：两椭圆共享同一组正交主轴 $\{u_1, u_2\}$，但**速度椭圆的长轴（$u_1$）严格对应力椭圆的短轴，速度椭圆的短轴（$u_2$）严格对应力椭圆的长轴**（两椭圆形状在此例中全等，但长轴朝向相差 $90^\circ$ 正交翻转）。

3. **任务空间标准正交主轴 $u_1, u_2$ 求解与验证**：
   - 对 $\lambda_1 = \frac{3+\sqrt{5}}{2}$，由 $(J J^T - \lambda_1 I)u_1 = 0$ 第一行：
     $$
     \left(2 - \frac{3 + \sqrt{5}}{2}\right) u_{1x} - u_{1y} = 0 \implies u_{1y} = \frac{1 - \sqrt{5}}{2} u_{1x} = -\phi^{-1} u_{1x}
     $$
     归一化模长 $\sqrt{1 + \phi^{-2}} = \sqrt{1 + \frac{3-\sqrt{5}}{2}} = \sqrt{\frac{5-\sqrt{5}}{2}} \approx 1.17557$，得（差一个整体正负号 $\pm$ 均代表同一主轴）：
     $$
     u_1 = \frac{1}{\sqrt{1 + \phi^{-2}}} \begin{bmatrix} -1 \\ \phi^{-1} \end{bmatrix} \approx \begin{bmatrix} -0.8507 \\ \phantom{-}0.5257 \end{bmatrix}
     \quad \big(\text{或 } [0.8507,\ -0.5257]^T\big)
     $$
   - 对 $\lambda_2 = \frac{3-\sqrt{5}}{2}$，同理 $(2 - \frac{3-\sqrt{5}}{2})u_{2x} - u_{2y} = 0 \implies u_{2y} = \phi u_{2x}$（等价于 $\phi^{-1} u_{2y} = u_{2x}$），取右手正交向得：
     $$
     u_2 = \frac{1}{\sqrt{1 + \phi^{-2}}} \begin{bmatrix} \phi^{-1} \\ 1 \end{bmatrix} \approx \begin{bmatrix} 0.5257 \\ 0.8507 \end{bmatrix}
     \quad \big(\text{或 } [-0.5257,\ -0.8507]^T\big)
     $$
   - **正交核验**：$u_1^T u_2 = \frac{-\phi^{-1} + \phi^{-1}}{1 + \phi^{-2}} = 0$ ✓。
   - **最大出力方向**：力椭圆长半轴为 $1/\sigma_2 \approx 1.6180\text{ N}$，因此**最大出力方向（长轴）严格沿 $\pm u_2 \approx \pm(0.5257, 0.8507)^T$**（大致沿基座指向末端 $(1, 1)$ 偏竖直的骨骼支撑方向）。

**评分要点（共 15 分）**：
- 第 1 问 **5 分**：$J$ 与 $J J^T$ 正确（2 分）；求出 $\sigma_1 \approx 1.6180, \sigma_2 \approx 0.6180$ 与 $\kappa \approx 2.6180$（3 分）。
- 第 2 问 **5 分**：速度椭圆与力椭圆半轴数值正确（3 分）；点明共主轴且长短轴正交互易（2 分）。
- 第 3 问 **5 分**：正确归一化算出 $u_1, u_2$（3.5 分，$\pm$ 号任取其一皆对）；验证正交并明确力椭圆长轴对应 $u_2$（1.5 分）。

---

## Q4. 机械臂各向同性构型设计（Isotropic Configuration：$\kappa(J) = 1$）（14 分，O4）

**参考答案**

1. **充要条件证明**：
   设 $J = U\Sigma V^T$，其中 $U, V \in O(2)$，$\Sigma = \operatorname{diag}(\sigma_1, \sigma_2)$。
   - 必要性：若 $\kappa(J) = \sigma_1 / \sigma_2 = 1$（非奇异 $\sigma_2 > 0$），令 $c = \sigma_1^2 = \sigma_2^2 > 0$，则 $\Sigma^2 = c I_2$，从而 $J^T J = V \Sigma^2 V^T = c V V^T = c I_2$。
   - 充分性：若存在 $c > 0$ 使 $J^T J = c I_2$，则 $J^T J$ 的两个特征值均为 $c$，即 $\sigma_1 = \sigma_2 = \sqrt{c} > 0$，故 $\kappa(J) = \sigma_1 / \sigma_2 = 1$。∎

2. **度量矩阵 $G(q) = J(q)^T J(q)$ 推导**：
   设 $J = [j_1\ \ j_2]$，利用三角恒等式 $s_1^2 + c_1^2 = 1,\ s_{12}^2 + c_{12}^2 = 1$ 及 $s_1 s_{12} + c_1 c_{12} = \cos(q_1 + q_2 - q_1) = \cos q_2$：
   - $G_{11} = \|j_1\|_2^2 = (-l_1 s_1 - l_2 s_{12})^2 + (l_1 c_1 + l_2 c_{12})^2 = l_1^2 + l_2^2 + 2 l_1 l_2 \cos q_2$；
   - $G_{12} = G_{21} = j_1^T j_2 = l_1 l_2(s_1 s_{12} + c_1 c_{12}) + l_2^2(s_{12}^2 + c_{12}^2) = l_2^2 + l_1 l_2 \cos q_2$；
   - $G_{22} = \|j_2\|_2^2 = l_2^2(s_{12}^2 + c_{12}^2) = l_2^2$。
   故：
   $$
   G(q) = J(q)^T J(q) = \begin{bmatrix} l_1^2 + l_2^2 + 2 l_1 l_2 \cos q_2 & l_2^2 + l_1 l_2 \cos q_2 \\ l_2^2 + l_1 l_2 \cos q_2 & l_2^2 \end{bmatrix}
   $$

3. **求解连杆比 $l_1 / l_2$、肘关节角 $q_2$ 与几何构型解释**：
   令 $G(q) = c I_2$，对照矩阵各元素：
   - 由 $G_{22} = c$ 得 $c = l_2^2 \implies$ **奇异值 $\sigma_1 = \sigma_2 = \sqrt{c} = l_2$**；
   - 由非对角元 $G_{12} = 0$（两列正交，因 $l_2 > 0$ 约去 $l_2$）：
     $$
     l_2 + l_1 \cos q_2 = 0 \implies \cos q_2 = -\frac{l_2}{l_1}
     $$
   - 由对角元相等 $G_{11} = G_{22} = l_2^2$，将 $l_1 \cos q_2 = -l_2$ 代入：
     $$
     l_1^2 + l_2^2 + 2 l_1 l_2 \left(-\frac{l_2}{l_1}\right) = l_2^2 \implies l_1^2 - 2 l_2^2 = 0 \implies \mathbf{\frac{l_1}{l_2} = \sqrt{2} \approx 1.4142}
     $$
   - 代回 $\cos q_2 = -\frac{1}{\sqrt{2}} = -\frac{\sqrt{2}}{2}$，在 $[-\pi, \pi]$ 内唯一解出双肘对称角：
     $$
     \mathbf{q_2 = \pm\frac{3\pi}{4}\ (\text{即 }\pm 135^\circ)}
     $$
   - **几何构型直觉**：雅可比第 1 列模长等于末端到基座距离 $r = \|p_{\text{ee}}\|_2$，第 2 列模长等于小臂长 $l_2$；两列正交意味着基座到末端的径向矢量 $p_{\text{ee}}$ 必须与小臂矢量**相互垂直**（夹角 $90^\circ$），且两列等模长要求 $r = l_2$！因此，基座 $O$、肘关节 $E$、末端 $P$ 三点恰好构成**以 $\angle OPE = 90^\circ$ 为直角、两直角边 $|OP| = |EP| = l_2$ 的等腰直角三角形**——斜边大臂 $|OE| = l_1$ 自然必须等于 $\sqrt{2} l_2$，而外偏角 $q_2$ 必为回折钝角 $\pm(180^\circ - 45^\circ) = \pm 135^\circ$！

**评分要点（共 14 分）**：
- 第 1 问 **3 分**：正反双向推导严谨。
- 第 2 问 **4 分**：$G(q)$ 四个元素全部化简正确（符号错扣 2 分）。
- 第 3 问 **7 分**：解出 $\cos q_2 = -l_2/l_1$（1.5 分）、$l_1/l_2 = \sqrt{2}$（2 分）、$q_2 = \pm 3\pi/4$ 与 $\sigma_1=\sigma_2=l_2$（1.5 分）；等腰直角三角形几何解释清晰（2 分）。

---

## Q5. Yoshikawa 可操作度 $w(q)$ 极值优化与三大工程局限（12 分，O5）

**参考答案**

1. **$w(q)$ 表达式与极值**：
   对 $2\times 2$ 方阵 $J(q)$，$\det(J J^T) = (\det J)^2 = (l_1 l_2 \sin q_2)^2$，故：
   $$
   w(q) = \sqrt{\det(J(q)J(q)^T)} = |\det J(q)| = l_1 l_2 |\sin q_2|
   $$
   当 $|\sin q_2| = 1 \iff \mathbf{q_2 = \pm\frac{\pi}{2}}$（$q_1 \in S^1$ 任意）时取得全局最大值 $\mathbf{w_{\max} = l_1 l_2}$。

2. **固定总臂展 $l_1 + l_2 = 2\text{ m}$ 下双方案定量对比**：
   - **方案甲（$l_1 = l_2 = 1\text{ m},\ q_2 = \pi/2$）**：
     $$
     w_{\text{甲}} = 1 \times 1 \times \sin\frac{\pi}{2} = \mathbf{1.0000\text{ m}^2}, \qquad \kappa_{\text{甲}} = \frac{3 + \sqrt{5}}{2} \approx \mathbf{2.6180}
     $$
   - **方案乙（$l_1 = \sqrt{2} l_2,\ l_1 + l_2 = 2 \implies l_2 = \frac{2}{\sqrt{2}+1} = 2(\sqrt{2}-1) \approx 0.8284\text{ m},\ l_1 \approx 1.1716\text{ m},\ q_2 = 3\pi/4$）**：
     此时 $\sigma_1 = \sigma_2 = l_2$，故：
     $$
     w_{\text{乙}} = \sigma_1 \sigma_2 = l_2^2 = 4(\sqrt{2} - 1)^2 = 12 - 8\sqrt{2} \approx \mathbf{0.6863\text{ m}^2}, \qquad \kappa_{\text{乙}} = \mathbf{1.0000}
     $$
   - **权衡结论**：$w(q) = \sigma_1 \sigma_2$ 度量的是速度椭圆的**总面积**（总体积），而 $\kappa(J) = \sigma_1 / \sigma_2$ 度量的是椭圆的**各向同性圆度**。方案甲虽然椭圆面积大了约 $45.7\%$，但长短轴相差 $2.62$ 倍；方案乙牺牲了约 $31.4\%$ 的最大面积（因肘部回折牺牲了部分等效臂长），换取了全方向 $1:1$ 的完美无偏力/速度传递。单纯最大化 $w(q)$ 无法约束长短轴畸变。

3. **另外两个本质工程局限**：
   - **执行器独立转矩饱和几何失配（$\ell_2$ 球 vs $\ell_\infty$ 超立方体）**：$w(q)$ 与力椭圆假设关节输入满足耦合欧氏球约束 $\tau_1^2 + \tau_2^2 \le \tau_{\max}^2$（仿佛两颗电机能互相借用电流配额），而物理硬件中每颗电机独立受限于 $|\tau_i| \le \tau_{i,\max}$（盒约束 $\|\tau\|_\infty \le \tau_{\max}$）。真实末端可行出力集是平行多面体（Force Polytope），在角点与边上的出力边界与光滑椭圆存在最高达 $\sqrt{n}$ 倍的偏差。
   - **三维 $SE(3)$ 空间 6D 雅可比物理量纲不自洽（非尺度不变性）**：对空间机械臂 $J \in \mathbb{R}^{6\times n}$，前 3 行（或后 3 行）量纲为长度 $\text{m}$（线速度），其余 3 行无量纲 $\text{rad}$（角速度）。$J J^T$ 直接将 $\text{m}^2$ 与 $1$ 相加或相乘，一旦将建模长度单位从米（$\text{m}$）改为毫米（$\text{mm}$），平移奇异值放大 $10^3$ 倍，导致 $w(q)$ 数值及最优构型随人为选定的单位制而改变。

**评分要点（共 12 分）**：
- 第 1 问 **4 分**：表达式 $l_1 l_2 |\sin q_2|$（2 分）；最优位形 $q_2 = \pm\pi/2$ 与 $w_{\max} = l_1 l_2$（2 分）。
- 第 2 问 **4 分**：准确算出方案甲 $(1.0000, 2.6180)$ 与方案乙 $(0.6863, 1.0000)$（2.5 分）；点明面积（$\sigma_1\sigma_2$）与圆度（$\sigma_1/\sigma_2$）目标冲突（1.5 分）。
- 第 3 问 **4 分**：独立电机盒式约束 $\|\tau\|_\infty$ / Force Polytope 失配（2 分）；6D 雅可比平移与旋转量纲混合/单位非不变性（2 分）。

---

## Q6. 14-bit 双编码器量化误差传播与近奇异正逆灵敏度分析（13 分，O5）

**参考答案**

1. **编码器单步量化角、标准差与笛卡尔协方差映射**：
   - 单步量化分辨率：
     $$
     \Delta q = \frac{2\pi}{16384} \approx \mathbf{3.835 \times 10^{-4}\text{ rad}}
     $$
     换算为角秒：$\frac{360 \times 3600}{16384} = \frac{1296000}{16384} \approx \mathbf{79.1''}$（角秒）。
   - 均匀量化标准差：
     $$
     \sigma_q = \frac{\Delta q}{\sqrt{12}} \approx \frac{3.8350 \times 10^{-4}}{3.4641} \approx \mathbf{1.107 \times 10^{-4}\text{ rad}}
     $$
   - 笛卡尔协方差与 SVD 的关系：
     $$
     \Sigma_x(q) = J(q)\Sigma_q J(q)^T = \sigma_q^2 J(q)J(q)^T = \sigma_q^2 U \Sigma^2 U^T = \sum_{i=1}^{2} (\sigma_q \sigma_i)^2 u_i u_i^T
     $$
     （即笛卡尔位置误差椭圆的主轴方向为 $u_i$，主轴标准差半长为 $\sigma_q \sigma_i$。）

2. **位形 $q_A = (0, \pi/2)$ 与 $q_B = (0, 0.05)$ 的奇异值与正向最大误差比**：
   已知 $l_1 = l_2 = l = 0.20\text{ m}$，半步长界 $\epsilon_q = \frac{\Delta q}{2} \approx 1.9175 \times 10^{-4}\text{ rad}$。
   - **位形 A（$q_A = (0, \pi/2)$）**：由 Q3 比例缩放 $l = 0.20\text{ m}$ 立得：
     $$
     \sigma_1(q_A) = 0.20 \phi \approx \mathbf{0.3236\text{ m/rad}}, \qquad
     \sigma_2(q_A) = 0.20 \phi^{-1} \approx \mathbf{0.1236\text{ m/rad}}
     $$
     正向最大误差上界：$\|\delta x\|_{\max}(q_A) = \sigma_1(q_A)\frac{\Delta q}{2} \approx 0.323607 \times 1.91748 \times 10^{-4}\text{ m} \approx \mathbf{62.05\,\mu\text{m}}$。
   - **位形 B（$q_B = (0, 0.05\text{ rad})$）**：
     由 Q4 度量矩阵公式，$\operatorname{tr}(J^T J) = 2l^2(1 + \cos 0.05) + l^2 = l^2(3 + 2\cos 0.05) \approx 0.04 \times (3 + 1.9976) = 0.1999\text{ m}^2$；而 $\det J = l^2 \sin 0.05 \approx 0.04 \times 0.0500 = 0.0020\text{ m}^2 \implies \sigma_2^2 \ll \sigma_1^2$。故：
     $$
     \sigma_1(q_B) \approx \sqrt{0.1999} \approx \mathbf{0.4471\text{ m/rad}}\ (\approx 0.20\sqrt{5}), \qquad
     \sigma_2(q_B) = \frac{|\det J|}{\sigma_1(q_B)} \approx \frac{0.0020}{0.4471} \approx \mathbf{0.0045\text{ m/rad}}\ (\text{精确 } 0.004472)
     $$
     正向最大误差上界：$\|\delta x\|_{\max}(q_B) = \sigma_1(q_B)\frac{\Delta q}{2} \approx 0.447079 \times 1.91748 \times 10^{-4}\text{ m} \approx \mathbf{85.73\,\mu\text{m}}$。
   - **正向最大位置量化误差比值**：
     $$
     \frac{\|\delta x\|_{\max}(q_B)}{\|\delta x\|_{\max}(q_A)} = \frac{\sigma_1(q_B)}{\sigma_1(q_A)} \approx \frac{0.4471}{0.3236} \approx \mathbf{1.3816}\quad \left(\text{趋于极限 }\frac{\sqrt{5}}{\phi} \approx 1.3820\right)
     $$
     *(注：若在附注中讨论双轴独立盒约束 $|\delta q_i| \le \Delta q/2$，角点最大误差比值为 $\frac{0.5998}{0.4472} \approx 1.3413$，同样约为 $1.3\sim 1.4$ 倍。)*

3. **正逆灵敏度本质对比与逆向噪声放大计算**：
   - **正向不爆炸原因**：正向映射 $\delta x = J(q)\delta q$ 的最坏增益是最大奇异值 $\sigma_1(q) = \|J(q)\|_2$，它在整个紧致配置空间 $T^2$ 上有严格有限几何上界 $\sqrt{(l_1+l_2)^2 + l_2^2} = \sqrt{5}l$（仅仅因为手臂伸直使切向杠杆从折臂变长了约 $38\%$，而径向灵敏度 $\sigma_2 \to 0$ 反而使径向位置对编码器误差一阶脱敏）。
   - **$q_B$ 处的条件数**：
     $$
     \kappa(J(q_B)) = \frac{\sigma_1(q_B)}{\sigma_2(q_B)} \approx \frac{0.44708}{0.004472} \approx \mathbf{99.98}\ (\approx 100)
     $$
   - **逆向 $0.1\text{ mm}$ 径向测量抖动诱发的关节跳变**：
     在 $q_B = (0, 0.05)$ 处：
     $$
     J(q_B) = \begin{bmatrix} -0.20\sin 0.05 & -0.20\sin 0.05 \\ 0.20(1 + \cos 0.05) & 0.20\cos 0.05 \end{bmatrix}
     \approx \begin{bmatrix} -0.01000 & -0.01000 \\ \phantom{-}0.39975 & \phantom{-}0.19975 \end{bmatrix}, \quad \det J(q_B) \approx 0.00200
     $$
     求逆左乘径向扰动 $\delta x_{\text{meas}} = (10^{-4}, 0)^T\text{ m}$：
     $$
     \delta q = J(q_B)^{-1}\begin{bmatrix} 10^{-4} \\ 0 \end{bmatrix} = \frac{1}{\det J}\begin{bmatrix} \phantom{-}J_{22} & -J_{12} \\ -J_{21} & \phantom{-}J_{11} \end{bmatrix}\begin{bmatrix} 10^{-4} \\ 0 \end{bmatrix}
     \approx \frac{10^{-4}}{0.00200}\begin{bmatrix} \phantom{-}0.19975 \\ -0.39975 \end{bmatrix} \approx \begin{bmatrix} +0.0100 \\ -0.0200 \end{bmatrix}\ \text{rad}
     $$
     其中肘关节跳变幅值 $|\delta q_2| \approx 0.0200\text{ rad}$（约 $1.15^\circ$），折合 `14-bit` 编码器脉冲步数为：
     $$
     N_{\text{counts}} = \frac{0.0200}{3.835 \times 10^{-4}} \approx \mathbf{52.1\text{ 个编码器计数步}}
     $$
     （向量欧氏范数 $\|\delta q\|_2 \approx 0.0224\text{ rad}$，折合 $\mathbf{58.3}$ 个计数步！）区区 $0.1\text{ mm}$ 的径向噪声因为撞上了 $1/\sigma_2 \approx 223.6\text{ rad/m}$ 的病态逆增益，瞬间激发出五十多个脉冲的剧烈关节抽搐！

**评分要点（共 13 分）**：
- 第 1 问 **3 分**：$\Delta q \approx 3.835\times 10^{-4}\text{ rad}\ (79.1'')$ 与 $\sigma_q \approx 1.107\times 10^{-4}\text{ rad}$（2 分）；$\Sigma_x = \sigma_q^2 U\Sigma^2 U^T$（1 分）。
- 第 2 问 **5 分**：两组 $(\sigma_1, \sigma_2)$ 数值正确（2.5 分）；算出微米级误差与比值 $\approx 1.3816$（2.5 分）。
- 第 3 问 **5 分**：解释正向受 $\sigma_1$ 有界控制不爆炸（1.5 分）；算出 $\kappa \approx 100$（1 分）；正确算出 $\delta q \approx (+0.0100, -0.0200)^T\text{ rad}$ 及约 $52$（或模长 $58$）个编码器步数（2.5 分）。

---

## Q7. 空间雅可比 $J_s(q)$ 与点速度雅可比 $\frac{\partial p}{\partial q}$ 的坐标架变换陷阱（10 分，O1）

**参考答案**

1. **$6\times 2$ 空间雅可比 $J_s(q)$ 与 $q = (0, \pi/2)$ 数值子矩阵**：
   在任意位形 $q$ 下，两旋转轴方向均为 $\omega_1 = \omega_2' = (0, 0, 1)^T$：
   - 关节 1 轴恒过世界系原点 $a_1 = (0, 0, 0)^T \implies v_1 = -\omega_1 \times a_1 = (0, 0, 0)^T$；
   - 关节 2 当前轴过肘点 $a_2'(q) = (l_1\cos q_1,\ l_1\sin q_1,\ 0)^T \implies v_2'(q) = -(0,0,1)^T \times (l_1 c_1, l_1 s_1, 0)^T = (l_1\sin q_1,\ -l_1\cos q_1,\ 0)^T$。
   故 $J_s(q)$ 为：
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
   代入 $l_1 = l_2 = 1,\ q = (0, \pi/2)$（$\sin 0 = 0, \cos 0 = 1$），第 4、5 行构成的 $xy$ 子矩阵为：
   $$
   J_{s, xy}(0, \pi/2) = \begin{bmatrix} 0 & \phantom{-}0 \\ 0 & -1 \end{bmatrix}
   \neq \frac{\partial p}{\partial q}(0, \pi/2) = \begin{bmatrix} -1 & -1 \\ \phantom{-}1 & \phantom{-}0 \end{bmatrix}
   $$

2. **刚体运动学物理解释与精确转换验证**：
   - **物理含义差异**：空间运动旋量 $\mathcal{V}_s = (\omega_s, v_s)^T = J_s(q)\dot q$ 中的 $v_s$ **不是末端坐标系原点 $p_{\text{ee}}$ 的移动速度**，而是将末端连杆视作充满全空间的无限大刚体时，**当前瞬时恰好重合于空间固定系 $\{s\}$ 原点 $(0,0,0)$ 的那个刚体点的线速度**！（例如只动关节 1 时，末端刚体绕原点纯转动，位于原点处的点速度自然为 $0$，所以 $J_{s,xy}$ 第 1 列全为零！）
   - **刚体速度场转换公式**：空间点 $p_{\text{ee}}$ 的真实线速度等于原点处刚体点速度叠加上绕该点转动的叉乘牵连速度：
     $$
     \dot p_{\text{ee}} = v_s + \omega_s \times p_{\text{ee}}(q)
     \implies
     \frac{\partial p_{\text{ee}}}{\partial q} = J_{s, v}(q) - [p_{\text{ee}}(q)]\, J_{s, \omega}(q)
     $$
   - **数值代入还原**：在 $q = (0, \pi/2)$ 处，末端位于 $p_{\text{ee}} = (1, 1, 0)^T$，而两列的角速度均为 $\omega_{s, i} = \hat{z} = (0, 0, 1)^T$。计算牵连项：
     $$
     \hat{z} \times p_{\text{ee}} = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix} \times \begin{bmatrix} 1 \\ 1 \\ 0 \end{bmatrix} = \begin{bmatrix} -1 \\ \phantom{-}1 \\ \phantom{-}0 \end{bmatrix}
     $$
     将其分别加到 $J_{s, xy}(0, \pi/2)$ 的两列上：
     - 第 1 列：$\begin{bmatrix} 0 \\ 0 \end{bmatrix} + \begin{bmatrix} -1 \\ 1 \end{bmatrix} = \begin{bmatrix} -1 \\ \phantom{-}1 \end{bmatrix}$；
     - 第 2 列：$\begin{bmatrix} 0 \\ -1 \end{bmatrix} + \begin{bmatrix} -1 \\ 1 \end{bmatrix} = \begin{bmatrix} -1 \\ \phantom{-}0 \end{bmatrix}$。
     拼合得 $\begin{bmatrix} -1 & -1 \\ 1 & 0 \end{bmatrix} = \frac{\partial p}{\partial q}(0, \pi/2)$，**精确还原**！∎

**评分要点（共 10 分）**：
- 第 1 问 **4 分**：$J_s(q)$ 一般式正确（2.5 分）；算出 $J_{s,xy}(0,\pi/2) = \begin{bmatrix} 0 & 0 \\ 0 & -1 \end{bmatrix}$（1.5 分）。
- 第 2 问 **6 分**：准确点破 $v_s$ 是“流经世界系原点 $(0,0,0)$ 的刚体点速度”（3 分）；写出 $v_s + \omega_s \times p_{\text{ee}}$ 并完成两列数值还原（3 分）。

---

## Q8. 中心有限差分最优步长推导与 MuJoCo 雅可比对账契约（12 分，O1）

**参考答案**

1. **二阶中心差分公式与 $O(\epsilon^2)$ 截断误差证明**：
   - 第 $j$ 列近似公式（$e_j$ 为第 $j$ 个标准基向量）：
     $$
     J_{\text{fd}, :, j}(q) = \frac{f(q + \epsilon e_j) - f(q - \epsilon e_j)}{2\epsilon}
     $$
   - 对光滑函数沿 $q_j$ 做三阶 Taylor 展开：
     $$
     \begin{aligned}
     f(q + \epsilon e_j) &= f(q) + \epsilon \frac{\partial f}{\partial q_j} + \frac{\epsilon^2}{2}\frac{\partial^2 f}{\partial q_j^2} + \frac{\epsilon^3}{6}\frac{\partial^3 f}{\partial q_j^3} + O(\epsilon^4) \\
     f(q - \epsilon e_j) &= f(q) - \epsilon \frac{\partial f}{\partial q_j} + \frac{\epsilon^2}{2}\frac{\partial^2 f}{\partial q_j^2} - \frac{\epsilon^3}{6}\frac{\partial^3 f}{\partial q_j^3} + O(\epsilon^4)
     \end{aligned}
     $$
     两式相减除以 $2\epsilon$，二阶导数偶次项 $\frac{\epsilon^2}{2}\frac{\partial^2 f}{\partial q_j^2}$ **精确相消**：
     $$
     \frac{f(q + \epsilon e_j) - f(q - \epsilon e_j)}{2\epsilon} - \frac{\partial f}{\partial q_j}(q) = \frac{\epsilon^2}{6}\frac{\partial^3 f}{\partial q_j^3}(q) + O(\epsilon^4) = O(\epsilon^2)
     $$
     相比前向差分 $\frac{f(q+\epsilon e_j)-f(q)}{\epsilon}$ 的 $O(\epsilon)$ 误差，中心差分在仅多一次函数求值的代价下将收敛阶提升了一整阶（例如 $\epsilon = 10^{-6}$ 时截断误差从 $10^{-6}$ 直降至 $10^{-12}$ 量级）。

2. **最优步长 $\epsilon^*$ 极值推导与 $\epsilon = 10^{-14}$ 恶化分析**：
   - 对 $E(\epsilon) = C_1 \epsilon^2 + C_2 \epsilon_{\text{mach}} \epsilon^{-1}$ 关于 $\epsilon > 0$ 求一阶导数并令其为零：
     $$
     \frac{\mathrm{d}E}{\mathrm{d}\epsilon} = 2 C_1 \epsilon - \frac{C_2 \epsilon_{\text{mach}}}{\epsilon^2} = 0
     \implies
     \epsilon^* = \left(\frac{C_2}{2 C_1}\right)^{1/3} \epsilon_{\text{mach}}^{1/3}
     $$
     代入 $\epsilon_{\text{mach}} \approx 2.22 \times 10^{-16}$ 且 $C_1, C_2 \sim O(1)$，得最优步长量级与最小总误差量级：
     $$
     \epsilon^* \sim \epsilon_{\text{mach}}^{1/3} \approx \mathbf{6 \times 10^{-6}}\ (\text{工程常取 } 10^{-6}), \qquad
     E(\epsilon^*) \sim \epsilon_{\text{mach}}^{2/3} \approx \mathbf{3.7 \times 10^{-11}}
     $$
   - **若误取 $\epsilon = 10^{-14}$**：函数值 $f(q \pm 10^{-14} e_j)$ 的前 14 位有效十进制数字完全相同，相减发生**灾难性有效数字抵消（Catastrophic Cancellation）**，舍入误差上界飙升至 $\frac{\epsilon_{\text{mach}}}{\epsilon} \approx \frac{2.22 \times 10^{-16}}{10^{-14}} \approx \mathbf{2.2 \times 10^{-2}}$（实测典型误差落在 $10^{-3} \sim 10^{-2}$ 量级，比 $\epsilon = 10^{-6}$ 时的 $\sim 10^{-11}$ 恶化了约 **8 个数量级**），导致完全正确的解析雅可比单测直接报错失败！

3. **MuJoCo `mj_jacSite` 前置调用铁律与 5 条黄金不变量断言**：
   - **前置必调函数**：修改 `data.qpos` 后，调用 `mujoco.mj_jacSite` 之前**必须先调用 `mujoco.mj_kinematics(model, data)`（以及 `mujoco.mj_comPos(model, data)`，或直接一步调用完整前向管道 `mujoco.mj_forward(model, data)`）**！注：在 MuJoCo C 引擎内部，`mj_jac` 计算旋转轴叉乘依赖子树质心/全局轴向缓存（稳妥起见单测中推荐调 `mujoco.mj_forward(model, data)` 或 `mj_kinematics` + `mj_comPos`）；若完全不调前向更新，`data.site_xpos` 与关节全局轴向仍停留在旧帧或全零初值，算出的 `jacp` 完全错误！
   - **5 条核心数值不变量断言**：
     1. **中心差分一致性**：100 组随机 $q$ 下 `norm(J_ana(q) - J_fd(q, eps=1e-6), 'fro') < 1e-8`；
     2. **MuJoCo 跨引擎黄金一致性**：100 组随机 $q$ 经 `mj_forward` 后，`norm(J_ana(q) - jacp[:2, :], 'fro') < 1e-8`；
     3. **空间雅可比转换一致性**：验证 `norm(J_ana(q) - (Js_v[:2, :] - cross_z_matrix(p_ee) @ Js_w), 'fro') < 1e-12`；
     4. **虚功伴随内积恒等式（Adjoint Duality Invariant）**：随机采样 $\dot q \in \mathbb{R}^2$ 与 $F \in \mathbb{R}^2$，断言机械功率严格守恒 `abs(np.dot(F, J @ dq) - np.dot(static_torque(q, F), dq)) < 1e-12`；
     5. **SVD 椭圆对偶与奇异降秩断言**：非奇异点处验证力椭圆长短轴乘积与速度椭圆长短轴乘积互为倒数 `(s1 * s2) * (f_major * f_minor) == pytest.approx(1.0)`；在 $q_2 \in \{0, \pi\}$ 处断言 `manipulability(q) < 1e-12` 且径向力 `static_torque([q1, 0], [cos(q1), sin(q1)])` 范数 `< 1e-12`。

**评分要点（共 12 分）**：
- 第 1 问 **4 分**：中心差分公式（1.5 分）；Taylor 三阶展开消偶次项得 $\frac{\epsilon^2}{6}f'''$（2.5 分）。
- 第 2 问 **4 分**：求导解出 $\epsilon^* \sim \epsilon_{\text{mach}}^{1/3} \approx 6\times 10^{-6}$ 与 $E_{\min} \sim \epsilon_{\text{mach}}^{2/3} \approx 10^{-11}$（3 分）；算出 $\epsilon=10^{-14}$ 时误差恶化至 $\sim 10^{-2}$ 量级（1 分）。
- 第 3 问 **4 分**：点明前置调用 `mj_forward` / `mj_kinematics` 及惰性缓存原因（1.5 分）；5 条断言具体深刻且覆盖多维度不变量（2.5 分，每条 0.5 分）。

---

## 附：达标线解读与复盘行动指南

| 得分档位 | 诊断结论与下一步行动 |
| :---: | :--- |
| **90 – 100 分** | **炉火纯青**。SVD 正交倒数对偶、虚功原理与旋量参考点变换已融会贯通，可直接进军 `MS03` 3R 冗余臂阻尼伪逆（DLS）与零空间投影。 |
| **75 – 89 分** | **准予进入 `MS03`**，但请针对失分点补齐直觉：若失分在 **Q6**，务必用 Python 画一遍 $q_2 \to 0$ 时 $\sigma_1(q)$ 与 $1/\sigma_2(q)$ 的双对数曲线；若失分在 **Q7**，重读 [notes.md](notes.md) §1.2 关于空间旋量原点速度的图解。 |
| **< 75 分** | **暂停推进，切勿跳过奇异谱直觉硬写 `MS03`！** `MS03` 的 DLS 滤波因子 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2}$ 与 `MS07` 的二维操作空间阻抗控制完全建立在本卷 Q1–Q4 的谱分解与虚功对偶之上。请结合 MuJoCo 施力实验重新推演一遍椭圆对偶后再测。 |
