# MS03 考题参考答案与评分要点

> 配套试卷见 [exam.md](exam.md)，核心讲义见 [notes.md](notes.md)。**请务必先独立闭卷限时 90 分钟完成作答，再对照本文件逐题批改。**文末附有达标线诊断指南。

---

## Q1. DLS IK 的变分推导与奇异值谱滤波分析（12 分，M3.2）

**参考答案**

1. **变分推导与唯一性**：
   展开目标泛函 $\phi(\dot q) = (J\dot q - v)^T(J\dot q - v) + \lambda^2 \dot q^T \dot q = \dot q^T(J^T J + \lambda^2 I_n)\dot q - 2 v^T J \dot q + v^T v$。
   对 $\dot q$ 求梯度与海森矩阵：
   $$
   \nabla_{\dot q}\phi(\dot q) = 2(J^T J + \lambda^2 I_n)\dot q - 2 J^T v, \qquad
   \nabla^2_{\dot q}\phi(\dot q) = 2(J^T J + \lambda^2 I_n)
   $$
   对任意非零向量 $z \in \mathbb{R}^n$，$z^T(J^T J + \lambda^2 I_n)z = \|Jz\|_2^2 + \lambda^2\|z\|_2^2 \ge \lambda^2\|z\|_2^2 > 0$（因 $\lambda > 0$）。故海森矩阵严格对称正定，$\phi(\dot q)$ 为 $\mathbb{R}^n$ 上的强凸函数，一阶驻点条件 $\nabla_{\dot q}\phi = 0$ 给出唯一全局极小解：
   $$
   (J^T J + \lambda^2 I_n)\dot q = J^T v \quad \Longrightarrow \quad \dot q = (J^T J + \lambda^2 I_n)^{-1} J^T v
   $$

2. **SVD 奇异方向增益与极值证明**：
   将 $J = U\Sigma V^T$ 代入，Moore-Penrose 伪逆对非零奇异值方向的增益为 $g_{\text{MP}}(\sigma_i) = \frac{1}{\sigma_i}$；DLS 伪逆在所有第 $i$ 奇异方向上的标量滤波增益为：
   $$
   g_{\text{DLS}}(\sigma_i) = \frac{\sigma_i}{\sigma_i^2 + \lambda^2} \quad (\sigma_i \ge 0)
   $$
   对 $\sigma \ge 0$ 求一阶导数：
   $$
   \frac{d g_{\text{DLS}}}{d\sigma} = \frac{(\sigma^2 + \lambda^2) - \sigma(2\sigma)}{(\sigma^2 + \lambda^2)^2} = \frac{\lambda^2 - \sigma^2}{(\sigma^2 + \lambda^2)^2}
   $$
   当 $\sigma \in [0, \lambda)$ 时导数 $>0$ 单调递增；当 $\sigma \in (\lambda, +\infty)$ 时导数 $<0$ 单调递减。因此在临界奇异值 **$\sigma^* = \lambda$** 处取得全局唯一最大值：
   $$
   g_{\max} = g_{\text{DLS}}(\lambda) = \frac{\lambda}{\lambda^2 + \lambda^2} = \frac{1}{2\lambda}
   $$
   当逼近奇异位形 $\sigma_i \to 0$ 时，$g_{\text{MP}}(\sigma_i) = 1/\sigma_i \to +\infty$ 引发关节角速度爆炸；而 $g_{\text{DLS}}(\sigma_i) \approx \sigma_i/\lambda^2 \to 0$，平滑关断不可达方向的病态放大，且全程受限于上界 $\frac{1}{2\lambda}$。

3. **数值核算与物理代价**：
   代入 $\sigma_i = 0.01,\ \lambda = 0.1$：
   - 精确伪逆增益：$g_{\text{MP}} = \frac{1}{0.01} = \mathbf{100.0}$；
   - DLS 增益：$g_{\text{DLS}} = \frac{0.01}{0.01^2 + 0.1^2} = \frac{0.01}{0.0101} = \frac{100}{101} \approx \mathbf{0.9901}$（压缩了超 100 倍！）；
   - 实际产生的该方向末端速度为 $\sigma_i g_{\text{DLS}}(\sigma_i) (u_i^T v) = \frac{\sigma_i^2}{\sigma_i^2 + \lambda^2}(u_i^T v) = \frac{1}{101}(u_i^T v)$，故相对期望速度的衰减率为：
     $$
     1 - \frac{\sigma_i^2}{\sigma_i^2 + \lambda^2} = \frac{\lambda^2}{\sigma_i^2 + \lambda^2} = \frac{0.01}{0.0101} = \frac{100}{101} \approx \mathbf{99.01\%}
     $$
   **物理代价**：DLS 本质上是用**奇异方向的主任务跟踪精度/瞬时带宽换取关节速度范数有界**——$\lambda$ 越大越平顺安全，但末端跟踪相位滞后与稳态偏差越大。

**评分要点**：第 1 问 4 分（梯度推导 2 分，严格正定可逆性说明 2 分）；第 2 问 5 分（两增益表达式 2 分，求导证 $\sigma^*=\lambda$ 及 $g_{\max}=1/(2\lambda)$ 2 分，$\sigma\to 0$ 极限对比 1 分）；第 3 问 3 分（两增益数值 1.5 分，衰减率 $99.01\%$ 与物理代价阐述 1.5 分）。

---

## Q2. Push-Through 对偶恒等式与 $m < n$ vs $m > n$ 计算复杂度抉择（12 分，M3.2）

**参考答案**

1. **纯矩阵代数证明**：
   由矩阵乘法分配律与结合律直接检验：
   $$
   (J^T J + \lambda^2 I_n) J^T = J^T J J^T + \lambda^2 J^T = J^T (J J^T + \lambda^2 I_m)
   $$
   因为 $\lambda > 0$，对任意 $x \neq 0$ 有 $x^T(J^T J + \lambda^2 I_n)x = \|Jx\|_2^2 + \lambda^2\|x\|_2^2 > 0$，对任意 $y \neq 0$ 有 $y^T(J J^T + \lambda^2 I_m)y = \|J^T y\|_2^2 + \lambda^2\|y\|_2^2 > 0$，故 $(J^T J + \lambda^2 I_n) \in \mathbb{R}^{n\times n}$ 与 $(J J^T + \lambda^2 I_m) \in \mathbb{R}^{m\times m}$ 均对称正定且严格可逆。
   在上述恒等式两端同时左乘 $(J^T J + \lambda^2 I_n)^{-1}$、右乘 $(J J^T + \lambda^2 I_m)^{-1}$，立即得到：
   $$
   J^T (J J^T + \lambda^2 I_m)^{-1} = (J^T J + \lambda^2 I_n)^{-1} J^T \qquad \blacksquare
   $$

2. **维度与 Cholesky 计算量决策**：
   左式需对 $n\times n$ 矩阵做 Cholesky 分解（约 $\frac{1}{3}n^3$），右式需对 $m\times m$ 矩阵做 Cholesky 分解（约 $\frac{1}{3}m^3$）：
   - **场景 A（全身人形单手控制，$m=6 < n=28$，欠定冗余）**：**必选右式** $J^T(JJ^T + \lambda^2 I_6)^{-1}v$！分解 $6\times 6$ 对比分解 $28\times 28$，Cholesky 分解浮点运算量之比为 $(28/6)^3 = 21952 / 216 \approx \mathbf{101.6\text{ 倍}}$（即使计入构造 $JJ^T$ 的 $m^2 n$ 开销，整体仍快一个数量级以上）。
   - **场景 B（单关节系统辨识，$m=1000 > n=4$，超定回归）**：**必选左式** $(J^T J + \lambda^2 I_4)^{-1} J^T v$！分解 $4\times 4$ 对比分解 $1000\times 1000$，Cholesky 运算量相差 $(1000/4)^3 = \mathbf{1.5625 \times 10^7\text{ 倍}}$（超过一千万倍，且右式还会放大病态条件数并耗尽高速缓存）。

3. **3R 全伸直奇异位形手算**：
   在 $q = (0, 0, 0)$、$l_1=l_2=l_3=1$ 时，$\theta_1 = \theta_{12} = \theta_{123} = 0$，故 $\sin = 0, \cos = 1$：
   $$
   J(0,0,0) = \begin{bmatrix} 0 & 0 & 0 \\ 3 & 2 & 1 \end{bmatrix} \quad (\operatorname{rank} J = 1,\ \text{径向 } x \text{ 速度完全丢失})
   $$
   取 $\lambda = 1$，用低维右式计算 $2\times 2$ 正则化 Gram 矩阵：
   $$
   J J^T + \lambda^2 I_2 = \begin{bmatrix} 0 & 0 \\ 0 & 3^2 + 2^2 + 1^2 \end{bmatrix} + \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} 1 & 0 \\ 0 & 15 \end{bmatrix}
   $$
   对角阵求逆立得 $(J J^T + I_2)^{-1} = \operatorname{diag}(1, \frac{1}{15})$，故：
   $$
   J^\# = J^T (J J^T + I_2)^{-1} = \begin{bmatrix} 0 & 3 \\ 0 & 2 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} 1 & 0 \\ 0 & \frac{1}{15} \end{bmatrix} = \begin{bmatrix} 0 & \frac{3}{15} \\ 0 & \frac{2}{15} \\ 0 & \frac{1}{15} \end{bmatrix} = \begin{bmatrix} 0 & \frac{1}{5} \\ 0 & \frac{2}{15} \\ 0 & \frac{1}{15} \end{bmatrix}
   $$
   （可见对不可达径向指令 $v_x$ 输出严格为 $0$，对切向指令 $v_y$ 按力臂 $3:2:1$ 加权平顺分配！）

**评分要点**：第 1 问证明 4 分（漏写正定可逆性说明扣 1 分）；第 2 问两个场景选择与立方量级对比 4 分（每场景 2 分）；第 3 问写出 $J$ 1.5 分、算出 $JJ^T+I_2 = \operatorname{diag}(1,15)$ 及最终分数矩阵 $J^\#$ 2.5 分。

---

## Q3. Newton-Raphson 迭代 IK 手算、步长失控与 DLS 修正对比（14 分，M3.3）

**参考答案**

1. **Newton-Raphson 单步更新公式**：
   定义位置残差 $e^{(k)} = p^* - f(q^{(k)})$，一阶泰勒展开给出：
   $$
   q^{(k+1)} = q^{(k)} + \Delta q_{\text{NR}}, \qquad \Delta q_{\text{NR}} = J^{\dagger}(q^{(k)})\,e^{(k)} \quad (\text{方阵非奇异时 } J^\dagger = J^{-1})
   $$

2. **初值 $q^{(0)} = (0.3, 0.3)^T$ 逐步手算**（$\theta_1 = 0.3,\ \theta_{12} = 0.6$）：
   - 正运动学末端位置：
     $$
     f(q^{(0)}) = \begin{bmatrix} \cos 0.3 + \cos 0.6 \\ \sin 0.3 + \sin 0.6 \end{bmatrix} \approx \begin{bmatrix} 0.955336 + 0.825336 \\ 0.295520 + 0.564642 \end{bmatrix} \approx \mathbf{\begin{bmatrix} 1.7807 \\ 0.8602 \end{bmatrix}}
     $$
   - 位置残差：
     $$
     e^{(0)} = p^* - f(q^{(0)}) \approx \begin{bmatrix} 1 - 1.7807 \\ 1 - 0.8602 \end{bmatrix} = \mathbf{\begin{bmatrix} -0.7807 \\ 0.1398 \end{bmatrix}}
     $$
   - 雅可比矩阵与行列式：
     $$
     J(q^{(0)}) = \begin{bmatrix} -s_1 - s_{12} & -s_{12} \\ c_1 + c_{12} & c_{12} \end{bmatrix} \approx \mathbf{\begin{bmatrix} -0.8602 & -0.5646 \\ 1.7807 & 0.8253 \end{bmatrix}}, \qquad
     \det J(q^{(0)}) = l_1 l_2 \sin q_2 = \sin 0.3 \approx \mathbf{0.2955}
     $$
   - 全步长牛顿增量：
     $$
     \Delta q_{\text{NR}} = J(q^{(0)})^{-1} e^{(0)} = \frac{1}{0.29552}\begin{bmatrix} 0.82534 & 0.56464 \\ -1.78067 & -0.86016 \end{bmatrix} \begin{bmatrix} -0.78067 \\ 0.13984 \end{bmatrix} \approx \mathbf{\begin{bmatrix} -1.9131 \\ 4.2970 \end{bmatrix}}\text{ rad}
     $$
     *（注：若中途保留 4 位小数手算得 $(-1.91, 4.30)\text{ rad}$ 同样给满分。）*

3. **物理合理性与失控机理分析**：
   **极不合理**！$\Delta q_2 \approx 4.30\text{ rad} \approx 246^\circ > \pi$，一步迭代就跨过了大半个圆周，把肘关节从微弯 $0.3\text{ rad}$ 猛甩到反向折叠之后。原因在于：虽然 $\det J \approx 0.2955 \neq 0$，但初始点距目标高达 $\|e^{(0)}\|_2 \approx 0.793\text{ m}$（接近单杆全长），且 $q_2 = 0.3\text{ rad}$ 偏伸直导致径向奇异值较小（$\sigma_2 \approx 0.134$），一阶切平面近似在如此大的残差跨度上完全失效。若进一步进入真奇异邻域 $q_2 \to 0$，则 $\det J = \sin q_2 \to 0,\ \sigma_2 \to 0$，$J^{-1}$ 增益 $1/\sigma_2 \to \infty$，步长将趋于无穷大并完全被病态奇异方向绑架，引发剧烈震荡或发散。

4. **同点位 $\lambda = 0.5$ 的 DLS 更新步对比与工程对策**：
   计算 $J J^T + 0.5^2 I_2$：
   $$
   J J^T = \begin{bmatrix} (-0.8602)^2 + (-0.5646)^2 & (-0.8602)(1.7807) + (-0.5646)(0.8253) \\ -1.9977 & 1.7807^2 + 0.8253^2 \end{bmatrix} \approx \begin{bmatrix} 1.0587 & -1.9977 \\ -1.9977 & 3.8520 \end{bmatrix}
   $$
   加上 $\lambda^2 I_2 = \operatorname{diag}(0.25, 0.25)$ 得 $A = \begin{bmatrix} 1.3087 & -1.9977 \\ -1.9977 & 4.1020 \end{bmatrix}$，$\det A \approx 1.3775$。求解 $A z = e^{(0)}$ 得 $z \approx [-0.3910,\ 0.1404]^T$，再左乘 $J^T$：
   $$
   \Delta q_{\text{DLS}} = J^T (J J^T + 0.25 I_2)^{-1} e^{(0)} \approx \mathbf{\begin{bmatrix} 0.0458 \\ 0.3734 \end{bmatrix}}\text{ rad} \quad (\|\Delta q_{\text{DLS}}\|_2 \approx 0.3762\text{ rad} \approx 21.6^\circ)
   $$
   步长范数从失控的 $4.70\text{ rad}$ 瞬间驯服至温和合理的 $0.38\text{ rad}$，且引导肘关节正方向弯曲脱离近伸直区！
   **工程对策**（任答两项满分）：① **DLS / Levenberg-Marquardt 自适应阻尼**（随残差或奇异度动态调 $\lambda$）；② **关节步长信赖域裁剪（Step Clamping）**（若 $\|\Delta q\|_\infty > \Delta q_{\max}$ 如 $0.2\text{ rad}$，等比例缩放 $\Delta q$）；③ **Armijo 回溯线搜索（Backtracking Line Search）**（选步长因子 $\alpha \in (0,1]$ 确保真非线性残差 $\|p^* - f(q + \alpha\Delta q)\|_2 < \|e^{(k)}\|_2$）；④ **任务空间目标插值（Waypoint Clamping）**（把远距离 $e^{(0)}$ 截断为 $\le 0.05\text{ m}$ 的局部引导点）。

**评分要点**：第 1 问 2 分；第 2 问 5 分（$f, e, J, \det J$ 各 1 分，$\Delta q_{\text{NR}}$ 1 分，允许手算舍入误差 $\pm 0.02$）；第 3 问 3 分（指出过冲不合理 1 分，大残差切平面失真 + 奇异放大机理 2 分）；第 4 问 4 分（$\Delta q_{\text{DLS}} \approx (0.0458, 0.3734)$ 2.5 分，两项工程对策 1.5 分）。

---

## Q4. 连续轨迹开环积分漂移与速度级 CLIK（$v_d + K_p e$）稳定性分析（12 分，M3.3）

**参考答案**

1. **纯开环速度积分必产生长期漂移（Secular Drift）的根源**（任答两点即满分）：
   - **离散数值积分截断误差累积**：前向欧拉 $q_{k+1} = q_k + \Delta t\,\dot q_k$ 每步引入 $O(\Delta t^2)$ 局部曲率截断误差，由于开环律不含位置状态 $f(q_k)$ 反馈，对位置偏差呈纯积分器（极点在 $s=0$），误差随机游走/单向累加永不归零；
   - **DLS 阻尼引入的系统性幅值缩水**：只要 $\lambda > 0$，$J J^\# = I_m - \lambda^2(JJ^T + \lambda^2 I_m)^{-1} \prec I_m$，即 $J\dot q \neq v_d$，每次经过低奇异值区域都会少走一截且事后不补；
   - **初始位姿失配与底层伺服跟踪滞后**：$t=0$ 若 $f(q(0)) \neq p_d(0)$，开环积分只会平行平移整条错误轨迹。

2. **连续时间 CLIK 误差微分方程与解析解**：
   在行满秩非奇异区，$\operatorname{rank} J(q) = m \implies J(q) J^\dagger(q) = J J^T (J J^T)^{-1} = I_m$。
   对跟踪误差 $e(t) = p_d(t) - f(q(t))$ 关于时间求导：
   $$
   \dot e(t) = \dot p_d(t) - \frac{\partial f}{\partial q}\dot q(t) = \dot p_d(t) - J(q) J^\dagger(q)\big(\dot p_d(t) + k_p e(t)\big) = \dot p_d(t) - \big(\dot p_d(t) + k_p e(t)\big) = -k_p e(t)
   $$
   即各笛卡尔坐标解耦为一阶线性渐近稳定系统 $\dot e + k_p e = 0$，其唯一解析解为指数衰减：
   $$
   e(t) = e^{-k_p t} e(0) \xrightarrow{t \to \infty} 0 \quad (\forall k_p > 0)
   $$

3. **离散 `1 kHz` 前向欧拉稳定区间与大阶跃抗饱和保护**：
   由 $e_{k+1} = (1 - k_p \Delta t) e_k$，标量特征乘子为 $\rho = 1 - k_p \Delta t$（其中 $\Delta t = 10^{-3}\text{ s}$）：
   - **(a) 渐近稳定充要条件**：$|\rho| < 1 \iff -1 < 1 - k_p \Delta t < 1 \iff 0 < k_p < \frac{2}{\Delta t} = \mathbf{2000\text{ s}^{-1}}$，即开区间 **$(0,\ 2000)\text{ s}^{-1}$**；
   - **(b) 单调无正负交替振荡收敛条件**：$0 \le \rho < 1 \iff 0 < k_p \le \frac{1}{\Delta t} = \mathbf{1000\text{ s}^{-1}}$，即 **$(0,\ 1000]\text{ s}^{-1}$**（若 $1000 < k_p < 2000$，则 $\rho \in (-1, 0)$，误差每拍正负翻号产生 `500 Hz` 奈奎斯特拍频振铃！）。
   - **大目标跳变风险与单行保护**：当 $\|e_0\|_2 = 0.5\text{ m}$ 且 $k_p = 200\text{ s}^{-1}$ 时，比例纠偏速度指令高达 $\|k_p e_0\|_2 = 100\text{ m/s}$！下发给 $J^\#$ 会瞬间打满电机速度/电流上限，导致多关节各轴按不同比例非等比截断（破坏笛卡尔直线方向，末端走出大幅弯曲弧线甚至激发机械冲击）。
   - **代码单行保护（笛卡尔速度球面钳位）**：在乘 $J^\#$ 之前对纠偏速度限幅：
     `v_corr = kp * e * min(1.0, v_corr_max / (np.linalg.norm(kp * e) + 1e-9))`（保持误差指向不变，将纠偏线速度限制在如 `0.5 m/s` 以内）。

**评分要点**：第 1 问两个独立根源 3 分；第 2 问推导 $\dot e = -k_p e$ 及指数解 4 分（须明确写出 $JJ^\dagger = I_m$ 满秩前提）；第 3 问两个区间 `(0, 2000)` 与 `(0, 1000]` 3 分，大阶跃风险与等方向速度钳位 2 分。

---

## Q5. 自适应阻尼 $\lambda$ 设计与高维可操作度判据失效陷阱（12 分，M3.2）

**参考答案**

1. **常数阻尼两难与分段自适应光滑性验证**：
   - **两难矛盾**：若 $\lambda$ 设得大，全工作空间常态运动均遭受 $O(\lambda^2/\sigma_i^2)$ 速度滞后与零空间泄漏；若 $\lambda$ 设得极小，真正撞上奇异边界时最大增益 $\frac{1}{2\lambda}$ 仍然过大，挡不住关节爆速。
   - **边界 $w = w_0$ 连续性与一阶光滑性**：
     左极限 $\lim_{w \to w_0^-} \lambda^2(w) = \lambda_0^2(1 - 1)^2 = 0 = \lambda^2(w_0^+)$，函数值连续；同时对 $\lambda(w) = \lambda_0(1 - w/w_0)\ (w < w_0)$，虽 $\lambda(w)$ 在 $w_0$ 处左导数为 $-\lambda_0/w_0$，但进入正规方程实际生效的是**平方项 $\lambda^2(w)$**：
     $$
     \left.\frac{d(\lambda^2)}{dw}\right|_{w \to w_0^-} = \lambda_0^2 \cdot 2\left(1 - \frac{w}{w_0}\right)\left(-\frac{1}{w_0}\right)\Bigg|_{w=w_0} = 0 = \left.\frac{d(\lambda^2)}{dw}\right|_{w \to w_0^+}
     $$
     故矩阵 $(JJ^T + \lambda^2(w) I_m)^{-1}$ 在穿越阈值 $w = w_0$ 时**一阶连续可微（$C^1$ 光滑）**，不会引起关节角加速度突变抖动！
   - **数值计算**：当 $\lambda_0 = 0.20,\ w = 0.5 w_0$ 时，$\lambda = 0.20 \times (1 - 0.5) = \mathbf{0.10}$（$\lambda^2 = 0.01$）。

2. **高维各向异性反例计算与判据修正**：
   - **位形 A**（$\sigma_1 = 100, \sigma_2 = 0.01$）：$w_A = \sigma_1 \sigma_2 = 100 \times 0.01 = \mathbf{1.0}$；条件数 $\kappa_A = \frac{100}{0.01} = \mathbf{10000}$！
   - **位形 B**（$\sigma_1 = 1, \sigma_2 = 1$）：$w_B = 1 \times 1 = \mathbf{1.0}$；条件数 $\kappa_B = \frac{1}{1} = \mathbf{1.0}$！
   - **失效机理**：Yoshikawa 可操作度 $w = \prod_{i=1}^m \sigma_i$ 度量的是速度椭球的**超体积**。位形 A 在第 2 方向已极度接近奇异（伪逆增益高达 $1/\sigma_2 = 100$，条件数恶化一万倍），但被第 1 方向巨大的 $\sigma_1 = 100$ 掩盖，算出的 $w_A = 1.0$ 与完全各向同性的健康位形 B 完全相同，导致自适应阻尼拒绝启动（漏报奇异）！在 6D 空间雅可比中平移与旋转量纲不同，乘积更无统一物理尺度。
   - **正确替代指标**：直接监控**最小奇异值 $\sigma_{\min}(J)$**（6D 情形先对平移/特征长度无量纲化后再取 $\sigma_{\min}$）。

3. **安全限速最小阻尼下界 $\lambda_{\min}$**：
   由 DLS 谱范数全局上界 $\|\dot q\|_2 = \|J^\# v_{\text{cmd}}\|_2 \le \|J^\#\|_2 \|v_{\text{cmd}}\|_2 \le \frac{\|v_{\text{cmd}}\|_2}{2\lambda}$，令其不超过硬件上限 $V_{q,\max}$：
   $$
   \frac{\|v_{\text{cmd}}\|_2}{2\lambda} \le V_{q,\max} \quad \Longrightarrow \quad \lambda \ge \lambda_{\min} = \frac{\|v_{\text{cmd}}\|_2}{2 V_{q,\max}} = \frac{0.80}{2 \times 4.0} = \mathbf{0.10\text{ m}}
   $$

**评分要点**：第 1 问 4 分（两难说明 1 分，$\lambda^2(w)$ 连续光滑性验证 2 分，$\lambda = 0.10$ 数值 1 分）；第 2 问 5 分（算出 $w_A=w_B=1, \kappa_A=10^4, \kappa_B=1$ 2 分，体积掩盖机理 2 分，答出 $\sigma_{\min}(J)$ 1 分）；第 3 问 3 分（不等式推导 2 分，$\lambda_{\min} = 0.10$ 1 分）。

---

## Q6. 精确 Nullspace 投影算子的代数与几何性质（12 分，M3.4）

**参考答案**

已知 $\operatorname{rank} J = m < n$，$J^\dagger = J^T(JJ^T)^{-1}$，先备好基本恒等式 $J J^\dagger = J J^T (J J^T)^{-1} = I_m$。

1. **对称性与幂等性**：
   - 对称性：因 $((JJ^T)^{-1})^T = (JJ^T)^{-1}$，有 $(J^\dagger J)^T = J^T (J^\dagger)^T = J^T (JJ^T)^{-1} J = J^\dagger J$，故 $P^T = I_n^T - (J^\dagger J)^T = I_n - J^\dagger J = P$。
   - 幂等性：
     $$
     P^2 = (I_n - J^\dagger J)(I_n - J^\dagger J) = I_n - 2 J^\dagger J + J^\dagger \underbrace{(J J^\dagger)}_{I_m} J = I_n - 2 J^\dagger J + J^\dagger J = P
     $$

2. **零化性质**：
   $$
   J P = J(I_n - J^\dagger J) = J - (J J^\dagger) J = J - I_m J = 0_{m\times n}
   $$
   转置立得 $P J^T = P^T J^T = (J P)^T = 0_{n\times m}$。

3. **特征值与迹**：
   对任意幂等对称矩阵 $P^2 = P$，若 $Px = \mu x\ (x\neq 0)$，则 $\mu^2 x = P^2 x = Px = \mu x \implies \mu \in \{0, 1\}$。
   - 当 $x \in \mathcal{N}(J)$（维数 $n - m$）时，$Jx = 0 \implies Px = x - J^\dagger(0) = 1\cdot x$，故特征值 **$1$ 的重数为 $n - m$**；
   - 当 $x \in \mathcal{R}(J^T)$（维数 $m$，令 $x = J^T y$）时，由第 2 问 $Px = P J^T y = 0\cdot x$，故特征值 **$0$ 的重数为 $m$**。
   由于 $\mathbb{R}^n = \mathcal{N}(J) \oplus \mathcal{R}(J^T)$，以上即为全部 $n$ 个特征值，矩阵的迹为：
   $$
   \operatorname{tr}(P) = \sum_{i=1}^n \mu_i = (n - m)\cdot 1 + m\cdot 0 = \mathbf{n - m}
   $$

4. **主任务精确满足与速度正交勾股分解**：
   - **(a) 主任务不变性**：$J\dot q = J(J^\dagger v + P\dot q_0) = (J J^\dagger)v + (J P)\dot q_0 = I_m v + 0 = v$。
   - **(b) 正交性与勾股分解**：计算内积
     $$
     \dot q_{\text{task}}^T \dot q_{\text{null}} = (J^\dagger v)^T (P \dot q_0) = v^T (JJ^T)^{-1} \underbrace{(J P)}_{0_{m\times n}} \dot q_0 = 0
     $$
     因此 $\|\dot q\|_2^2 = \|\dot q_{\text{task}} + \dot q_{\text{null}}\|_2^2 = \|\dot q_{\text{task}}\|_2^2 + 2\dot q_{\text{task}}^T \dot q_{\text{null}} + \|\dot q_{\text{null}}\|_2^2 = \|J^\dagger v\|_2^2 + \|P\dot q_0\|_2^2$。$\blacksquare$

**评分要点**：第 1 问 3 分（对称 1 分，幂等 2 分）；第 2 问 2 分；第 3 问 3.5 分（特征值 0 和 1 及各自重数 2.5 分，迹 $n-m$ 1 分）；第 4 问 3.5 分（$J\dot q = v$ 1.5 分，内积为零与勾股定理 2 分）。

---

## Q7. DLS 近似投影算子的零空间泄漏（Nullspace Leakage）推导与定量评估（14 分，M3.4）

**参考答案**

1. **主任务泄漏速度闭式证明**：
   将 $J^\# = J^T(JJ^T + \lambda^2 I_m)^{-1}$ 左乘 $J$，利用加减 $\lambda^2 I_m$ 凑项拆解：
   $$
   J J^\# = J J^T (J J^T + \lambda^2 I_m)^{-1} = \big[(J J^T + \lambda^2 I_m) - \lambda^2 I_m\big] (J J^T + \lambda^2 I_m)^{-1} = I_m - \lambda^2 (J J^T + \lambda^2 I_m)^{-1}
   $$
   代入 $J P_{\text{DLS}} \dot q_0 = J(I_n - J^\# J)\dot q_0 = (I_m - J J^\#) J \dot q_0$，即得：
   $$
   \Delta v_{\text{leak}} = J P_{\text{DLS}} \dot q_0 = \lambda^2 (J J^T + \lambda^2 I_m)^{-1} J \dot q_0 \neq 0 \qquad \blacksquare
   $$
   对误差导数 $\dot e = \dot p_d - J\dot q = \dot p_d - J J^\# v - J P_{\text{DLS}}\dot q_0$，次级任务造成的附加扰动项为：
   $$
   \dot e_{\text{leak}} = -\lambda^2 (J J^T + \lambda^2 I_m)^{-1} J \dot q_0
   $$

2. **SVD 对角化与非幂等性证明**：
   设 $J = U\Sigma V^T$（前 $r = \operatorname{rank} J$ 个奇异值 $\sigma_i > 0$），则 $J^\# J = V \operatorname{diag}\!\left(\frac{\sigma_1^2}{\sigma_1^2+\lambda^2}, \dots, \frac{\sigma_r^2}{\sigma_r^2+\lambda^2}, 0, \dots, 0\right) V^T$。故：
   $$
   P_{\text{DLS}} = I_n - J^\# J = V \operatorname{diag}\!\left(\frac{\lambda^2}{\sigma_1^2+\lambda^2}, \dots, \frac{\lambda^2}{\sigma_r^2+\lambda^2}, 1, \dots, 1\right) V^T
   $$
   平方后 $P_{\text{DLS}}^2 = V \operatorname{diag}\!\left(\left(\frac{\lambda^2}{\sigma_1^2+\lambda^2}\right)^2, \dots, 1, \dots, 1\right) V^T$。只要存在 $\sigma_i > 0$ 且 $\lambda > 0$，就有 $0 < \frac{\lambda^2}{\sigma_i^2 + \lambda^2} < 1$，从而 $\left(\frac{\lambda^2}{\sigma_i^2+\lambda^2}\right)^2 < \frac{\lambda^2}{\sigma_i^2+\lambda^2}$，证得 **$P_{\text{DLS}}^2 \neq P_{\text{DLS}}$**。

3. **定量泄漏核算与工程治理**：
   将 $\Delta v_{\text{leak}}$ 投影到左奇异基 $U$：$u_i^T \Delta v_{\text{leak}} = \frac{\lambda^2 \sigma_i}{\sigma_i^2 + \lambda^2} (v_i^T \dot q_0)$。代入 $\lambda = 0.1$（$\lambda^2 = 0.01$）及 $v_1^T \dot q_0 = v_2^T \dot q_0 = 1.0\text{ rad/s}$：
   - 良态方向 $u_1$（$\sigma_1 = 2.0$）：
     $$
     |\Delta v_{\text{leak}, 1}| = \frac{0.01 \times 2.0}{2.0^2 + 0.01} \times 1.0 = \frac{0.02}{4.01} = \frac{2}{401} \approx \mathbf{0.0050\text{ m/s}} \quad (\text{仅 } 5\text{ mm/s},\ \text{几乎可忽略})
     $$
   - 近奇异方向 $u_2$（$\sigma_2 = 0.1 = \lambda$）：
     $$
     |\Delta v_{\text{leak}, 2}| = \frac{0.01 \times 0.1}{0.1^2 + 0.01} \times 1.0 = \frac{0.001}{0.02} = \mathbf{0.0500\text{ m/s}} \quad (\text{高达 } 50\text{ mm/s}!\ \text{恰达峰值 } \frac{\lambda}{2} = 0.05)
     $$
   （总泄漏速度范数 $\|\Delta v_{\text{leak}}\|_2 = \sqrt{0.004988^2 + 0.05^2} \approx 0.0502\text{ m/s}$。）
   **工程抑制方案**（任答两种满分）：
   - **方案一（自适应 $\lambda$）**：仅在 $\sigma_{\min} < \epsilon_\sigma$ 时开启阻尼，常态良态区保持 $\lambda = 0 \implies P_{\text{DLS}} \equiv P_{\text{exact}}$ 绝对零泄漏；
   - **方案二（奇异邻域同步衰减零空间权重）**：令次级任务实际权重 $k_{\text{eff}} = k_{\text{null}} \cdot \max(0,\ 1 - \lambda^2/\lambda_0^2)$，靠近奇异点时主动关闭摆肘优化，全力保主任务与安全限速；
   - **方案三（SVD 正交投影）**：既然已做 $2\times 3$ 或 $6\times 7$ SVD，直接用未阻尼右奇异向量构造严格正交投影 $P_{\text{SVD}} = I_n - \sum_{\sigma_i > \epsilon_{\text{rank}}} v_i v_i^T$，彻底解耦主任务阻尼与零空间正交性。

**评分要点**：第 1 问严格推出 $\lambda^2(JJ^T+\lambda^2 I_m)^{-1}J\dot q_0$ 及负号误差扰动 5 分（符号弄反扣 1.5 分）；第 2 问写出 SVD 对角阵并证 $P_{\text{DLS}}^2 \neq P_{\text{DLS}}$ 4 分；第 3 问两个方向数值 `0.0050 m/s` 与 `0.0500 m/s` 3 分，两种工程方案 2 分。

---

## Q8. 3R 平面臂零空间基向量与关节限位梯度投影手算（12 分，M3.4）

**参考答案**

1. **计算 $2\times 3$ 雅可比矩阵**：
   由 $q = (0, \pi/2, -\pi/2)^T$ 得累计角 $\theta_1 = 0,\ \theta_{12} = \pi/2,\ \theta_{123} = 0$。对应三角函数值：$(c_1, s_1) = (1, 0)$，$(c_{12}, s_{12}) = (0, 1)$，$(c_{123}, s_{123}) = (1, 0)$。代入 $l_1=l_2=l_3=1$：
   $$
   J(q) = \begin{bmatrix}
   -(0 + 1 + 0) & -(1 + 0) & -0 \\
   \phantom{-}(1 + 0 + 1) & \phantom{-}(0 + 1) & \phantom{-}1
   \end{bmatrix} = \mathbf{\begin{bmatrix} -1 & -1 & 0 \\ 2 & 1 & 1 \end{bmatrix}}
   $$

2. **求解单位零空间基向量 $n$**：
   解 $Jn = 0$：
   - 第一行：$-n_1 - n_2 = 0 \implies n_2 = -n_1$；
   - 第二行：$2n_1 + n_2 + n_3 = 0 \implies 2n_1 - n_1 + n_3 = 0 \implies n_3 = -n_1$。
   取 $n_1 > 0$ 并归一化（$\sqrt{1^2 + (-1)^2 + (-1)^2} = \sqrt{3}$）：
   $$
   n = \mathbf{\frac{1}{\sqrt{3}}\begin{bmatrix} 1 \\ -1 \\ -1 \end{bmatrix}}
   $$

3. **验证与自运动几何图像**：
   验证：$J n = \frac{1}{\sqrt{3}}\begin{bmatrix} -1(1) - 1(-1) + 0(-1) \\ 2(1) + 1(-1) + 1(-1) \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$ ✓。
   物理几何图像：当前三杆呈“水平向右 $\to$ 竖直向上 $\to$ 水平向右”的台阶折线，末端位于 $(2, 1)$。沿 $\dot q = \alpha n$ 运动时，**末端指尖钉死在 $(2, 1)$ 纹丝不动**，肩关节逆时针抬起 $+\alpha/\sqrt{3}$ 的同时，肘关节与腕关节同步顺时针回折 $-\alpha/\sqrt{3}$（改变中间折线的凹凸拱起姿态，即内部自运动 Self-Motion）。

4. **关节限位负梯度计算与零空间投影方向**：
   因 $\bar q_i = 0,\ k = 1$，$[\dot q_0]_i = -\frac{\partial H}{\partial q_i} = -\frac{q_i}{\Delta_i^2}$。代入 $q = (0, \pi/2, -\pi/2)^T$ 及 $\Delta_1 = \Delta_2 = \pi,\ \Delta_3 = \pi/2$：
   $$
   \dot q_0 = -\nabla H(q) = \begin{bmatrix} 0 \\ -\dfrac{\pi/2}{\pi^2} \\ -\dfrac{-\pi/2}{(\pi/2)^2} \end{bmatrix} = \mathbf{\begin{bmatrix} 0 \\ -\dfrac{1}{2\pi} \\ +\dfrac{2}{\pi} \end{bmatrix}} \approx \begin{bmatrix} 0 \\ -0.1592 \\ +0.6366 \end{bmatrix}\text{ rad/s}
   $$
   因为 $\dim \ker J = 1$，精确零空间投影矩阵即为秩 1 矩阵 $P = n n^T$。先算投影标量系数 $n^T \dot q_0$：
   $$
   n^T \dot q_0 = \frac{1}{\sqrt{3}}\left(1\cdot 0 + (-1)\left(-\frac{1}{2\pi}\right) + (-1)\left(+\frac{2}{\pi}\right)\right) = \frac{1}{\sqrt{3}}\left(\frac{1}{2\pi} - \frac{4}{2\pi}\right) = \mathbf{-\frac{\sqrt{3}}{2\pi}} \approx -0.2757 < 0
   $$
   故实际自运动角速度严格沿 **$-n$ 方向**，具体向量为：
   $$
   P\dot q_0 = (n^T \dot q_0) n = \left(-\frac{\sqrt{3}}{2\pi}\right)\frac{1}{\sqrt{3}}\begin{bmatrix} 1 \\ -1 \\ -1 \end{bmatrix} = \mathbf{\frac{1}{2\pi}\begin{bmatrix} -1 \\ +1 \\ +1 \end{bmatrix}} \approx \begin{bmatrix} -0.1592 \\ +0.1592 \\ +0.1592 \end{bmatrix}\text{ rad/s}
   $$
   **物理检验**：$[P\dot q_0]_3 = +\frac{1}{2\pi} > 0$，成功驱动踩在负向硬限位 $q_3 = -\pi/2$ 上的手腕向 $0$ 恢复（代价是容忍行程宽裕的肘关节 $q_2$ 从 $\pi/2$ 略微增大以维持指尖不动）！
   *(思考点解析：若 $\Delta_1 = \Delta_2 = \Delta_3 = \Delta$，则 $\dot q_0 = [0, -\frac{\pi}{2\Delta^2}, +\frac{\pi}{2\Delta^2}]^T$，此时 $n^T \dot q_0 = \frac{1}{\sqrt{3}}(0 + \frac{\pi}{2\Delta^2} - \frac{\pi}{2\Delta^2}) = 0 \implies P\dot q_0 = 0$！这意味着在等权重下，救手腕带来的收益与弯手肘付出的惩罚在一维自运动流形上恰好互相抵消，当前位形已是主任务等式约束下的条件极小驻点 $\nabla H \in \mathcal{R}(J^T)$。)*

**评分要点**：第 1 问算出整数雅可比 $J$ 3 分；第 2 问单位零空间基 $n$ 2.5 分（未归一化扣 0.5 分）；第 3 问验证与物理自运动说明 2 分；第 4 问算出 $\dot q_0$ 1.5 分、算出 $P\dot q_0 = \frac{1}{2\pi}[-1,1,1]^T$ 并明确答出 **$-n$ 方向**及手腕脱离限位 3 分（答出等权重驻点思考题可补前面小笔误扣分，总分不超过 12 分）。

---

## 附：达标线解读

| 分数段 | 诊断结论与下一步行动指南 |
| :---: | :--- |
| **≥ 85 分** | **冗余运动学底座完全夯实**！你对 SVD 阻尼谱、降维求逆与零空间泄漏的理解已达工业级 WBC / OSC 水准，可直接推进至第二幕真机首电里程碑 `MS04`。 |
| **70 – 84 分** | **准予放行进入 `MS04`**，但需针对失分题在 `arm3r` 代码中做专项补强（常见失分点集中在 Q2 维度选反、Q4 离散增益越界振铃或 Q7 漏掉泄漏正负号）。 |
| **< 70 分** | **暂停前进，回炉重推**！重点重读 [notes.md](notes.md) §3–§6 并亲手跑完 [README.md](README.md) 中的三个 Predict-Then-Poke 破坏实验，切勿带着含糊的雅可比与投影算子概念进入第三幕 7 轴空间臂。 |
