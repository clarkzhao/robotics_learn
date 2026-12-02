# MS05 考题参考答案与评分要点

> 配套试卷见 [exam.md](exam.md)（题目与出题意图），公式讲义见 [notes.md](notes.md)。
> **请先限时 75 分钟闭卷独立完成后，再对照本文件逐题批改。** 文末附达标线解读。

---

## Q1. 单关节动力学折算、线性回归器与 Stribeck 可辨识性（12 分，O1）

**参考答案**

1. **等效惯量、重力矩幅值与线性回归器**：
   - 电机转子角位移 $q_m = N q$，转子动能 $\frac{1}{2}I_m \dot q_m^2 = \frac{1}{2}(N^2 I_m)\dot q^2$；质点砝码绕关节轴惯量为 $m_p l_p^2$。故折算到关节输出轴的总有效转动惯量与总重力矩幅值为：
     $$I = I_{\text{link}} + m_p l_p^2 + N^2 I_m, \qquad G = mgr = (m_{\text{link}} r_{\text{link}} + m_p l_p) g$$
   - 四参数动力学方程可写为内积形式 $Y(q, \dot q, \ddot q)\theta = \tau$：
     $$Y(q, \dot q, \ddot q) = \begin{bmatrix} \ddot q & \dot q & \operatorname{sgn}(\dot q) & \cos q \end{bmatrix} \in \mathbb{R}^{1\times 4}, \qquad \theta = \begin{bmatrix} I \\ b \\ \tau_c \\ mgr \end{bmatrix} \in \mathbb{R}^4$$

2. **$m$ 与 $r$ 能否独立辨识**：
   - **数学上不可行**。在固定基座旋转关节的全部运动学与动力学项中，质量 $m$ 与质心半径 $r$ 仅通过二阶矩 $I$（含 $m r^2 + I_c$）和一阶静力矩 $mgr = (mr)g$ 进入方程。对于任意缩放因子 $\gamma > 0$，令 $\tilde m = \gamma m,\ \tilde r = r / \gamma$，同时相应调整质心转动惯量 $\tilde I_c = I - \tilde m \tilde r^2$，对所有轨迹 $(q(t), \dot q(t), \ddot q(t))$ 产生的关节力矩 $\tau(t)$ **恒等不变**（不可观子流形）。
   - **工程拆解方法**：先用高精度电子秤单独称出拆卸件质量 $m_{\text{link}}$ 与 $m_p$（从而已知总质量 $m$），再由 OLS 辨识出的 $\widehat{mgr}$ 除以 $mg$ 即可唯一定出综合质心距离 $r = \frac{\widehat{mgr}}{mg}$；或通过加挂已知质量 $m_p$ 在已知半径 $l_p$ 处做差分实验验证力矩常数 $k_t$。

3. **Stribeck 模型非线性分析与两步辨识法**：
   - **不能写成单次线性最小二乘**。原因：展开 $\tau_{\text{fric}}(\dot q) = b\dot q + \tau_c\left(1 - e^{-(\dot q/v_s)^2}\right)\operatorname{sgn}(\dot q) + \tau_s e^{-(\dot q/v_s)^2}\operatorname{sgn}(\dot q)$ 可见，未知特征速度 $v_s$ 嵌套在超越指数函数 $e^{-(\dot q/v_s)^2}$ 内部，$\frac{\partial \tau}{\partial \tilde\theta}$ 仍依赖未知参数 $v_s$，违背参数线性性。
   - **两步解耦实验流程**：
     1. **静态/准静态摩擦曲线测绘**：拆下偏心摆杆（光轴状态，$\tau_g \equiv 0$）或在水平放置转轴（消除重力）下，令电机跟踪一组密集正负恒速台阶 $\dot q \in [-2.0, +2.0]\text{ rad/s}$（在恒速段 $\ddot q = 0$，取平均稳态力矩 $\bar\tau(\dot q)$），用非线性最小二乘（如 `scipy.optimize.curve_fit`）拟合一维曲线得到 $(\hat b, \hat\tau_c, \hat\tau_s, \hat v_s)$；
     2. **动态激励线性 OLS**：装回摆杆与砝码，运行覆盖高速区的多频正反转轨迹，固定 $\hat v_s$（或截取 $|\dot q| > 3\hat v_s$ 数据段），用线性 OLS 精确求解 $(I, mgr)$ 并交叉校验 $(b, \tau_c)$。

**评分要点**：第 1 问 4 分（漏 $N^2 I_m$ 扣 1.5 分，$Y$ 矩阵 2 分）；第 2 问 4 分（给出缩放不变性/乘积耦合证明 2.5 分，称重或加载拆解法 1.5 分）；第 3 问 4 分（指出 $v_s$ 指数非线性 2 分，两步实验合理可行 2 分）。

---

## Q2. OLS 回归矩阵秩亏陷阱与 4 点精确手算（14 分，O1 + O2）

**参考答案**

1. **三种激励方案的秩亏判据**：
   - **方案 A（单向恒速 $\dot q \equiv \omega_0 > 0$）**：
     - $\ddot q_k \equiv 0 \implies \text{col}_1 = \mathbf{0}$；
     - $\dot q_k \equiv \omega_0,\ \operatorname{sgn}(\dot q_k) \equiv +1 \implies \text{col}_2 = \omega_0\,\text{col}_3$；
     - $\cos q_k$ 随 $q \in [-\pi, \pi]$ 变化，与常数列线性无关。
     - 故 $\operatorname{rank}(\mathbf{Y}) = 2$。**惯量 $I$ 完全不可辨识**，$b$ 与 $\tau_c$ 仅能辨识组合值 $(b\omega_0 + \tau_c)$，仅 $mgr$ 可唯一辨识。
   - **方案 B（水平面运动，重力正交）**：
     - 动力学中重力投影恒为零（物理上等效于无重力变化激励，或模型中第 4 列失去物理重力源；若仍按角度形式塞入 $\cos q_k$，真实力矩中重力系数恒为 0，若从物理模型角度重力轴与转轴平行则重力矩恒为 0 列）。更严格地：若机械安装使重力沿 $-z$ 轴，真实重力矩列恒为 $0$（在正确物理回归器中第 4 列全零，$\operatorname{rank}(\mathbf{Y}) = 3$，$mgr$ 完全不可观；若错误保留数学列 $\cos q_k$ 则辨识出 $\widehat{mgr} = 0$，丢失真实静态质量矩信息）。
   - **方案 C（绕 $q = -\pi/2$ 的单频微幅简谐振动 $q(t) = -\frac{\pi}{2} + \epsilon\sin(\omega_0 t)$）**：
     - 第 4 列：$\cos q(t) = \cos\!\left(-\frac{\pi}{2} + \epsilon\sin(\omega_0 t)\right) = \sin(\epsilon\sin(\omega_0 t)) \approx \epsilon\sin(\omega_0 t)$；
     - 第 1 列：$\ddot q(t) = -\epsilon\omega_0^2\sin(\omega_0 t) \approx -\omega_0^2 \cos q(t)$，即 **$\text{col}_1 + \omega_0^2\,\text{col}_4 = \mathbf{0}$（严格共线）**！
     - 第 2 列 $\dot q(t) = \epsilon\omega_0\cos(\omega_0 t)$ 与第 3 列方波 $\operatorname{sgn}(\cos(\omega_0 t))$ 线性无关，且均与 $\sin(\omega_0 t)$ 正交。
     - 故在一阶小角近似下 $\operatorname{rank}(\mathbf{Y}) = 3$。**$I$ 与 $mgr$ 无法拆分**（仅能辨识出等效刚度组合 $mgr - I\omega_0^2$），而 $b$ 与 $\tau_c$ 可辨识。

2. **4 时刻精确手算求解**：
   计算各时刻三角函数与符号：$\cos 0 = 1$，$\cos(\pi/2) = 0$。写出 $\mathbf{Y}\theta = \boldsymbol{\tau}$：

   $$\begin{bmatrix} 0 & 1 & 1 & 1 \\ 0 & -1 & -1 & 1 \\ 0 & 2 & 1 & 0 \\ 10 & 1 & 1 & 0 \end{bmatrix} \begin{bmatrix} I \\ b \\ \tau_c \\ mgr \end{bmatrix} = \begin{bmatrix} 0.85 \\ 0.45 \\ 0.25 \\ 0.40 \end{bmatrix}$$

   逐步消元：
   - 第 1 行 + 第 2 行（正反转对称消去奇函数摩擦项）：$2\,mgr = 0.85 + 0.45 = 1.30 \implies \widehat{mgr} = 0.65\text{ N·m}$；
   - 第 1 行 − 第 2 行：$2(b + \tau_c) = 0.85 - 0.45 = 0.40 \implies b + \tau_c = 0.20$；
   - 代入第 3 行（$q_3 = \pi/2$ 竖直位自然消去重力）：$2b + \tau_c = 0.25$，减去上式得 $\hat b = 0.25 - 0.20 = 0.05\text{ N·m·s/rad}$，进而 $\hat\tau_c = 0.20 - 0.05 = 0.15\text{ N·m}$；
   - 代入第 4 行：$10\hat I + (\hat b + \hat\tau_c) = 10\hat I + 0.20 = 0.40 \implies \hat I = 0.020\text{ kg·m}^2$。

   最终解：
   $$\hat\theta = \begin{bmatrix} 0.020\text{ kg·m}^2 \\ 0.050\text{ N·m·s/rad} \\ 0.150\text{ N·m} \\ 0.650\text{ N·m} \end{bmatrix}$$

**评分要点**：第 1 问每方案 2 分（共 6 分，方案 C 必须抓出 $\ddot q \approx -\omega_0^2 \cos q$ 共线关系才给满分）；第 2 问写出正确 $\mathbf{Y}$ 矩阵 3 分，四个参数数值正确 4 分（各 1 分），物理单位完整正确 1 分。

---

## Q3. 因果滤波相位滞后污染最小二乘的定量证明（12 分，O2）

**参考答案**

1. **正交基展开**：
   由 $\tan\Delta\phi = \eta$ 且 $\Delta\phi \in (0, \pi/2)$，有 $\cos\Delta\phi = \frac{1}{\sqrt{1+\eta^2}}$，$\sin\Delta\phi = \frac{\eta}{\sqrt{1+\eta^2}}$。展开正弦差角：

   $$\begin{aligned}
   \hat{\ddot q}(t) &= \frac{-A\omega^2}{\sqrt{1+\eta^2}}\big(\sin\omega t\cos\Delta\phi - \cos\omega t\sin\Delta\phi\big) \\
   &= \frac{1}{1+\eta^2}\big(-A\omega^2\sin\omega t\big) + \frac{\eta\omega}{1+\eta^2}\big(A\omega\cos\omega t\big) \\
   &= \frac{1}{1+\eta^2}\ddot q(t) + \frac{\eta\omega}{1+\eta^2}\dot q(t)
   \end{aligned}$$

2. **最小二乘闭式有偏估计推导**：
   在整周期 $T_p = 2\pi/\omega$ 内，$\ddot q(t)$ 与 $\dot q(t)$ 严格正交（$\int_0^{T_p}\ddot q(t)\dot q(t)\,dt = 0$），且二者均非零，故 $\{\ddot q, \dot q\}$ 构成二维正交基。将线性组合代入拟合模型：

   $$\hat I \hat{\ddot q}(t) + \hat b \dot q(t) = \left(\frac{\hat I}{1+\eta^2}\right)\ddot q(t) + \left(\frac{\hat I \eta\omega}{1+\eta^2} + \hat b\right)\dot q(t)$$

   当上式精确等于真实力矩 $\tau(t) = I\ddot q(t) + b\dot q(t)$ 时，残差平方积分达到全局最小值 $0$。对比正交基系数唯一解得：

   $$\frac{\hat I}{1+\eta^2} = I \implies \hat I = I\left(1 + \frac{\omega^2}{\omega_c^2}\right)$$

   $$\frac{\hat I \eta\omega}{1+\eta^2} + \hat b = b \implies \hat b = b - I\eta\omega = b - \frac{I\omega^2}{\omega_c}$$

3. **数值计算与零相位修复架构**：
   代入 $I = 0.020\text{ kg·m}^2,\ b = 0.050\text{ N·m·s/rad},\ \omega = 20\text{ rad/s},\ \omega_c = 40\text{ rad/s}$，得 $\eta = 0.5$：
   - $\hat I = 0.020 \times (1 + 0.5^2) = 0.0250\text{ kg·m}^2$，相对误差为 **$+25.0\%$**（高估惯量）；
   - $\hat b = 0.050 - 0.020 \times 0.5 \times 20 = 0.050 - 0.200 = -0.150\text{ N·m·s/rad}$，相对误差为 **$-400.0\%$**（正阻尼直接翻转成高幅负阻尼！）。
   - **修复方案**：离线辨识时采用双向零相位滤波 `scipy.signal.filtfilt`（使全频段相位滞后 $\Delta\phi \equiv 0$）配合二阶中心差分求 $\ddot q$，同时对回归矩阵 $\mathbf{Y}$ 的所有列和测量力矩向量 $\boldsymbol{\tau}$ 施加**完全相同的零相位滤波器**（Filtered Regressor），同步抵消幅频衰减 $|H(j\omega)|^2$。

**评分要点**：第 1 问展开正确 4 分（符号错扣 2 分）；第 2 问推出 $\hat I$ 与 $\hat b$ 各 2 分；第 3 问数值与百分比 2 分，同时答出“零相位 `filtfilt`”与“两端同滤波器抵消幅值衰减”2 分（缺后者扣 1 分）。

---

## Q4. 梯形/三角形速度剖面临界距离与切换点力矩冲击（14 分，O3）

**参考答案**

1. **临界位移推导与计算**：
   由静止以 $+a_{\max}$ 加速至 $v_{\max}$ 需时 $t_a = v_{\max}/a_{\max}$，加速段位移 $\Delta q_a = \frac{1}{2}a_{\max} t_a^2 = \frac{v_{\max}^2}{2a_{\max}}$；对称减速段位移相同。要存在非负匀速段，总位移 $D = |q_f - q_0|$ 必须满足：
   $$D \ge D_{\text{crit}} = 2\Delta q_a = \frac{v_{\max}^2}{a_{\max}} = \frac{4.0^2}{16.0} = 1.00\text{ rad}$$

2. **两项任务时序求解**：
   - **任务 A**：$D_A = |0.50 - (-1.50)| = 2.00\text{ rad} > D_{\text{crit}} = 1.00\text{ rad}$，故为**常规梯形剖面**：
     - 实际峰值速度 $v_p = v_{\max} = 4.00\text{ rad/s}$；
     - 加速时间 $t_a = \frac{4.0}{16.0} = 0.25\text{ s}$；
     - 匀速时间 $t_v = \frac{D_A - D_{\text{crit}}}{v_{\max}} = \frac{2.00 - 1.00}{4.0} = 0.25\text{ s}$；
     - 总运动时间 $T_A = 2t_a + t_v = 0.75\text{ s}$。
   - **任务 B**：$D_B = |0.32 - (-0.32)| = 0.64\text{ rad} < D_{\text{crit}} = 1.00\text{ rad}$，故退化为**对称三角形剖面**：
     - 匀速时间 $t_v = 0\text{ s}$；
     - 由 $D_B = a_{\max} t_a^2$ 得加速时间 $t_a = \sqrt{\frac{0.64}{16.0}} = \sqrt{0.04} = 0.20\text{ s}$；
     - 实际峰值速度 $v_p = a_{\max} t_a = 16.0 \times 0.20 = 3.20\text{ rad/s} < v_{\max}$；
     - 总运动时间 $T_B = 2t_a = 0.40\text{ s}$。

3. **任务 A 过水平点时刻与前馈力矩跳变**：
   - 加速段结束时（$t = 0.25\text{ s}$）位置为 $q(0.25) = -1.50 + \frac{1}{2}\times 16.0 \times 0.25^2 = -1.00\text{ rad}$；
   - 随后进入匀速段（$t \in [0.25, 0.50]\text{ s}$，$\dot q \equiv +4.0\text{ rad/s}$），从 $-1.00\text{ rad}$ 到 $0.00\text{ rad}$ 需时 $\frac{1.00}{4.0} = 0.25\text{ s}$。因此穿越水平位 $q = 0$ 的时刻**恰好是匀速段切入减速段的交界点 $t_0 = 0.50\text{ s}$**！
   - 在 $t_0 = 0.50\text{ s}$ 左右两侧，位置 $q = 0$（$\cos 0 = 1$）、速度 $\dot q = +4.0\text{ rad/s}$（$\operatorname{sgn}(\dot q) = +1$）均连续：
     - $t_0^-$（匀速段右端点，$\ddot q(t_0^-) = 0$）：
       $$\tau_{\text{ff}}(t_0^-) = 0 + 0.050\times 4.0 + 0.150\times 1 + 0.650\times 1 = 0.200 + 0.150 + 0.650 = 1.000\text{ N·m}$$
     - $t_0^+$（减速段左端点，$\ddot q(t_0^+) = -16.0\text{ rad/s}^2$）：
       $$\tau_{\text{ff}}(t_0^+) = 0.020\times(-16.0) + 1.000 = -0.320 + 1.000 = 0.680\text{ N·m}$$
     - 力矩瞬时跳变量：$|\Delta\tau_{\text{ff}}| = |\tau_{\text{ff}}(t_0^+) - \tau_{\text{ff}}(t_0^-)| = I a_{\max} = 0.320\text{ N·m}$。
   - **物理现象**：准直驱电机底层 FOC 电流环带宽有限且铝型材支架具有有限结构刚度，前馈力矩瞬间阶跃 $0.32\text{ N·m}$ 会引起 $q$ 轴电流尖峰过冲、行星齿轮齿隙敲击清脆异响（Backlash knock）以及台架机械振铃。

**评分要点**：第 1 问 3 分；第 2 问任务 A 2.5 分、任务 B 2.5 分；第 3 问准确算出 $t_0 = 0.50\text{ s}$ 刚好落在切换点 2 分，$\tau_{\text{ff}}(t_0^-)=1.00\text{ N·m}$、$\tau_{\text{ff}}(t_0^+)=0.68\text{ N·m}$ 与 $|\Delta\tau_{\text{ff}}|=0.32\text{ N·m}$ 3 分，物理解释 1 分。

---

## Q5. 7 段式 Jerk-Limited S-Curve 时序规划（12 分，O3）

**参考答案**

1. **加速阶段时序检验**：
   - 加加速时间：$t_j = \frac{a_{\max}}{j_{\max}} = \frac{16.0}{160.0} = 0.10\text{ s}$；
   - 仅靠一升一降两段 Jerk 斜坡累积的速度增量为 $\Delta v_j = \frac{a_{\max}^2}{j_{\max}} = \frac{16.0^2}{160.0} = 1.60\text{ rad/s} < v_{\max} = 4.0\text{ rad/s}$，故**能够达到 $a_{\max}$，存在匀加速段**；
   - 匀加速段时间：$t_{ca} = \frac{v_{\max} - \Delta v_j}{a_{\max}} = \frac{4.0 - 1.60}{16.0} = 0.15\text{ s}$；
   - 加速阶段总时长：$T_a = 2t_j + t_{ca} = 2\times 0.10 + 0.15 = 0.35\text{ s}$。

2. **加速位移、匀速段与总时间**：
   - 利用对称 S-Curve 在 $[0, T_a]$ 上的速度关于 $(T_a/2, v_{\max}/2)$ 奇对称（平均速度恒为 $v_{\max}/2$）：
     $$\Delta q_a = \frac{1}{2} v_{\max} T_a = 0.5 \times 4.0 \times 0.35 = 0.70\text{ rad}$$
     *（亦可分段积分复核：$q_1 = \frac{1}{6}j_{\max}t_j^3 = \frac{0.16}{6}$，$q_2 = \frac{1}{2}j_{\max}t_j^2 t_{ca} + \frac{1}{2}a_{\max}t_{ca}^2 = 0.12 + 0.18 = 0.30$，$q_3 = v_{\max}t_j - \frac{1}{6}j_{\max}t_j^3 = 0.40 - \frac{0.16}{6}$，求和 $\Delta q_a = 0.70\text{ rad}$ ✓）*
   - 对称加减速共需位移 $2\Delta q_a = 1.40\text{ rad} < D = 2.00\text{ rad}$，故**存在匀速巡航段**；
   - 匀速段时间：$T_v = \frac{D - 2\Delta q_a}{v_{\max}} = \frac{2.00 - 1.40}{4.0} = 0.15\text{ s}$；
   - 全部 7 段总时间：$T_{\text{total}} = 2T_a + T_v = 2\times 0.35 + 0.15 = 0.85\text{ s}$。

3. **耗时增量规律与力矩变化率**：
   - 相比 Q4 任务 A 梯形总时间 $T_{\text{trap}} = 0.75\text{ s}$，S-Curve 多付出 $0.85 - 0.75 = 0.10\text{ s} = 100\text{ ms}$；
   - 一般代数恒等式（当两剖面均含匀加速与匀速段时）：
     $$T_{\text{S-curve}} - T_{\text{trap}} = \left(\frac{D}{v_{\max}} + \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}}\right) - \left(\frac{D}{v_{\max}} + \frac{v_{\max}}{a_{\max}}\right) = \frac{a_{\max}}{j_{\max}} = t_j$$
   - 惯性前馈力矩最大变化率：$|\dot\tau_{\text{ff}}|_{\max} \approx I j_{\max} = 0.020 \times 160.0 = 3.20\text{ N·m/s}$（由梯形时的 $\infty$ 降为温和的有限斜率）。

**评分要点**：第 1 问 4 分（$t_j, \Delta v_j$ 判据, $t_{ca}, T_a$ 各 1 分）；第 2 问 $\Delta q_a = 0.70\text{ rad}$ 2 分，$T_v = 0.15\text{ s}$ 与 $T_{\text{total}} = 0.85\text{ s}$ 各 1 分；第 3 问 `100 ms` 增量 1 分，一般式 $t_j = a_{\max}/j_{\max}$ 1.5 分，$|\dot\tau_{\text{ff}}|_{\max} = 3.20\text{ N·m/s}$ 1.5 分。

---

## Q6. 执行器力矩饱和与 Back-Calculation 抗积分饱和（12 分，O3）

**参考答案**

1. **无抗饱和（$T_t \to \infty$）时的积分器蓄能与退饱和延迟**：
   - 在 $e_0 = +0.25\text{ rad}$ 下，$\dot z_I = K_i e_0 = 40.0 \times 0.25 = +10.0\text{ N·m/s}$；
   - 第 $5.0\text{ s}$ 末：$z_I(5.0) = 10.0 \times 5.0 = 50.0\text{ N·m}$，未饱和指令 $\tau_{\text{unsat}}(5.0) = K_p e_0 + z_I(5.0) = 20.0\times 0.25 + 50.0 = 55.0\text{ N·m}$（为实际限幅 $3.0\text{ N·m}$ 的 $18.3$ 倍！）；
   - 当误差变为 $e = -0.05\text{ rad}$ 时，泄放速率 $\dot z_I = 40.0 \times (-0.05) = -2.0\text{ N·m/s}$，积分器归零耗时：
     $$t_{\text{unwind}} = \frac{50.0}{2.0} = 25.0\text{ s}$$
     （在这整整 25 秒内，尽管位置已经过冲到反方向，电机仍被蓄积的积分项死死顶在正向饱和力矩上！）

2. **启用 Back-Calculation（$T_t = 0.05\text{ s}$）时的稳态值**：
   - 比例项单独输出 $K_p e_0 = 20.0 \times 0.25 = 5.0\text{ N·m} > \tau_{\lim} = 3.0\text{ N·m}$，系统处于正向饱和 $\tau_{\text{act}} = +3.0\text{ N·m}$；
   - 令 $\dot z_I = 0$：
     $$K_i e_0 + \frac{1}{T_t}\left(\tau_{\lim} - \tau_{\text{unsat}}^*\right) = 0 \implies \tau_{\text{unsat}}^* = \tau_{\lim} + K_i T_t e_0 = 3.0 + 40.0 \times 0.05 \times 0.25 = 3.50\text{ N·m}$$
   - 对应稳态积分状态：
     $$z_I^* = \tau_{\text{unsat}}^* - K_p e_0 = 3.50 - 5.00 = -1.50\text{ N·m}$$
     （注意 $z_I^*$ 自动变为负值以抵消过大的比例项，将 $\tau_{\text{unsat}}^*$ 钳制在限幅线上方仅 $0.50\text{ N·m}$ 处！）

3. **前向欧拉离散化步长条件**：
   - 饱和期间 $\tau_{\text{act},k} = \tau_{\lim}$，$\tau_{\text{unsat},k} = K_p e_0 + z_{I,k}$，前向欧拉迭代方程为：
     $$z_{I,k+1} = z_{I,k} + \Delta t\left[K_i e_0 + \frac{1}{T_t}(\tau_{\lim} - K_p e_0 - z_{I,k})\right] = \left(1 - \frac{\Delta t}{T_t}\right)z_{I,k} + \frac{\Delta t}{T_t} z_I^*$$
   - 一阶线性差分方程特征根为 $\lambda_z = 1 - \frac{\Delta t}{T_t}$：
     - **渐近稳定（收敛）充要条件**：$|\lambda_z| < 1 \iff \left|1 - \frac{\Delta t}{T_t}\right| < 1 \iff 0 < \Delta t < 2 T_t$；
     - **无正负交替振荡单调收敛条件**：$0 \le \lambda_z < 1 \iff 0 < \Delta t \le T_t$（即追踪时间常数 $T_t$ 绝不能设得比控制采样周期 $\Delta t$ 更小）。

**评分要点**：第 1 问 $z_I(5)=50$、$\tau_{\text{unsat}}(5)=55$、$t_{\text{unwind}}=25\text{ s}$ 共 4 分；第 2 问 $\tau_{\text{unsat}}^* = 3.50\text{ N·m}$ 与 $z_I^* = -1.50\text{ N·m}$ 各 2 分；第 3 问写出离散特征根 $1 - \Delta t/T_t$ 2 分，两个不等式各 1 分。

---

## Q7. 零重力悬停中光滑 `tanh` 摩擦补偿的噪声与失稳陷阱（12 分，O4）

**参考答案**

1. **零点负阻尼斜率与速度噪声放大计算**：
   - 利用 $\left.\frac{d}{du}\tanh u\right|_{u=0} = 1$，局部线性化等效负阻尼增益为：
     $$G_0 = \left.\frac{d\tau_{\text{comp}}}{d\dot q}\right|_{\dot q=0} = \frac{\alpha \tau_{c,\text{true}}}{v_\varepsilon}$$
   - 代入 $\alpha = 1.0,\ \tau_{c,\text{true}} = 0.15\text{ N·m},\ v_\varepsilon = 0.005\text{ rad/s},\ \sigma_{\dot q} = 0.02\text{ rad/s}$：
     - 静止 $+1\sigma_{\dot q}$ 噪声触发的力矩幅值：$\tau_{\text{comp}}(0.02) = 0.15 \times \tanh\!\left(\frac{0.02}{0.005}\right) = 0.15 \times \tanh(4.0) \approx 0.15 \times 0.99933 \approx 0.150\text{ N·m}$（即 $1\sigma$ 微小噪声就已经把 `tanh` 完全推入双侧饱和区，等效退化回满幅 $\pm 0.15\text{ N·m}$ 方波振鸣！）；
     - 零点斜率 $G_0 = \frac{0.15}{0.005} = 30.0\text{ N·m·s/rad}$，而系统总正阻尼为 $b_{\text{phys}} + K_d = 0.05 + 0.05 = 0.10\text{ N·m·s/rad}$，二者比值高达 $\frac{G_0}{b_{\text{phys}} + K_d} = 300$ 倍！

2. **过补偿（$\alpha = 1.25$）引发的自持匀速逃逸角速度**：
   - 对 $\dot q > 0$ 且 $v_\varepsilon \to 0^+$，电机施加正反馈推力 $+\alpha\tau_{c,\text{true}} = +0.1875\text{ N·m}$，物理摩擦与虚拟阻尼产生阻力 $\tau_{c,\text{true}} + (b_{\text{phys}} + K_d)\dot q = 0.150 + 0.10\,\dot q$；
   - 运动微分方程为：
     $$I\ddot q = \left(\alpha\tau_{c,\text{true}} - \tau_{c,\text{true}}\right) - (b_{\text{phys}} + K_d)\dot q = 0.0375 - 0.10\,\dot q$$
   - 令 $\ddot q = 0$（对任意正初速度均单调收敛至该稳定不动点），解得自持匀速逃逸角速度：
     $$\dot q_{\text{runaway}} = \frac{(\alpha - 1)\tau_{c,\text{true}}}{b_{\text{phys}} + K_d} = \frac{0.0375}{0.10} = +0.375\text{ rad/s}\quad (\approx 21.49^\circ/\text{s})$$
     （物理表现：手碰一下松开后，摆杆不仅不悬停，反而像幽灵推着一样以 `21.5°/s` 一路匀速滑向机械硬限位！）

3. **两种模式下的安全工程准则**：
   - **（i）零重力自由悬停 / 拖动示教模式**（无期望轨迹，必须用实测滤波速度 $\tilde{\dot q}$）：严格遵循**欠补偿原则** $\alpha \in [0.70, 0.85] < 1$ 防止逃逸，且平滑速度阈值必须兼顾抗噪与局部正阻尼：$v_\varepsilon \ge \max\!\left(\frac{\alpha\hat\tau_c}{b_{\text{phys}}+K_d},\ 3\sigma_{\dot q}\right)$（典型值 `0.06–0.12 rad/s`）；
   - **（ii）已知参考轨迹跟踪模式**：**严禁用实测速度 $\tilde{\dot q}$**，一律将零噪声解析期望速度 $\dot q_d(t)$ 喂入 $\hat\tau_c\tanh(\dot q_d(t)/v_\varepsilon)$ 做纯开环前馈，从根源切断测量正反馈与编码器噪声放大。

**评分要点**：第 1 问公式 1 分，$\tau_{\text{comp}}(0.02)\approx 0.15\text{ N·m}$ 1.5 分，比值 $300$ 倍 1.5 分；第 2 问列出净力矩方程 2.5 分，解出 $\dot q_{\text{runaway}} = 0.375\text{ rad/s}$ 2.5 分；第 3 问两模式区分准确各 1.5 分。

---

## Q8. 受限力矩单摆静态卡死角与倒立顶点 LQR 线性化（12 分，O4）

**参考答案**

1. **准静态抬升卡死证明与 $q_{\text{stall}}$ 计算**：
   - 令 $\dot q = 0,\ \ddot q = 0$，静力矩平衡要求电机输出 $\tau(q) = mgr\cos q$。在水平位 $q = 0$ 处所需最大抗重力矩为 $mgr\cos 0 = 0.650\text{ N·m} > \tau_{\max} = 0.500\text{ N·m}$，故单调准静态抬升必在水平位下方提前卡死。
   - 在 $q \in (-\pi/2, 0)$ 区间内令 $mgr\cos q_{\text{stall}} = \tau_{\max}$：
     $$\cos q_{\text{stall}} = \frac{0.500}{0.650} = \frac{10}{13} \approx 0.76923 \implies q_{\text{stall}} = -\arccos\!\left(\frac{10}{13}\right) \approx -0.69\text{ rad}\ (-0.6932\text{ rad},\ \text{即 }-39.72^\circ)$$

2. **倒立顶点雅可比线性化与开环极点**：
   - 将 $q = \frac{\pi}{2} + \delta q$ 代入重力项：$\cos\!\left(\frac{\pi}{2} + \delta q\right) = -\sin(\delta q) = -\delta q + O(\delta q^3)$；
   - 一阶线性化微分方程为 $I\delta\ddot q + b\delta\dot q - mgr\,\delta q = \tau$，整理为状态空间形式 $\delta\ddot q = \frac{mgr}{I}\delta q - \frac{b}{I}\delta\dot q + \frac{1}{I}\tau$。代入数值 $\frac{0.650}{0.020} = 32.5\text{ s}^{-2}$，$\frac{0.050}{0.020} = 2.5\text{ s}^{-1}$，$\frac{1}{0.020} = 50.0\text{ (kg·m}^2)^{-1}$：
     $$A = \begin{bmatrix} 0 & 1 \\ 32.5 & -2.5 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ 50.0 \end{bmatrix}$$
   - 特征方程 $\det(\lambda I - A) = \lambda^2 + 2.5\lambda - 32.5 = 0$：
     $$\lambda_{1,2} = \frac{-2.5 \pm \sqrt{2.5^2 + 4\times 32.5}}{2} = \frac{-2.5 \pm \sqrt{136.25}}{2} \implies \lambda_1 \approx +4.5863\text{ s}^{-1},\quad \lambda_2 \approx -7.0863\text{ s}^{-1}$$
   - 右半平面不稳定实极点 $\lambda_1 \approx +4.5863\text{ s}^{-1}$，对应开环指数倾覆时间常数：
     $$\tau_{\text{fall}} = \frac{1}{\lambda_1} \approx 0.2180\text{ s}\quad (\text{约 } 218\text{ ms})$$

3. **顶点静态可镇定极限角与切换判据**：
   - 在顶点附近 $\delta\dot q = 0$ 时，抗重力平衡需求为 $|mgr\cos(\pi/2 + \delta q)| = mgr|\sin\delta q| \le \tau_{\max}$，故静态极限偏角为：
     $$|\delta q|_{\max}^{\text{static}} = \arcsin\!\left(\frac{10}{13}\right) \approx 0.88\text{ rad}\ (0.8776\text{ rad},\ \text{即 } 50.28^\circ)$$
   - **Swing-Up $\to$ LQR 切换判据设计**：当摆杆荡向顶点且携带非零角速度 $\delta\dot q \neq 0$ 时，电机还需额外力矩刹停动能，因此实际受限吸引域远小于静态极限角 $0.88\text{ rad}$。工程上利用 LQR 黎卡提方程正定解 $P$ 构造二次 Lyapunov 水平集 $V(x) = x^T P x \le c$（其中常数 $c$ 满足在该椭球内 $|{-K_{\text{LQR}} x}| \le \tau_{\max}$，或工程简化为同时校验角度与角速度双门限 $|\delta q| < 0.30\text{ rad}$ 且 $|\delta\dot q| < 1.5\text{ rad/s}$）作为无冲击切换条件。

**评分要点**：第 1 问证明与算出 $-0.69\text{ rad}\ (-39.72^\circ)$ 共 4 分（漏负号扣 1 分）；第 2 问 $A, B$ 矩阵 3 分（`+32.5` 写反成 `-32.5` 扣 2 分），两个特征值与 $\tau_{\text{fall}} \approx 0.218\text{ s}$ 2 分；第 3 问算出 $0.88\text{ rad}\ (50.28^\circ)$ 1.5 分，答出需同时约束速度 $\delta\dot q$ 或 Lyapunov 椭球 $x^T P x \le c$ 1.5 分。

---

## 附：达标线解读

| 分数段 | 评估结论与后续动作 |
| :--- | :--- |
| **≥ 90 分** | 机电辨识、摩擦非线性与轨迹抗饱和内功扎实，可直接进入 `MS06` 拼装双电机竖直 `2R` 真机。 |
| **80 – 89 分** | 达标通过；针对失分点回看 [notes.md](notes.md) 对应章节（常见扣分点为 Q2c 小角共线陷阱与 Q3 因果相位偏差符号），修正代码后进入 `MS06`。 |
| **< 80 分** | **暂缓拼装第二颗电机**！在单关节台架上尚未吃透摩擦符号与饱和保护时，双连杆耦合重力矩翻倍会显著放大飞车风险；请重做错题对应的 Predict-Then-Poke 实验后再推进。 |
