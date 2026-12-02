# MS05 核心知识点讲义与公式速查（Notes）

> 配套里程碑说明见 [README.md](README.md)；随堂自测题见 [exam.md](exam.md)。
> 本讲义跳过教科书入门 PID 套话，直击准直驱（QDD）真机在系统辨识、摩擦补偿与大跨度轨迹跟踪中的六大硬核物理非理想性。

---

## 1. 坐标系约定与单关节完整非线性动力学

### 1.1 竖直平面角度约定（统一 manipulator 系与单摆系）

为保证 `MS01–MS10` 全链路代码零符号冲突，单摆严格沿用平面机械臂第一关节坐标系：
- 关节转轴沿 $+z$（垂直纸面向外，右手螺旋定正方向）；
- $q = 0$ 指向水平右方 $+x$ 轴，重力加速度 $\vec g = (0, -g)^T$ 沿 $-y$ 轴向下；
- 连杆综合质心距转轴距离为 $r = l_{\text{com}}$，总质量为 $m$，则重力势能为 $V(q) = mgr\sin q$；
- 对势能求导得重力力矩项：
  $$\tau_g(q) = \frac{\partial V(q)}{\partial q} = mgr\cos q$$

> **与经典控制教材倒立摆记号的双射换算**：控制理论教材常定义从竖直下垂位起算的偏角 $\phi = q + \frac{\pi}{2}$。注意三角恒等式 $\sin\phi = \sin\!\left(q + \frac{\pi}{2}\right) \equiv \cos q$：
> - **自然下垂稳定平衡点**：$q = -\frac{\pi}{2} \iff \phi = 0$，此时 $\tau_g = 0$，$\frac{\partial\tau_g}{\partial q} = +mgr > 0$（正恢复刚度）；
> - **水平最大重力臂点**：$q = 0 \iff \phi = \frac{\pi}{2}$，此时 $\tau_g = +mgr$（电机需输出逆时针正力矩托住摆杆）；
> - **竖直倒立不稳定平衡点（Apex）**：$q = +\frac{\pi}{2} \iff \phi = \pi$，此时 $\tau_g = 0$，$\frac{\partial\tau_g}{\partial q} = -mgr < 0$（负重力刚度，开环发散）。

### 1.2 含反射惯量与 Coulomb–Stribeck 摩擦的完整动力学

对于减速比 $N = 10$ 的 `DM-J4310-2EC` 驱动单摆（含连杆绕轴惯量 $I_{\text{link}}$、距轴 $l_p$ 处的点质量砝码 $m_p$、转子惯量 $I_m$），折算到关节输出轴的完整动力学方程为：

$$I\ddot q + \underbrace{b\dot q + \tau_c\operatorname{sgn}(\dot q) + (\tau_s - \tau_c)e^{-(\dot q / v_s)^2}\operatorname{sgn}(\dot q)}_{\tau_{\text{fric}}(\dot q)} + mgr\cos q = \tau$$

其中各项物理含义与典型量级如下：
1. **输出侧等效总惯量**：
   $$I = I_{\text{link}} + m_p l_p^2 + N^2 I_m$$
   其中 $N^2 I_m$ 为行星减速器放大的转子反射惯量（对应 MuJoCo `<joint armature="..."/>`）。对于 `200 mm` 轻质铝杆 + `200g` 砝码，$m_p l_p^2 = 0.20 \times 0.20^2 = 0.0080\text{ kg·m}^2$，而 $N^2 I_m \approx 0.0035\text{ kg·m}^2$ 占比近三成，**绝不可忽略**。
2. **总一阶质量矩（静不平衡量）**：
   $$mgr = (m_{\text{link}} r_{\text{link}} + m_p l_p) g$$
   注意在任何仅旋转的关节动力学中，$m$ 与 $r$ 永远以乘积 $mgr$（或 $mr$）形式成对出现，单靠关节力矩与角度测量**无法单独拆分 $m$ 与 $r$**。
3. **三段式摩擦机理（Viscous + Coulomb + Stribeck）**：
   - $b\dot q$：润滑脂剪切与涡流引起的线性粘滞阻尼（`N·m·s/rad`）；
   - $\tau_c\operatorname{sgn}(\dot q)$：动摩擦（库仑干摩擦，`DM-J4310` 10:1 行星齿实测约 `0.10–0.22 N·m`）；
   - $\tau_s > \tau_c$：最大静摩擦（Breakaway torque / Stiction），$v_s$ 为 **Stribeck 特征速度**（典型值 `0.02–0.10 rad/s`）。

### 1.3 为什么 Stribeck 效应会导致低速 PID 积分器产生 Stick-Slip 爬行？

对 $\dot q > 0$ 求摩擦曲线的局部微分阻尼（切线斜率）：

$$\frac{\partial \tau_{\text{fric}}(\dot q)}{\partial \dot q} = b - \frac{2(\tau_s - \tau_c)\dot q}{v_s^2} e^{-(\dot q / v_s)^2}$$

在极低速混合润滑区（$0 < \dot q \lesssim v_s$），第二项指数衰减引起摩擦随速度增大而骤降，切线斜率往往变成**负值**（等效负阻尼）！当你在低速精细定位时开大 PID 的积分增益 $K_i$：
1. **Stick 阶段**：关节被静摩擦 $\tau_s$ 卡死（$\dot q = 0$），积分器不断蓄能直至总力矩突破 $\tau_s$；
2. **Slip 突跳阶段**：一旦起动，摩擦瞬间从 $\tau_s$ 跌落至 $\tau_c$（净多余驱动力矩 $\Delta\tau = \tau_s - \tau_c > 0$），负斜率区像顺风推一把使转子猛冲过头；
3. **再卡死阶段**：误差反号后速度降回零再次被卡死，周而复始形成锯齿状 **Stick-Slip 极限环**。

---

## 2. 参数线性化回归器（Linear-in-Parameters）与持续激励

### 2.1 四参数标准线性回归形式

当运动主要处于超 Stribeck 速度区（$|\dot q| \gg v_s$，指数项衰减为零）时，虽然方程关于状态 $(q, \dot q)$ 含非光滑 $\operatorname{sgn}(\dot q)$ 与三角函数 $\cos q$，但关于未知集总参数向量 $\theta \in \mathbb{R}^4$ **严格线性**：

$$Y(q, \dot q, \ddot q)\,\theta = \tau, \qquad Y(q, \dot q, \ddot q) = \begin{bmatrix} \ddot q & \dot q & \operatorname{sgn}(\dot q) & \cos q \end{bmatrix}, \qquad \theta = \begin{bmatrix} I \\ b \\ \tau_c \\ mgr \end{bmatrix}$$

采集 $M$ 个时刻的数据（通常剔除 $|\dot q_k| < v_{\text{min}}$ 的过零死区点以避免静摩擦双值模糊与 Stribeck 污染），纵向堆叠为 $\mathbf{Y} \in \mathbb{R}^{M\times 4}$ 与 $\boldsymbol{\tau} \in \mathbb{R}^M$。当 $\operatorname{rank}(\mathbf{Y}) = 4$ 时，普通最小二乘（OLS）唯一闭式解及参数估计协方差为：

$$\hat\theta = (\mathbf{Y}^T\mathbf{Y})^{-1}\mathbf{Y}^T\boldsymbol{\tau}, \qquad \operatorname{Cov}(\hat\theta) = \hat\sigma_\varepsilon^2 (\mathbf{Y}^T\mathbf{Y})^{-1}, \quad \hat\sigma_\varepsilon^2 = \frac{\|\boldsymbol{\tau} - \mathbf{Y}\hat\theta\|_2^2}{M - 4}$$

> **Stribeck 非线性参数的工程两步法**：注意特征速度 $v_s$ 位于指数 $e^{-(\dot q/v_s)^2}$ 内部，**不属于线性参数**！若需精细刻画低速摩擦轮廓，切勿强塞进线性 OLS，而应采用两步法：
> 1. 先卸下偏心摆杆（仅留对称光轴/法兰，$\tau_g \equiv 0$）或在已知 $\widehat{mgr}\cos q$ 后将其从 $\tau$ 中扣除，令电机跟踪一系列准静态极慢匀速斜坡（$\ddot q \approx 0$，$\dot q \in [-2.0, +2.0]\text{ rad/s}$ 密集取点），用非线性最小二乘（Levenberg–Marquardt）直接拟合静态 $(\dot q, \tau_{\text{fric}})$ 散点得到 $(\tau_c, \tau_s, b, v_s)$；
> 2. 再挂上摆杆与砝码跑宽频动态激励轨迹，用线性 OLS 精确锁死 $(I, mgr)$ 并复核 $(b, \tau_c)$。

### 2.2 持续激励（Persistent Excitation）与条件数 $\kappa(\mathbf{Y})$

由矩阵扰动理论，力矩测量/建模残差 $\Delta\boldsymbol{\tau}$ 对参数估计的相对误差放大受回归矩阵条件数 $\kappa(\mathbf{Y}) = \frac{\sigma_{\max}(\mathbf{Y})}{\sigma_{\min}(\mathbf{Y})}$ 控制（且 $\kappa(\mathbf{Y}^T\mathbf{Y}) = \kappa(\mathbf{Y})^2$）。常见导致 $\mathbf{Y}$ 秩亏或病态的三大死穴：
1. **恒速运动**（$\dot q \equiv \omega_0 > 0$）：第 1 列 $\ddot q \equiv 0$（$I$ 完全不可观），且第 2 列 $\dot q \equiv \omega_0$ 与第 3 列 $\operatorname{sgn}(\dot q) \equiv +1$ 严格共线（$b$ 与 $\tau_c$ 无法拆分），$\operatorname{rank}(\mathbf{Y}) \le 2$；
2. **绕下垂平衡点的单频微幅正弦摆动**（$q(t) = -\frac{\pi}{2} + \epsilon\sin(\omega_0 t),\ |\epsilon|\ll 1$）：此时 $\cos q = \sin(\epsilon\sin\omega_0 t) \approx \epsilon\sin(\omega_0 t)$，而 $\ddot q = -\epsilon\omega_0^2\sin(\omega_0 t) \approx -\omega_0^2\cos q$！第 1 列与第 4 列近似严格反比例共线，你只能辨识出组合量 $(mgr - I\omega_0^2)$，拆不开 $I$ 和 $mgr$；
3. **列量纲严重失衡**：在动态轨迹中 $\ddot q$ 幅值常达 `20–50 rad/s²`，而 $|\cos q| \le 1$。在计算条件数与数值求解时，应对 $\mathbf{Y}$ 做列范数归一化（Column Scaling）并用 `np.linalg.lstsq`（底层 SVD / QR 分解），**严禁在代码里显式求逆 `inv(Y.T @ Y)`**。

**多谐波傅里叶激励轨迹模板**（Swevers et al., 1997）：

$$q_{\text{exc}}(t) = q_0 + \sum_{k=1}^{K} \left[ \frac{a_k}{\omega_f k}\sin(\omega_f k t) - \frac{b_k}{\omega_f k}\cos(\omega_f k t) \right]$$

取基频 $\omega_f = 2\pi \times 0.2\text{ rad/s}$（周期 `5 s`，连采 3 个整周期共 `15 s`），叠加 $K=4$ 个谐波（覆盖 `0.2 Hz` 慢速重力段至 `2.5 Hz` 高加速度惯量段），即可轻松将归一化条件数压至 $\kappa(\bar{\mathbf{Y}}) < 15$。

---

## 3. 离线加速度估计：为什么因果差分会毁掉 OLS？

### 3.1 因果滤波相位滞后污染定理（定量剖析）

真机 CAN 帧只返回位置 $q_k$ 与低精度速度 $\dot q_k$，不直接测角加速度 $\ddot q_k$。新手最常犯的致命错误是：对单侧有限差分做一次普通前向因果低通滤波 `lfilter`（例如一阶低通 $H(s) = \frac{\omega_c}{s + \omega_c}$）得到 $\hat{\ddot q}(t)$，然后直接拿 $\hat{\ddot q}(t)$、未对齐滤波的 $\dot q(t)$ 与 $\tau(t)$ 喂给最小二乘！

考察正弦运动 $q(t) = A\sin(\omega t)$：真实速度 $\dot q(t) = A\omega\cos(\omega t)$ 与真实加速度 $\ddot q(t) = -A\omega^2\sin(\omega t)$ 在整周期内**严格正交**（$\int_0^T \ddot q(t)\dot q(t)\,dt = 0$）。
但经过因果一阶低通 $H(j\omega) = \frac{1}{1 + j\eta}$（记频率比 $\eta = \omega / \omega_c$，幅值衰减 $\frac{1}{\sqrt{1+\eta^2}}$，相位滞后 $\Delta\phi = \arctan\eta$）后，稳态加速度变成：

$$\hat{\ddot q}(t) = \frac{-A\omega^2}{\sqrt{1+\eta^2}}\sin(\omega t - \Delta\phi) = \frac{1}{1+\eta^2}\ddot q(t) + \frac{\eta\omega}{1+\eta^2}\dot q(t)$$

看右边第二项：**相位滞后把一部分真实的惯性加速度投影到了速度基函数 $\dot q(t)$ 上**！用 $[\hat{\ddot q}(t),\ \dot q(t)]$ 去拟合真实无噪力矩 $\tau(t) = I\ddot q(t) + b\dot q(t)$，由于张成子空间相同，令正交基系数相等立得渐近有偏估计：

$$\hat I = I(1 + \eta^2), \qquad \hat b = b - I\eta\omega = b - \frac{I\omega^2}{\omega_c}$$

**触目惊心的工程后果**：取典型真机参数 $I = 0.02\text{ kg·m}^2,\ b = 0.05\text{ N·m·s/rad}$，激励频率 $\omega = 20\text{ rad/s}$，滤波截止频率 $\omega_c = 40\text{ rad/s}$（$\eta = 0.5$），算出的阻尼竟然是 $\hat b = 0.05 - 0.20 = -0.15\text{ N·m·s/rad} < 0$！把负阻尼回填进仿真或前馈器会直接引发系统爆炸。

### 3.2 正确工程流：零相位 `filtfilt` + 双端同滤波器（Filtered Regressor）

1. **零相位双向滤波**：离线处理完整序列时拥有“未来数据”，调用 `scipy.signal.filtfilt(b_butt, a_butt, x)` 先正向滤波一次、反转时间轴再反向滤波一次。等效频响为：
   $$H_{\text{eff}}(j\omega) = H(j\omega) H(-j\omega) = |H(j\omega)|^2 \in \mathbb{R}_{\ge 0}$$
   **全频段相位滞后恒等于 0**（$\angle H_{\text{eff}}(j\omega) \equiv 0$），彻底消灭正交通道串扰！
2. **二阶中心差分**：在零相位平滑后的位置序列 $\tilde q_k$ 上用对称模板求导（截断误差 $O(\Delta t^2)$ 且零群延迟）：
   $$\tilde{\dot q}_k = \frac{\tilde q_{k+1} - \tilde q_{k-1}}{2\Delta t}, \qquad \tilde{\ddot q}_k = \frac{\tilde q_{k+1} - 2\tilde q_k + \tilde q_{k-1}}{\Delta t^2}$$
3. **方程两端频带严格对齐（Filtered Dynamic Model）**：由于线性算子可交换，对非线性项 $\operatorname{sgn}(\dot q)$、$\cos q$ 构造好原始回归行后，**对 $\mathbf{Y}$ 的每一列与测量力矩 $\boldsymbol{\tau}$ 施加完全相同的零相位低通滤波器 $\mathcal{F}_0[\cdot]$**：
   $$\mathcal{F}_0[\mathbf{Y}]\,\theta = \mathcal{F}_0[\boldsymbol{\tau}]$$
   这样连 `filtfilt` 带来的幅值滚降 $|H(j\omega)|^2$ 也在等式两边完美抵消！最后切掉首尾各 `0.3 s` 的滤波器边界瞬态窗口即可送入 `lstsq`。

---

## 4. 轨迹时间缩放：梯形/三角形剖面与 7 段式 S-Curve

### 4.1 梯形速度剖面与三角形退化判据

设点对点总位移幅值为 $D = |q_f - q_0| > 0$，方向符号 $\sigma = \operatorname{sgn}(q_f - q_0)$，给定最大速度 $v_{\max} > 0$ 与最大加速度 $a_{\max} > 0$。
从静止加速到 $v_{\max}$ 需时间 $t_a = \frac{v_{\max}}{a_{\max}}$，走过位移 $\frac{v_{\max}^2}{2a_{\max}}$；对称减速同样走过 $\frac{v_{\max}^2}{2a_{\max}}$。由此定义**临界位移**：

$$D_{\text{crit}} = \frac{v_{\max}^2}{a_{\max}}$$

| 工况判据 | 实际峰值速度 $v_p$ | 加速时间 $t_a$ | 匀速时间 $t_v$ | 总运动时间 $T$ |
| :--- | :--- | :--- | :--- | :--- |
| **常规梯形**（$D \ge D_{\text{crit}}$） | $v_{\max}$ | $\dfrac{v_{\max}}{a_{\max}}$ | $\dfrac{D - D_{\text{crit}}}{v_{\max}} = \dfrac{D}{v_{\max}} - \dfrac{v_{\max}}{a_{\max}}$ | $\dfrac{D}{v_{\max}} + \dfrac{v_{\max}}{a_{\max}}$ |
| **退化三角形**（$D < D_{\text{crit}}$） | $\sqrt{a_{\max} D} < v_{\max}$ | $\sqrt{\dfrac{D}{a_{\max}}}$ | $0$ | $2\sqrt{\dfrac{D}{a_{\max}}}$ |

### 4.2 7 段式加加速度受限（Jerk-Limited Double-S / S-Curve）剖面

梯形剖面在 $t = 0, t_a, t_a+t_v, T$ 四个切换点处加速度 $\ddot q(t)$ 发生 $\pm a_{\max}$ 阶跃跳变（$\dddot q = \pm\infty$），导致动力学前馈力矩 $\tau_{\text{ff}} = I\ddot q + \dots$ 出现幅值为 $I a_{\max}$ 的方波突变，激发机械谐振与电流超调。

引入最大加加速度（Jerk）约束 $|\dddot q(t)| \le j_{\max}$，对称 **7 段式 S-Curve** 的加加速度序列为 $\{+j_{\max},\ 0,\ -j_{\max},\ 0,\ -j_{\max},\ 0,\ +j_{\max}\}$：

1. **判断加速段能否触及 $a_{\max}$（匀加速段是否存在）**：
   加加速斜坡升至 $a_{\max}$ 耗时 $t_j = \frac{a_{\max}}{j_{\max}}$，一升一降两段斜坡累计获得的速度增量为 $\Delta v_j = \frac{a_{\max}^2}{j_{\max}}$。
   - **情形 A（$v_{\max} \ge \frac{a_{\max}^2}{j_{\max}}$，可达 $a_{\max}$）**：
     $$t_j = \frac{a_{\max}}{j_{\max}}, \qquad t_{ca} = \frac{v_{\max}}{a_{\max}} - \frac{a_{\max}}{j_{\max}}, \qquad T_a = 2t_j + t_{ca} = \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}}$$
   - **情形 B（$v_{\max} < \frac{a_{\max}^2}{j_{\max}}$，达不到 $a_{\max}$，加速度呈三角形）**：
     令 $t_{ca} = 0$，实际峰值加速度 $a_p = \sqrt{v_{\max} j_{\max}} < a_{\max}$，则 $t_j = \sqrt{\frac{v_{\max}}{j_{\max}}}$，$T_a = 2t_j$。
2. **利用奇对称性秒算加速段位移 $\Delta q_a$**：
   由于 $[0, T_a]$ 上的速度曲线 $v(t)$ 关于中点 $(T_a/2,\ v_{\max}/2)$ 中心对称（即 $v(t) + v(T_a - t) \equiv v_{\max}$），无论情形 A 或 B，完整加速段走过的位移恒等于平均速度 $\frac{1}{2}v_{\max}$ 乘以 $T_a$：
   $$\Delta q_a = \frac{1}{2} v_{\max} T_a$$
3. **判断匀速巡航段是否存在（$D \ge 2\Delta q_a$）**：
   - 若 $D \ge 2\Delta q_a$（完整 7 段或无匀加速 5 段）：匀速时间 $T_v = \frac{D - 2\Delta q_a}{v_{\max}}$，总时间 $T_{\text{total}} = 2T_a + T_v$。特别地在情形 A 下：
     $$T_{\text{total}} = \frac{D}{v_{\max}} + \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}} = T_{\text{trap}} + t_j$$
     **黄金结论**：在不触发短行程退化时，将梯形轨迹升级为 $C^2$ 光滑的 7 段式 S-Curve，全程总耗时**仅仅多付出一个 $t_j = a_{\max}/j_{\max}$**（通常仅 `50–100 ms`），却能将力矩阶跃彻底削平为连续斜坡！
   - 若 $D < 2\Delta q_a$（短行程退化，$T_v = 0$，达不到 $v_{\max}$）：此时峰值速度 $v_p < v_{\max}$：
     - 若 $D \ge \frac{2 a_{\max}^3}{j_{\max}^2}$（仍可达 $a_{\max}$）：由 $D = 2\Delta q_a(v_p) = v_p\left(\frac{v_p}{a_{\max}} + \frac{a_{\max}}{j_{\max}}\right)$ 解一元二次方程 $\frac{1}{a_{\max}}v_p^2 + t_j v_p - D = 0$ 得唯一正根 $v_p = \frac{a_{\max}}{2}\left(\sqrt{t_j^2 + \frac{4D}{a_{\max}}} - t_j\right)$；
     - 若 $D < \frac{2 a_{\max}^3}{j_{\max}^2}$（既达不到 $v_{\max}$ 也达不到 $a_{\max}$，纯 4 段 Jerk 脉冲）：$t_{ca} = T_v = 0$，由 $D = 2 j_{\max} t_j^3$ 直接给出闭式解 $t_j = \left(\frac{D}{2 j_{\max}}\right)^{1/3}$，总时间 $T_{\text{total}} = 4 t_j$！

---

## 5. 执行器饱和与 Back-Calculation 动态抗饱和（Anti-Windup）

`DM-J4310` 受驱动板相电流极限与你在主机侧设定的安全钳位 $\tau_{\lim}$ 约束，真实输出力矩为 $\tau_{\text{act}} = \operatorname{sat}(\tau_{\text{unsat}}, \tau_{\lim})$，其中 $\operatorname{sat}(u, \tau_{\lim}) = \operatorname{clip}(u, -\tau_{\lim}, +\tau_{\lim})$。

当控制律包含积分器 $z_I$（如 $\tau_{\text{unsat}} = K_p e + K_d \dot e + z_I + \tau_{\text{ff}}$）时，一旦发生堵转或大阶跃饱和（$|\tau_{\text{unsat}}| > \tau_{\lim}$），反馈环等效开路。**Back-Calculation** 通过将执行器饱和差值 $\tau_{\text{act}} - \tau_{\text{unsat}}$ 以追踪时间常数 $T_t$ 动态负反馈回积分器入口：

$$\dot z_I = K_i e + \frac{1}{T_t}\left(\tau_{\text{act}} - \tau_{\text{unsat}}\right)$$

- **未饱和区**（$|\tau_{\text{unsat}}| \le \tau_{\lim}$）：$\tau_{\text{act}} - \tau_{\text{unsat}} = 0$，退化为完全正常的线性积分器 $\dot z_I = K_i e$；
- **饱和稳态行为**（设恒定堵转误差 $e_0 > 0$，$\dot e = 0$，$\tau_{\text{ff}} = 0$，$\tau_{\text{act}} = +\tau_{\lim}$）：令 $\dot z_I = 0$ 得稳态积分值：
  $$z_I^* = \tau_{\lim} - K_p e_0 + K_i T_t e_0 \implies \tau_{\text{unsat}}^* = \tau_{\lim} + K_i T_t e_0$$
  积分器不会无休止冲向无穷大，而是被紧锁在饱和边界上方仅高出 $K_i T_t e_0$ 的微幅缓冲区内，一旦误差反向几乎瞬间退饱和！
- **离散化步长稳定红线**：在采样周期 $\Delta t$ 下采用前向欧拉更新 $z_{I,k+1} = z_{I,k} + \Delta t\left[K_i e_k + \frac{1}{T_t}(\tau_{\text{act},k} - \tau_{\text{unsat},k})\right]$，饱和期间齐次特征根为 $z = 1 - \frac{\Delta t}{T_t}$。数值稳定要求 $0 < \Delta t < 2T_t$，**无振荡单调退饱和要求 $\Delta t \le T_t$**（工程推荐整定：$T_t \in [5\Delta t,\ 0.25 T_i]$，其中 $T_i = K_p / K_i$）。

---

## 6. 光滑 `tanh` 摩擦补偿的死区、噪声放大与自激极限环陷阱

理想干摩擦补偿 $\hat\tau_f = \hat\tau_c\operatorname{sgn}(\dot q)$ 在 $\dot q = 0$ 处不连续。真实 `14-bit` 编码器存在微幅速度测量噪声 $\tilde{\dot q} = \dot q + \eta_v$，静止时 $\eta_v$ 正负交替翻转会触发电机以 `1 kHz` 输出 $\pm\hat\tau_c$ 满幅方波振鸣。工程上改用光滑双曲正切函数：

$$\tau_{\text{comp}}(v) = \alpha \hat\tau_c \tanh\!\left(\frac{v}{v_\varepsilon}\right)$$

但**喂给 $\tau_{\text{comp}}(v)$ 的速度变量 $v$ 选谁**，决定了系统是丝滑如丝绸还是原地起飞：

1. **有参考轨迹跟踪模式（$q_d(t), \dot q_d(t)$ 已知）—— 铁律：永远喂期望速度 $v = \dot q_d(t)$！**
   $$\tau_{\text{ff}}(t) = \hat I \ddot q_d(t) + \hat b \dot q_d(t) + \hat\tau_c \tanh\!\left(\frac{\dot q_d(t)}{v_\varepsilon}\right) + \widehat{mgr}\cos q_d(t)$$
   因为 $\dot q_d(t)$ 是解析生成的零噪声光滑信号，开环前馈完全不构成测量正反馈回路，**绝不改变闭环极点，也绝不放大编码器噪声**。
2. **无参考轨迹的零重力拖动 / 自由悬停模式（$\dot q_d \equiv 0, K_p = 0$）—— 必须喂实测滤波速度 $v = \dot q$，此时构成正反馈回路！**
   必须同时守住两条硬边界：
   - **欠补偿铁律（防高速逃逸）**：取欠补偿系数 $\alpha \in [0.70, 0.85] < 1$。若因参数误差出现过补偿（$\alpha \hat\tau_c > \tau_{c,\text{true}}$），在粘滞阻尼较小时，一旦手指拨动使 $|\dot q|$ 越过阈值，电机输出推力大于真实物理阻力，摆杆会自动加速飞车！
   - **零点局部正阻尼与抗噪铁律（防静止微颤）**：$\tau_{\text{comp}}(\dot q)$ 在 $\dot q = 0$ 处的切线斜率相当于注入了**负虚拟阻尼** $-G_0 = -\frac{\alpha\hat\tau_c}{v_\varepsilon}$。
     1. 若真实静摩擦在微米级预滑动区（Pre-sliding / Dahl 刷毛弹性区）表现为有限阻尼，或考虑采样延迟，必须保证零点净微分阻尼为正且不过度放大速度噪声标准差 $\sigma_{\dot q}$：
        $$v_\varepsilon \ge \max\!\left(\frac{\alpha\hat\tau_c}{b_{\text{phys}} + K_d},\; 3\sigma_{\dot q}\right)$$
     2. 实测经验值：在 `DM-J4310` 上取 $\alpha = 0.75\text{–}0.80$、$v_\varepsilon = 0.06\text{–}0.12\text{ rad/s}$、配合微小物理稳定垫底阻尼 $K_d = 0.08\text{ N·m·s/rad}$，即可实现“手指一碰即走、松手即刻失重凝滞且安静无声”的黄金手感。

---

## 7. 真机辨识参数回填 MuJoCo MJCF 对照表

在 MuJoCo 中无需手写 `tanh` 摩擦近似——MuJoCo 的凸优化约束求解器原生支持精确干摩擦锥（Box-constrained friction loss，静止时自动计算满足 $|\tau_f| \le \tau_c$ 的静摩擦力矩实现真正锁死）：

```xml
<mujoco model="dm_j4310_pendulum">
  <compiler angle="radian" coordinate="local"/>
  <option timestep="0.001" integrator="implicitfast" gravity="0 -9.81 0"/>
  <worldbody>
    <body name="link1" pos="0 0 0">
      <!-- pos="0 0 0" 时沿 +x 建模连杆，q=0 即水平向右，与数学推导 100% 同构 -->
      <joint name="j1" type="hinge" axis="0 0 1"
             armature="0.0035"
             damping="0.050"
             frictionloss="0.150"/>
      <inertial pos="0.189 0 0" mass="0.350" diaginertia="0.001 0.0045 0.0045"/>
      <geom type="capsule" fromto="0 0 0 0.20 0 0" size="0.012"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="tau_j1" joint="j1" ctrlrange="-12.5 12.5" ctrllimited="true"/>
  </actuator>
</mujoco>
```

> **注意惯量去重（严禁把 $N^2 I_m$ 算两遍！）**：OLS 辨识出的总惯量为 $I_{\text{total}} = I_{\text{link+load, origin}} + N^2 I_m$。当你在 MJCF `<joint>` 上填写了 `armature="0.0035"`（即 $N^2 I_m$）后，MuJoCo 会在组装广义质量矩阵时自动加上 `armature`；因此 `<inertial>` 的平行轴定理惯量 $m r^2 + I_{\text{com}}$ 只能填**纯连杆+砝码机械部分** $I_{\text{total}} - N^2 I_m$，否则惯量会被重复累加！
