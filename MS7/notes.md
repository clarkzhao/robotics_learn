# Milestone 7 知识点讲义与核心公式速查：二维运动学 OSC、各向异性刚度与无传感器力控

> 配套导读见 [README.md](README.md)；随堂试卷见 [exam.md](exam.md)；参考解答见 [sol.md](sol.md)。
> 物理约定：竖直平面 `2R` 机械臂，$x$ 轴水平向右，$y$ 轴竖直向上，重力加速度沿 $-y$（$g = 9.81\text{ m/s}^2$）。连杆长 $l_1, l_2$，关节角 $q = (q_1, q_2)^T$。

---

## 1. 运动学 OSC / 笛卡尔阻抗控制（Kinematic OSC / Cartesian Impedance）

### 1.1 从任务空间人工势能到无需 IK 的力矩控制律

给定末端正运动学 $x(q) \in \mathbb{R}^2$、雅可比矩阵 $J(q) = \frac{\partial x}{\partial q} \in \mathbb{R}^{2\times 2}$ 与参考轨迹 $(x_d, \dot x_d)$。构造任务空间二次型弹性势能：

$$
V_{\text{task}}(q) = \frac{1}{2}\big(x_d - x(q)\big)^T K_{\text{cart}}\big(x_d - x(q)\big), \qquad K_{\text{cart}} = K_{\text{cart}}^T \succ 0
$$

沿配置空间流形求负梯度，即得等效保守广义恢复力矩：

$$
\tau_{\text{spring}}(q) = -\left(\frac{\partial V_{\text{task}}}{\partial q}\right)^T = J(q)^T K_{\text{cart}}\big(x_d - x(q)\big)
$$

引入笛卡尔耗散阻尼力 $F_{\text{damp}} = D_{\text{cart}}\big(\dot x_d - \dot x\big) = D_{\text{cart}}\big(\dot x_d - J(q)\dot q\big)$（$D_{\text{cart}} = D_{\text{cart}}^T \succ 0$）并叠加 `MS05/MS06` 辨识出的重力补偿 $\tau_g(q)$ 与可选摩擦前馈 $\hat\tau_{\text{fric}}(\dot q)$，得到完整的**运动学操作空间控制律（Kinematic OSC）**：

$$
\tau_{\text{cmd}} = J(q)^T \Big[ R_{\text{task}} K_x R_{\text{task}}^T \big(x_d - x(q)\big) + R_{\text{task}} D_x R_{\text{task}}^T \big(\dot x_d - J(q)\dot q\big) \Big] + \tau_g(q) + \hat\tau_{\text{fric}}(\dot q)
$$

> **与 Khatib (1987) 动力学完整 OSC 的关系**：
> 完整动力学 OSC 写为 $\tau = J^T \Lambda(q)\big[\ddot x_d + K_p e_x + K_d \dot e_x - \dot J \dot q\big] + \mu(q,\dot q) + g(q)$，其中任务空间质量矩阵 $\Lambda(q) = \big(J(q)M(q)^{-1}J(q)^T\big)^{-1}$ 用于把各向异性的连杆惯量精确整形为单位阵。
> 在桌面准直驱 QDD（`DM-J4310` $N=10$，反射惯量极小）及中低速接触任务（$|\dot x| < 0.5\text{ m/s}$）中，科氏离心项与 $\dot J \dot q$ 远小于弹簧阻尼项，直接设定物理牛顿量纲的刚度 $K_{\text{cart}}$（单位 $\text{N/m}$）与阻尼 $D_{\text{cart}}$（单位 $\text{N·s/m}$）不仅省去了 $\Lambda(q)$ 在奇异点求逆发散的隐患，而且满足严格**李雅普诺夫能量无源性**（对静态目标 $\dot x_d = 0$，取总能量 $H = \frac{1}{2}\dot q^T M(q)\dot q + V_{\text{task}}(q)$，利用 $\dot M - 2C$ 斜对称性立得 $\dot H = -\dot q^T J^T D_{\text{cart}} J \dot q \le 0$，全局渐近稳定！）。

### 1.2 达妙 `DM-J4310` MIT 模式真机落地铁律

达妙驱动器板载 MIT 混合控制律为：

$$
\tau_{\text{motor}} = k_p^{\text{mit}}(q_{\text{des}} - q) + k_d^{\text{mit}}(\dot q_{\text{des}} - \dot q) + \tau_{\text{ff}}
$$

运行上位机 `1 kHz` 笛卡尔 OSC 时：
1. **严禁双重刚度叠加**：必须令 $k_p^{\text{mit}} = 0$！若遗留 $k_p^{\text{mit}} > 0$ 且 $q_{\text{des}}$ 未同步更新，电机将在关节空间死拽回旧角度，彻底扭曲笛卡尔柔顺方向。
2. **高频底层微阻尼增稳技巧**：理论上可令 $k_d^{\text{mit}} = 0$，完全靠上位机 $-J^T D_{\text{cart}} J\dot q$ 注入阻尼；但上位机受限于 `1 kHz` USB-CAN 通信延迟（约 `1–1.5 ms`），而驱动器板载 $k_d^{\text{mit}}$ 跑在 `20 kHz` FOC 环内。给板载保留微小物理阻尼底座（如 $k_d^{\text{mit}} = 0.05\text{ N·m·s/rad}$，$\dot q_{\text{des}} = 0$），能有效吸收离散采样引发的高频能量泄漏，显著拓宽不震颤的最大法向刚度 $k_n$。

---

## 2. 旋转任务坐标系与斜面各向异性刚度（Rotated Task Frame）

设接触表面或虚拟导轨相对世界水平轴 $+x$ 逆时针倾斜角为 $\phi$。定义正交任务坐标系 $\{\text{task}\}$：
- 沿导轨切向单位向量 $\hat t = (\cos\phi,\ \sin\phi)^T$（期望低刚度 $k_t$，自由滑动）；
- 垂直导轨法向单位向量 $\hat n = (-\sin\phi,\ \cos\phi)^T$（期望高刚度 $k_n$，刚性支撑）。

任务系到世界系的旋转矩阵为 $R_{\text{task}} = R_\phi = [\hat t\ \ \hat n] = \begin{bmatrix} \cos\phi & -\sin\phi \\ \sin\phi & \cos\phi \end{bmatrix} \in SO(2)$。将任务系对角刚度 $K_x = \operatorname{diag}(k_t, k_n)$ 相似变换回世界笛卡尔系：

$$
K_{\text{cart}} = R_\phi \begin{bmatrix} k_t & 0 \\ 0 & k_n \end{bmatrix} R_\phi^T
= \begin{bmatrix}
k_t \cos^2\phi + k_n \sin^2\phi & (k_t - k_n)\sin\phi\cos\phi \\
(k_t - k_n)\sin\phi\cos\phi & k_t \sin^2\phi + k_n \cos^2\phi
\end{bmatrix}
$$

**核心几何与物理性质**：
1. **谱不变性与对称正定**：正交相似变换保持特征值不变，$\lambda(K_{\text{cart}}) = \{k_t, k_n\}$。只要 $k_t, k_n > 0$，必有 $K_{\text{cart}} = K_{\text{cart}}^T \succ 0$，力场严格保守无旋（$\nabla \times F = 0$）。
2. **非对角耦合项 $K_{xy} = \frac{1}{2}(k_t - k_n)\sin(2\phi)$ 的物理触感**：当 $k_n \gg k_t$ 且 $0 < \phi < \pi/2$ 时，$K_{xy} < 0$。若外力强行把末端纯水平向右拉离平衡点 $\delta p = (\delta x, 0)^T$（$\delta x > 0$），控制器输出的恢复力为：
   $$
   F = -K_{\text{cart}}\delta p = \begin{bmatrix} -K_{xx}\delta x \\ -K_{yx}\delta x \end{bmatrix}, \qquad F_y = (k_n - k_t)\sin\phi\cos\phi\,\delta x > 0
   $$
   即**纯水平位移激发出竖直向上的抬升分力**，主动把末端推向倾角为 $\phi$ 的低势能滑槽谷底！阻尼矩阵同理取 $D_{\text{cart}} = R_\phi \operatorname{diag}(d_t, d_n) R_\phi^T$（工程上常按各轴等效质量 $m_{\text{eff}} \approx 0.3\text{–}0.6\text{ kg}$ 配准临界阻尼 $d_i = 2\zeta\sqrt{m_{\text{eff}} k_i}$，$\zeta \in [0.7, 1.0]$）。

---

## 3. 诱导关节刚度与外载几何刚度项（Induced & Geometric Joint Stiffness）

考虑静力映射 $\tau(q) = J(q)^T F(x(q))$，其中笛卡尔弹性力 $F(x) = K_{\text{cart}}(x_d - x)$。在任意平衡工作点 $(q_0, F_0)$（此处 $F_0 = K_{\text{cart}}(x_d - x(q_0))$ 为当前静态输出力）附近对 $q$ 做一阶泰勒展开。定义局部等效关节刚度矩阵 $K_q \triangleq -\frac{\partial \tau}{\partial q}\big|_{q_0}$。由乘积求导法则：

$$
\frac{\partial \tau_i}{\partial q_j} = \frac{\partial}{\partial q_j}\left(\sum_{k=1}^{2} J_{ki}(q) F_k(x(q))\right)
= \sum_{k=1}^{2} J_{ki}(q) \sum_{l=1}^{2} \underbrace{\frac{\partial F_k}{\partial x_l}}_{-(K_{\text{cart}})_{kl}} J_{lj}(q) + \sum_{k=1}^{2} \frac{\partial J_{ki}(q)}{\partial q_j} F_k
$$

写成紧凑矩阵形式即得**刚度映射基本定理**：

$$
K_q(q) = -\frac{\partial \tau}{\partial q} = \underbrace{J(q)^T K_{\text{cart}} J(q)}_{\text{运动学映射刚度 } K_{q,\text{kin}}} - \underbrace{\left.\frac{\partial \big(J(q)^T F\big)}{\partial q}\right|_{F = F_0}}_{\text{外载几何刚度项 } \Gamma(q, F_0)}
$$

其中第二项的第 $(i,j)$ 元为 $\Gamma_{ij}(q, F_0) = \sum_{k=1}^{2} \frac{\partial^2 x_k}{\partial q_i \partial q_j} F_{0,k}$（对称 Hessian 缩并，故 $K_q$ 始终严格对称！）。

### 3.1 两个不可忽视的工程推论

1. **零外载平衡点（$x(q_0) = x_d \implies F_0 = 0$）与无源性天花板**：
   自由空间悬停在目标点时 $\Gamma = 0$，$K_q = J(q)^T K_{\text{cart}} J(q) \succeq 0$。注意 $K_q$ 的最大特征值与力臂平方成正比：例如两杆全展时 $\|J\|_2 \approx l_1 + l_2 = 0.40\text{ m}$（详细奇异值 $\sqrt{0.4^2+0.2^2}\approx 0.447\text{ m}$），$\lambda_{\max}(K_q)$ 高达 $0.20\,k_{\max}$；而弯肘位形下同方向刚度映射可能仅 $0.04\,k_{\max}$（相差 **5 倍**！）。若在弯肘区把 $k_n$ 调到接近震颤边缘，机械臂一伸远必触发离散采样失稳自激！
2. **大接触力下的「压杆失稳 / 单摆拉直」几何效应（$F_0 \neq 0$）**：
   设 $K_{\text{cart}} = 0$（纯恒力输出模式），手臂伸直在 $q = (0, 0)$：
   - 若控制器持续向外施推力 $F_0 = (+F_x, 0)^T$（$F_x > 0$，相当于外力沿 $+x$ 拉伸连杆末端），此时 $\frac{\partial (J^T F_0)}{\partial q_1}\big|_{q=0} = -(l_1+l_2)F_x < 0$，故 $K_{q,11} = +(l_1+l_2)F_x > 0$，连杆像受拉弦/风向标一样趋于自动对准 $+x$；
   - 反之，若控制器持续向内拉（$F_x < 0$）或受压构型反号，$K_{q,11} = -(l_1+l_2)|F_x| < 0$ 呈现**负刚度（欧拉压杆屈曲失稳）**——若 $J^T K_{\text{cart}} J$ 在横向提供的正刚度不足以抵消该负几何刚度，肘部将突然向一侧折弯坍塌（Buckling）！

---

## 4. 奇异位形下的行为剖析：为什么 OSC 天然有界？

对 $J(q) \in \mathbb{R}^{2\times 2}$ 做奇异值分解 $J = U\Sigma V^T = \sigma_1 u_1 v_1^T + \sigma_2 u_2 v_2^T$（$\sigma_1 \ge \sigma_2 \ge 0$）：

| 映射类型 | 控制方程 | SVD 谱展开式 | 当 $\sigma_2 \to 0$（趋近奇异）时的渐近行为 |
| :--- | :--- | :--- | :--- |
| **运动学速度逆解** | $\dot q = J(q)^{-1} v_d$ | $\frac{u_1^T v_d}{\sigma_1} v_1 + \frac{u_2^T v_d}{\sigma_2} v_2$ | 增益 $\frac{1}{\sigma_2} \to \infty$，**关节指令爆速飞车** |
| **动力学解耦矩阵** | $\Lambda = (J M^{-1} J^T)^{-1}$ | 奇异方向有效质量 $\to \infty$ | 未正则化时奇异方向加速度力矩**发散** |
| **运动学 OSC** | $\tau = J(q)^T F_d$ | $\sigma_1 (u_1^T F_d) v_1 + \sigma_2 (u_2^T F_d) v_2$ | 增益 $\sigma_2 \to 0$，**力矩严格有界且平滑归零** |
| **无传感器力估计** | $\hat F = J(q)^{-T} \tau_{\text{res}}$ | $\frac{v_1^T \tau_{\text{res}}}{\sigma_1} u_1 + \frac{v_2^T \tau_{\text{res}}}{\sigma_2} u_2$ | 增益 $\frac{1}{\sigma_2} \to \infty$，**传感器噪声与摩擦死区爆炸放大** |

以竖直 `2R` 全伸直奇异位形 $q_2 = 0$ 为例（径向单位向量 $\hat e_r = (\cos q_1, \sin q_1)^T$，切向单位向量 $\hat e_\theta = (-\sin q_1, \cos q_1)^T$）：
- 此时 $J(q_1, 0) = \hat e_\theta \begin{bmatrix} l_1 + l_2 & l_2 \end{bmatrix}$，非零奇异方向为切向 $u_1 = \hat e_\theta$（$\sigma_1 = \sqrt{(l_1+l_2)^2 + l_2^2}$），退化左零空间为径向 $u_2 = \hat e_r$（$\sigma_2 = 0$）。
- **径向目标越界绝对安全**：即便把 $x_d$ 拖到工作空间外 10 米远，径向误差 $e_r \hat e_r \in \ker J^T$，映射力矩 $J^T (k_r e_r \hat e_r) \equiv 0$，手臂安静停在外边界上，绝不过流。
- **径向与切向物理触感的不对称对偶**：在 $q_2 = 0$ 处，外部径向推力完全由铝合金/碳纤连杆骨骼轴向硬承压（结构刚度近似无穷大，不耗电机电流）；而外部切向拨动力具有最长力臂 $l_1 + l_2$，在电机峰值力矩受限 $|\tau_i| \le \tau_{\max}$ 时，切向最大抗推力最弱（$F_{\theta,\max} = \min\big(\frac{\tau_{1,\max}}{l_1+l_2}, \frac{\tau_{2,\max}}{l_2}\big)$）。同时，一旦手臂完美卡在 $q_2 = 0$，若目标点突然沿径向往内缩回，由于径向主动恢复力矩 $\sigma_2 = 0$，除非存在微小切向扰动或肘部偏角 $q_2 \neq 0$，否则纯径向误差无法自己掰弯肘关节（死点效应 Dead-center）。

---

## 5. 无力传感器外力估计（Proprioceptive Wrench Estimation）

### 5.1 准静态残差法与 DLS 阻尼转置伪逆

在低速或静态工况下，刚体动力学简化为 $\tau_{\text{meas}} \approx \tau_g(q) + \tau_{\text{fric}}(\dot q) - J(q)^T F_{\text{env\_on\_ee}}$（若定义 $\tau_{\text{ext}} = J(q)^T F_{\text{ext}}$ 为外界作用于机械臂的广义外力矩，则 $\tau_{\text{meas}} + \tau_{\text{ext}} = \tau_g(q) + \tau_{\text{fric}}(\dot q)$，注意符号约定：电机为平衡外载所**额外多出**的测量力矩残差 $\tau_{\text{res}} \triangleq \tau_{\text{meas}} - \tau_g(q) - \hat\tau_{\text{fric}}(\dot q)$ 对应机械臂**施加给环境**的力 $F_{\text{apply}} = -\hat F_{\text{ext}}$；例如挂重物沿 $-y$ 下拉时，$F_{\text{ext}} = (0, -mg)^T$，电机需额外向上出力矩 $\tau_{\text{res}} = -J^T F_{\text{ext}}$，故 $\hat F_{\text{ext}} = -J^{-T}\tau_{\text{res}}$）。

为防止接近 $q_2 = 0, \pi$ 时 $\sigma_{\min}(J) \to 0$ 导致估计值发散，工程上统一采用**阻尼最小二乘（DLS）力观测器**：

$$
\hat F_{\text{ext}} = -(J(q)^T)^\#_{\lambda_F}\, \tau_{\text{res}} = -\Big(J(q) J(q)^T + \lambda_F^2 I_2\Big)^{-1} J(q)\,\big(\tau_{\text{meas}} - \tau_g(q) - \hat\tau_{\text{fric}}(\dot q)\big)
$$

**未建模摩擦误差传播上界**：设摩擦补偿残差为 $\Delta\tau_{\text{fric}}$，在非奇异区（$\lambda_F = 0$）：

$$
\|\Delta \hat F_{\text{ext}}\|_2 \le \|J(q)^{-T}\|_2 \|\Delta\tau_{\text{fric}}\|_2 = \frac{\|\Delta\tau_{\text{fric}}\|_2}{\sigma_{\min}(J(q))},
\qquad
|\Delta \hat F_k| \le \sum_{i=1}^{2} |(J^{-T})_{ki}|\,|\Delta\tau_{\text{fric},i}|
$$

### 5.2 动态无角加速度广义动量观测器（Generalized Momentum Observer）

当机械臂快速擦拭或摆动时，惯性力 $M(q)\ddot q$ 与科氏力 $C(q,\dot q)\dot q$ 不可忽略，但对 `14-bit` 编码器做二阶数值差分求 $\ddot q$ 会引入毁灭性的高频噪声。
利用拉格朗日动力学基本方程 $M(q)\ddot q + C(q,\dot q)\dot q + g(q) + \tau_{\text{fric}} = \tau + \tau_{\text{ext}}$ 及**斜对称恒等式 $\dot M(q) = C(q,\dot q) + C(q,\dot q)^T$**，定义广义动量 $p \triangleq M(q)\dot q$：

$$
\dot p = \dot M\dot q + M\ddot q = (C + C^T)\dot q + (\tau + \tau_{\text{ext}} - C\dot q - g - \tau_{\text{fric}}) = \tau + C(q,\dot q)^T\dot q - g(q) - \tau_{\text{fric}} + \tau_{\text{ext}}
$$

构造动量残差向量 $\hat r(t) \in \mathbb{R}^n$（对角正定增益矩阵 $K_O = \operatorname{diag}(\omega_{o,1}, \dots, \omega_{o,n}) \succ 0$）：

$$
\hat r(t) = K_O \left[ M(q(t))\dot q(t) - M(q(0))\dot q(0) - \int_0^t \Big(\tau + C(q,\dot q)^T\dot q - g(q) - \hat\tau_{\text{fric}} + \hat r(s)\Big)\,\mathrm{d}s \right]
$$

对时间求导立得：

$$
\dot{\hat r}(t) = K_O\big(\tau_{\text{ext}}(t) - \hat r(t)\big) \quad \Longleftrightarrow \quad \hat r_i(s) = \frac{\omega_{o,i}}{s + \omega_{o,i}}\,\tau_{\text{ext},i}(s)
$$

**精妙之处**：全程**零角加速度 $\ddot q$、零矩阵求逆 $M(q)^{-1}$**，$\hat r(t)$ 精确等价于真实外力矩 $\tau_{\text{ext}}$ 经过截止角频率为 $\omega_{o,i}$ 的一阶低通滤波器！随后再喂给 $\hat F_{\text{ext}} = (J^T)^\#_{\lambda_F} \hat r$（注意此处 $\tau_{\text{ext}} = +J^T F_{\text{ext}}$ 为环境作用于臂的广义力矩，无需负号），即可在高速运动中干净估计接触外力。

---

## 6. 间接力控：串联刚度模型与虚拟穿透法则（Indirect Force Control）

设被擦拭表面未受压时的法向坐标为 $n_{\text{surf}}$，环境自身法向接触刚度为 $k_{\text{env}}$（如海绵 $k_{\text{env}} \approx 1500\text{–}2000\text{ N/m}$，硬木桌面 $k_{\text{env}} > 2\times 10^4\text{ N/m}$），控制器设定法向刚度为 $k_n$。当虚拟平衡点 $n_d$ 设在表面下方（$n_d < n_{\text{surf}}$，定义虚拟穿透量 $\Delta n_d \triangleq n_{\text{surf}} - n_d > 0$）时，静态平衡位置 $n^*$ 满足力平衡：

$$
F_n = k_n (n^* - n_d) = k_{\text{env}} (n_{\text{surf}} - n^*)
$$

消去 $n^*$ 得到**串联弹簧等效刚度定律**：

$$
F_n = k_{\text{eq}}\,\Delta n_d, \qquad k_{\text{eq}} = \frac{k_n k_{\text{env}}}{k_n + k_{\text{env}}} < \min(k_n, k_{\text{env}})
$$

- **虚拟穿透深度公式**：为实现期望接触正压力 $F_{\text{des}}$，应取
  $$
  n_d = n_{\text{surf}} - \frac{F_{\text{des}}}{k_{\text{eq}}} \quad \Big(\text{当刚性环境 } k_{\text{env}} \gg k_n \text{ 时简化为 } n_d \approx n_{\text{surf}} - \frac{F_{\text{des}}}{k_n}\Big)
  $$
- **表面起伏/视觉标定误差敏感度**：若真实台面高度存在未知波动 $\delta n_{\text{surf}}$，接触力波动幅度为：
  $$
  |\delta F_n| = k_{\text{eq}}\,|\delta n_{\text{surf}}| \le k_n\,|\delta n_{\text{surf}}|
  $$
  **这就是柔顺力控的灵魂权衡**：取适中偏软的 $k_n = 500\text{–}600\text{ N/m}$ 时，哪怕单目相机或台面安装偏了 `±0.6 mm`，正压力波动也不过 `±0.36 N`，绝不会压碎鸡蛋或卡死机械臂；若盲目套用位置环思维设 $k_n = 5000\text{ N/m}$，仅仅 `1 mm` 的高度误差就会瞬间暴增 `5 N` 冲击力！
