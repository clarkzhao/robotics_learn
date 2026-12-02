# MS06 核心知识点讲义与公式速查（Notes）

> 配套里程碑说明见 [README.md](README.md)；随堂自测题见 [exam.md](exam.md)。
> 本讲义涵盖竖直平面 `2R` 完整拉格朗日动力学推导、双电机 CAN 菊花链硬件工程规范、关节空间阻抗 LaSalle 稳定性证明，以及离散采样保持（ZOH）与环路延迟下的无源性丧失与精确稳定刚度边界。

---

## 1. 竖直平面 `2R` 完整拉格朗日动力学推导

### 1.1 几何参数、质心运动学与集总惯性常数

延续全局坐标系约定：基座位于原点，转轴均沿 $+z$，水平向右为 $+x$，竖直向上为 $+y$，重力加速度 $\vec g = (0, -g)^T$ 沿 $-y$。
- **连杆 1（大臂）**：长度 $l_1$，总质量 $m_1$，质心距肩轴 $r_1$，绕自身质心的转动惯量 $I_{c1}$，肩关节电机反射转子惯量 $I_{a1} = N_1^2 I_{m1}$；
  > *真机建模贴士*：锁死在连杆 1 末端（肘轴中心 $l_1$ 处）的第 2 颗 `DM-J4310` 定子壳体质量 $m_{\text{stat2}}$ 始终随大臂绕肩轴做半径为 $l_1$ 的圆周运动，可直接并入连杆 1 的等效质量与等效质心：$m_1 \leftarrow m_{\text{rod1}} + m_{\text{stat2}}$，$m_1 r_1 \leftarrow m_{\text{rod1}} r_{\text{rod1}} + m_{\text{stat2}} l_1$。
- **连杆 2（小臂 + 可选末端负载 $m_p$）**：长度 $l_2$，小臂质量 $m_2$（质心距肘轴 $r_2$，绕质心惯量 $I_{c2}$），肘关节反射转子惯量 $I_{a2} = N_2^2 I_{m2}$；若在末端 $l_2$ 处加挂点质量砝码 $m_p$，在势能中单独写出或在惯量中按平行轴定理并入小臂均可。

记 $c_1 = \cos q_1,\ s_1 = \sin q_1,\ c_2 = \cos q_2,\ s_2 = \sin q_2,\ c_{12} = \cos(q_1+q_2),\ s_{12} = \sin(q_1+q_2)$。两连杆质心坐标与速度平方为：

$$p_{c1} = \begin{bmatrix} r_1 c_1 \\ r_1 s_1 \end{bmatrix} \implies v_{c1}^2 = r_1^2 \dot q_1^2$$

$$p_{c2} = \begin{bmatrix} l_1 c_1 + r_2 c_{12} \\ l_1 s_1 + r_2 s_{12} \end{bmatrix} \implies v_{c2}^2 = l_1^2 \dot q_1^2 + r_2^2(\dot q_1 + \dot q_2)^2 + 2 l_1 r_2 c_2\,\dot q_1(\dot q_1 + \dot q_2)$$

> *关于电机 2 转子反射惯量的精确项 vs 对角 `armature` 模型*：物理上电机 2 定子随连杆 1 以 $\dot q_1$ 旋转，故其转子在惯性系下的绝对角速度为 $\dot q_1 + N_2 \dot q_2$，精确转子动能为 $\frac{1}{2}I_{m2}(\dot q_1 + N_2\dot q_2)^2 = \frac{1}{2}I_{m2}\dot q_1^2 + N_2 I_{m2}\dot q_1\dot q_2 + \frac{1}{2}N_2^2 I_{m2}\dot q_2^2$。在 MuJoCo 标准 `<joint armature="Ia2"/>` 及工业准直驱建模中，通常忽略量级小 $N_2$ 倍的交叉项 $N_2 I_{m2}$ 与小 $N_2^2$ 倍的 $I_{m2}$，直接采用纯对角反射惯量 $\frac{1}{2}I_{a1}\dot q_1^2 + \frac{1}{2}I_{a2}\dot q_2^2$。下文与考题统一采用与 MuJoCo `<joint armature="..."/>` 严格一致的对角 `armature` 约定。

### 1.2 显式 $2\times 2$ 广义惯量矩阵 $M(q)$

总动能为（暂将末端负载并入连杆 2 参数 $m_2, r_2, I_{c2}$）：

$$T(q, \dot q) = \frac{1}{2}m_1 v_{c1}^2 + \frac{1}{2}I_{c1}\dot q_1^2 + \frac{1}{2}m_2 v_{c2}^2 + \frac{1}{2}I_{c2}(\dot q_1 + \dot q_2)^2 + \frac{1}{2}I_{a1}\dot q_1^2 + \frac{1}{2}I_{a2}\dot q_2^2 = \frac{1}{2}\dot q^T M(q)\dot q$$

定义纯刚体部分的三个**集总基础惯性常数（Base Inertial Parameters）**：

$$\delta_0 = I_{c2} + m_2 r_2^2, \qquad \alpha_0 = I_{c1} + m_1 r_1^2 + m_2 l_1^2 + \delta_0, \qquad \beta = m_2 l_1 r_2$$

**极其关键的防错细节**：注意小臂刚体转动动能 $\frac{1}{2}\delta_0(\dot q_1 + \dot q_2)^2$ 同时贡献给 $M_{11}, M_{12}, M_{22}$，而对角电机反射惯量项 $\frac{1}{2}I_{a1}\dot q_1^2 + \frac{1}{2}I_{a2}\dot q_2^2$ 中，$I_{a1}$ **仅进入 $M_{11}$**，$I_{a2}$ **仅进入 $M_{22}$**（不进入 $M_{11}$ 与耦合非对角项 $M_{12}$）：

$$M(q) = \begin{bmatrix} \alpha_0 + I_{a1} + 2\beta\cos q_2 & \delta_0 + \beta\cos q_2 \\ \delta_0 + \beta\cos q_2 & \delta_0 + I_{a2} \end{bmatrix}$$

（当讨论纯刚体无减速器模型 $I_{a1}=I_{a2}=0$ 时，即还原为 MR 教材标准三参数矩阵 $M_{\text{rigid}}(q) = \begin{bmatrix}\alpha_0 + 2\beta\cos q_2 & \delta_0 + \beta\cos q_2 \\ \delta_0 + \beta\cos q_2 & \delta_0\end{bmatrix}$；且由于常数项 $I_{a1}, I_{a2}$ 对 $q$ 偏导为零，两种形式导出的科氏矩阵 $C(q,\dot q)$ **100% 完全一致**！）

**$M(q)$ 的三大结构性质**：
1. **严格对称正定**：$M(q) = M(q)^T \succ 0$，$\forall q \in T^2$；
2. **肩角平移不变性**：$M(q)$ 仅是肘部相对角 $q_2$ 的偶函数，与 $q_1$ 完全无关（$\frac{\partial M}{\partial q_1} \equiv 0$）；
3. **强烈的构型惯量缩放**：在桌面 `2R` 真机上，$M_{11}(0) = M_{11,\min} + 4\beta$ 往往是折叠位 $M_{11}(\pi)$ 的 **$2.5\text{–}3.5$ 倍**！

### 1.3 Christoffel 符号、科氏/离心矩阵 $C(q, \dot q)$ 与 $\dot M - 2C$ 斜对称性

拉格朗日方程 $\frac{d}{dt}\frac{\partial\mathcal{L}}{\partial\dot q} - \frac{\partial\mathcal{L}}{\partial q} = \tau$ 展开为标准机器人动力学方程：

$$M(q)\ddot q + C(q, \dot q)\dot q + \tau_g(q) = \tau$$

由第二类 Christoffel 符号定义 $C(q, \dot q)$ 的第 $(i,j)$ 元：

$$C_{ij}(q, \dot q) = \sum_{k=1}^{n} c_{ijk}(q)\dot q_k, \qquad c_{ijk}(q) = \frac{1}{2}\left(\frac{\partial M_{ij}}{\partial q_k} + \frac{\partial M_{ik}}{\partial q_j} - \frac{\partial M_{jk}}{\partial q_i}\right)$$

对平面 `2R`，仅 $\frac{\partial M_{11}}{\partial q_2} = -2\beta\sin q_2$ 与 $\frac{\partial M_{12}}{\partial q_2} = \frac{\partial M_{21}}{\partial q_2} = -\beta\sin q_2$ 非零，其余偏导全为 $0$！逐项代入立得（记 $h(q_2) = -\beta\sin q_2$）：
- $c_{111} = 0$，$c_{112} = c_{121} = \frac{1}{2}(-2\beta\sin q_2) = -\beta\sin q_2 = h$；
- $c_{122} = \frac{1}{2}(-\beta\sin q_2 - \beta\sin q_2 - 0) = -\beta\sin q_2 = h$；
- $c_{211} = \frac{1}{2}(0 + 0 - (-2\beta\sin q_2)) = +\beta\sin q_2 = -h$；
- $c_{212} = c_{221} = c_{222} = 0$。

拼成标准 Christoffel 科氏矩阵 $C(q, \dot q)$：

$$C(q, \dot q) = \begin{bmatrix} -\beta\sin q_2\,\dot q_2 & -\beta\sin q_2(\dot q_1 + \dot q_2) \\ \beta\sin q_2\,\dot q_1 & 0 \end{bmatrix} \implies C(q, \dot q)\dot q = \begin{bmatrix} -\beta\sin q_2\left(2\dot q_1\dot q_2 + \dot q_2^2\right) \\ \beta\sin q_2\,\dot q_1^2 \end{bmatrix}$$

- **物理拆解**：$\dot q_1 \dot q_2$ 交叉项为**科里奥利力矩（Coriolis torque）**，$\dot q_1^2$ 与 $\dot q_2^2$ 平方项为**向心/离心力矩（Centrifugal torque）**；当小臂伸直或全折（$q_2 = 0, \pi$）时 $\sin q_2 = 0$，科氏/离心力瞬时归零。
- **斜对称性（Skew-Symmetry）检验**：
  $$\dot M(q) - 2C(q, \dot q) = \begin{bmatrix} -2\beta\sin q_2\,\dot q_2 & -\beta\sin q_2\,\dot q_2 \\ -\beta\sin q_2\,\dot q_2 & 0 \end{bmatrix} - \begin{bmatrix} -2\beta\sin q_2\,\dot q_2 & -2\beta\sin q_2(\dot q_1 + \dot q_2) \\ 2\beta\sin q_2\,\dot q_1 & 0 \end{bmatrix} = \begin{bmatrix} 0 & \beta\sin q_2(2\dot q_1 + \dot q_2) \\ -\beta\sin q_2(2\dot q_1 + \dot q_2) & 0 \end{bmatrix}$$
  主对角线全为 $0$，非对角元互为相反数，$(\dot M - 2C)^T = -(\dot M - 2C)$ 恒成立！因此对**任意**向量 $\boldsymbol{\xi} \in \mathbb{R}^2$（不仅限于 $\boldsymbol{\xi} = \dot q$，这对 Slotine–Li 滑模参考误差向量 $s = \dot e + \Lambda e$ 至关重要！），二次型 $\boldsymbol{\xi}^T(\dot M - 2C)\boldsymbol{\xi} \equiv 0$。

### 1.4 显式耦合重力向量 $\tau_g(q)$

计入连杆 1、连杆 2 及末端 $l_2$ 处挂载的独立负载质量 $m_p$，总重力势能为：

$$V(q) = m_1 g r_1 \sin q_1 + m_2 g\big(l_1\sin q_1 + r_2\sin(q_1 + q_2)\big) + m_p g\big(l_1\sin q_1 + l_2\sin(q_1 + q_2)\big)$$

对 $q_1, q_2$ 分别求偏导得重力补偿力矩向量 $\tau_g(q) = \nabla_q V(q)$：

$$\tau_g(q) = \begin{bmatrix} \tau_{g1}(q_1, q_2) \\ \tau_{g2}(q_1, q_2) \end{bmatrix} = \begin{bmatrix} G_1 \cos q_1 + G_2 \cos(q_1 + q_2) \\ G_2 \cos(q_1 + q_2) \end{bmatrix}$$

其中两个集总静力矩常数为：

$$G_1 = (m_1 r_1 + m_2 l_1 + m_p l_1) g, \qquad G_2 = (m_2 r_2 + m_p l_2) g$$

> **核心耦合洞察**：观察 $\tau_{g1} = G_1\cos q_1 + \tau_{g2}$！即便大臂竖直朝上（$q_1 = \pi/2 \implies \cos q_1 = 0$），只要小臂前伸（如 $q_2 = -\pi/2$ 使 $q_1+q_2=0$），肩关节 `J1` 仍必须输出整整 $+G_2$ 的静态电磁力矩来平衡肘关节传下来的悬臂反作用力矩！

---

## 2. 双电机 CAN 菊花链拓扑、通信批量优化与硬限位安规

### 2.1 高速 CAN/CAN-FD 菊花链与 `120 Ω` 终端匹配铁律

```text
[Mac mini] ==USB-C==> [隔离 USB-CANFD (120Ω ON)] ===XT30(2+2)===> [J1 肩电机 0x01 (120Ω OFF)] ===XT30(2+2)===> [J2 肘电机 0x02 (120Ω ON)]
```

1. **首末双终端 `60 Ω` 铁律**：标准 CAN 双绞线特征阻抗为 $Z_0 = 120\,\Omega$。必须在物理总线的**最首端**（`USB-CANFD` 模块拨码开关）与**最末端**（`J2` 电机的第二个空余 `XT30(2+2)` 口插入 `120 Ω` 终端电阻插头）各接一颗 $120\,\Omega$，中间节点 `J1` **绝不接终端电阻**！断电时用万用表电阻档测量总线上任意口的 `CAN_H` 与 `CAN_L`，读数必须为 $120\,\Omega \parallel 120\,\Omega = 60\,\Omega$。
   - 若三处全接：$120 / 3 = 40\,\Omega$，加重收发器驱动负载导致差分幅值跌落；
   - 若漏接或接成从电源盒分叉两条长线的“Y 型星型拓扑”：阻抗突变在支线末端产生信号反射振铃（Ringing），`1 Mbps / 5 Mbps` 下在电机大电流 PWM 换相瞬间极易引发位错误与掉线失控。
2. **macOS USB-CDC 双轴 `1 kHz` 批量流水线（Burst Write Coalescing）**：
   macOS 的 USB 全速/高速虚拟串口驱动以微帧（`125 µs` 或 `1 ms`）调度事务。如果写成串行阻塞问答（发 `J1` $\to$ 等收 `J1` $\to$ 发 `J2` $\to$ 等收 `J2`），每步跨两次 USB 往返延迟，控制帧率会从 `1000 Hz` 暴跌至 `250–330 Hz` 且伴随毫秒级抖动！
   **正确写法**：将 `J1` 和 `J2` 的两帧 MIT 指令字节流拼接成一个 `bytearray` **单次调用 `ser.write(pkt_j1 + pkt_j2)`** 一次性推入 USB 发送端点，再批量读取返回的两帧状态报文，单拍总往返耗时稳定在 `0.30–0.42 ms`。
3. **肘部硬限位与线束应力释放环（Service Loop）**：
   跨过 `J1` 与 `J2` 转轴的 `XT30(2+2)` 线束同时承载 `24V` 动力电与 `CAN` 信号线。必须在肘关节处预留宽松的 U 型硅胶线弧度，并用铝合金/聚氨酯橡胶限位柱将机械行程物理锁死在 $q_2 \in [-145^\circ, +145^\circ]$ 内——一旦无硬限位导致电机疯转缠断线束，**`24V` 正极搭上 `CAN_H` 会在微秒内击穿整条总线上所有电机的 CAN 收发器芯片**！

---

## 3. 关节空间阻抗控制与 LaSalle 能量稳定性证明

设定关节目标位形 $q_d$（常向量）与对称正定刚度/阻尼矩阵 $K_p = \operatorname{diag}(k_{p1}, k_{p2}) \succ 0$、$K_d = \operatorname{diag}(k_{d1}, k_{d2}) \succ 0$，控制律为：

$$\tau = K_p(q_d - q) - K_d\dot q + \tau_g(q)$$

代入多刚体动力学 $M(q)\ddot q + C(q,\dot q)\dot q + \tau_g(q) = \tau$，重力项精确相消，得闭环自治误差系统（记 $e = q - q_d,\ \dot e = \dot q$）：

$$M(q)\ddot q + C(q,\dot q)\dot q + K_d\dot q + K_p e = 0$$

**全局渐近稳定性证明（总机械能 + 虚拟弹簧势能 Lyapunov 法）**：
1. 构造径向无界的正定储能函数：
   $$\mathcal{V}(e, \dot q) = \frac{1}{2}\dot q^T M(q)\dot q + \frac{1}{2}e^T K_p e \ge 0 \quad (\text{仅在 } e=0,\ \dot q=0 \text{ 处为零})$$
2. 沿闭环轨迹求时间导数：
   $$\dot{\mathcal{V}} = \dot q^T M(q)\ddot q + \frac{1}{2}\dot q^T \dot M(q)\dot q + \dot q^T K_p e = \dot q^T\big(-C(q,\dot q)\dot q - K_d\dot q - K_p e\big) + \frac{1}{2}\dot q^T \dot M(q)\dot q + \dot q^T K_p e$$
3. 利用刚体斜对称恒等式 $\frac{1}{2}\dot q^T(\dot M(q) - 2C(q,\dot q))\dot q \equiv 0$ 消去全部非线性惯量变化与科氏力做功项：
   $$\dot{\mathcal{V}}(e, \dot q) = -\dot q^T K_d \dot q \le 0$$
4. **LaSalle 不变集收口**：注意 $\dot{\mathcal{V}}$ 仅半负定（当 $\dot q = 0,\ e \neq 0$ 时 $\dot{\mathcal{V}} = 0$）。考察集合 $\mathcal{S} = \{(e, \dot q) \mid \dot{\mathcal{V}} = 0\} = \{(e, \dot q) \mid \dot q = 0\}$ 中能恒久停留的最大正不变集：若某轨迹恒有 $\dot q(t) \equiv 0$，则必有 $\ddot q(t) \equiv 0$，代入闭环方程得 $K_p e \equiv 0 \implies e \equiv 0$（因 $K_p \succ 0$ 可逆）。故最大不变集仅含唯一平衡点 $\{(0, 0)\}$，由 LaSalle 定理证得 $(q, \dot q) \to (q_d, 0)$ **全局渐近稳定**！

---

## 4. 离散采样保持（ZOH）与通信延迟下的刚度稳定边界

连续证明告诉我们任意大的 $K_p \succ 0$ 都稳定；但真机一旦数字闭环，**ZOH 采样保持与通信延迟彻底打破了虚拟弹簧的能量守恒性**。下面给出从接触无源性到自由空间特征根的三套精确判据。

### 4.1 采样数据人机接触无源性判据（Colgate 不等式）

将连续物理对象（含关节连续物理粘滞阻尼 $b_{\text{phys}} > 0$）连接到采样周期为 $T = \Delta t$ 的零阶保持器（ZOH）虚拟墙 $u_k = -K q_k - B_v \frac{q_k - q_{k-1}}{T}$。由于 ZOH 在 $[kT, (k+1)T)$ 内保持阶梯常值力矩，等效引入 $\frac{T}{2}$ 相位滞后——当你压缩虚拟弹簧时采样点略晚（阻力偏小，做功少），弹簧回弹推你时保持常值力矩（释放功偏多），每来回按压一次虚拟墙就凭空净吐出 $\Delta E \propto \frac{1}{2} K T \dot q^2$ 的有源能量！

**Colgate & Schenkel (1997) 定理**：该采样端口对**任意无源外部环境（包括人手死死攥紧或撞击刚性铁块）**保持严格无源（Passive）的充要条件为：

$$b_{\text{phys}} > \frac{K \Delta t}{2} + |B_v| \qquad \text{（纯虚拟弹簧 } B_v = 0 \text{ 时简化为经典公式：} b_{\text{phys}} > \frac{1}{2} K \Delta t \iff K_{\max}^{\text{pass}} = \frac{2 b_{\text{phys}}}{\Delta t}\text{）}$$

> **深刻反直觉点**：在对抗任意最坏刚性环境时，后向差分数字阻尼 $B_v$ 出现在不等式**右边带正号**！因为近奈奎斯特高频振动（$\omega \to \pi/\Delta t$）下，后向差分伴随一拍延迟会相位翻转变成正反馈负阻尼；真正能无条件兜底吸收高频采样泄漏能量的，只有电机电磁涡流、反电动势短路阻尼与润滑脂提供的**连续物理阻尼 $b_{\text{phys}}$**（以及近似连续的 `20–40 kHz` 驱动器底层 FOC 电流/速度内环）！

### 4.2 自由空间 ZOH + 数字 PD 的精确 Jury 稳定边界（钟形曲线）

若机械臂悬在自由空气中（固定惯量 $I$，设极端最坏情况 $b_{\text{phys}} = 0$），仅靠采样周期为 $T = \Delta t$ 的数字 PD 控制律 $u_k = -K q_k - K_d \frac{q_k - q_{k-1}}{T}$ 镇定双积分器 $I\ddot q(t) = u(t)$：

1. **ZOH 精确离散化**：在 $[kT, (k+1)T)$ 内 $u(t) \equiv u_k$，积分得 $q_{k+1} = q_k + T\dot q_k + \frac{T^2}{2I}u_k$，$\dot q_{k+1} = \dot q_k + \frac{T}{I}u_k$，消去 $\dot q$ 得精确脉冲传递函数：
   $$G_{\text{ZOH}}(z) = \frac{Q(z)}{U(z)} = \frac{T^2}{2I}\frac{z + 1}{(z - 1)^2}$$
2. **推论 1（纯数字弹簧必发散定理）**：若 $K_d = 0$（仅 $u_k = -K q_k$），特征方程为 $z^2 + \left(\frac{KT^2}{2I} - 2\right)z + \left(1 + \frac{KT^2}{2I}\right) = 0$。由韦达定理，两特征根乘积 $|z_1 z_2| = 1 + \frac{KT^2}{2I} > 1$（$\forall K > 0, T > 0$），**极点恒在单位圆外，无阻尼纯数字弹簧 100% 发散**！
3. **推论 2（含数字阻尼 $K_d > 0$ 的精确钟形稳定域）**：定义两个无量纲控制参数：
   $$\alpha = \frac{K T^2}{I} > 0, \qquad \beta = \frac{K_d T}{I} > 0$$
   代入 $U(z) = -\left(K + \frac{K_d}{T}\frac{z-1}{z}\right)Q(z)$ 整理得闭环三次特征多项式：
   $$P(z) = z^3 + \left(\frac{\alpha + \beta}{2} - 2\right)z^2 + \left(1 + \frac{\alpha}{2}\right)z - \frac{\beta}{2} = 0$$
   应用三阶 Jury 判据（$P(1) = \alpha > 0$，$-P(-1) = 4 > 0$，$|a_0| = \frac{\beta}{2} < 1$，以及 $1 - a_0^2 > |a_0 a_2 - a_1|$）化简得**自由空间渐近稳定充要条件**：
   $$0 < \beta < 2 \quad \text{且} \quad 0 < \alpha < \frac{2\beta(2 - \beta)}{2 + \beta}$$
   还原为物理量 $(K, K_d, I, T)$：
   $$0 < K_d < \frac{2I}{T}, \qquad K < \frac{K_d}{T} \cdot \frac{2\left(2 - \frac{K_d T}{I}\right)}{2 + \frac{K_d T}{I}}$$
   - **快采样极限**（$\beta = \frac{K_d T}{I} \ll 1$）：右边分式趋于 $\frac{4}{2} = 2$，退化为 $K < \frac{2 K_d}{T} \iff K_d > \frac{1}{2} K T$（与 Colgate 形式无缝合一！）；
   - **高数字阻尼崩塌壁垒**（$\beta \to 2^-$，即 $K_d \to \frac{2I}{T}$）：分子 $(2 - \beta) \to 0$，最大允许刚度跌回 $0$；当 $\beta = 2, \alpha \to 0$ 时 $P(z) = (z-1)(z^2+1)$，一对共轭复根从 $z = \pm j$（对应四分之一采样率 $f = \frac{1}{4T}$）冲出单位圆，越过 $K_d = \frac{2I}{T}$ 后仅靠数字阻尼自身就会引发高频自激振荡！
   - **全局绝对刚度天花板**：对 $\beta \in (0,2)$ 求导极值，在最优无量纲阻尼 $\beta^* = 2(\sqrt{2} - 1) \approx 0.8284$ 处取得绝对最大刚度：
     $$\alpha_{\max}^* = 4(3 - 2\sqrt{2}) \approx 0.6863 \implies K_{\max}^* \approx 0.6863\,\frac{I}{T^2}$$
     **核心定律**：纯数字闭环的最大可实现刚度与采样周期平方成反比（$\propto 1/T^2$）、与有效惯量 $I$ 成正比！采样率从 `1 kHz` 掉到 `200 Hz`（慢 5 倍），自由刚度天花板直接暴跌 **25 倍**！

### 4.3 连续环路纯延迟模型 $I\ddot q(t) + b\dot q(t) + K q(t - \tau_d) = 0$

当把 ZOH 半拍延迟（$0.5\Delta t$）、USB-CAN 往返传输延迟与电机响应延迟集总为等效纯时滞 $\tau_d > 0$，而 $b > 0$ 代表驱动器底层高频阻尼（或物理阻尼）时，超越特征方程为 $I s^2 + b s + K e^{-s\tau_d} = 0$。令根穿越虚轴 $s = j\omega_c\ (\omega_c > 0)$：

$$-I\omega_c^2 + j b \omega_c + K\cos(\omega_c\tau_d) - j K\sin(\omega_c\tau_d) = 0 \implies \begin{cases} K\cos(\omega_c\tau_d) = I\omega_c^2 \\ K\sin(\omega_c\tau_d) = b\omega_c \end{cases}$$

1. **时滞无关稳定充分条件（与惯量 $I$ 无关）**：由虚部方程 $\frac{\sin(\omega_c\tau_d)}{\omega_c\tau_d} = \frac{b}{K\tau_d}$，因对一切 $u > 0$ 恒有 $\frac{\sin u}{u} < 1$，故只要：
   $$K \le \frac{b}{\tau_d} \quad \left(\text{代入仅含 ZOH 时的 }\tau_d = \frac{\Delta t}{2}\text{ 即还原出 } K \le \frac{2b}{\Delta t}\text{！}\right)$$
   特征根永远无法穿越虚轴，对任意 $I > 0$ 绝对渐近稳定！
2. **精确临界延迟与自激频率闭式公式**（当 $K > b/\tau_d$ 时）：两式平方相加消去 $\tau_d$ 得 $I^2\omega_c^4 + b^2\omega_c^2 - K^2 = 0$，解得精确振荡角频率与最大容许时滞：
   $$\omega_c = \sqrt{\frac{-b^2 + \sqrt{b^4 + 4 I^2 K^2}}{2 I^2}}, \qquad \tau_{d,\max}(K) = \frac{1}{\omega_c}\arctan\!\left(\frac{b}{I\omega_c}\right) \in \left(0, \frac{\pi}{2\omega_c}\right)$$

---

## 5. 编码器位置量化经 $K_d / \Delta t$ 放大引发的高频啸叫

设编码器单圈分辨率为 $B$ 位（如 `DM-J4310` 输出端第二编码器 $B = 14$），则最小位置量化步长（1 LSB）为：

$$\Delta q_{\text{LSB}} = \frac{2\pi}{2^B}$$

若在控制周期 $\Delta t$ 下直接做无滤波后向差分 $\hat{\dot q}_k = \frac{q_k - q_{k-1}}{\Delta t}$，则速度最小分辨台阶被放大了 $1/\Delta t$ 倍：

$$\Delta\dot q_{\text{LSB}} = \frac{\Delta q_{\text{LSB}}}{\Delta t} = \frac{2\pi}{2^B \Delta t} \implies \Delta\tau_{d,\text{step}} = K_d \Delta\dot q_{\text{LSB}} = \frac{2\pi K_d}{2^B \Delta t}$$

- **震撼算账**：对 $B = 14, \Delta t = 1\text{ ms}$：$\Delta q_{\text{LSB}} \approx 3.835\times 10^{-4}\text{ rad}$，$\Delta\dot q_{\text{LSB}} \approx 0.3835\text{ rad/s}$。当转子停在两个相邻码值交界处受热噪微扰发生 $+1\text{ LSB} \leftrightarrow -1\text{ LSB}$ 交替跳变时，速度在 $\pm 0.3835\text{ rad/s}$ 间翻转（峰峰值 $2\Delta\dot q_{\text{LSB}} = 0.767\text{ rad/s}$）！若取 $K_d = 2.5\text{ N·m·s/rad}$，电机输出端会爆发峰峰值高达 **$1.92\text{ N·m}$** 的 `500 Hz` 方波转矩纹波，发出刺耳蝉鸣并迅速烧热线圈！
- **双编码器架构与内环下放之道**：
  1. **用转子侧高速编码器求速度**：电机前级转子同样装有 `14-bit` 磁编，经 $N = 10$ 行星减速折算到输出轴后，等效分辨率提升 $N$ 倍（$\Delta q_{\text{eff}} = \frac{2\pi}{N \cdot 2^{14}}$），量化噪声瞬间下降 **10 倍（`20 dB`）** 且不引入低通滤波相位滞后！（输出端编码器仅用于上电绝对零位对齐，运行期微分律永远优先读转子侧折算速度）；
  2. **把刚度/阻尼下放到电机驱动板 `20 kHz` MIT 内环**：在关节空间阻抗控制中，直接利用达妙 MIT 帧自带的硬件槽位 `(q_des, dq_des, kp, kd, tau_ff)`——让驱动板 MCU 以几十 kHz 无通信延迟地执行 `kp(q_des - q) + kd(dq_des - dq)`，上位机 Mac mini 仅以 `1 kHz` 平滑更新前馈重力项 `tau_ff = tau_g(q)` 与参考轨迹！而在 `MS07` 进入耦合笛卡尔空间阻抗 $\tau = J(q)^T F$（单电机内环无法独自获知另一轴角度计算的耦合雅可比项）时，上位机才真正直面跨总线 `1 kHz` 刚度边界的硬核考验。
