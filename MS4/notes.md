# MS04 参考讲义与机电硬件速查：减速比选型、热/反电动势边界、MIT 协议与安全供电

> 配套导读见 [README.md](README.md)；闭卷考题见 [exam.md](exam.md)。本讲义专为有 EE 与控制背景、但十年未碰功率硬件的工程师撰写，聚焦机电折算、功率电子母线物理边界、CAN 总线信号完整性与位级通信规范。

---

## 1. 反射惯量 $I_{\text{ref}} = N^2 I_m$ 的动能证明与单关节功率折算

设电机裸转子轴角位置为 $\theta_m$、转子自身转动惯量为 $I_m$；经减速比为 $N > 1$ 的刚性无隙减速器连接到关节输出轴 $q$（外部连杆与负载绕关节轴总转动惯量为 $I_{\text{load}}$）。运动学硬约束为：

$$
\theta_m = N q, \qquad \dot\theta_m = N \dot q, \qquad \ddot\theta_m = N \ddot q
$$

### 1.1 拉格朗日总动能证明
系统总旋转动能等于高速转子动能与低速负载动能之和：

$$
T = \frac{1}{2} I_m \dot\theta_m^2 + \frac{1}{2} I_{\text{load}} \dot q^2
  = \frac{1}{2} I_m (N \dot q)^2 + \frac{1}{2} I_{\text{load}} \dot q^2
  = \frac{1}{2} \Big(\underbrace{N^2 I_m}_{I_{\text{ref}}} + I_{\text{load}}\Big) \dot q^2
$$

由此可见，尽管电机转子本身既小又轻（例如 `DM-J4310` 外转子 $I_m \approx 6.0\times 10^{-5}\text{ kg}\cdot\text{m}^2$），一旦经过减速比 $N$，它在关节输出端等效呈现的**反射惯量（Reflected Inertia）按平方律 $N^2$ 急剧放大**！

### 1.2 计及正向传动效率 $\eta$ 的电机侧转矩方程
在正向驱动加速工况下，电机电磁力矩 $\tau_m$ 首先克服转子自身惯性力矩 $I_m \ddot\theta_m = I_m N \ddot q$，剩余轴力矩 $(\tau_m - I_m N \ddot q)$ 经减速器放大 $N$ 倍并乘正向机械效率 $\eta \in (0, 1]$ 后驱动外部负载惯量与重力/外力矩 $\tau_{\text{ext}}$：

$$
\eta N \big(\tau_m - I_m N \ddot q\big) = I_{\text{load}} \ddot q + \tau_{\text{ext}}
\quad \Longleftrightarrow \quad
\tau_m(N) = \frac{I_{\text{load}} |\ddot q| + |\tau_{\text{ext}}|}{\eta N} + I_m N |\ddot q|
$$

---

## 2. 无约束最优减速比 $N^* = \sqrt{A/B}$ 与惯量匹配物理图像

给定任务所需的峰值输出角加速度 $|\ddot q_{\max}| > 0$ 与同向最坏静态负载力矩（如水平位最大重力矩 $|\tau_{g,\max}|$），定义两个与减速比 $N$ 无关的正物理常数：

$$
A \triangleq \frac{I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|}{\eta} > 0, \qquad
B \triangleq I_m |\ddot q_{\max}| > 0
$$

则电机转子侧所需峰值电磁转矩为定义在 $N \in (0, +\infty)$ 上的严格凸函数（二阶导 $\tau_m''(N) = \frac{2A}{N^3} > 0$）：

$$
\tau_m(N) = \frac{A}{N} + B N
$$

令一阶导数为零 $-\frac{A}{N^2} + B = 0$，解得使电机所需转矩最小的**无约束理论最优减速比 $N^*$** 及对应最小转子力矩 $\tau_{m,\min}$：

$$
N^* = \sqrt{\frac{A}{B}} = \sqrt{\frac{I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|}{\eta I_m |\ddot q_{\max}|}}, \qquad
\tau_m(N^*) = 2\sqrt{A B}
$$

- **纯惯性无损特例（$\tau_g = 0,\ \eta = 1$）**：$N^* = \sqrt{I_{\text{load}} / I_m} \iff (N^*)^2 I_m = I_{\text{load}}$，即经典伺服工程中的 **1:1 惯量匹配准则**（此时电机一半电磁力矩推负载，一半推自己转子）。
- **过犹不及陷阱**：若盲目取 $N \gg N^*$，$B N = I_m N |\ddot q_{\max}|$ 项线性暴涨——电机的绝大部分电流都耗费在给高速狂转的转子自身加速上，输出响应反而变慢，且碰撞冲击灾难性恶化！

---

## 3. 执行器三大技术路线物理分水岭（QDD vs 谐波 vs 串行舵机）

为什么现代具身机器人（`OpenArm`、四足与人形双足）宁可选直径更大、铜重略增的外转子电机把减速比压到 $N \approx 6\text{–}10$（刻意工作在 $N < N^*$ 附近），也坚决不用高减速比方案？核心在于**刚性碰撞冲量**与**力矩双向透明性（Backdrivability）**：

当关节以角速度 $\dot q_0$ 意外撞击刚性环境并在极短接触时间 $\Delta t \sim 1\text{–}5\text{ ms}$ 内刹停时（撞击带宽高达数百 Hz，远超软件控制环响应速度），关节输出端与减速器齿面承受的平均机械冲击力矩完全由总有效惯量决定：

$$
\bar\tau_{\text{impact}} = \frac{(I_{\text{load}} + N^2 I_m)\,\dot q_0}{\Delta t}
$$

| 维度 | 准直驱 QDD（如 `DM-J4310` / `CubeMars AK`） | 谐波减速模组（传统协作/工业臂） | 串行总线舵机（如 `SO-101` 用 `STS3215`） |
| :--- | :--- | :--- | :--- |
| **典型减速比 $N$** | **$6 : 1 \sim 10 : 1$**（单级行星） | **$80 : 1 \sim 160 : 1$**（柔轮谐波） | **$200 : 1 \sim 350 : 1$**（3–4 级直齿） |
| **反射惯量放大倍数 $N^2$** | **$36 \sim 100$**（与连杆惯量同量级） | **$6,400 \sim 25,600$**（吞噬连杆真实动力学） | **$40,000 \sim 120,000$**（完全刚性锁死） |
| **反驱摩擦与可背驱性** | 极低（`< 0.15 N·m`），断电/零刚度如丝般顺滑 | 高（数 `N·m`），柔轮非线性摩擦与迟滞严重 | 不可背驱，外力强掰直接扫断末级齿轮 |
| **接触力感知方式** | **零外置传感器**！直接由相电流 $\hat\tau = \eta N K_t i_q$ 观测 | 必须额外加装昂贵易碎的关节扭矩计（JTS）或六维力传感器 | 无真实电流环，仅靠位置偏差估占空比，无法力控 |
| **意外高速碰撞后果** | 转子顺势被环境顶回，冲击力小 **1–2 个数量级** | 巨大 $N^2 I_m$ 动量硬砸环境，极易震裂柔轮 | 瞬间崩齿或烧毁 H 桥驱动芯片 |
| **断电保持能力** | 无自锁，垂直重载臂需配电磁失电抱闸或被动短接制动 | 摩擦较大但重载仍需抱闸 | 高减速比静摩擦天然断电自锁（适合轻载夹爪/云台） |

---

## 4. PMSM 热—电双边界：$I^2 R$ 连续 RMS 转矩与反电动势高速截断

### 4.1 电磁等效电路与转矩-转速包络线（T-N Curve）
在磁场定向控制（FOC）$i_d = 0$ 策略下，电机电磁转矩与交轴电流成严格正比 $\tau_m = K_t i_q$，同时旋转转子切割磁感线产生反电动势 $e_{\text{emf}} = K_e \omega_m = K_e N \dot q$（在国际单位制 SI 下，若均按同一相/等效两相功率守恒定义，有数值恒等 $K_t [\text{N}\cdot\text{m/A}] = K_e [\text{V}\cdot\text{s/rad}]$）。

设逆变器受直流母线电压 $V_{\text{bus}}$ 与 SVPWM 调制比限制的最大等效驱动电压幅值为 $V_{\lim}$，等效回路电阻为 $R$，电压平衡方程 $V_{\lim} \ge K_e N |\dot q| + R |i_q|$ 给出高速区最大输出转矩的**反电动势线性截断边界**：

$$
|\tau_{\text{out}}(\dot q)| \le \min\!\left(\tau_{\text{peak}},\; \frac{\eta N K_t}{R}\big(V_{\lim} - K_e N |\dot q|\big)\right), \qquad
\dot q_{\text{no-load}} = \frac{V_{\lim}}{N K_e}
$$

- **低速恒转矩区**：受驱动器 MOSFET 峰值限流 $I_{\max}$ 与磁芯饱和限制，上限为水平线 $\tau_{\text{peak}}$（达妙 `DM-J4310` 为 `12.5 N·m`，仅允许维持数秒！）；
- **高速弱出力区**：反电动势吃掉绝大部分母线电压，压差 $(V_{\lim} - K_e N |\dot q|)$ 无法再把大电流推进电感线圈，最大可用转矩随转速线性跌落至空载极速点 $\dot q_{\text{no-load}}$。

### 4.2 绕组铜损 $I^2 R$ 热模型、RMS 校核铁律与铜温漂正反馈
电机定子发热的主导源是焦耳铜损 $P_{\text{Cu}}(t) \propto i_q(t)^2 R_w(T_w) \propto \tau(t)^2$。一阶集总热路方程为：

$$
C_{\text{th}} \frac{d T_w}{d t} = P_{\text{Cu}}(t) - \frac{T_w - T_{\text{amb}}}{R_{\text{th}}}
$$

由于定子绕组热时间常数 $\tau_{\text{th}} = R_{\text{th}} C_{\text{th}} \sim 30\text{–}180\text{ s}$ 远大于机械臂单次往复动作周期 $T_{\text{cyc}} \sim 1\text{–}5\text{ s}$，稳态温升完全取决于一个周期内的**平均发热功率**，从而严格对应周期**均方根力矩（RMS Torque）**：

$$
\tau_{\text{rms}} = \sqrt{\frac{1}{T_{\text{cyc}}} \int_0^{T_{\text{cyc}}} \tau(t)^2\,dt} \le \tau_{\text{rated}} \quad \text{且} \quad \max_{t \in [0, T_{\text{cyc}}]} |\tau(t)| \le \tau_{\text{peak}}
$$

> **致命选型误区**：由柯西-施瓦茨不等式，恒有 $\tau_{\text{rms}} \ge \bar\tau = \frac{1}{T_{\text{cyc}}}\int_0^{T_{\text{cyc}}} |\tau(t)|\,dt$（在脉冲大加速任务中 $\tau_{\text{rms}}$ 常比平均力矩 $\bar\tau$ 大 $30\%\text{–}100\%$）。用平均力矩校核连续额定值必烧线圈！
> **铜电阻正温度系数（TCR）正反馈**：漆包铜线电阻随温度线性增长：
> $$
> R_w(T) = R_w(25^\circ\text{C})\big[1 + \alpha_{\text{Cu}} (T - 25^\circ\text{C})\big], \qquad \alpha_{\text{Cu}} \approx 0.00393\,\text{K}^{-1}
> $$
> 线圈从室温 $25^\circ\text{C}$ 升至 $85^\circ\text{C}$（$\Delta T = 60\,\text{K}$）时，输出**完全相同的力矩**（即相同电流 $i_q$）产生的铜损发热功率会额外暴增 **$23.58\%$**；若升至 $125^\circ\text{C}$ 则暴增 **$39.3\%$**，极易在散热不良时触发热失控（Thermal Runaway）退磁钕铁硼永磁体（N42SH/UH 牌号退磁红线通常为 $120\text{–}150^\circ\text{C}$，桌面实验外壳/线圈红线严控 `≤ 60°C`）！

---

## 5. 再生制动（Regenerative Braking）反电动势泵升与 Brake Chopper 设计

当运动中的机械臂执行主动急停或下放重物减速（机械功率 $P_{\text{mech}} = \tau \cdot \dot q < 0$，工作于第二/第四象限）时，FOC 三相半桥电感与电机反电动势构成一个高效的**同步升压整流器（Boost Converter）**，将旋转系统的机械动能 $\frac{1}{2}J_{\text{tot}}\dot q_0^2$ 转化为反向电流倒灌回 `24V` 直流母线！

- **为什么开关稳压电源救不了你？**
  绝大部分桌面直流稳压电源（包括 `30V/10A` 数控电源）输出级均为单象限拓扑（含次级整流管或防反灌理想二极管），**只能向外吐电流（$I_{\text{psu}} \ge 0$），绝对无法吸收反向倒灌电流**！一旦反灌发生，电源输出端相当于自动断开，整条母线变成一座孤岛，全部回灌电能只能硬塞进驱动板自身的贴片/电解滤波电容 $C_{\text{bus}}$（单颗 QDD 驱动板通常仅 $220\text{–}470\,\mu\text{F}$）！
- **无泄放母线飙压定量公式**：
  设初始母线电压为 $V_0$（如 $24.0\text{ V}$），制动过程扣除了电机绕组铜损/铁损后的净电能回灌效率为 $\eta_{\text{regen}} \in (0, 1]$（最坏无损上界取 $\eta_{\text{regen}} = 1$），由电容储能守恒 $\Delta E_C = E_{\text{regen}}$：
  $$
  \frac{1}{2} C_{\text{bus}} \left(V_{\max}^2 - V_0^2\right) = \eta_{\text{regen}} \cdot \frac{1}{2} J_{\text{tot}} \dot q_0^2
  \quad \Longrightarrow \quad
  V_{\max} = \sqrt{V_0^2 + \frac{\eta_{\text{regen}} J_{\text{tot}} \dot q_0^2}{C_{\text{bus}}}}
  $$
  仅 $1\text{ J}$ 不到的回灌能量打进 $470\,\mu\text{F}$ 电容，就会把 $24\text{ V}$ 母线瞬间顶穿 **$60\text{–}70\text{ V}$**，直接雪崩击穿 `40V/60V` 耐压等级的驱动 MOSFET 或烧穿栅极驱动电源芯片！
- **Brake Chopper（制动斩波泄放模块）选型准则**：
  并联在母线正负极上的滞回电压比较器监控 $V_{\text{bus}}$：一旦 $V_{\text{bus}} > V_{\text{on}}$（如 `26.5 V`），立即导通大功率 MOSFET 将水泥泄放电阻 $R_{\text{dump}}$ 接入母线把电能烧成热；跌回 $V_{\text{off}}$（如 `25.5 V`）自动关断。为在钳位电压 $V_{\text{clamp}}$ 下吞下制动初瞬间的峰值回灌电功率 $P_{\text{regen,peak}} = \eta_{\text{regen}} |\tau_{\text{brake}} \dot q_0|$，泄放电阻阻值必须满足：
  $$
  \frac{V_{\text{clamp}}^2}{R_{\text{dump}}} \ge P_{\text{regen,peak}} \quad \Longrightarrow \quad R_{\text{dump}} \le \frac{V_{\text{clamp}}^2}{P_{\text{regen,peak}}}
  $$
  （同时校验不触发 MOSFET 过流：$V_{\text{clamp}} / R_{\text{dump}} \le I_{\text{chopper,max}}$，桌面 `24V` 双关节台架常用 $5\,\Omega \sim 15\,\Omega$、`50W` 铝壳/水泥电阻。）

---

## 6. 达妙 `DM-J4310-2EC` MIT 协议 8-Byte 位打包与半 LSB 零偏死区

### 6.1 板载阻抗控制律与参数对齐铁律
上位机以 `1 kHz` 通过 CAN 发送 8 字节 MIT 指令帧，电机板载 MCU 解码后以 `10–20 kHz` 电流环速率执行局部弹簧-阻尼+前馈控制律：

$$
\tau_{\text{des}} = k_p (q_d - q) + k_d (\dot q_d - \dot q) + \tau_{\text{ff}}
$$

> **头号防飞车铁律**：MIT 帧传输的是归一化无符号整数，解码物理量程 `[-P_MAX, P_MAX]`、`[-V_MAX, V_MAX]`、`[-T_MAX, T_MAX]` 存储在电机 Flash 参数表中！**写第一行 Python 代码前，必须用达妙上位机读出（或统一写入）该电机的三个 MAX 值并硬编码对齐**。若电机内部 `T_MAX = 18.0` 而你代码按 `10.0` 打包，所有非零力矩都会放大 `1.8` 倍，一旦偏移错位即刻暴走！

按本项目标准设定（对齐 [`../milestones_plan.md`](../milestones_plan.md)）：
- 位置 $q_d \in [-12.5,\ +12.5]\text{ rad}$（`16-bit`，跨度 $25.0\text{ rad}$，最大整数 $2^{16}-1 = 65535$）
- 速度 $\dot q_d \in [-30.0,\ +30.0]\text{ rad/s}$（`12-bit`，跨度 $60.0\text{ rad/s}$，最大整数 $2^{12}-1 = 4095$）
- 刚度 $k_p \in [0.0,\ 500.0]\text{ N}\cdot\text{m/rad}$（`12-bit`，跨度 $500.0$，最大整数 $4095$）
- 阻尼 $k_d \in [0.0,\ 5.0]\text{ N}\cdot\text{m}\cdot\text{s/rad}$（`12-bit`，跨度 $5.0$，最大整数 $4095$）
- 前馈力矩 $\tau_{\text{ff}} \in [-18.0,\ +18.0]\text{ N}\cdot\text{m}$（`12-bit`，跨度 $36.0\text{ N}\cdot\text{m}$，最大整数 $4095$）

### 6.2 线性编解码公式、量化步长与半 LSB 非对称零偏
对任意范围 $[x_{\min}, x_{\max}]$ 与位宽 $b \in \{12, 16\}$（记 $M_b = 2^b - 1$）：

$$
u = \operatorname{round}\!\left(\frac{\operatorname{clip}(x, x_{\min}, x_{\max}) - x_{\min}}{x_{\max} - x_{\min}} \cdot (2^b - 1)\right), \qquad
\hat x(u) = x_{\min} + \frac{u}{2^b - 1}(x_{\max} - x_{\min}), \qquad
\Delta x = \frac{x_{\max} - x_{\min}}{2^b - 1}
$$

*(注：部分 C 语言嵌入式例程直接用强转截断 `(int)(...)` 代替 `round(...)`，两者对半整数点相差 `1 LSB`。)*

| 字段 | 位宽 | 量程范围 | 最小量化步长 $\Delta x$ | 关键工程影响 |
| :---: | :---: | :---: | :---: | :--- |
| `p_int` | `16-bit` | `[-12.5, +12.5] rad` | $3.8148 \times 10^{-4}\text{ rad}$ (**$78.68''$**) | 位置分辨率约 $0.0219^\circ$，做 `200 mm` 臂末端定位极限分辨率约 `0.076 mm` |
| `v_int` | `12-bit` | `[-30.0, +30.0] rad/s` | $0.01465\text{ rad/s}$ | 反馈速度分辨率较粗，外环若对反馈 `dq` 二次差分求加速度噪声极大 |
| `kp_int` | `12-bit` | `[0.0, 500.0]` | $0.1221\text{ N·m/rad}$ | 零刚度 `kp = 0.0` 精确对应 `u = 0`（无零偏！） |
| `kd_int` | `12-bit` | `[0.0, 5.0]` | $0.001221\text{ N·m·s/rad}$ | 零阻尼 `kd = 0.0` 精确对应 `u = 0`（无零偏！） |
| `t_int` | `12-bit` | `[-18.0, +18.0] N·m` | **$8.7912\text{ mN·m}$** | **存在 $\pm 4.3956\text{ mN·m}$ 半 LSB 静态零偏！**（见下） |

> **深度硬件洞察：奇数分母 $2^b - 1$ 引发的零点非对称陷阱**
> 注意 $k_p, k_d$ 的下界是 $0$，所以 $0.0$ 精确映射为整数 `0`。但对称双极性变量 $(q_d, \dot q_d, \tau_{\text{ff}})$ 把 $[-X_{\max}, +X_{\max}]$ 切分为 **$2^b - 1$（奇数！）** 个等长区间！因此精确物理零点 $x = 0$ 落在半整数 $\frac{2^b - 1}{2}$（`32767.5` 或 `2047.5`）上：
> - 对 $\tau_{\text{ff}} = 0$：若用 `round` 发 `u = 2048`（`0x800`），电机实际解码出 $+\frac{18}{4095} = \mathbf{+4.3956\text{ mN}\cdot\text{m}}$；若用 C 截断发 `u = 2047`（`0x7FF`），实际解码出 $\mathbf{-4.3956\text{ mN}\cdot\text{m}}$！
> - 在 `DM-J4310` 上因为行星减速器静摩擦力矩（$\sim 80\text{ mN}\cdot\text{m}$）远大于 $4.4\text{ mN}\cdot\text{m}$，空载光轴不会自转；但若移植到无减速直驱云台电机（静摩擦 `< 2 mN·m`），发 `(0,0,0,0,0)` 会导致转子缓慢单向爬行！同时在微小重力补偿区（$|\tau_g| < \Delta\tau_{\text{ff}} = 8.79\text{ mN}\cdot\text{m}$），前馈补偿会被量化阶梯截断产生静差死区。

### 6.3 8 字节 CAN 数据帧位拼接布局（`16 + 12 + 12 + 12 + 12 = 64 bits`）

- **下发控制帧（CAN 标准帧 ID = 电机 `Slave ID`，如 `0x01`）**：
  ```text
  DATA[0] = p_int[15:8]
  DATA[1] = p_int[7:0]
  DATA[2] = v_int[11:4]
  DATA[3] = (v_int[3:0] << 4) | kp_int[11:8]
  DATA[4] = kp_int[7:0]
  DATA[5] = kd_int[11:4]
  DATA[6] = (kd_int[3:0] << 4) | t_int[11:8]
  DATA[7] = t_int[7:0]
  ```
- **特殊状态管理魔数帧（前 7 字节全为 `0xFF`）**：
  - 进入使能态：`FF FF FF FF FF FF FF FC`
  - 退出使能态（高阻/自由态）：`FF FF FF FF FF FF FF FD`
  - 保存当前位置为零点：`FF FF FF FF FF FF FF FE` *(严禁在实时控制循环内周期调用，会写穿片内 Flash 并造成毫秒级中断卡顿！)*
  - 清除过压/过温故障锁：`FF FF FF FF FF FF FF FB`
- **电机返回反馈帧（ID = `Master ID`，8 字节）**：
  `DATA[0]` 高 4 位为故障码 `ERR`（`1`=正常使能，`8`=超压，`9`=欠压，`A`=过流，`B`=MOS 过温，`C`=线圈过温，`D`=通讯丢失，`E`=过载），低 4 位为电机 ID；`DATA[1..5]` 依次打包 `16-bit pos`、`12-bit vel`、`12-bit torque_est`；`DATA[6]` 为 `T_MOS (°C)`，`DATA[7]` 为 `T_Rotor (°C)`。

---

## 7. 隔离 CAN 物理层、编码器反接飞车机理与 `IEC 60204-1` 急停安规

### 7.1 CAN/CAN-FD 双端 `120 Ω` 终端阻抗匹配与共地烧口防御
1. **传输线特征阻抗匹配**：高速 CAN 双绞线特征阻抗为 $Z_0 \approx 120\,\Omega$。根据传输线反射系数 $\Gamma = \frac{R_L - Z_0}{R_L + Z_0}$，**必须在且仅在菊花链物理最远的两端（首端 USB-CAN 模块 + 末端最后一颗电机）各并联一颗 `120 Ω` 终端电阻**，中间途经的所有节点必须将内置 `120 Ω` 拨码开关置 `OFF`！
   - **断电万用表铁律**：断电测任意插头 `CAN_H`–`CAN_L` 直流电阻，标准值为 $120\,\Omega \parallel 120\,\Omega = \mathbf{60\,\Omega}$。若测出 `120 Ω`（漏开一端，边沿振铃反射丢包）、`40 Ω`（误开三颗电阻，收发器驱动过载发热、差分幅值不足）或 `∞ / 数十 kΩ`（全关，总线根本无法从显性态快速拉回隐性态，完全不通），严禁上电使能！
2. **共地环路（Ground Loop）烧毁电脑主板机理**：
   若使用廉价非隔离 USB-CAN 模块，模块的 `CAN_GND` 与 Mac mini 的 `USB_GND` 直通。当 `24V` 大电流回路负极端（`PGND`）因接线柱松动、线阻压降或再生制动高 $di/dt$ 产生数伏地电位抬升（甚至负极意外脱落）时，高达数安培的 `24V` 电机工作电流会顺着 `电机地 → CAN_GND → USB 屏蔽壳 → Mac mini 主板 Type-C 口` 寻找回流路径，瞬间烧毁电脑主板！**必须使用内置 `ISO1042` 信号隔离芯片 + 隔离 DC-DC 电源（耐压 `≥ 2500 Vrms`）的隔离型 USB-CANFD 模块**，将逻辑侧与功率侧彻底浮地解耦。

### 7.2 编码器/坐标系极性反接的正反馈指数飞车定理
设单关节惯量为 $J$，锁零位控制律 $\tau = k_p(0 - q_{\text{meas}}) + k_d(0 - \dot q_{\text{meas}})$（$k_p, k_d > 0$）。
- **正常负反馈（$q_{\text{meas}} = +q,\ \dot q_{\text{meas}} = +\dot q$）**：$J\ddot q + k_d\dot q + k_p q = 0$，特征根实部严格为负，渐近稳定。
- **全极性反接（$q_{\text{meas}} = -q,\ \dot q_{\text{meas}} = -\dot q$）**：闭环方程突变为正反馈：
  $$
  J\ddot q - k_d\dot q - k_p q = 0 \quad \Longrightarrow \quad s^2 - \frac{k_d}{J}s - \frac{k_p}{J} = 0
  $$
  必存在一个实正根 $s_+ = \frac{k_d + \sqrt{k_d^2 + 4 J k_p}}{2 J} > 0$！哪怕仅有 $0.01\text{ rad}$ 噪声扰动，角度与力矩也会按 $e^{s_+ t}$ 在 **几十毫秒内** 指数爆炸顶满峰值力矩（远快于人类 `200–300 ms` 拍急停的生理极限，唯有电源硬件 `OCP = 0.50 A` 能在几微秒内切断母线救场！）。
- **半极性反接（位置正 $q_{\text{meas}} = +q$，但速度算反 $\dot q_{\text{meas}} = -\dot q$）**：闭环变为负阻尼振荡器 $J\ddot q - k_d\dot q + k_p q = 0$，当 $k_d^2 < 4 J k_p$ 时具有一对右半平面共轭复根 $s = +\frac{k_d}{2J} \pm j\sqrt{\frac{k_p}{J} - \frac{k_d^2}{4J^2}}$，表现为振幅指数发散的剧烈高频摆振敲击限位柱！

### 7.3 `IEC 60204-1` 机械电气停机等级（Stop Category 0 / 1 / 2）
- **Stop Category 0（非受控停机）**：通过机电硬触点**立即切断机器执行器的动力电源**（如本实验将常闭急停开关直接串联在 `24V` 母线正极）。优点：不依赖任何 MCU、固件或 MOS 管完好性，绝对防软件死锁飞车；缺点：切电瞬间电磁力矩消失，无自锁关节在重力或残余动量下自由滑行/下坠。**极轻桌面单摆（配合橡胶硬限位）首选 Cat 0**。
- **Stop Category 1（受控停机后断电）**：按下急停后保留动力供电短暂窗口，由安全驱动器强制执行最大电制动减速（消耗动能至 Brake Chopper），待速度归零、**失电常闭电磁摩擦抱闸（Spring-Applied Brake）锁死轴端后**，安全继电器再物理切断动力电源。**中大型垂直重力机械臂（如 7 轴工业/人形大臂）必选 Cat 1 + 失电抱闸（或硬件三相绕组短接被动电涡流阻尼 Dynamic Braking）**，否则 Cat 0 切电瞬间大臂犹如断线铡刀直接砸毁工作台！
- **Stop Category 2（受控停机不断电）**：减速到零后不断开动力电源，靠伺服闭环继续悬停保位。属于普通工艺暂停，**严禁单独作为安全急停（E-Stop）使用**。
