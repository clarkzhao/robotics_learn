# MS06：拼装竖直 2R 力控真机、拉格朗日重力/动力学前馈与离散采样延迟下的关节阻抗稳定边界

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第二幕 `MS06`（约 `5h`）。
> 配套材料：核心公式讲义与速查见 [notes.md](notes.md)，随堂考题（100 分制，不含答案）见 [exam.md](exam.md)，手工验算参考答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone 后，你将第 2 颗达妙 `DM-J4310-2EC` 锁紧在第 1 根 `200 mm` 连杆末端，你的案头正式诞生了一条**原生 macOS `1 kHz` CAN-FD 菊花链驱动的竖直平面 `2R` 真力控机械臂**：

1. **双电机 `1 kHz` 零丢包菊花链与多刚体 Golden 对账**：规范布设 `XT30(2+2)` 电源/CAN 菊花链与 `120 Ω` 首末双终端电阻，装妥肘部与肩部物理橡胶硬限位柱及过关节应力释放线环；在 Python 中手推并实现竖直 `2R` 显式拉格朗日动力学 $(M(q), C(q,\dot q), \tau_g(q))$，与 `Pinocchio`（`pin.crba` / `pin.rnea`）及 `MuJoCo`（`mj_fullM` / `qfrc_bias`）随机采样 500 组状态交叉验证误差 `< 1e-7`。
2. **全工作空间二维失重悬浮拖动（Full-Workspace Zero-Gravity Floating）**：上线耦合双关节重力+摩擦前馈器 $\tau_{\text{ff}}(q_1, q_2, \dot q_1, \dot q_2)$ 并置刚度 `kp = [0, 0]`。用手捏住 `2R` 末端在竖直圆环工作空间内随意画圆、折叠、全伸直，无论停在哪个姿态松手，重达半公斤的双连杆机械臂都能像悬浮在太空中一样原地静止不坠，为 `MS10` 具身拖动示教（Kinesthetic Teaching）打通物理底座。
3. **亲耳听见并测绘出离散延迟下的最大刚度边界曲线 $K_{\max}(\Delta t)$**：叠加关节空间柔顺阻抗 $\tau = K_p(q_d - q) + K_d(\dot q_d - \dot q) + \tau_g(q)$，通过在主机循环中人为注入 `0 ms → 2 ms → 5 ms → 15 ms` 环形缓冲延迟，实测绘出真机从柔顺稳定跨入高频嗡鸣自激的临界刚度曲线 $K_{\max}(\tau_d)$，与你手算的 Colgate 无源性不等式 $b > \frac{1}{2}K\Delta t$ 及精确离散特征根边界定量吻合。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["MS05 单关节辨识参数\n(I, b, tau_c, mgl)"] --> B["双电机菊花链 CAN 组装\n120Ω 终端 + 机械硬限位"]
    A --> C["竖直 2R 拉格朗日动力学\n显式 M(q), C(q,dq), tau_g(q)"]
    C --> D["斜对称性 dM/dt - 2C\nPinocchio & MuJoCo 对账"]
    B --> E["全工作空间零重力拖动\n耦合重力前馈验证"]
    D --> E
    D --> F["关节阻抗控制 + LaSalle 稳定\nτ = Kp(qd - q) - Kd dq + tau_g(q)"]
    E --> F
    F --> G["ZOH 采样与通信延迟无源性丧失\nColgate 判据 b > 0.5 K Δt"]
    G --> H["编码器量化噪声 Kd/Δt 放大\n与真机 K_max(Δt) 边界实测"]
```

> **真机安全红线**：`J1` 肩关节此刻不仅悬挑两根连杆，还背负了整颗 `J2` 电机本体（`~350 g` 悬在 `0.20 m` 处，仅此一项即产生 `~0.69 N·m` 静态弯矩！）。首次给双电机上电时，数控电源 OCP 限流锁在 `1.5 A`，先对 `J1, J2` 只读拧动核对极性，**绝不允许在未装肘关节防绕线硬限位前使能电机**！

---

## 2. 教学大纲与子目标总览（合计 5.0h）

| # | 子目标 | 学时 | 代码与文档产出 | 量化验收标准 |
| :--- | :--- | ---: | :--- | :--- |
| **O1** | 竖直 `2R` 拉格朗日动力学完整推导与三方对账 | `1.5h` | [notes.md](notes.md) §1 + `planar2r_dyn.py` | 显式写出 $M(q), C(q,\dot q), \tau_g(q)$ 并证 $\dot M - 2C$ 反对称；与 Pinocchio/MuJoCo 对账 `< 1e-7` |
| **O2** | 双电机 CAN 菊花链总线组装与全工作空间零重力悬浮 | `1.0h` | `actuation/dm_can.py` 双轴版 | 批量串口读写跑稳双轴 `1 kHz`（抖动 `< 0.3 ms`，丢包 `< 0.05%`）；全工作空间任意位形松手悬停 |
| **O3** | 关节空间阻抗控制与 LaSalle 能量稳定性证明 | `1.0h` | `control/impedance.py` | 证明无需科氏力抵消的全局渐近稳定性；实测不同对角刚度下的各向同性/异性关节顺应感 |
| **O4** | 离散延迟无源性判据、速度量化啸叫与刚度边界实测 | `1.5h` | `scripts/sweep_stiffness.py` | 推导 Colgate 判据与 ZOH 精确 Jury 边界；实测 `1–15 ms` 延迟下的 $K_{\max}(\tau_d)$ 曲线 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. 竖直 `2R` 拉格朗日动力学完整推导与三方对账（1.5h）

**学习目标**：
- 从连杆质心运动学出发写出总动能 $T(q,\dot q) = \frac{1}{2}\dot q^T M(q)\dot q$ 与势能 $V(q)$，完整手推 `2R` 机械臂的 $2\times 2$ 对称正定惯量矩阵 $M(q_2)$、第二类 Christoffel 符号构造的科氏/离心力矩阵 $C(q,\dot q)$ 与耦合重力向量 $\tau_g(q_1, q_2)$。
- 看懂多连杆动力学的两大物理特征：① $M_{11}(q_2)$ 随肘角从折叠（$q_2=\pi$）到伸直（$q_2=0$）剧烈膨胀近 $3$ 倍；② 刚体动力学固有的能量守恒无源结构——$\dot M(q) - 2C(q,\dot q)$ 严格反对称（且仅在 Christoffel 定义下成立！）。

**必读材料与取舍理由**：
- **主读**：本地 `../books/Modern Robotics.pdf` Ch.8 §8.1–§8.2（Lagrangian Formulation of Manipulator Dynamics, Example 8.1 Planar `2R` 完整推导，Christoffel Symbols 与命题 $\dot M - 2C$ Skew-Symmetry）。理由：MR §8.1.2 直接以平面 `2R` 为例走完整个拉格朗日与 Christoffel 推导，记号清晰凝练，读完立刻动手写 `planar2r_dyn.py`。
- **对照**：本地 `../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）Ch.6 §6.4–§6.7（Newton-Euler vs Lagrangian state-space equation）。理由：对比牛顿-欧拉递推视角，为后续理解 `Pinocchio` 内部 `rnea` 算法铺路。

---

### O2. 双电机 CAN 菊花链组装与零重力悬浮（1.0h）

**学习目标**：
- 掌握高速差分 CAN/CAN-FD 总线物理层规范：双绞线直线菊花链拓扑、首末两端各一颗 `120 Ω` 终端电阻（等效并联 `60 Ω` 匹配特征阻抗）、杜绝星型分叉长支线反射，以及过旋转关节线束“U 型应力释放环”防扯断短路规范。
- 解决 macOS `/dev/cu.usbmodem*` 串口双电机通信瓶颈：用单次批量写入（Burst Write Coalescing）替代逐电机阻塞问答，把双轴周期压进 `< 0.45 ms`，稳跑 `1 kHz`。

**必读材料与取舍理由**：
- **工程参考**：开源 7 轴臂通信参考库 [`enactic/openarm_can`](https://github.com/enactic/openarm_can) 及达妙 `DM-J4310-2EC` 通信协议说明。理由：对照工业级开源项目如何管理多关节 `CAN ID` 映射、使能序列与超时看门狗。

---

### O3. 关节空间阻抗控制与重力前馈耦合（1.0h）

**学习目标**：
- 掌握关节空间阻抗控制律 $\tau = K_p(q_d - q) + K_d(\dot q_d - \dot q) + \tau_g(q)$ 的物理含义：不是死板地让误差归零，而是把机械臂塑造成一套**可控刚度 $K_p$ 与可控阻尼 $K_d$ 的多维虚拟弹簧阻尼机构**（Hogan, 1985）。
- 利用储能 Lyapunov 函数 $\mathcal{V}(q,\dot q) = \frac{1}{2}\dot q^T M(q)\dot q + \frac{1}{2}e^T K_p e$ 与 $\dot M - 2C$ 反对称性，结合 LaSalle 不变集原理严格证明：定点调节时完全不需要脆弱的 $M(q)$ 求逆与带噪科氏项抵消即可全局渐近稳定。

**必读材料与取舍理由**：
- **扩展阅读**：Bruno Siciliano et al., *Robotics: Modelling, Planning and Control* (Springer, 2009), Ch.8 §8.5.1 (*PD Control with Gravity Compensation*) & Ch.9 §9.2 (*Impedance Control*)；以及 Neville Hogan (1985), *"Impedance control: An approach to manipulation: Part I—Theory"*, ASME Journal of Dynamic Systems, Measurement, and Control, 107(1), 1–7（按作者与标题检索）。理由：Siciliano §8.5.1 给出了最简洁教科书级的 LaSalle 能量证明；Hogan 1985 则是现代具身柔顺控制的思想源头。

---

### O4. 离散采样保持（ZOH）延迟无源性丧失与稳定刚度边界（1.5h）

**学习目标**：
- 彻底破除连续时间错觉（“只要 $K_p > 0, K_d > 0$ 弹簧阻尼就永远稳定”）：理解零阶保持器（ZOH）半拍有效延迟 $\frac{\Delta t}{2}$ 与通信延迟如何在每个采样周期向机械臂偷偷注入“非无源幽灵能量”，使得刚度一旦越界就爆发高频自激振荡。
- 打通三条定量分析武器：
  1. **人机接触无源性判据（Colgate 虚拟墙不等式）**：物理连续阻尼必须满足 $b_{\text{phys}} > \frac{1}{2} K \Delta t + |B_v|$（纯弹簧下 $b_{\text{phys}} > \frac{1}{2}K\Delta t$）；
  2. **自由空间 ZOH + 后向差分数字 PD 精确 Jury 边界**：推出三次特征方程与钟形稳定域 $\frac{K\Delta t^2}{I} < \frac{2\beta(2-\beta)}{2+\beta}$（其中 $\beta = \frac{K_d\Delta t}{I} \in (0,2)$），看清为什么数字阻尼 $K_d$ 既不能太小（压不住弹簧能量泄漏），也不能太大（$\beta \ge 2$ 时高频相位反转直接引发奈奎斯特拍频爆炸！）；
  3. **编码器速度量化噪声放大**：算清 `14-bit` 角度量化经 $K_d / \Delta t$ 差分后产生的蝉鸣级高频转矩纹波，理解为什么电机底层 FOC 环（`20 kHz` + 转子侧编码器）跑 `kp, kd` 天然比上位机串口（`1 kHz` 或 `200 Hz`）跑 `tau_ff` 支撑高得多的刚度上限！

**必读材料与取舍理由**：
- **必读经典论文（按作者与标题检索）**：
  1. J. Edward Colgate and Gerd G. Schenkel (1997), *"Passivity of a class of sampled-data systems: Application to haptic interfaces"*, Journal of Robotic Systems, 14(1), 37–47。（或早期会议版 Colgate, Grafing, Stanley & Brown, 1993, *"Implementation of stiff virtual walls in force-reflecting interfaces"*）。理由：著名的 $b > \frac{K T}{2} + |B|$ 采样无源定理原始出处，力控与触觉硬件工程师人人必读的镇山之作。
  2. Jake J. Abbott and Allison M. Okamura (2005), *"Effects of position quantization and sampling rate on virtual-wall passivity"*, IEEE Transactions on Robotics, 21(5), 952–964；以及 Nicola Diolaiti, Günter Niemeyer, Federico Barbagli, and J. Kenneth Salisbury (2006), *"Stability of haptic rendering: Discretization, quantization, time delay, and Coulomb effects"*, IEEE Transactions on Robotics, 22(2), 256–268。理由：把 ZOH 离散化、编码器量化步长 $\Delta q$、环路时间延迟 $\tau_d$ 与物理库仑摩擦如何共同重塑稳定区域讲得入木三分。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 必做三组「先定量预测，再亲手推一把验证」物理实验

1. **实验一：肩关节构型惯量坍缩引发的姿态依赖性失稳（Configuration-Dependent Buzz）**
   - **Predict**：先用你的 `planar2r_dyn.py` 算出全伸直 $q_2 = 0$ 与全折叠 $q_2 = \pi$ 时肩关节对角惯量 $M_{11}(q_2)$ 的比值（约 `2.7–3.0` 倍！）。在主机侧以较慢周期（如人为降频到 `200 Hz` / $\Delta t = 5\text{ ms}$，关闭电机板载 `kd`，纯靠上位机算 `tau = -Kp*e - Kd*dq`）在**全伸直位 $q_2=0$** 把 $K_{d1}$ 调到接近稳定上限 $\beta(0) = \frac{K_{d1}\Delta t}{M_{11}(0)} \approx 1.1$。定量预测：当你用手把小臂慢慢折回 $q_2 = \pi$ 时，$\beta(\pi)$ 会变成多少？越过 `2.0` 红线时会发生什么？
   - **Poke**：保持参数不变，亲手把 `2R` 小臂往回折，感受折过某一临界肘角瞬间肩关节突然窜起的高频颤振！随后切回 `1 kHz` 或下放 `kd` 至电机内部 FOC 环，验证全工作空间恢复宁静。

2. **实验二：人为注入环形缓冲延迟测绘 $K_{\max}(\tau_d)$ 曲线**
   - **Predict**：固定电机阻尼（例如等效阻尼 $b \approx 0.30\text{ N·m·s/rad}$），用 [notes.md](notes.md) §4 的延迟稳定公式预先算出总环路延迟 $\tau_d \in \{1.5,\ 5.0,\ 10.0,\ 15.0\}\text{ ms}$ 各自对应的临界发散刚度 $K_{\max}$ 与自激频率 $f_c$（预期随延迟增大呈反比塌缩！）。
   - **Poke**：在上位机发送队列加一个 `collections.deque` 延迟缓冲器，对每个延迟档位从低到高慢步递增 `kp`，每档用手指轻弹 `2R` 末端一下：记录阻尼衰减过渡到持续等幅嗡鸣的临界 $K_{\max}$ 与 `PlotJuggler` FFT 峰值频率，把实测点叠画在你的理论边界曲线上！

3. **实验三：刚性接触 vs 自由空气的无源性试金石**
   - **Predict**：在 `5 ms` 延迟下找一组“在空气里悬空微调略超 Colgate 无源界 $b/\tau_d$、但靠高数字阻尼勉强维持自由稳定”的增益参数，预测此时若拿一把金属扳手或硬木块突然硬顶住 `2R` 末端会发生什么？
   - **Poke**：用硬物轻靠末端，体验经典的**接触失稳（Contact Instability / Chattering Hammering）**——在空气里好端端的机械臂一碰硬物立刻像电钻一样哒哒弹跳！彻底领悟为什么 Colgate 无源判据比自由空间极点判据更严苛、也更关乎人机交互安全。

---

### MS06 通关验收 Checklist

- [ ] 硬件安规复核：`USB-CANFD` 与末端 `J2` 各启用 `120 Ω` 终端电阻（万用表断电测 `CAN_H`–`CAN_L` 电阻为 `60 ± 3 Ω`）；`J1`、`J2` 物理橡胶硬限位与线束应力释放环就位，全行程转动绝无拉扯电源/CAN 线
- [ ] `planar2r_dyn.py` 单元测试全绿：$M(q)$ 正定对称、$\dot M - 2C$ 反对称范数 `< 1e-12`、与 `Pinocchio` 和 `MuJoCo` 随机 500 点对账误差 `< 1e-7`
- [ ] 双电机菊花链通信指标：macOS 原生串口连续运行 10 分钟，双轴往返控制帧率 `1000 Hz`（周期均值 `1.0 ms`，P99 `< 1.4 ms`，丢包率 `< 0.05%`）
- [ ] 全工作空间零重力拖动验收：挂载/不挂载末端砝码两种工况下，任意可达姿态 `(q1, q2)` 松手静止保持（漂移 `< 3°/s`），拖动阻力均匀柔和
- [ ] 关节阻抗与稳定边界测绘：产出实测 $K_{\max}$ vs 注入延迟 $\tau_d \in [1, 15]\text{ ms}$ 对比图，与理论公式趋势一致
- [ ] 闭卷独立完成 [exam.md](exam.md)（限时 `75 min`，100 分制），对照 [sol.md](sol.md) 批改达到 **≥ 80 分**（通过后即可在 `MS07` 将雅可比映射 $\tau = J^T F$ 接入这套底座，开启二维笛卡尔虚拟墙！）
