# MS05：真机单摆系统辨识（System-ID）、库仑/Stribeck 摩擦建模、梯形/S-Curve 轨迹抗饱和与纯前馈无重力悬停

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第二幕 `MS05`（约 `6h`）。
> 配套材料：核心公式讲义与速查见 [notes.md](notes.md)，随堂考题（100 分制，不含答案）见 [exam.md](exam.md)，手工验算参考答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone 后，你桌面上的达妙 `DM-J4310-2EC`（`24V`）+ `200 mm` 铝合金单摆杆 + 末端 `200g` 砝码不再是一个靠高增益 PID 硬拽的黑盒，而是一台**物理参数完全透明、虚实同构（Sim-to-Real 对齐）的精密准直驱实验台**：

1. **真机—MuJoCo 双胞胎对齐（`< 5%` 轨迹 RMSE）**：采集一段 15 秒的多频正反转持续激励数据，经离线零相位 `filtfilt` 中心差分与最小二乘回归器 $Y(q, \dot q, \ddot q)\theta = \tau$ 辨识出真实等效惯量 $I$、粘滞阻尼 $b$、库仑摩擦 $\tau_c$（及低速 Stribeck 轮廓）与重力矩幅值 $mgl_{\text{com}}$。将辨识值回填至 `arm1r.xml` 的 `<joint armature="..." damping="..." frictionloss="..."/>` 后，输入同一组开环力矩序列，真机与 MuJoCo 的角度轨迹归一化均方根误差 `< 5%`。
2. **零刚度纯前馈失重悬停（Zero-`kp` Gravity Hover）**：令位置反馈增益 `kp = 0`（仅挂极小安全阻尼 `kd = 0.05–0.15`），上线光滑重力+摩擦前馈补偿器 $\tau_{\text{ff}}(q, \dot q)$。用一根手指把挂着 `200g` 砝码的摆杆轻轻拨到 `[-140°, +140°]` 内的**任意角度**，松手瞬间摆杆如同漂浮在国际空间站微重力舱内一样稳稳悬停，既不下坠也不产生高频颤振。
3. **S-Curve 轨迹规划抗饱和（峰值电流削减 `> 50%`）**：面对同一个 `120°`（`2.094 rad`）大跨度快速点对点指令，直观对比直接下发 `Step Command`（电流瞬间顶死限流上限、反冲超调、台架剧烈砸响）与 `7 段式 Jerk-Limited S-Curve + 动力学前馈`（母线与 $q$ 轴峰值电流下降 `50%` 以上、加速度与力矩连续无跳变、毫秒级丝滑落位）。
4. **（Feynman 趣味加餐）欠驱动受限力矩自动甩摆倒立（Swing-Up & Catch）**：故意在软件中将电机力矩上限锁死在无法静态抬起摆杆的欠驱动区间（$|\tau| \le \tau_{\max} < mgl_{\text{com}}$），用 50 行能量泵浦 / 直接配点 MPC + 顶点 LQR，让单摆从自然下垂位 $q = -\pi/2$ 自动来回借力荡起，在倒立顶点 $q = +\pi/2$（对应下垂偏角 $\phi = \pi$）稳稳刹停锁死。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["MS04 安全首电与 1kHz MIT 帧\n(q, dq, tau_est) 采样"] --> B["单摆非线性动力学\n惯量 + 重力 + Coulomb/Stribeck"]
    B --> C["参数线性化回归器\nY(q, dq, ddq) θ = τ"]
    A --> D["零相位 filtfilt 滤波\n+ 二阶中心差分估计 ddq"]
    D --> C
    C --> E["持续激励轨迹设计\n最小化条件数 κ(Y)"]
    E --> F["真机 OLS 辨识回填 MuJoCo\n轨迹重合误差 < 5%"]
    F --> G["纯前馈零重力悬停\ntanh 摩擦平滑防颤振"]
    F --> H["梯形 vs 7段 S-Curve 时间缩放\nD_crit = v_max² / a_max"]
    H --> I["力矩限幅与抗积分饱和\nBack-Calculation Anti-Windup"]
    G --> J["受限力矩 Swing-Up\nMPC/能量泵浦 + 顶点 LQR"]
    I --> J
```

> **调试铁律**：先确保 `MS04` 第 4 步右手螺旋极性与零位角约定无误（水平 $+x$ 为 $q=0$，自然下垂为 $q=-\pi/2$），再做离线辨识；**严禁在未辨识出真实 $mgl_{\text{com}}$ 符号与量级前盲发大电流前馈**。

---

## 2. 教学大纲与子目标总览（合计 6.0h）

| # | 子目标 | 学时 | 代码与文档产出 | 量化验收标准 |
| :--- | :--- | ---: | :--- | :--- |
| **O1** | 单摆非线性动力学、Stribeck 摩擦与线性回归器 | `1.5h` | [notes.md](notes.md) §1–§2 | 能手写 $Y(q,\dot q,\ddot q)\theta=\tau$，准确区分可线性化参数与非线性 Stribeck 特征速度 $v_s$ |
| **O2** | 零相位 `filtfilt` 差分、持续激励采集与 Sim-to-Real 对账 | `1.5h` | `control/sysid.py` + `arm1r.xml` | 回归矩阵条件数 $\kappa(\mathbf{Y}) < 30$；辨识参数回填 MuJoCo 后开环/闭环轨迹 RMSE `< 5%` |
| **O3** | 梯形 / 7 段 S-Curve 时间缩放与抗积分饱和 | `1.5h` | `control/trajectory.py` | 正确处理 $D < D_{\text{crit}}$ 三角形退化与 S-Curve 退化分支；`120°` 机动峰值电流较阶跃降低 `> 50%` |
| **O4** | 纯前馈失重悬停、`tanh` 死区镇定与受限甩摆加餐 | `1.5h` | `control/hover_swingup.py` | `kp=0` 全行程任意角度松手悬停漂移 `< 2°/s` 且无高频啸叫；可选完成 $\tau_{\max} < mgl$ 自动倒立锁死 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. 单摆非线性动力学、Stribeck 摩擦与线性回归器（1.5h）

**学习目标**：
- 统一坐标系：延续 [`../AGENTS.md`](../AGENTS.md) 全局约定，连杆在竖直 $xy$ 平面运动，水平 $+x$ 为 $q=0$，重力沿 $-y$，因此自然下垂平衡点为 $q = -\pi/2$，竖直倒立顶点为 $q = +\pi/2$，重力力矩项为 $+mgr\cos q$（若引入下垂偏角 $\phi = q + \pi/2$，则 $\phi=0$ 下垂、$\phi=\pi$ 倒立，且 $\sin\phi \equiv \cos q$）。
- 建立含齿轮反射惯量 $N^2 I_m$、粘滞阻尼 $b\dot q$、库仑干摩擦 $\tau_c\operatorname{sgn}(\dot q)$ 与低速 Stribeck 负斜率效应的完整方程，看清为什么传统线性控制在低速微动时会出现“爬行（Stick-Slip）”。
- 将关于状态强非线性的动力学方程严格改写为关于集总参数 $\theta = [I,\ b,\ \tau_c,\ mgr]^T$ 的线性回归形式 $Y(q, \dot q, \ddot q)\theta = \tau$。

**必读材料与取舍理由**：
- **主读**：本地 `../books/Modern Robotics.pdf` Ch.8 §8.1 & §8.9（单关节有效惯量与齿轮传动反射惯量 $N^2 I_m$）。理由：明确电机侧电流估计力矩 $\tau_{\text{est}} = N k_t i_q$ 与输出轴损耗的物理位置。
- **核心扩展**：Bruno Siciliano et al., *Robotics: Modelling, Planning and Control* (Springer, 2009), Ch.7 §7.7 (*Identification of Dynamic Parameters*)。理由：工业界标准的参数线性化（Linear-in-Parameters）与最小二乘辨识框架出处，单摆四参数回归正是后续 6/7 轴整臂最小惯性参数集（Base Inertial Parameters）的缩影。
- **经典文献（检索阅读）**：Brian Armstrong-Hélouvry, Pierre Dupont, and Carlos Canudas de Wit (1994), *"A survey of models, analysis tools and compensation methods for the control of machines with friction"*, Automatica, 30(7), 1083–1138。理由：机电控制领域摩擦建模圣经，重点看 §2 Stribeck 曲线四个润滑区间与 §4 Stick-Slip 极限环产生机理，15 分钟扫图即可建立终生受用的硬件直觉。

---

### O2. 离线零相位滤波（`filtfilt`）与持续激励 System-ID 实战（1.5h）

**学习目标**：
- 深刻理解**为什么因果有限差分 + 因果低通滤波会彻底毁掉最小二乘辨识**：相位滞后将角加速度 $\ddot q(t)$ 的能量正交投影泄漏到角速度 $\dot q(t)$ 通道，导致辨识出的粘滞阻尼 $\hat b$ 严重偏小甚至算出荒谬的**负阻尼**！
- 掌握离线辨识黄金管线：对 $q_k$ 与 $\tau_k$ 同步施加完全相同的零相位双向滤波器（`scipy.signal.filtfilt` 构造 Filtered Regressor），再用二阶中心差分求 $\ddot q_k$。
- 用有限项傅里叶级数设计持续激励轨迹（Persistent Excitation），通过监控条件数 $\kappa(\mathbf{Y})$ 避开匀速、单频小幅微振等秩亏陷阱。

**必读材料与取舍理由**：
- **经典文献（检索阅读）**：Jan Swevers, Chris Ganseman, D. Bilgin Tükel, Joris De Schutter, and Hendrik Van Brussel (1997), *"Optimal robot excitation and identification"*, IEEE Transactions on Robotics and Automation, 13(5), 730–740。理由：提出用有限谐波正弦和作为周期激励轨迹并优化回归矩阵条件数 $\kappa(\mathbf{Y})$ 的奠基论文，思想极简，在单关节上 10 行 Python 即可复现。
- **经典文献（检索阅读）**：Maxime Gautier and Wisama Khalil (1992), *"Exciting trajectories for the identification of base inertial parameters of robots"*, International Journal of Robotics Research, 11(4), 362–375。理由：理解为什么噪声存在时单纯 $\operatorname{rank}(\mathbf{Y}) = p$ 不够，必须压缩条件数 $\kappa(\mathbf{Y})$。
- **工具文档**：[MuJoCo 官方文档 — Modeling / Joint attributes](https://mujoco.readthedocs.io/)。重点核对 `<joint armature="..." damping="..." frictionloss="..."/>` 三个属性与你辨识出的 $(N^2 I_m, b, \tau_c)$ 的精确一一对应关系。

---

### O3. 梯形 / S-Curve 轨迹时间缩放与执行器抗饱和（1.5h）

**学习目标**：
- 掌握路径几何与时间缩放（Time-Scaling $s(t)$）的正交解耦思想；完整推导梯形速度剖面的临界距离 $D_{\text{crit}} = v_{\max}^2 / a_{\max}$，写出 $D < D_{\text{crit}}$ 自动退化为对称三角形速度剖面的无分支漏洞代码。
- 理解梯形剖面的加速度跳变（无穷大 Jerk）在准直驱电机上如何引起前馈力矩阶跃冲击；实现 7 段式加加速度受限（Jerk-Limited）S-Curve 生成器。
- 针对你熟悉的 PID/MPC 视角补齐硬件非线性一环：当大跨度误差或外部按压导致电机触发电流/力矩硬限幅 $\operatorname{sat}(\tau, \tau_{\lim})$ 时，用 **Back-Calculation 动态抗积分饱和**（追踪时间常数 $T_t$）防止积分器蓄能反冲。

**必读材料与取舍理由**：
- **主读**：本地 `../books/Modern Robotics.pdf` Ch.9 §9.1–9.2（Point-to-Point Trajectories: Straight-Line Paths,三次/五次多项式与 Trapezoidal Motion Profiles 时间缩放）。理由：建立 $q(t) = q_0 + s(t)(q_f - q_0)$ 的标准抽象，未来直接推广到三维 `SE(3)` 测地线插值。
- **对照**：本地 `../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）Ch.7 §7.2–7.3（Linear function with parabolic blends）。理由：补充抛物线过渡段拼接时序细节。
- **扩展阅读**：Siciliano et al. Ch.4 §4.2（Trapezoidal & Double-S / S-Curve velocity profiles），以及 Karl J. Åström & Tore Hägglund, *Advanced PID Control* (ISA, 2006), Ch.3 §3.5 (*Integrator Windup and Back-Calculation*)。理由：Siciliano Ch.4 对 7 段 Double-S 的全部短距离退化分支给出了最严密的代数判据；Åström 则给出了 Back-Calculation 时间常数 $T_t$ 的标准工程整定准则。

---

### O4. 纯前馈失重悬停、`tanh` 死区镇定与受限单摆甩摆（1.5h）

**学习目标**：
- 实现纯前馈无重力悬停控制器 $\tau = \widehat{mgr}\cos q + \alpha \hat\tau_c \tanh(\dot q / v_\varepsilon) + K_d(0 - \dot q)$，从无源耗散不等式与编码器速度噪声放大两个维度，定量推导平滑阈值 $v_\varepsilon$ 与欠补偿系数 $\alpha \in [0.7, 0.85]$ 的选取铁律（绝不把 $\operatorname{sgn}(\dot q)$ 裸接真机测量速度！）。
- 发挥你在凸优化 / MPC / RL 上的核心长板：写出基于能量差 $E(q,\dot q) - E_{\text{top}}$ 的能量泵浦律或短时域 NMPC，衔接顶点线性化 LQR（在 $q = +\pi/2$ 处雅可比线性化），攻克 $\tau_{\max} < mgr$ 力矩受限倒立摆真机实测。

**必读材料与取舍理由**：
- **经典课程参考**：Russ Tedrake, *Underactuated Robotics* (MIT 6.832 Lecture Notes), Ch.2 (*The Simple Pendulum*) & Ch.3 (*Acrobot and Cart-Pole: Energy Shaping & LQR Stabilization*)。按书名与作者检索公开讲义即可。理由：把欠驱动单摆的同宿轨道（Homoclinic orbit）能量整形与 LQR 吸引域椭球讲得最具物理美感，与你的最优控制背景无缝合拍。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 必做三组「先定量预测，再上电捅破它」物理实验

1. **实验一：因果差分污染实验（离线数据即可秒验）**
   - **Predict**：拿同一组真机正弦摆动日志，预测如果不用 `filtfilt`，而是对位置做因果后向差分再串一个截止频率 $f_c = 6\text{ Hz}$ 的因果一阶低通滤波器去跑 OLS，辨识出的粘滞阻尼 $\hat b$ 会变大还是变小？（提示：用 [notes.md](notes.md) §3 的闭式公式先算出数值，你会惊奇地发现 $\hat b$ 直接算成负数！）
   - **Poke**：在 `sysid.py` 里跑一遍对比 `causal_lpf` vs `zero_phase_filtfilt`，把两组参数分别喂进前馈控制器或仿真器，亲眼见证负阻尼模型如何自激起飞。

2. **实验二：`tanh` 摩擦过补偿自激咔哒实验**
   - **Predict**：在 `kp = 0, kd = 0.05` 的零重力悬停模式下，若将摩擦补偿写成 $\tau_{\text{comp}} = 1.2 \hat\tau_c \tanh(\dot q / 0.002)$（过补偿 $20\%$ 且斜率极陡 $\hat\tau_c / v_\varepsilon \gg b + K_d$），预测松手静止在 $q = -\pi/4$ 时摆杆会发生什么？
   - **Poke**：手扶急停开关，把 $v_\varepsilon$ 从 `0.15 rad/s` 逐步下调到 `0.002 rad/s`，在 `PlotJuggler` / `Rerun` 中观察零速附近浮现的高频极限环抖动与电机咔哒声，再调回 $\alpha = 0.80,\ v_\varepsilon = 0.08\text{ rad/s}$ 验证丝滑悬停。

3. **实验三：`120°` 大跨度阶跃 vs 7 段式 S-Curve 冲击对决**
   - **Predict**：设定从 $q_0 = -120^\circ$ 到 $q_f = 0^\circ$（水平抗重力最重位），限流电源设 `OCP = 5.0 A`。先手算 `kp = 18, kd = 0.8` 下直接发 `Step Command` 在 $t = 0^+$ 时刻请求的未饱和瞬时力矩 $K_p \Delta q \approx 37.7\text{ N·m}$（远超 `DM-J4310` 峰值 `12.5 N·m`！），再手算 S-Curve（$v_{\max}=4\text{ rad/s}, a_{\max}=16\text{ rad/s}^2, j_{\max}=160\text{ rad/s}^3$）全过程峰值力矩（仅 `~1.1 N·m`）。
   - **Poke**：在真机上先后触发两次运动（Step 模式务必先给软件力矩加 `3.5 N·m` 钳位保护台架！），同屏对比电流曲线 $i_q(t)$、跟踪误差 $e(t)$ 与台架震动声响，验证峰值电流削减超过 `50%`。

---

### MS05 通关验收 Checklist

- [ ] 极性与零位核验：水平 $+x$ 读数为 `0.00 ± 0.01 rad`，自然下垂读数为 `-1.571 ± 0.01 rad`，逆时针旋转角度与力矩正方向一致
- [ ] `sysid.py` 实现多谐波激励生成、`filtfilt` 同频带滤波、中心差分与 OLS 求解，输出参数标准差估计与条件数 $\kappa(\mathbf{Y}) < 30$
- [ ] 真机与回填参数后的 MuJoCo `arm1r.xml` 在独立测试集（未参与拟合的新轨迹）上角度 RMSE `< 5%`（相对于行程幅值）
- [ ] `trajectory.py` 完整通过单元测试：覆盖梯形常规段、$D < D_{\text{crit}}$ 三角形退化、S-Curve 7 段及短行程退化，边界速度/加速度连续无 `NaN`
- [ ] 真机 `kp = 0` 纯前馈失重悬停验收：挂载 `200g` 砝码在 `-120°`、`-60°`、`0°`、`+60°`、`+120°` 五个姿态松手，3 秒内漂移 `< 5°` 且无电机高频振鸣
- [ ] 真机 `120°` 快速机动验收：`S-Curve + 前馈` 相比 `Step` 指令峰值相电流下降 `> 50%`，到位稳态误差 `< 0.5°`
- [ ] 闭卷独立完成 [exam.md](exam.md)（限时 `75 min`，100 分制），对照 [sol.md](sol.md) 批改达到 **≥ 80 分**
