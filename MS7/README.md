# Milestone 7（MS07）：竖直 2R 真机操作空间控制（OSC）、各向异性笛卡尔虚拟墙与无传感器恒力接触擦拭

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第二幕收官里程碑 `MS07`（预计学时 ~5h）。
> 核心知识点与公式速查见 [notes.md](notes.md)；配套随堂考题（100 分制，不含答案）见 [exam.md](exam.md)；手工验算参考答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone 后，你桌面上那台由两颗 24V 达妙 `DM-J4310-2EC` 准直驱电机拼成的竖直 `2R` 机械臂，将彻底脱胎换骨——从“只会跟踪关节角度的死板执行器”变成现代具身智能（Diffusion Policy / VLA）最核心的**柔顺笛卡尔交互接口**，现场达成以下三项可量化物理效果：

1. **悬空隐形滑轨与任意倾角虚拟弹性墙（Anisotropic Virtual Rail & Tilted Wall）**：
   在 Mac mini 原生 `1 kHz` 控制环中关掉电机底层位置刚度（设 MIT 帧 `kp = 0`，全靠 `tau_ff` 注入运动学 OSC 力矩），在半空中设定各向异性笛卡尔刚度矩阵 $K_x = \operatorname{diag}(15, 600)\text{ N/m}$。闭上眼睛捏住 `2R` 末端碳纤杆头：沿水平 $x$ 方向拨动如滑过涂油直线导轨（拉动 `10 cm` 仅需 `1.5 N` 指尖轻力），沿竖直 $y$ 方向下压却如同撞上一块悬浮在空气里的硬桌面（下压 `5 mm` 即顶回 `3.0 N` 支撑力）。再切换旋转任务坐标系 $K_{\text{cart}} = R_\phi \operatorname{diag}(k_t, k_n) R_\phi^T$（$\phi = 30^\circ$），亲手验证末端被隐形锁死在一条 $30^\circ$ 空中斜坡上自由上下滑行！
2. **零力传感器恒力海绵擦拭（Sensorless Constant-Force Surface Wiping）**：
   不装任何昂贵的六维腕力传感器，在桌面上摆一台普通厨房电子秤并在秤盘上铺一块清洁海绵。通过间接力控的**虚拟目标穿透法则** $y_d = y_{\text{surface}} - F_{\text{des}} / k_{\text{eq}}$，指挥 `2R` 末端贴着海绵表面横向往复擦拭 `12 cm` 行程（速度 `0.06 m/s`）。即使海绵表面高低不平或人为在秤盘下垫入一枚硬币制造倾角，电子秤实时读数全程稳定维持在 **`3.0 ± 0.4 N`（约 `306 ± 40 g`）**，不弹跳、不脱开、不过流。
3. **相电流残差无传感器外力估计与 `±10 g` 空中电子秤（Proprioceptive Wrench Observer）**：
   复用 `MS05/MS06` 辨识出的精确重力向量 $\tau_g(q)$ 与摩擦模型 $\hat\tau_{\text{fric}}(\dot q)$，从达妙反馈力矩 $\tau_{\text{meas}}$ 中实时解算笛卡尔外力 $\hat F_{\text{ext}} = (J(q)^T)^\#_\lambda (\tau_{\text{meas}} - \tau_g(q) - \hat\tau_{\text{fric}}(\dot q))$，并在 `Rerun` 视口实时渲染末端受力三维矢量箭头。在良态弯肘工作区（如 $q = (0, -\pi/2)$）随机悬挂 `100 g` / `200 g` 砝码片，静态无传感器称重误差稳定在 **`±10 g`（`±0.10 N`）以内**——直接验证主计划 Final Project `OpenScoop` 铲屎称重预警的核心算法底座。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    MS02["MS02 静力对偶\nτ = J(q)ᵀ F 与力椭圆"] --> OSC["O1 运动学 OSC / 笛卡尔阻抗\n零 IK 势场塑形"]
    MS06["MS06 竖直 2R 真机\nτ_g(q) 补偿与无源刚度上界"] --> OSC
    OSC --> Rot["O1 旋转任务坐标系\nK_cart = R_φ K_x R_φᵀ"]
    OSC --> Stiff["O2 诱导关节刚度与外载几何刚度\nK_q = Jᵀ K_x J − ∂(Jᵀ F)/∂q"]
    Stiff --> Sing["O2 奇异位形行为对比\nOSC 自然有界 vs J⁻¹ 爆速"]
    MS06 --> Obs["O3 无传感器外力观测器\nF̂_ext 与广义动量滤波"]
    MS02 --> Obs
    Rot --> SimReal["O4 MuJoCo + 2R 真机 1kHz\n空中水平滑槽 & 斜面墙"]
    Sing --> SimReal
    Obs --> Wipe["O5 虚拟穿透恒力擦拭 (3.0±0.4N)\n+ ±10g 无传感器称重"]
    SimReal --> Wipe
```

依赖逻辑一目了然：**正因为运动学 OSC 走的是伴随力映射 $\tau = J(q)^T F$（左乘 $\sigma_i$），它在奇异点天然有界；而无传感器外力观测器走的是逆转置映射 $\hat F = J(q)^{-T}\tau_{\text{res}}$（除以 $\sigma_i$），它在奇异点必然病态放大**。把这对数学对偶在同一个台架上亲手摸透，你的力控直觉就彻底通透了。

---

## 2. 教学大纲与子目标总览（合计 5.0h）

| # | 子目标 | 学时 | 产出物 | 量化验收标准 |
| :--- | :--- | --: | :--- | :--- |
| **O1** | 笛卡尔阻抗 / 运动学 OSC 与斜面刚度合成 | 1.0h | `impedance.py: cartesian_osc_2d` | 任意旋转角 $\phi$ 下 $K_{\text{cart}} \succ 0$ 对称正定，零关节 IK 实现任意斜面滑槽约束 |
| **O2** | 诱导关节刚度、外载几何刚度与奇异性有界分析 | 1.0h | 推导验证 + `exam.md` Q2/Q3 | 解析 $K_q = -\partial\tau/\partial q$ 与中心有限差分误差 `< 1e-7`；跨越 $q_2 = 0$ 力矩无尖峰 |
| **O3** | 无力传感器外力观测器（静态 DLS + 广义动量法） | 1.0h | `impedance.py: WrenchObserver2D` | 无需角加速度 $\ddot q$；良态区 `100g/200g` 挂重静态估计误差 `≤ ±0.10 N`（`±10 g`） |
| **O4** | `MuJoCo` + 桌面 `2R` 真机 `1 kHz` 虚拟滑槽同屏 | 1.0h | `runner.py` + 真机 `1 kHz` 回路 | $K_x = \operatorname{diag}(15, 600)\text{ N/m}$ 无高频自激嗡鸣，`Rerun` 实时显示位移与 $\hat F_{\text{ext}}$ |
| **O5** | 虚拟穿透间接力控与海绵恒力擦拭闭环实验 | 1.0h | 恒力擦拭脚本 + 时序录波图 | `12 cm` 横向擦拭全行程电子秤读数落在 `3.0 ± 0.4 N` 包络内 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. 从 Hogan 阻抗哲学到运动学 OSC（1.0h）

**核心目标**：理解为什么物理接触任务绝不能用高增益纯位置环硬顶，掌握基于任务势能塑形的运动学 OSC 控制律及旋转任务坐标系变换。

- **物理端口因果律（Causality）**：刚性环境本质上是“运动约束源 / 导纳型对象”（输入接触力，决定允许的位置边界）。若机器人控制器也是纯刚性位置源（高增益 PID + 积分项），接触瞬间微小的几何标定误差就会使积分器疯狂累积力矩直至脱开或剧烈震颤（Contact Chattering）。Hogan 提出的**阻抗控制（Impedance Control）**让控制器扮演“机械阻抗”（输入位置偏差 $x_d - x(q)$ 与速度偏差 $\dot x_d - \dot x$，输出广义力 $F$），与刚性环境构成端口互补的无源互联系统。
- **动力学完整 OSC vs 准直驱运动学 OSC**：Khatib (1987) 原始公式通过任务空间惯量矩阵 $\Lambda(q) = (J M^{-1} J^T)^{-1}$ 对关节动力学做精确反馈线性化解耦；但在桌面低速接触与准直驱 QDD（`DM-J4310` 反射惯量极小）场景下，省去高噪 $\Lambda(q)$ 求逆的**运动学 OSC（即重力补偿笛卡尔阻抗控制）**兼具全局无源稳定性、零质量矩阵建模敏感度与奇异点绝对有界三大工程优势。

**必读材料与取舍**：
- **必读经典论文 1**：Neville Hogan (1985), *"Impedance Control: An Approach to Manipulation: Part I—Theory"*, ASME Journal of Dynamic Systems, Measurement, and Control, Vol. 107, No. 1, pp. 1–7.（按标题检索；精读前 5 页关于物理端口功率共轭对 effort/flow 因果性的论述，跳过键合图细枝末节。）
- **必读经典论文 2**：Oussama Khatib (1987), *"A Unified Approach for Motion and Force Control of Robot Manipulators: The Operational Space Formulation"*, IEEE Journal of Robotics and Automation, Vol. RA-3, No. 1, pp. 43–53.（按标题检索；重点看 §II 人工势场与任务空间力映射 $\tau = J^T F^*$；关于 $\Lambda(q)$ 动态解耦与动力学一致伪逆 $\bar J$ 先建印象，`MS09` 7 轴高速控制时再彻底展开。）
- **教材对照**：MR Ch.11 §11.3–11.4（Force Control & Hybrid Motion–Force Control vs Impedance Control），`../books/Modern Robotics.pdf`；Craig Ch.11（Stiffness Control & Task Frame $\{C\}$），`../books/Introduction to Robotics Mechanics and Control.pdf`。
- **公开视频**：[Stanford SEE CS223A](https://see.stanford.edu/Course/CS223A)（Khatib 本人讲授 Operational Space & Force Control 专题讲次）。

### O2. 诱导关节刚度、外载几何刚度与奇异性对偶（1.0h）

**核心目标**：看穿“常数笛卡尔刚度 $K_x$ 映射回关节空间是位形强相关的时变刚度 $K_q(q)$”，抓出两个真机调参最隐蔽的物理现象：
1. **外载几何刚度项 $-\frac{\partial (J^T F)}{\partial q}$**：当末端持续顶着墙面输出大法向力 $F_0$ 时，雅可比矩阵随关节微偏的变化会产生类似**欧拉压杆屈曲（Euler Column Buckling）**的正/负附加刚度；
2. **跨工作空间无源性越界**：即使 $K_x$ 固定不变，当手臂从弯肘折叠伸展到长力臂构型时，$\lambda_{\max}(J^T K_x J)$ 会随力臂平方暴涨——在弯肘区安静稳定的 $K_x$，伸远后可能直接冲破 `MS06` 测出的离散采样无源刚度上限 $K_{q,\max}$，诱发高频嗡鸣！
3. **奇异位形自然有界性**：严格对比 $\dot q = J^{-1}v$（增益 $1/\sigma_i \to \infty$）与 $\tau = J^T K_x e_x$（增益 $\sigma_i \to 0$）。

**必读材料**：[notes.md](notes.md) §3–§4；对照 Siciliano et al., *Robotics: Modelling, Planning and Control*, Ch.9 §9.2–9.3（Stiffness Control 中关于几何刚度张量 $\partial J^T/\partial q$ 的推导）。

### O3. 无传感器外力估计与广义动量观测器（1.0h）

**核心目标**：榨干 QDD 电机内置相电流采样的最后一滴价值，同时清醒认识其物理边界。
- 准静态残差法 $\hat F_{\text{ext}} = (J^T)^\#_\lambda (\tau_{\text{meas}} - \tau_g(q) - \hat\tau_{\text{fric}}(\dot q))$：为什么 `MS05` 摩擦辨识残差 $|\Delta\tau_{\text{fric}}|$ 与雅可比最小奇异值 $\sigma_{\min}(J)$ 共同决定了你的“空中电子秤”能准到 `±10 g` 还是飘出 `±1 kg`？
- 动态无加速度观测器：**广义动量观测器（Generalized Momentum Observer）**利用拉格朗日斜对称恒等式 $\dot M(q) = C(q,\dot q) + C(q,\dot q)^T$，彻底消去噪声爆炸的角加速度差分 $\ddot q$ 与质量矩阵求逆 $M(q)^{-1}$，把外力矩估计变成干净的一阶低通滤波 $\dot{\hat r} = K_O(\tau_{\text{ext}} - \hat r)$。

**推荐拓展文献**：Alessandro De Luca & Raffaella Mattone (2003), *"Actuator Failure Detection and Isolation Using Generalized Momenta"*, IEEE ICRA, pp. 634–639；以及 Sami Haddadin et al. (2017), *"Robot Collisions: A Survey on Detection, Isolation, and Identification"*, IEEE Transactions on Robotics, Vol. 33, No. 6, pp. 1292–1312（按标题检索，碰撞检测与无传感器力控工业圣经）。

### O4 & O5. 双端 `1 kHz` 实现与恒力接触擦拭实战（2.0h）

**核心目标**：先在 `MuJoCo` 中用鼠标外力微扰与刚体碰撞面板验证 `cartesian_osc_2d`，随后在桌面 `2R` 达妙真机上跑通水平/斜面虚拟滑槽、海绵恒力擦拭与砝码称重。
- **达妙 MIT 帧防坑红线**：下发笛卡尔阻抗力矩时，**必须将电机板载位置增益清零 `kp = 0.0`**！若误保留 `MS06` 的关节 `kp > 0`，关节弹簧会与笛卡尔弹簧在空间打架。板载 `kd` 建议设为 `0.0`（完全由上位机 $J^T D_x \dot x$ 提供笛卡尔方向阻尼）或保留极小底层安全阻尼 `kd = 0.05 N·m·s/rad`（利用驱动器 `20 kHz` 电流环高频耗散编码器微分高频噪声，实测能将上位机 `1 kHz` 可稳定实现的笛卡尔刚度上限提升 `30%–50%`！）。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 四个必做 Predict-Then-Poke 实验（先写纸面预测，再上手推真机！）

1. **实验一：近伸直奇异点「骨架硬顶 vs 切向失守」触觉封神实验**
   - **设置**：令 $l_1 = l_2 = 0.20\text{ m}$，设各向同性笛卡尔弹簧 $K_x = \operatorname{diag}(250, 250)\text{ N/m}$，把目标点设在近全伸直位形 $x_d = (0.399, 0)\text{ m}$（对应 $q_2 \approx 0.10\text{ rad}$），再设在不可达外点 $x_d = (0.48, 0)\text{ m}$。
   - **先预测**：① 当目标跳到不可达点 $(0.48, 0)$ 时，两个电机的指令力矩 $\tau_{\text{cmd}}$ 会像 `J^{-1}` IK 那样暴冲过流吗？稳态时 $\tau_{\text{cmd}}$ 是多少？② 当手臂停在 $(0.40, 0)$ 全伸直时，你用手指沿 $-x$ 径向往回猛顶它 vs 沿 $+y$ 切向轻轻拨它，手感有何天壤之别？
   - **再动手 Poke**：在 `Rerun` 中观察 `tau_cmd` 曲线——你会亲眼看到手臂平顺伸直到 $(0.40, 0)$ 后**电机输出力矩安静归零**（径向误差完全落入 $\ker J^T$！）；正面往回顶硬如钢筋（机械连杆轴向承压，电机电流几乎不动），侧面一拨则柔顺弯肘让开。
2. **实验二：$30^\circ$ 斜坡虚拟滑槽的「非对角耦合力」盲测**
   - **设置**：设 $x_d = (0.20, 0.20)\text{ m}$，倾角 $\phi = 30^\circ$，$k_t = 15\text{ N/m}, k_n = 600\text{ N/m}$，合成 $K_{\text{cart}} = R_\phi \operatorname{diag}(k_t, k_n) R_\phi^T$。
   - **先预测**：写出 $K_{\text{cart}}$ 的非对角元 $K_{xy}$ 符号；若你捏着末端严格**水平向右**拉动 $\delta x = +1\text{ cm}$（锁住 $\delta y = 0$），机械臂除了向左回拉你之外，会向上顶你的手还是向下拽你的手？力有多大？
   - **再动手 Poke**：闭眼轻推末端，感受非对角刚度项 $K_{xy} < 0$ 如何产生一股神奇的竖直向上抬升力 $F_y = -K_{yx}\delta x > 0$，把你的手指顺着 $30^\circ$ 隐形轨道推向斜上方！
3. **实验三：跨工作空间力臂放大引发的无源性越界嗡鸣（Passivity Breakdown）**
   - **设置**：在上位机回路人为串入 `4 ms` 环形缓冲延迟，调大竖直刚度 $K_x = \operatorname{diag}(15, 900)\text{ N/m}$。
   - **先预测**：对比短力臂位形 $x_d = (0.08, 0.20)\text{ m}$ 与长水平力臂位形 $x_d = (0.36, 0.10)\text{ m}$，哪一处的诱导关节刚度 $\lambda_{\max}(J^T K_x J)$ 更大？相差约多少倍？
   - **再动手 Poke**：把目标点从近端平滑拖向远端，手扶台架并随时准备按蘑菇头急停——亲耳捕捉跨越临界半径瞬间从安静柔顺突变为高频震颤嗡鸣的边界点，再对比开启电机底层 `kd = 0.05` 前后该稳定半径的扩张幅度。
4. **实验四：擦拭海绵抽垫硬币抗扰 & 关掉摩擦补偿后的称重迟滞**
   - **设置**：执行电子秤海绵擦拭（$k_n = 600\text{ N/m}, \Delta y_d = 6.7\text{ mm}$）；随后切到悬空称重模式挂 `100 g` 砝码，一键切换 `enable_friction_comp = True / False`。
   - **先预测**：在秤盘一侧垫高 `2 mm` 时正压力变化 $\Delta F_n$ 有多大？关掉库仑摩擦补偿后，从上方松手 vs 从下方托起松手，静态称重读数会出现多大的正负迟滞死区（Hysteresis）？
   - **再动手 Poke**：记录电子秤曲线与 `Rerun` 称重残差，验证柔顺刚度对几何误差的天然包容性，以及摩擦辨识对无传感器力控的决定性意义。

---

### 通关验收 Checklist

- [ ] **硬件安规前置复核**：24V 母线并联再生制动泄放模块（Brake Chopper）已接入，物理蘑菇头急停串联在母线正极，数控电源 OCP 限流设在 `3.0 A`，双关节橡胶硬限位柱完好，软件速度看门狗 `|\dot q_i| > 10 rad/s` 触发失能帧已激活。
- [ ] `cartesian_osc_2d` 通过单元测试：旋转刚度矩阵对称正定验证、诱导关节刚度解析式与有限差分误差 `< 1e-7`、与 `MuJoCo` 静力平衡位置误差 `< 1e-5 m`。
- [ ] 真机悬空虚拟滑槽（$\phi = 0^\circ$ 与 $\phi = 30^\circ$）手感分明，全工作空间拖动无自激震颤。
- [ ] 真机无传感器恒力擦拭 `12 cm` 行程电子秤实测正压力全程落在 **`3.0 ± 0.4 N`** 内。
- [ ] 良态弯肘位形下 `100 g` / `200 g` 砝码无传感器静态称重误差 **`≤ ±10 g`**，且近奇异位形下 DLS 阻尼力估计器不发散。
- [ ] 独立闭卷完成 [exam.md](exam.md)（8 题共 100 分，限时 90 分钟），对照 [sol.md](sol.md) 批改达到 **≥ 75 分**。
