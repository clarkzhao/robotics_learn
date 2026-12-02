# 机器人学与具身控制：费曼式「虚实双线」小 Milestone 实战计划

> *"Study hard what interests you the most in the most undisciplined, irreverent and original manner possible."* — Richard Feynman

本文件是 `robotics_learn` 的主计划（单一事实来源），替代归档于 [`archive/month1_plan_v1_202607.md`](archive/month1_plan_v1_202607.md) 的旧版 100h 线性教纲。

---

## 0. 为什么要重构？（保留科班硬核，砍掉形式主义与工具弯路）

你的底子是 **MPC/RL 接近 PhD + PID/凸优化专家 + EE 本科（十年未碰硬件）**。原版 100h 计划把重心放在机电 sizing、安全上电与阻抗控制上非常精准，但存在四个严重消耗心流的结构性阻力，本次一次性优化到位：

1. **砍掉「凑 100h 工时记账 + 熬过 80h 才见仿真、熬完 100h 才摸电机」的慢反馈链路**：拆解为 **10 个独立闭环的小 Milestone（`MS01`–`MS10`，每个约 3～6 小时）**。从 `MS01` 第一天起就在 `clarkmac-mini` 上原生打开 `MuJoCo` 交互视口，同时下单桌面双电机套件，学到哪一步就能亲手掰转子验证哪一步。
2. **砍掉「16GB Mac mini 跑 Ubuntu 虚拟机 + ROS 2 配置八股 + rosbag 转换」的 18h 绕路**：macOS 没有内核 `SocketCAN`，且虚拟机 USB 透传在高频力控下存在致命毫秒级抖动。全流程改为 **100% 原生 macOS 极简栈**（[`uv`][20] + [`MuJoCo`][12] + [`Pinocchio`][14] + 原生 `/dev/cu.usbmodem*` 串口转 CAN-FD `1 kHz` 直控 + [`Rerun`][21]/[`PlotJuggler`][16] + [`LeRobot`][13] Parquet）。
3. **补齐「二维 `SE(2)` 平面臂到三维 `SE(3)` 空间机械臂」的关键断崖**：保留 `单关节 → 竖直 2R/3R` 把物理触感与真机辨识打透，紧接着在 `MS08–MS09` 直接切入 **7 轴 [`OpenArm`][22] 的 `SO(3)` 姿态对数映射误差、Space/Body Jacobian 陷阱与三维 6D 阻抗控制**。
4. **把 2.5h 大考卷重排为「随堂三角反馈闭环」**：**做题绝不砍**（好题是检验符号、坐标架与量纲直觉最锋利的刀），但不再攒成期末行政考核，而是绑定到每个小 Milestone：**① Golden 自动单测 + ② 2～4 道 20 分钟精悍手算题 + ③ 一次“先定量预测、再亲手推一把搞坏它”的物理实验**。

---

## 1. 一期桌面硬件采购包（¥2,600 级 · 未来 100% 原装直升 7 轴 `OpenArm`）

> **在启动 `MS01` 当天即可下单**（国内顺丰 2–4 天到货，刚好在 `MS04` 接上真机，零等待空窗）。
> **零沉没成本设计**：全球主流开源 7 轴力控臂 [`OpenArm`][22] 的小臂/手腕关节（J5/J6/J7）与力控二指夹爪原装选型正是 **达妙 `DM-J4310-2EC`（24V）**。你在桌面玩透单摆和竖直 `2R` 臂后，这两颗电机和全套电源/CAN 基建可 **一颗螺丝不浪费地拆入未来的 7 轴大臂**。

| 类别 | 推荐具体型号与规格 | 数量 | 参考总价 | 选型理由与硬件老手防坑叮嘱 |
| :--- | :--- | :---: | :---: | :--- |
| **核心准直驱电机** | **达妙 `DM-J4310-2EC`**（24V，额定 `3.5 N·m` / 峰值 `12.5 N·m`，10:1 行星减速，**双编码器**） | 2 颗 | ~¥1,700 | 原生支持 MIT 阻抗模式 `(q, dq, kp, kd, tau_ff)`；输出端自带第二绝对值磁编（掉电不丢零点）；24V 桌面裸调极其安全 |
| **macOS 原生 CAN 桥** | **达妙官方隔离 `USB-CDC 转 CAN-FD` 模块**（或支持 SLCAN 虚拟串口协议的隔离模块，带 `ISO1042` 隔离芯片 + `120 Ω` 终端电阻开关） | 1 个 | ~¥160 | **关键坑点**：macOS 无 Linux `SocketCAN`，切勿买纯 `gs_usb` 固件模块！必须选枚举为 `/dev/cu.usbmodem*` 的 CDC 虚拟串口模块，macOS Python/C++ 免驱直跑 `1 kHz` |
| **数控限流稳压电源** | `30V / 10A` 数控可调直流稳压电源（带 **OCP 硬件过流切断按钮** 与四位功率/电流实时数显，如优利德/固纬入门款） | 1 台 | ~¥320 | 首次上电将 OCP 锁在 `0.5 A`，代码写反符号飞车瞬间电源硬件跳闸断电，比一次性玻璃保险丝精准百倍 |
| **反电动势泄放模块** | **`24V` 再生制动能量泄放模块（Brake Chopper + 水泥泄放电阻）** | 1 个 | ~¥45 | **必买保命件**：稳压电源只能吐电不能吸电！高速摆臂急停时电机发电回灌母线会瞬间飙超 `40V` 击穿驱动 MOS，必须并联在母线上 |
| **急停与主回路线束** | 工业蘑菇头自锁急停开关（常闭触点串联在 **24V 直流母线正极**）+ `XT30(2+2)` 达妙成品菊花链线束 + `16 AWG` 硅胶线 | 1 套 | ~¥95 | 对应 `IEC 60204-1 Category 0` 硬切断驱动供电，绝不依赖软件发停止帧 |
| **桌面台架与 2R 连杆** | `2040` 欧标铝型材立柱底座（加 2 个重型桌面 G 字夹锁死桌沿）+ 2 根 `200 mm` 铝合金/碳纤扁连杆 + 法兰盘 + `100g/200g` 砝码片 + 机械限位橡胶柱 | 1 套 | ~¥280 | 先装 1 颗电机+单杆做 `MS04–MS05` 单摆测试台；`MS06` 拧上第 2 颗电机秒变竖直平面 `2R` 力控真机臂 |

---

## 2. 全景路线图与 10 个小 Milestone 详解

```mermaid
flowchart LR
  subgraph Act1["第一幕：平面几何与奇异性直觉 (Mac mini 原生 MuJoCo)"]
    MS01["MS01 (4h)\n2R FK/IK 双分支\n+ MuJoCo 首帧同屏"]
    MS02["MS02 (4h)\nJacobian 谱分解\n速度/力椭圆对偶"]
    MS03["MS03 (5h)\n3R 冗余 DLS 防爆速\n+ Nullspace 摆肘"]
    MS01 --> MS02 --> MS03
  end

  subgraph Act2["第二幕：24V 真机单关节 → 竖直 2R 力控炼金术"]
    MS04["MS04 (5h)\n减速比 N* 选型\n+ 真机10步安全首电"]
    MS05["MS05 (6h)\n真机摩擦/惯量辨识\n+ 重力悬停 & 甩摆"]
    MS06["MS06 (5h)\n拼装竖直 2R 真机\n+ 关节阻抗刚度边界"]
    MS07["MS07 (5h)\n2R 真机二维 OSC\n虚拟弹簧墙 & 奇异按压"]
    MS04 --> MS05 --> MS06 --> MS07
  end

  subgraph Act3["第三幕：跃迁三维 SE(3) 与具身策略闭环"]
    MS08["MS08 (5h)\nSO(3) 姿态对数误差\nSpace vs Body 雅可比"]
    MS09["MS09 (5h)\nMuJoCo 7轴 OpenArm\n三维 6D 柔顺 OSC"]
    MS10["MS10 (6h)\n2R 拖动示教采 Episode\n+ Studio 训策略回灌"]
    MS08 --> MS09 --> MS10
  end

  MS03 --> MS04
  MS07 --> MS08
```

---

### 第一幕：平面几何与奇异性直觉（对应并复用 `module1/`）

#### `MS01`：C-Space 流形、2R 双法正运动学、闭式双分支 IK 与 MuJoCo 首帧同屏（~4h）
- **核心直觉**：分清关节配置空间 $T^2 = S^1 \times S^1$ 与笛卡尔工作空间圆环；用几何法与旋量指数积（POE）推出完全一致的竖直平面 2R 正运动学：
  $$
  p(q) = \begin{bmatrix} l_1\cos q_1 + l_2\cos(q_1+q_2) \\ l_1\sin q_1 + l_2\sin(q_1+q_2) \end{bmatrix}
  $$
  并用 `atan2` 严格管理 `elbow-up / elbow-down` 两个分支与不可达域判据（拒绝 `acos(>1)` 静默吐 `NaN`）。
- **定向材料**：[`module1/README.md`](module1/README.md) `O1–O3`；本地 `books/Modern Robotics.pdf` Ch.2 §2.1–2.3、Ch.3 前三节、Ch.4 §4.1。*(同时完成第 1 节硬件下单。)*
- **动手构建**：用 `uv init` 建仓，实现 `Planar2R.fk / ik`，写一份 25 行的 `arm2r.xml`（MJCF），在 Mac mini 原生弹出 `python -m mujoco.viewer` 窗口，验证你的解析 `fk(q)` 与 `mujoco.mj_kinematics` 的 `site_xpos` 误差 `< 1e-8`。
- **随堂做题**：完成 [`module1/exam.md`](module1/exam.md) **Q1、Q2、Q3、Q4、Q5、Q11**（做完核对 [`module1/sol.md`](module1/sol.md)）。
- **Predict-Then-Poke 实验**：令 $l_1 = 0.20\text{ m}, l_2 = 0.15\text{ m}$，先手算工作空间内圆半径 $|l_1-l_2|$ 与外圆半径 $l_1+l_2$；再喂一个落在内圆空洞里的点 $(0.02, 0.01)$ 给你的 IK，确认防御契约干净拦截。

#### `MS02`：Jacobian 谱结构、奇异退化与「速度椭圆 ↔ 力椭圆」对偶（~4h）
- **核心直觉**：由虚功原理 $\delta W = F^T \delta x = \tau^T \delta q$ 推出静力映射 $\tau = J(q)^T F$；用 SVD $J = U\Sigma V^T$ 把 **可操作度 $w(q) = \sqrt{\det(JJ^T)} = |l_1 l_2 \sin q_2|$、速度椭圆半轴 $\sigma_i$、关节力矩受限下的末端出力椭圆半轴 $1/\sigma_i$、以及编码器噪声协方差传播 $\Sigma_x = J\Sigma_q J^T$** 统一在同一张奇异值图谱里。
- **定向材料**：[`module1/README.md`](module1/README.md) `O4–O5`；MR Ch.5 §5.1–5.4；Yoshikawa (1985) manipulability 论文 [7]。
- **动手构建**：实现 `jacobian`（与有限差分误差 `< 1e-6`，并与 `Pinocchio` 或 `roboticstoolbox` 交叉验证）、`manipulability`、速度椭圆/力椭圆与误差椭圆同屏可视化脚本。
- **随堂做题**：完成 [`module1/exam.md`](module1/exam.md) **Q6** + 附加手推题：设两个关节编码器为 `14-bit`（$\Delta q = 2\pi / 2^{14}$），求 $q = (0, \pi/2)$ 与近奇异位形 $q = (0, 0.05)$ 处末端最大位置量化误差之比。
- **Predict-Then-Poke 实验**：在 MuJoCo 里把 2R 臂摆成近伸直 $q = (0, 0.02\text{ rad})$，按住 `Ctrl + 右键` 在径向（$+x$）和切向（$+y$）分别拖拽末端施力，观察关节反力矩 $\tau = J^T F$ 的极端不对称性（径向几乎不耗电机力矩，切向微小外力即把肩关节力矩顶爆）。

#### `MS03`：3R 冗余臂、DLS 阻尼伪逆防爆速与 Nullspace 零空间摆肘（~5h）
- **核心直觉**：理解精确伪逆增益 $1/\sigma_i$ 在奇异点发散的根源，掌握阻尼最小二乘（DLS）增益 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2}$ 的正则化物理意义，以及零空间投影算子 $P = I - J^\# J$ 如何让次级目标（远离关节限位 $\dot q_0 = -k\nabla H(q)$）在不扰动末端轨迹的前提下重塑肘部姿态。
- **定向材料**：[`module1/README.md`](module1/README.md) `O6–O8`；MR Ch.6 §6.2；Stanford CS223A Khatib 冗余讲次。
- **动手构建**：实现 `Planar3R.dls_ik_step` 与 `nullspace_projector`；在 MuJoCo 中钉死 3R 末端在固定坐标 $(x^*, y^*)$，正弦驱动 $\dot q_0$，亲眼看到“指尖纹丝不动、中间两个肘关节像跳舞一样自由摆动”。
- **随堂做题**：完成 [`module1/exam.md`](module1/exam.md) **Q7、Q8、Q9、Q10、Q12**（至此 `module1/exam.md` 全卷收官）。
- **Predict-Then-Poke 实验**：指挥 3R 末端匀速直线飞越工作空间外边界（故意给不可达目标），对比 $\lambda = 0$（Moore-Penrose 关节角速度瞬间炸飞 `NaN`）与 $\lambda = 0.05$（手臂平顺伸直停在边界上，关节速度有界收敛）。

---

### 第二幕：24V 真机单关节 → 竖直 2R 力控炼金术（桌面硬件实战）

#### `MS04`：减速比 $N^* = \sqrt{A/B}$ 定量选型、热包络计算与 `DM-J4310` 10 步安全首电（~5h）
- **核心直觉**：从单关节动力学推出电机转子侧折算力矩 $\tau_m(N) = \frac{I_{\text{out}}\ddot q + \tau_g}{\eta N} + I_m N \ddot q$，彻底看懂为什么 **QDD（$N \approx 6\text{–}10$，反射惯量 $N^2 I_m$ 极小、天然可背驱、碰撞安全）** 取代了传统高减速比谐波（$N=100$，反射惯量放大一万倍、撞击硬如岩石）成为现代具身机器人的主流。
- **定向材料**：MR Ch.8 §8.1 & §8.9（齿轮传动与反射惯量）；达妙 `DM-J4310-2EC` 官方手册（CAN 帧格式、MIT 模式浮点线性映射位宽与温升曲线）。
- **动手构建**：
  1. 写出 `motor_sizing.py`，画出 `DM-J4310` 的转矩-转速包络线（额定连续区 vs 短时峰值区）与反射惯量比曲线；
  2. 按下方 **第 3 节 10 步安全上电规程** 给桌面第 1 颗 `DM-J4310` 上电；在 Mac mini 上用百行 Python/C++ 跑通 `/dev/cu.usbmodem*` `1 kHz` MIT 通信帧，发纯阻尼指令 `(kp=0, kd=1.0, tau_ff=0)` 并实时把 `(t, q, dq, tau_est, temp_mos, temp_rotor)` 画进 `Rerun` / `PlotJuggler`。
- **随堂手算好题（3 题，自建 `module2_actuation/problems.md`）**：
  1. 推导无约束最优减速比 $N^* = \sqrt{A/B}$，并代入 `DM-J4310` 参数算反射转子惯量 $N^2 I_m$ 占 `200 mm` 连杆惯量的百分比；
  2. **MIT 帧量化精度题**：达妙 MIT 协议将 $q \in [-12.5, 12.5]\text{ rad}$ 映射为 `16-bit` 无符号整数、$k_p \in [0, 500]$ 映射为 `12-bit`、$\tau_{\text{ff}} \in [-18, 18]\text{ N·m}$ 映射为 `12-bit`，手算位置最小分辨角（弧秒）、前馈力矩最小量化步长，以及它对微小重力补偿死区的影响；
  3. **再生制动能量题**：总惯量 $J_{\text{tot}}$ 的摆杆从 $\dot q = 12\text{ rad/s}$ 在 $50\text{ ms}$ 内急停，若无泄放电阻、仅靠驱动板 $470\,\mu\text{F}$ 母线电容吸收，忽略铜损估算母线电压从 $24\text{ V}$ 飙升到多少伏？（直观看懂为什么不加泄放模块必炸 MOS 管！）
- **Predict-Then-Poke 实验**：在 `kp=0` 下分别设 `kd = 0.2, 1.5, 4.5 N·m·s/rad` 用手拨动摆杆，亲手体验“空气感 → 蜂蜜粘滞感 → 液压阻尼器感”；再故意断掉急停开关，实测 Category 0 自由滑行角度。

#### `MS05`：真机单摆系统辨识（System-ID）、纯力矩重力悬停与轨迹抗饱和（~6h）
- **核心直觉**：仿真里的光滑方程到了真机上会被 **库仑静摩擦 $\tau_c \operatorname{sgn}(\dot q)$、低速 Stribeck 爬行、电流饱和与相位延迟** 狠狠教训。
- **动手构建**：
  1. 在单摆上挂 `200g` 砝码，采一组多速度正反转与自由摆动数据，用最小二乘辨识出真实 $(I, b, \tau_c, mgl_{\text{com}})$ 并回填进你的 `SingleJointPlant` 与 `MuJoCo` MJCF（调准 `damping` 与 `frictionloss`），使真机与 MuJoCo 轨迹重合度 `< 5%`；
  2. 实现梯形与 S-curve 轨迹生成器；关掉位置反馈（或极小 `kp`），写出**纯前馈重力+摩擦补偿器**，实现“手指把摆杆拨到任意角度，松手即像失重一样稳稳悬停”；
  3. *(Feynman 趣味加餐)*：发挥你的控制强项，用 `50 lines` LQR / MPC 让这根受限力矩单摆从自然下垂状态自动来回借力甩起，稳稳倒立锁在顶点 $q = \pi$！
- **随堂手算好题（2 题）**：
  1. 梯形 vs 三角形速度剖面临界距离 $D_{\text{crit}} = v_{\max}^2 / a_{\max}$ 推导与归一化峰值功率对比；
  2. 线性回归辨识矩阵构造：如何把非线性的 $I\ddot q + b\dot q + \tau_c\operatorname{sgn}(\dot q) + mgr\cos q = \tau$ 写成关于未知参数向量 $\theta = [I, b, \tau_c, mgr]^T$ 的严格线性观测方程 $Y(q, \dot q, \ddot q)\theta = \tau$（为高维机械臂动力学参数线性化埋伏笔）。
- **Predict-Then-Poke 实验**：同一个 $120^\circ$ 大跨度阶跃目标，对比直接发 `Step Command`（电流瞬间顶满限流上限、反冲超调、台架剧震）与 `S-Curve 轨迹 + 动力学前馈`（峰值电流下降一半以上、丝滑落位）。

#### `MS06`：拼装竖直 `2R` 力控真机 + 关节阻抗刚度稳定边界实测（~5h）
- **核心直觉**：把第 2 颗 `DM-J4310` 锁在第 1 根连杆末端（注意整理拖链线束与机械硬限位柱！），理解离散采样周期 $\Delta t$ 与速度滤波延迟如何限制最大可实现虚拟刚度 $K_{\max}$（Passivity 无源性判据：采样越慢或延迟越大，刚度调高必引发高频自激震颤）。
- **动手构建**：双电机菊花链 `CAN ID = 0x01, 0x02` `1 kHz` 同步读写；推导并上线竖直 `2R` 重力补偿向量 $\tau_g(q_1, q_2)$（先开重力补偿零刚度拖动整条双连杆臂，验证全工作空间任意位形松手即停！），再叠加关节阻抗 $\tau = K(q_d - q) + D(\dot q_d - \dot q) + \tau_g(q)$。
- **随堂手算好题（2 题）**：
  1. 用拉格朗日势能 $V(q)$ 完整手推含连杆质心 $(r_1, r_2)$ 与末端负载 $m_p$ 的竖直 `2R` 重力矩 $\tau_{g1}(q), \tau_{g2}(q)$（对照归档题 A4）；
  2. 离散弹簧稳定性分析：证明含一拍延迟 $\Delta t$ 的纯虚拟弹簧 $\tau_k = -K q_{k-1}$ 在无物理阻尼时必发散，求镇压它所需的最小物理/虚拟阻尼约束。
- **Predict-Then-Poke 实验**：在控制环里人为注入 `1ms → 5ms → 15ms` 环形缓冲延迟，用手轻敲 `2R` 末端，亲耳听见刚度越界瞬间的嗡鸣自激（记住这个声音，以后调任何 7 轴真机一听就知道是延迟超了还是 `Kd` 噪了）。

#### `MS07`：竖直 `2R` 真机操作空间控制（OSC）：在空气中造一面虚拟弹性墙（~5h）
- **核心直觉**：把 `MS02` 的 $\tau = J(q)^T F$ 与 `MS06` 的 $\tau_g(q)$ 合体：
  $$
  \tau_{\text{cmd}} = J(q)^T \Big( K_x (x_d - x(q)) + D_x (\dot x_d - J(q)\dot q) \Big) + \tau_g(q)
  $$
  **零关节逆运动学求解**，直接在笛卡尔空间指定各向异性刚度矩阵 $K_x = \operatorname{diag}(K_{\text{tangent}}, K_{\text{normal}})$！这正是现代 Diffusion Policy / VLA 底层最核心的柔顺执行器接口。
- **动手构建**：在 `2R` 真机与 MuJoCo 双端同步跑通二维 OSC：设定 $K_x = \operatorname{diag}(15, 600)\text{ N/m}$，在空气中造一条水平虚拟滑槽——用手抓着末端左右推顺滑无阻，上下推硬如桌面；再让末端贴着一块真实海绵/电子秤横向擦过，保持恒定 `3 N` 下压力。
- **随堂手算好题（2 题）**：
  1. 证明任务空间刚度矩阵 $K_x$ 经雅可比映射回关节空间的等效刚度（忽略 $\partial J^T/\partial q$ 几何刚度项时为 $J^T K_x J$，含外力载荷时补充几何刚度项 $\frac{\partial (J^T F)}{\partial q}$ 的物理意义）；
  2. 分析当 `2R` 接近伸直奇异位形 $q_2 \to 0$ 时，为什么运动学 OSC $\tau = J^T F$ 相比速度逆解 $\dot q = J^{-1} v$ **天然不会数值爆炸**，但切向恢复力会消失？
- **Predict-Then-Poke 实验**：把 `2R` 真机目标点设在几乎完全伸直的边界处，亲手从正面往回顶它（骨架构型硬顶）vs 从侧面轻拨它，让 `MS02` 纸面上的力椭圆在指尖彻底封神。

---

### 第三幕：跃迁三维 `SE(3)` 空间机械臂与具身策略闭环

#### `MS08`：跨过 2D→3D 最大鸿沟：`SO(3)` 姿态误差、Space vs Body Jacobian 与 `Pinocchio` 对账（~5h）
- **核心直觉**：二维角度可以相减 $e_\theta = \theta_d - \theta$，**但三维欧拉角相减是万恶之源（万向节锁与非交换性）**！三维姿态控制必须用旋转矩阵相对误差在李代数 $\mathfrak{so}(3)$ 上的对数映射 $e_R = \operatorname{vee}(\log(R^T R_d))$（或四元数双覆盖符号对齐 $q_d \cdot q < 0 \Rightarrow -q_d$），并彻底理清 Space Jacobian $J_s(q)$ 与 Body Jacobian $J_b(q)$ 差一个伴随变换 $\operatorname{Ad}_{T_{sb}}$ 的坐标架铁律。
- **定向材料**：本地 `books/Modern Robotics.pdf` Ch.3 §3.2–3.3（$\mathfrak{so}(3)/\mathfrak{se}(3)$ 指数与对数映射、Adjoint）、Ch.4 §4.1（6 轴 POE）、Ch.5 §5.1（$J_s$ vs $J_b$）。
- **动手构建**：手写 `so3.py / se3.py`（`exp_so3` Rodrigues 公式、`log_so3`、`adjoint`、`poe_fk`、`space_jacobian`、`body_jacobian`），直接加载开源 7 轴 [`OpenArm`][22] 的官方 URDF，与 [`Pinocchio`][14] 随机采样 1,000 组关节角的 FK 和 Jacobian 做黄金对账（误差 `< 1e-7`）。
- **随堂手算好题（3 题）**：
  1. 证明反对称矩阵性质与 Rodrigues 旋转公式 $e^{[\hat\omega]\theta} = I + \sin\theta[\hat\omega] + (1-\cos\theta)[\hat\omega]^2$，并讨论 $\theta \to 0$ 与 $\theta \to \pi$ 时的数值稳定写法；
  2. **四元数双覆盖陷阱题**：为什么单位四元数 $q$ 与 $-q$ 表示同一个三维旋转？若反馈律直接写 $e_q = \text{vec}(q_d \otimes q^{-1})$ 而不检查标量部符号，机械臂手腕会发生什么灾难动作（原地狂甩 $360^\circ$）？
  3. 给定 $T_{sb}$ 与物体坐标系下的 6D 力旋量 $\mathcal{F}_b$，推导 $\tau = J_b^T \mathcal{F}_b$ 与 $\tau = J_s^T \mathcal{F}_s$ 的等价关系。
- **Predict-Then-Poke 实验**：故意在姿态控制器里关掉四元数符号翻转检查，给一个仅差 $2^\circ$ 但符号相反的目标四元数，在仿真里亲眼看手腕疯狂转一整圈“自残”，再打开修复一行代码治好它。

#### `MS09`：`MuJoCo` 7 轴 `OpenArm` 三维 6D 任务空间阻抗控制 + 零空间避障（~5h）
- **核心直觉**：把你在 `MS03`（零空间投影）+ `MS07`（笛卡尔阻抗）+ `MS08`（`SE(3)` 姿态误差）攒下的三块积木拼成**现代通用 7 轴人形机械臂的终极底层控制器**：
  $$
  \tau = J_b(q)^T \mathcal{F}_{\text{task}} + g(q) + \left(I - J_b^T J_b^{\#T}\right)\tau_{\text{null}}
  $$
  其中动力学重力/科氏补偿直接调 `Pinocchio` RNEA（`pin.rnea`）或 `MuJoCo` `qfrc_bias`。
- **定向材料**：MR Ch.8 §8.1–8.3（拉格朗日质量矩阵 $M(q)$ 与任务空间惯量矩阵 $\Lambda(q) = (J M^{-1} J^T)^{-1}$ 概念，Khatib 1987 OSC 经典论文）。
- **动手构建**：在 Mac mini `MuJoCo` 中加载 7 轴 `OpenArm` 模型，实现完整 6D 位姿跟踪（画三维空间圆弧同时保持夹爪垂直朝下指向圆心），叠加零空间肘部高度调节；用鼠标外力猛拽大臂和手腕，验证全臂柔顺退让且末端姿态快速回弹。
- **随堂手算好题（2 题）**：
  1. 推导任务空间有效质量矩阵 $\Lambda(q) = (J(q) M(q)^{-1} J(q)^T)^{-1}$，解释为什么做高速动态接触任务时用动力学一致伪逆 $\bar J = M^{-1} J^T \Lambda$ 优于几何伪逆 $J^\dagger$；
  2. 计算 7 轴臂抓取一个偏心重物（如装满水的水壶，质心偏移手腕 `15 cm`）产生的三维静力旋量 $\mathcal{F}_{\text{load}} = [m\vec g;\ \vec r \times m\vec g]$ 及各关节附加力矩。

#### `MS10`：打通 `LeRobot Episode` 闭环：桌面 `2R` 真机拖动示教 → `Mac Studio` 训策略 → 真机回灌（~6h）
- **核心直觉**：把古典控制底座正式交给具身学习大脑——你的真机/仿真底层跑着 `MS07/MS09` 的 `1 kHz` 柔顺阻抗环，而上层神经网络只需以 `20–50 Hz` 吐出未来 1 秒的目标位姿/关节动作块（Action Chunking），抖动由底层阻抗天然吸收！
- **动手构建**：
  1. 统一定义对齐 [`LeRobotDataset`][13]（Parquet + MP4）的 `episode.py` 采集器；
  2. 在桌面架一颗普通 USB 摄像头对着你的 `2R` 真机与桌面目标块（如推一个贴了颜色的积木到靶心）：开纯重力补偿模式用手握着 `2R` 末端拖动采集 **40 条真机示教轨迹**（耗时不到 15 分钟！）；
  3. 把数据集同步到内网 **`clarkmac-studio`（M5 Ultra 256GB）**，用 `LeRobot` 训一个轻量 **ACT 或 Diffusion Policy**（几十分钟收敛），把权重拉回 `clarkmac-mini`，看着你的 `2R` 真机自己看摄像头、输出动作块交给你的阻抗控制器自主把积木推进靶心！

---

## 3. 桌面真机首次上电 10 步铁律（`MS04` 必过门槛，严禁跳步）

> 哪怕只是一颗 24V 桌面电机，失控甩动 20cm 金属杆也足以打伤手指或砸碎屏幕。上电前逐行打钩：

| 步骤 | 前置条件 | 执行动作 | 硬性安全限制 | 通过判据 (Pass Criterion) | 异常处置 |
| :---: | :--- | :--- | :--- | :--- | :--- |
| **1** | 电机完全不接线 | 开数控稳压电源，万用表复核输出端 | 设 `24.0 V`，OCP 限流锁死 **`0.50 A`** | 电压误差 `< 0.1 V`，正负极性与 XT30 线序 100% 正确 | 立即断电改线 |
| **2** | 断电，并联 `24V` 制动泄放模块与串联急停 | 上电，不插电机，拍下蘑菇头急停再旋开 | Category 0 硬切母线正极 | 拍下急停负载侧电压瞬降 `0 V`，旋开恢复 `24 V` | 重查急停常闭触点 |
| **3** | **拆掉输出轴连杆（纯光轴！）**，台虎钳/G字夹锁死电机座 | 插上电源与隔离 USB-CANFD，**不发使能帧** | OCP = `0.50 A` | 静态待机电流 `< 0.08 A`，`/dev/cu.usbmodem*` 正常读回心跳与温度（`< 35°C`） | 查 `120 Ω` 终端电阻与波特率 |
| **4** | 光轴状态，手远离轴端 | 验证编码器正方向：不使能，手拧光轴顺/逆时针转 `90°` | 仅只读采样 | 角度读数增减方向与你代码及 MuJoCo 右手螺旋正方向 **100% 一致**，转一圈差值 `≈ 6.283 rad` | 严禁带符号反接进闭环！先修正极性映射 |
| **5** | 光轴状态 | 发送使能帧，指令设纯阻尼 `(kp=0, kd=0.5, tau=0)` | 软件力矩钳位 `|tau| ≤ 0.5 N·m` | 电机安静无啸叫，手拧光轴有均匀粘滞阻力，不自动疯转 | 拍急停，查 MIT 浮点打包偏移量 |
| **6** | 光轴状态 | 小幅纯位置平滑微动：`q_ref = q_now + 0.2 rad`（梯形曲线 1s） | `kp=5.0, kd=0.5`, OCP=`1.0 A` | 平滑转过 `~11.5°` 停稳，稳态误差 `< 0.02 rad`，无震荡 | 降 `kp` 或查速度极性是否与位置反号 |
| **7** | 断电，装上 `200 mm` 单摆杆，**左右装好物理橡胶硬限位柱** | 手动慢拨摆杆确认物理限位先于线束缠绕前挡死 | 机械行程限制在 `±150°` 内 | 任何角度绝不拉扯电源线与 CAN 线 | 重新捆扎应力释放环 |
| **8** | 带杆状态，手随时按在急停上 | 上电跑纯重力补偿 `(kp=0, kd=0.3, tau=mgl cos q)`，OCP=`2.0 A` | 软件速度看门狗：`|\dot q| > 8 rad/s` 自动发失能帧 | 任意角度松手微缓下落或悬停，**绝不向上加速飞车**（若符号写反会向上加速，触发看门狗或拍急停！） | 反转重力项符号 |
| **9** | 带杆状态，跑运动中急停实战演练 | 让摆杆以 `2 rad/s` 摆动时突然拍下物理急停 | 母线电压监控 `< 28 V` | 泄放模块吸收反电动势，电源不报 OVP，摆杆自然重力回落撞橡胶限位无损 | 检查泄放模块接线 |
| **10** | 挂载 `200g` 砝码连续正弦往复 15 分钟 | 监测 MOS 与线圈温升、通信丢包率 | 外壳/线圈温度红线 **`≤ 60°C`** | `1 kHz` 帧率丢包 `< 0.05%`，温升趋于热平衡 | 加装铝散热底座或下调连续电流 |

---

## 4. 原生 macOS 代码仓结构约定（`uv` 单仓渐进生长）

代码建议建在独立子目录 `code/`（或平级 `robotics_lab/`），从 `MS01` 到 `MS10` 渐进长出，不提前建空壳：

```text
robotics_lab/
  pyproject.toml                  # uv 管理：numpy, scipy, mujoco, pin, rerun-sdk, pyserial, pyarrow, pytest
  src/robotics_lab/
    kinematics/
      planar.py                   # MS01-MS03: Planar2R, Planar3R, DLS, Nullspace, Ellipsoids
      spatial.py                  # MS08: SO(3)/SE(3) exp/log, Adjoint, POE, Js vs Jb
    actuation/
      sizing.py                   # MS04: N* gear sweep, thermal/back-EMF calc, MIT bit-packer
      dm_can.py                   # MS04-MS07: macOS /dev/cu.usbmodem* 1kHz Damiao MIT driver + watchdog
    control/
      trajectory.py               # MS05: Trapezoid & S-curve profiles
      sysid.py                    # MS05: Least-squares (I, b, tau_c, mgl) identification
      impedance.py                # MS06-MS09: Joint impedance, 2D OSC, 6D SE(3) OSC + nullspace
    sim/
      models/                     # arm2r.xml, arm3r.xml, openarm_7dof/
      runner.py                   # MuJoCo interactive viewer & perturbation harness
    dataset/
      episode.py                  # MS10: LeRobot-compatible Parquet/MP4 episode recorder & loader
  tests/                          # Golden tests against Pinocchio & MuJoCo (< 1e-6)
```

---

## 5. Final Project 开源收官项目规划：低成本零 CNC 真力控机械臂与爆款视频

完成 `MS01–MS10` 后，以**「填补全球开源社区 `¥800 刚性玩具舵机臂 SO-101` 与 `¥7,000+ 定制 CNC 七轴 OpenArm` 之间的真空带」**为目标，开源一套人人可在家复现的低成本真力控（QDD MIT 阻抗）机械臂，并配套一期解决真实痛点的爆款视频与本套费曼教程。

### 5.1 开源可复现的三条硬件设计铁律
1. **绝对零 CNC 非标机加工**：全部关节连接座采用家用 3D 打印（`PETG / PLA-CF`，内置导风散热槽），连杆直接采购淘宝标准定长 **Ø20mm 碳纤维圆管**，任何拥有桌面 3D 打印机的玩家一晚即可打出全套结构件。
2. **QDD 与串行舵机的物理分工（基于反射惯量 $N^2 I_m$ 与球腕解耦）**：
   - **QDD（$N \approx 6\text{–}10$）vs 舵机（$N \approx 200\text{–}350$）**：QDD 反射惯量小三个数量级、内置 `10–20 kHz` 三相电流采样 FOC 与 `1 kHz` CAN/CAN-FD MIT 力控接口，具备双向机械透明性与无传感器外力估计能力；舵机无真实转矩环且不可背驱，但胜在极轻（`~55 g`）、便宜（`~¥115`）且断电摩擦自锁。
   - **自由度与构型选项（直接由桌面 2 颗 `DM-J4310` 升舱）**：
     - **极简 4-DoF 圆柱构型（~¥1,900）**：`底座旋转 J1 + 大臂 J2 + 小臂 J3 + 腕俯仰 J4`（可选 `+1` 舵机夹爪）。结构最简，但锁死了 `Roll = 0` 且偏航角绑定底座径向 $\theta = \operatorname{atan2}(y,x)$（仅限径向直进直出）。
     - **球腕解耦真 6-DoF 构型（消除径向死角的完全体 $SE(3)$）**：利用工业臂经典的**位置/姿态球腕解耦**——前 3 轴（腰、肩、肘）用 **3 颗主力 QDD** 承担 90% 重力负载与三维接触力阻抗 $\tau = J_v^T F$；后 3 轴短力臂球腕（`J4, J5, J6`）可选 **混动方案（3 颗高精金属齿总线舵机，整机 ~¥2,100）** 或 **纯血全 QDD 方案（3 颗轻量 `RS00`/微型 QDD，整机 ~¥3,400，支持完整 6D 旋量柔顺阻抗）**。
3. **传感器极简主义（用力控算法替代昂贵传感器）**：
   - **外置独立传感器仅 1～2 个（< ¥200）**：1 颗 `1080p` 全局快门广角 RGB 摄像头（如 `OV9782`；依靠末端阻抗触底柔顺顺应省去 ¥1,500 深度相机）+ 猫砂场景选配 1 颗 ¥15 `24GHz` 毫米波活体微动雷达（防猫在场误启动硬件锁）。
   - **零成本复用电机内置传感器**：充分挖掘每颗 QDD 内置的双 14-bit 磁编码器（免外部归零限位开关）、相电流采样 $i_q$（经 $\hat F_{\text{ext}} = (J^T)^\# (\tau_{\text{meas}} - \tau_g - \tau_{\text{fric}})$ 充当三维接触力传感器与 `±5g` 电子秤）及双 NTC 温感。

### 5.2 首发爆款视频切入点候选（二选一，共用同一套开源臂底座）
- **候选 A（极客圈高复现自繁殖闭环）：`PrintPal` —— 3D 打印机无人值守力控换盘 & 远程救炒面手**  
  直击数百万拓竹/Prusa 玩家半夜等换盘与上班怕炒面痛点（观众 100% 自备 3D 打印机，看完当晚即可打印复现）；核心展示 **大力掀起磁吸 PEI 钢板 + 平面阻抗盲插靠齐热床后方双限位块（容忍 `±1 cm` 视觉误差）+ 本地 VLM 识别局部拉丝推送到 `PeKoi` 手机端 3 秒揪除废件**。
- **候选 B（大众破圈千万播放题材）：`OpenScoop` —— 零卡猫风险的敞口猫砂盆力控铲屎 + 尿闭称重预警官**  
  直击封闭滚筒自动猫砂盆“卡猫事故 + 软便糊壁”痛点，直接摆在 ¥30 普通敞口大砂盆旁工作；核心展示 **法向 `3N` 恒力贴盆底弧面滑铲 + `6Hz` 手腕正弦筛砂 + 重力矩残差无传感器实时称尿团克数（接入 `PeKoi` 推送公猫尿闭早期医疗预警）+ 碰嫩豆腐不碎的原生碰撞安全**。

---

## 6. 已验证权威参考资料索引

[1]: https://hades.mech.northwestern.edu/images/7/7f/MR.pdf "Lynch & Park, Modern Robotics (Preprint PDF)"
[2]: https://www.pearson.com/en-us/subject-catalog/p/introduction-to-robotics-mechanics-and-control/P200000003304/9780137848744 "Craig, Introduction to Robotics: Mechanics and Control"
[3]: https://link.springer.com/book/10.1007/978-1-4899-7560-7 "Featherstone, Rigid Body Dynamics Algorithms"
[4]: https://www.orientalmotor.com/technology/motor-sizing-calculations.html "Oriental Motor, Motor Sizing Calculations"
[5]: https://simplefoc.com/ "SimpleFOC Documentation"
[6]: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html "ROS 2 Jazzy Documentation"
[7]: https://tsuneo-yoshikawa.my.coocan.jp/PDF-of-Papers/1985-EP2.pdf "Yoshikawa (1985), Manipulability of Robotic Mechanisms"
[8]: https://link.springer.com/book/10.1007/978-1-84628-642-1 "Siciliano et al., Robotics: Modelling, Planning and Control"
[9]: https://hades.mech.northwestern.edu/index.php/Modern_Robotics "Northwestern Modern Robotics Official Course & Exercise Solutions"
[10]: https://see.stanford.edu/Course/CS223A "Stanford CS223A Introduction to Robotics (Oussama Khatib)"
[11]: https://github.com/NxRLab/ModernRobotics "ModernRobotics Official Code Library"
[12]: https://github.com/google-deepmind/mujoco "MuJoCo Physics Simulator"
[13]: https://github.com/huggingface/lerobot "Hugging Face LeRobot"
[14]: https://github.com/stack-of-tasks/pinocchio "Pinocchio Rigid Body Dynamics Library"
[15]: https://github.com/petercorke/robotics-toolbox-python "Robotics Toolbox for Python"
[16]: https://github.com/facontidavide/PlotJuggler "PlotJuggler Time Series Visualization"
[17]: https://www.cubemars.com/ "CubeMars Actuators"
[18]: https://www.myactuator.com/ "MyActuator RMD Series"
[19]: https://control.ros.org/ "ros2_control Documentation"
[20]: https://docs.astral.sh/uv/ "uv Python Package and Project Manager"
[21]: https://github.com/rerun-io/rerun "Rerun Multimodal Robotics Data Visualizer"
[22]: https://github.com/enactic/openarm "OpenArm 7-DoF Open-Source Humanoid Arm (Damiao QDD)"
[23]: https://github.com/enactic/openarm_can "OpenArm CAN/CAN-FD Damiao Communication Library"
[24]: https://github.com/Physical-Intelligence/openpi "Physical Intelligence openpi (pi0 / pi0.5 VLA)"
