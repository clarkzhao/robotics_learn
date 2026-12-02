# 机器人学与具身控制：费曼式「虚实双线」小 Milestone 实战计划（MS1–MS10）

> *"Study hard what interests you the most in the most undisciplined, irreverent and original manner possible."* — Richard Feynman

本文件是 `robotics_learn` 的主计划（单一事实来源），替代归档于 [`archive/month1_plan_v1_202607.md`](archive/month1_plan_v1_202607.md) 的旧版 100h 线性教纲。每个 Milestone 均在对应子目录 `MS1/`–`MS10/` 下配备完整的**四件套教学包**（`README.md` 最终达成效果与教学大纲、`notes.md` 参考知识点讲义、`exam.md` 100 分制闭卷考题、`sol.md` 手算与脚本双重验算参考答案）。

---

## 0. 为什么要重构？（保留科班硬核，砍掉形式主义与工具弯路）

你的底子是 **MPC/RL 接近 PhD + PID/凸优化专家 + EE 本科（十年未碰硬件）**。原版 100h 计划把重心放在机电 sizing、安全上电与阻抗控制上非常精准，但存在四个严重消耗心流的结构性阻力，本次一次性优化到位：

1. **砍掉「凑 100h 工时记账 + 熬过 80h 才见仿真、熬完 100h 才摸电机」的慢反馈链路**：拆解为 **10 个独立闭环的小 Milestone（`MS1`–`MS10`，每个约 4～6 小时）**。从 `MS1` 第一天起就在 `clarkmac-mini` 上原生打开 `MuJoCo` 交互视口，同时下单桌面双电机套件，学到哪一步就能亲手掰转子验证哪一步。
2. **砍掉「16GB Mac mini 跑 Ubuntu 虚拟机 + ROS 2 配置八股 + rosbag 转换」的 18h 绕路**：macOS 没有内核 `SocketCAN`，且虚拟机 USB 透传在高频力控下存在致命毫秒级抖动。全流程改为 **100% 原生 macOS 极简栈**（[`uv`][20] + [`MuJoCo`][12] + [`Pinocchio`][14] + 原生 `/dev/cu.usbmodem*` 串口转 CAN-FD `1 kHz` 直控 + [`Rerun`][21]/[`PlotJuggler`][16] + [`LeRobot`][13] Parquet）。
3. **补齐「二维 `SE(2)` 平面臂到三维 `SE(3)` 空间机械臂」的关键断崖**：保留 `单关节 → 竖直 2R/3R` 把物理触感与真机辨识打透，紧接着在 `MS8–MS9` 直接切入 **7 轴 [`OpenArm`][22] 的 `SO(3)` 姿态对数映射误差、Space/Body Jacobian 陷阱与三维 6D 阻抗控制**。
4. **把 2.5h 大考卷升级为「每个 Milestone 独立四件套三角反馈闭环」**：**做题绝不砍**（好题是检验符号、坐标架与量纲直觉最锋利的刀），每个 `MSk/` 子目录统一通过 **① Code + Golden 自动单测（`< 1e-6`）+ ② 配套 `exam.md` 100 分制精悍考卷与 `sol.md` 详解 + ③ Predict-Then-Poke 破坏性物理实验** 验收。

---

## 1. 一期桌面硬件采购包（¥2,600 级 · 未来 100% 原装直升 7 轴 `OpenArm` 或开源收官臂）

> **在启动 `MS1` 当天即可下单**（国内顺丰 2–4 天到货，刚好在 `MS4` 接上真机，零等待空窗）。
> **零沉没成本设计**：全球主流开源 7 轴力控臂 [`OpenArm`][22] 的小臂/手腕关节（J5/J6/J7）与力控二指夹爪原装选型正是 **达妙 `DM-J4310-2EC`（24V）**。你在桌面玩透单摆和竖直 `2R` 臂后，这两颗电机和全套电源/CAN 基建可 **一颗螺丝不浪费地拆入未来的 7 轴大臂或第 5 节开源低成本力控臂**。

| 类别 | 推荐具体型号与规格 | 数量 | 参考总价 | 选型理由与硬件老手防坑叮嘱 |
| :--- | :--- | :---: | :---: | :--- |
| **核心准直驱电机** | **达妙 `DM-J4310-2EC`**（24V，额定 `3.5 N·m` / 峰值 `12.5 N·m`，10:1 行星减速，**双编码器**） | 2 颗 | ~¥1,700 | 原生支持 MIT 阻抗模式 `(q, dq, kp, kd, tau_ff)`；输出端自带第二绝对值磁编（掉电不丢零点）；24V 桌面裸调极其安全 |
| **macOS 原生 CAN 桥** | **达妙官方隔离 `USB-CDC 转 CAN-FD` 模块**（或支持 SLCAN 虚拟串口协议的隔离模块，带 `ISO1042` 隔离芯片 + `120 Ω` 终端电阻开关） | 1 个 | ~¥160 | **关键坑点**：macOS 无 Linux `SocketCAN`，切勿买纯 `gs_usb` 固件模块！必须选枚举为 `/dev/cu.usbmodem*` 的 CDC 虚拟串口模块，macOS Python/C++ 免驱直跑 `1 kHz` |
| **数控限流稳压电源** | `30V / 10A` 数控可调直流稳压电源（带 **OCP 硬件过流切断按钮** 与四位功率/电流实时数显，如优利德/固纬入门款） | 1 台 | ~¥320 | 首次上电将 OCP 锁在 `0.5 A`，代码写反符号飞车瞬间电源硬件跳闸断电，比一次性玻璃保险丝精准百倍 |
| **反电动势泄放模块** | **`24V` 再生制动能量泄放模块（Brake Chopper + 水泥泄放电阻）** | 1 个 | ~¥45 | **必买保命件**：稳压电源只能吐电不能吸电！高速摆臂急停时电机发电回灌母线会瞬间飙超 `40V` 击穿驱动 MOS，必须并联在母线上 |
| **急停与主回路线束** | 工业蘑菇头自锁急停开关（常闭触点串联在 **24V 直流母线正极**）+ `XT30(2+2)` 达妙成品菊花链线束 + `16 AWG` 硅胶线 | 1 套 | ~¥95 | 对应 `IEC 60204-1 Category 0` 硬切断驱动供电，绝不依赖软件发停止帧 |
| **桌面台架与 2R 连杆** | `2040` 欧标铝型材立柱底座（加 2 个重型桌面 G 字夹锁死桌沿）+ 2 根 `200 mm` 铝合金/碳纤扁连杆 + 法兰盘 + `100g/200g` 砝码片 + 机械限位橡胶柱 | 1 套 | ~¥280 | 先装 1 颗电机+单杆做 `MS4–MS5` 单摆测试台；`MS6` 拧上第 2 颗电机秒变竖直平面 `2R` 力控真机臂 |

---

## 2. 全景路线图、`MS1`–`MS10` 教学包总索引与各里程碑详解

```mermaid
flowchart LR
  subgraph Act1["第一幕：平面几何与奇异性直觉 (Mac mini 原生 MuJoCo)"]
    MS1["MS1 (4h) · 2R 双法 FK/IK + MuJoCo 首帧同屏"]
    MS2["MS2 (4h) · Jacobian 谱分解 + 速度/力椭圆对偶"]
    MS3["MS3 (5h) · 3R 冗余 DLS 防爆速 + Nullspace 摆肘"]
    MS1 --> MS2 --> MS3
  end

  subgraph Act2["第二幕：24V 真机单关节 → 竖直 2R 力控炼金术"]
    MS4["MS4 (5h) · 减速比 N* 选型 + 真机10步安全首电"]
    MS5["MS5 (6h) · 真机摩擦/惯量辨识 + 重力悬停 & 甩摆"]
    MS6["MS6 (5h) · 拼装竖直 2R 真机 + 离散阻抗稳定边界"]
    MS7["MS7 (5h) · 2R 真机二维 OSC + 虚拟墙 & 电流力感知"]
    MS4 --> MS5 --> MS6 --> MS7
  end

  subgraph Act3["第三幕：跃迁三维 SE(3) 与具身策略闭环"]
    MS8["MS8 (5h) · SO(3) 对数姿态误差 + Space/Body 雅可比"]
    MS9["MS9 (5h) · MuJoCo 7轴 OpenArm 6D 阻抗 & Λ(q) 零空间"]
    MS10["MS10 (6h) · 2R 拖动示教采 Episode + Studio 训策略回灌"]
    MS8 --> MS9 --> MS10
  end

  MS3 --> MS4
  MS7 --> MS8
```

### `MS1`–`MS10` 子目录四件套快速导航表

> **学时口径说明**：下表每级 `4–6h`（十级合计 `50h`）为**核心理论研习 + 代码实现 + 物理实验时间**；每级配套的 100 分制闭卷考卷 `exam.md` 建议在完成构建后**独立预留 75–90 分钟**自测通关（亦可拆入各子目标随堂演练）。

| 里程碑 | 核心学时 | 主题定位 | 达成效果与教学大纲 | 参考知识点讲义 | 100分制考题（不含答案） | 验算参考答案与评分要点 |
| :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| **`MS1`** | `4h` | C-Space 流形、2R 双法 FK/IK 与 MuJoCo 首帧对账 | [MS1/README.md](MS1/README.md) | [MS1/notes.md](MS1/notes.md) · [faq.md](MS1/faq.md) | [MS1/exam.md](MS1/exam.md) | [MS1/sol.md](MS1/sol.md) |
| **`MS2`** | `4h` | Jacobian 谱分解、虚功静力学与速度/力椭圆对偶 | [MS2/README.md](MS2/README.md) | [MS2/notes.md](MS2/notes.md) | [MS2/exam.md](MS2/exam.md) | [MS2/sol.md](MS2/sol.md) |
| **`MS3`** | `5h` | 3R 冗余臂、DLS 阻尼伪逆防爆速与 Nullspace 投影 | [MS3/README.md](MS3/README.md) | [MS3/notes.md](MS3/notes.md) | [MS3/exam.md](MS3/exam.md) | [MS3/sol.md](MS3/sol.md) |
| **`MS4`** | `5h` | 执行器减速比 $N^*$ 选型、热/反电动势与 10 步安全首电 | [MS4/README.md](MS4/README.md) | [MS4/notes.md](MS4/notes.md) | [MS4/exam.md](MS4/exam.md) | [MS4/sol.md](MS4/sol.md) |
| **`MS5`** | `6h` | 真机单摆 System-ID、摩擦辨识、S-Curve 与无重力悬停 | [MS5/README.md](MS5/README.md) | [MS5/notes.md](MS5/notes.md) | [MS5/exam.md](MS5/exam.md) | [MS5/sol.md](MS5/sol.md) |
| **`MS6`** | `5h` | 拼装竖直 2R 力控真机、重力前馈与离散阻抗稳定边界 | [MS6/README.md](MS6/README.md) | [MS6/notes.md](MS6/notes.md) | [MS6/exam.md](MS6/exam.md) | [MS6/sol.md](MS6/sol.md) |
| **`MS7`** | `5h` | 竖直 2R 真机二维 OSC、虚拟弹簧滑槽与无传感器力感知 | [MS7/README.md](MS7/README.md) | [MS7/notes.md](MS7/notes.md) | [MS7/exam.md](MS7/exam.md) | [MS7/sol.md](MS7/sol.md) |
| **`MS8`** | `5h` | 三维 `SO(3)/SE(3)` 对数误差、四元数双覆盖与 Space/Body 雅可比 | [MS8/README.md](MS8/README.md) | [MS8/notes.md](MS8/notes.md) | [MS8/exam.md](MS8/exam.md) | [MS8/sol.md](MS8/sol.md) |
| **`MS9`** | `5h` | 7 轴 `OpenArm` 操作空间惯量 $\Lambda(q)$、动力学零空间与 6D 阻抗 | [MS9/README.md](MS9/README.md) | [MS9/notes.md](MS9/notes.md) | [MS9/exam.md](MS9/exam.md) | [MS9/sol.md](MS9/sol.md) |
| **`MS10`** | `6h` | `LeRobot` 因果采集、2R 拖动示教、Action Chunking 回灌与开源收官 | [MS10/README.md](MS10/README.md) | [MS10/notes.md](MS10/notes.md) | [MS10/exam.md](MS10/exam.md) | [MS10/sol.md](MS10/sol.md) |

---

### 第一幕：平面几何与奇异性直觉（`MS1`–`MS3`）

#### `MS1`：C-Space 流形、2R 双法正运动学、闭式双分支 IK 与 MuJoCo 首帧同屏（~4h）
- **最终达成的效果**：在 `clarkmac-mini` 上用 `uv` 跑起原生 60 FPS `mujoco.viewer` 交互窗口；几何法 `fk(q)` 与旋量指数积 `fk_poe(q)` 1,000 组随机采样偏差 `< 1e-12`，半角消相消闭式双分支 `ik(p)` 在全可达集（含等长近原点微扰）回环误差 `< 1e-8 m` 且零 `NaN` 泄漏，与 MuJoCo 三维 `data.site("ee").xpos` 全分量对账误差 `< 1e-8 m`；同步完成第 1 节 24V 达妙桌面硬件下单。
- **核心直觉**：分清无界圆环面 $T^2 = S^1 \times S^1$ 与带硬限位闭区间的路径差异及笛卡尔工作空间圆环；用几何法与旋量指数积（POE）推出完全一致的竖直平面 2R 正运动学：
  $$
  p(q) = \begin{bmatrix} l_1\cos q_1 + l_2\cos(q_1+q_2) \\ l_1\sin q_1 + l_2\sin(q_1+q_2) \end{bmatrix}
  $$
  并用半角因式分解与 `atan2` 严格管理 `elbow-up / elbow-down` 两个分支、近原点精度与不可达域判据。
- **教学大纲与配套材料**：详见 [`MS1/README.md`](MS1/README.md)（`O1–O4` 阅读指南，精读本地 [`books/Modern Robotics.pdf`](books/Modern%20Robotics.pdf) Ch.2 §2.1–2.3、Ch.3 §3.1–3.3、Ch.4 §4.1 及 [`Craig`](books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf) Ch.4）、知识点讲义 [`MS1/notes.md`](MS1/notes.md)、费曼深挖 [`MS1/faq.md`](MS1/faq.md)。
- **动手构建**：用 `uv init` 建仓，实现 `Planar2R.fk / fk_poe / ik`，写一份显式声明 `<compiler angle="radian"/>` 的 `arm2r.xml`（MJCF），在 Mac mini 原生弹出 `python -m mujoco.viewer` 窗口，先以折角基准态 $q=(\pi/2, -\pi/2)$ 校准 `(0.15, 0.20, 0.0) m`，再验证随机位形与 `data.site("ee").xpos` 三维误差 `< 1e-8`。
- **配套考题与答案**：独立闭卷完成 [`MS1/exam.md`](MS1/exam.md)（8 题共 100 分），完成后对照 [`MS1/sol.md`](MS1/sol.md)。
- **Predict-Then-Poke 实验**：令 $l_1 = 0.20\text{ m}, l_2 = 0.15\text{ m}$，先手算预测工作空间内外半径及死区点 $(0.02, 0.01)$ 的最近剩余距离并在 Viewer 中折叠核验，再测试浮点边界/近原点相消与 MJCF 关节轴反号效应。

#### `MS2`：Jacobian 谱结构、奇异退化与「速度椭圆 ↔ 力椭圆」对偶（~4h）
- **最终达成的效果**：解析雅可比、中心有限差分与 MuJoCo `mj_jacSite` 三方对账误差 `< 1e-8`；一键画出任意位形下正交反转的**速度可操作度椭圆、末端出力椭圆与 14-bit 编码器量化误差椭圆**，并在 MuJoCo 中亲手体验近伸直态径向骨力硬抗 vs 切向力矩百倍放大的物理反差。
- **核心直觉**：由虚功原理 $\delta W = F^T \delta x = \tau^T \delta q$ 推出静力映射 $\tau = J(q)^T F$；用 SVD $J = U\Sigma V^T$ 把 **可操作度 $w(q) = \sqrt{\det(JJ^T)} = |l_1 l_2 \sin q_2|$、速度椭圆半轴 $\sigma_i$、关节力矩受限下的末端出力椭圆半轴 $1/\sigma_i$、以及编码器噪声协方差传播 $\Sigma_x = J\Sigma_q J^T$** 统一在同一张奇异值图谱里。
- **教学大纲与配套材料**：详见 [`MS2/README.md`](MS2/README.md)（`O1–O5` 大纲，精读 MR Ch.5 §5.1–5.4、Craig Ch.5 及 Yoshikawa 1985 原始论文 [7]）与核心讲义 [`MS2/notes.md`](MS2/notes.md)。
- **动手构建**：实现 `jacobian`、`static_torque`、`manipulability`、各向同性条件核验（$l_1/l_2=\sqrt{2},\ q_2=\pm 3\pi/4$）及三椭圆同屏可视化脚本。
- **配套考题与答案**：独立完成 [`MS2/exam.md`](MS2/exam.md)（8 题共 100 分，含黄金分割 SVD 手算、14-bit 编码器近奇异正逆灵敏度与空间雅可比陷阱），核对 [`MS2/sol.md`](MS2/sol.md)。
- **Predict-Then-Poke 实验**：在 MuJoCo 里把 2R 臂摆成近伸直 $q = (0, 0.02\text{ rad})$，按住 `Ctrl + 右键` 在径向（$+x$）和切向（$+y$）分别拖拽末端施力，观察关节反力矩 $\tau = J^T F$ 的极端不对称性。

#### `MS3`：3R 冗余臂、DLS 阻尼伪逆防爆速与 Nullspace 零空间摆肘（~5h）
- **最终达成的效果**：跑通基于 Push-Through 恒等式 $J^T(JJ^T+\lambda^2 I_m)^{-1}$ 的实时闭环阻尼最小二乘（DLS）逆运动学控制器与零空间限位规避器；在 `mujoco.viewer` 中实现**“末端指尖纹丝不动钉死在空间靶点，而中间肘关节自由大幅摆动避开限位”**，且目标越出工作空间外边界时关节角速度平滑有界零 `NaN`。
- **核心直觉**：理解精确伪逆增益 $1/\sigma_i$ 在奇异点发散的根源，掌握 DLS 谱滤波因子 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2}$（峰值 $\frac{1}{2\lambda}$）的正则化物理意义，以及零空间投影算子 $P = I - J^\# J$ 如何让次级目标（远离关节限位 $\dot q_0 = -k\nabla H(q)$）在不扰动末端主任务的前提下重塑肘姿。
- **教学大纲与配套材料**：详见 [`MS3/README.md`](MS3/README.md)（`O1–O5` 大纲，精读 MR Ch.6 §6.2–6.3、Stanford CS223A [10] 及 Nakamura 1986 / Chiaverini 1994 论文）与核心讲义 [`MS3/notes.md`](MS3/notes.md)。
- **动手构建**：实现 `Planar3R.dls_ik_step`、基于 $\sigma_{\min}$ 的自适应阻尼与 `nullspace_projector`；完成 MuJoCo 3R 钉尖摆肘与跨边界对比仿真。
- **配套考题与答案**：独立完成 [`MS3/exam.md`](MS3/exam.md)（8 题共 100 分，至此第一幕运动学收官），核对 [`MS3/sol.md`](MS3/sol.md)。
- **Predict-Then-Poke 实验**：指挥 3R 末端匀速直线飞越工作空间外边界，对比 $\lambda = 0$（Moore-Penrose 关节速度炸飞）与自适应 $\lambda(\sigma_{\min})$（手臂平顺伸直停在边界上，速度严格有界）。

---

### 第二幕：24V 真机单关节 → 竖直 2R 力控炼金术（`MS4`–`MS7` 桌面硬件实战）

#### `MS4`：减速比 $N^* = \sqrt{A/B}$ 定量选型、热包络计算与 `DM-J4310` 10 步安全首电（~5h）
- **最终达成的效果**：输出完整的机电选型与热/再生制动电压核算脚本；严格走完 10 步限流安全首电规程，在 `clarkmac-mini` 上通过 `/dev/cu.usbmodem*` 跑通**零丢包、周期抖动 `< 0.2 ms` 的 `1 kHz` 达妙 MIT 控制环**，将 `(q, dq, tau_meas, temp_mos, temp_rotor)` 实时推进 `Rerun`/`PlotJuggler`，亲手拨动输出轴体验从“空气感”到“液压阻尼感”的数字虚拟阻尼。
- **核心直觉**：从单关节动力学推出电机转子侧折算力矩 $\tau_m(N) = \frac{I_{\text{out}}\ddot q + \tau_g}{\eta N} + I_m N \ddot q$，彻底看懂为什么 **QDD（$N \approx 6\text{–}10$，反射惯量 $N^2 I_m$ 极小、天然可背驱、碰撞安全）** 取代了传统高减速比谐波（$N=100$，反射惯量放大一万倍、刚性碰撞冲击高出近 40 倍）成为现代具身机器人的主流。
- **教学大纲与配套材料**：详见 [`MS4/README.md`](MS4/README.md)（`O1–O5` 大纲，精读 MR Ch.8 §8.1 & §8.9、Seok et al. MIT Cheetah 本体驱动经典论文与达妙 `DM-J4310-2EC` 官方手册）及核心讲义 [`MS4/notes.md`](MS4/notes.md)。
- **动手构建**：编写 `sizing.py`（$N^*$ 寻优、$\tau_{\text{rms}}$ 铜损温升与母线电容反电动势飙升核算）与 `dm_can.py`（MIT 64-bit 协议打包解包 + 超时看门狗），完成真机首电。
- **配套考题与答案**：独立完成 [`MS4/exam.md`](MS4/exam.md)（8 题共 100 分，含 $N^*$ 推导、MIT 帧 Hex 手算与 4095 奇数分母半 LSB 零偏、无泄放急停飙升至 `63.4V` 炸管核算及编码器反接 `88.7 ms` 飞车分析），核对 [`MS4/sol.md`](MS4/sol.md)。
- **Predict-Then-Poke 实验**：在 `kp=0` 下分别设 `kd = 0.2, 1.5, 4.5 N·m·s/rad` 用手拨动摆杆体验粘滞力场；测试运动中拍下物理急停时 Brake Chopper 对 `24V` 母线过压的钳位保护。

#### `MS5`：真机单摆系统辨识（System-ID）、纯力矩重力悬停与轨迹抗饱和（~6h）
- **最终达成的效果**：用零相位滤波与线性最小二乘（OLS）精准辨识出你的桌面真机单摆四参数 $(I, b, \tau_c, mgr)$，回填 `MuJoCo` 实现 **Sim-to-Real 波形重合误差 `< 5%`**；跑通 7 段式 S-Curve 轨迹与抗积分饱和控制器；实现**零刚度（`kp=0`）纯前馈“太空失重悬停”**——手指将挂有 `200g` 砝码的摆杆拨到任意角度松手即停，并可用 50 行能量泵浦 + LQR 自动甩摆倒立锁死在顶点！
- **核心直觉**：仿真里的光滑方程到了真机上会被 **库仑静摩擦 $\tau_c \operatorname{sgn}(\dot q)$、低速 Stribeck 负阻尼爬行、因果滤波相位滞后引发的 OLS 参数污染、以及电流饱和积分 Windup** 狠狠教训。
- **教学大纲与配套材料**：详见 [`MS5/README.md`](MS5/README.md)（`O1–O5` 大纲，精读 MR Ch.9 轨迹规划、Åström 摩擦建模与控制抗饱和章节）及核心讲义 [`MS5/notes.md`](MS5/notes.md)。
- **动手构建**：实现 `sysid.py`（傅里叶激励 + `filtfilt` 零相位差分 + $Y\theta=\tau$ 回归）、`trajectory.py`（梯形与 S-Curve 生成器）、零刚度失重补偿器与自动起摆倒立控制器。
- **配套考题与答案**：独立完成 [`MS5/exam.md`](MS5/exam.md)（8 题共 100 分，含因果滤波把物理阻尼辨识成负数的严格证明、$D_{\text{crit}}$ 与 S-Curve 耗时恒等式、`tanh` 摩擦过补偿自持逃逸速度等），核对 [`MS5/sol.md`](MS5/sol.md)。
- **Predict-Then-Poke 实验**：同一个 $120^\circ$ 大跨度动作，对比直接发 `Step Command`（电流顶满饱和、剧烈超调震台）与 `S-Curve + 动力学前馈`（峰值电流减半、丝滑落位）。

#### `MS6`：拼装竖直 `2R` 力控真机 + 关节阻抗刚度稳定边界实测（~5h）
- **最终达成的效果**：第 2 颗 `DM-J4310` 上杆组成完整竖直平面 `2R` 力控真机臂，`1 kHz` 双轴 CAN-FD 菊花链同步收发稳如磐石；上线完整拉格朗日重力与摩擦前馈后，**整条双连杆真机可在整个二维工作空间内如羽毛般零刚度自由拖动、松手任意姿态悬停**；精准测绘出离散采样周期 $\Delta t$ 与通信延迟下的最大无源自激刚度边界 $K_{\max}$。
- **核心直觉**：掌握含对角电机反射惯量 `armature` 的 `2R` 惯量矩阵 $M(q)$（肩部惯量随肘角变化超 3 倍！）、科氏矩阵 $\dot M - 2C$ 斜对称无源性，以及 Colgate 离散接触无源判据与 Jury 数字 PD 稳定域——彻底听懂真机高频啸叫与低频发散背后的极点越界机理。
- **教学大纲与配套材料**：详见 [`MS6/README.md`](MS6/README.md)（`O1–O5` 大纲，精读 MR Ch.8 §8.1–8.2、Craig Ch.6 与 Colgate 离散阻抗无源性经典论文）及核心讲义 [`MS6/notes.md`](MS6/notes.md)。
- **动手构建**：完成双电机菊花链 `0x01/0x02` 联调、竖直 `2R` 重力前馈零刚度拖动模式、关节空间阻抗控制器与带负载在线单参数自适应重力修正。
- **配套考题与答案**：独立完成 [`MS6/exam.md`](MS6/exam.md)（8 题共 100 分，含含转子惯量 2R 拉格朗日推导、Jury 数字 PD 稳定天花板、时滞临界刚度与 14-bit 速度差分 `500 Hz` 电流纹波核算），核对 [`MS6/sol.md`](MS6/sol.md)。
- **Predict-Then-Poke 实验**：在控制环人为注入 `1ms → 5ms → 15ms` 环形缓冲延迟，用手轻敲 `2R` 末端，亲耳验证理论预测的临界自激刚度与振荡频率。

#### `MS7`：竖直 `2R` 真机操作空间控制（OSC）：在空气中造一面虚拟弹性墙（~5h）
- **最终达成的效果**：无需任何关节逆运动学求解，你的桌面 `2R` 真机直接在笛卡尔空间生成**法向硬如桌面（`600 N/m`）、切向顺滑如冰面（`15 N/m`）的任意倾角虚拟弹性滑槽**；同时跑通基于达妙 QDD 相电流残差与广义动量观测器的**零力传感器外力计**，让末端贴着高低起伏的海绵/斜面匀速划过并稳稳维持 `3.0 ± 0.4 N` 恒定下压力！
- **核心直觉**：把 `MS2` 的 $\tau = J(q)^T F$ 与 `MS6` 的 $\tau_g(q)$ 合体（同时切记将达妙底层硬件位置刚度 `kp_mit = 0` 置零以防双重刚度锁死！）：
  $$
  \tau_{\text{cmd}} = J(q)^T \Big( R_\phi K_{\text{task}} R_\phi^T (x_d - x(q)) - D_x J(q)\dot q \Big) + \tau_g(q)
  $$
  这正是现代 Diffusion Policy / VLA 底层最核心的柔顺执行器接口。
- **教学大纲与配套材料**：详见 [`MS7/README.md`](MS7/README.md)（`O1–O5` 大纲，精读 Hogan 1985 阻抗控制奠基作、MR Ch.11 混合力位/阻抗控制与 De Luca 广义动量碰撞观测器）及核心讲义 [`MS7/notes.md`](MS7/notes.md)。
- **动手构建**：在 `2R` 真机与 MuJoCo 双端同步跑通任意旋转角各向异性二维 OSC、无加速度广义动量外力观测器与恒力接触擦拭实验。
- **配套考题与答案**：独立完成 [`MS7/exam.md`](MS7/exam.md)（8 题共 100 分，含旋转任务刚度变换、外载几何刚度项 $\partial(J^T F)/\partial q$ 屈曲分析、海绵串联等效刚度虚拟穿透与无传感器称重死区边界），核对 [`MS7/sol.md`](MS7/sol.md)。
- **Predict-Then-Poke 实验**：把 `2R` 真机目标点设在几乎完全伸直的边界处，亲手从径向硬顶它 vs 从切向轻拨它，让 `MS2` 纸面上的奇异力椭圆在真实指尖彻底封神。

---

### 第三幕：跃迁三维 `SE(3)` 空间机械臂与具身策略闭环（`MS8`–`MS10`）

#### `MS8`：跨过 2D→3D 最大鸿沟：`SO(3)` 姿态误差、Space vs Body Jacobian 与 `Pinocchio` 对账（~5h）
- **最终达成的效果**：亲手写出全定义域数值稳定（含 $\theta \to 0$ 泰勒分支与 $\theta \to \pi$ 最大对角主元分支）的三维李群运动学核心库 `spatial.py`；直接加载开源 7 轴 [`OpenArm`][22] 官方模型，在 **1,000 组随机三维位形下与 [`Pinocchio`][14] 的正运动学、Space/Body/`LOCAL_WORLD_ALIGNED` 雅可比完成 `< 1e-8` 黄金对账**，彻底打通 MR $[\omega;\ v]$ 与 Pinocchio/MuJoCo $[v;\ \omega]$ 旋量转换罗塞塔石碑。
- **核心直觉**：二维角度可以相减，**但三维欧拉角相减是万恶之源（万向节锁与非交换性）**！三维姿态控制必须用旋转矩阵相对误差在 $\mathfrak{so}(3)$ 上的对数映射 $e_R = \operatorname{vee}(\log(R^T R_d))$（或四元数双覆盖符号对齐 $q_d^T q < 0 \Rightarrow -q_d$），并严格配对力旋量与雅可比参考系。
- **教学大纲与配套材料**：详见 [`MS8/README.md`](MS8/README.md)（`O1–O5` 大纲，精读 MR Ch.3 §3.2–3.3、Ch.4 §4.1–4.2、Ch.5 §5.1–5.2 及 Pinocchio 帧约定文档）与核心讲义 [`MS8/notes.md`](MS8/notes.md)。
- **动手构建**：实现 `exp_so3`、`log_so3`、`exp_se3`、`log_se3`、`adjoint`、`fkin_space/body`、`jacobian_space/body` 及 7 轴 `OpenArm` 随机对账测试套件。
- **配套考题与答案**：独立完成 [`MS8/exam.md`](MS8/exam.md)（8 题共 100 分，含欧拉角雅可比奇异证明、$\theta=\pi$ 对角退化提取、四元数双覆盖 `358°` 狂甩扭矩计算与 `WORLD` vs `LOCAL_WORLD_ALIGNED` 错配事故解算），核对 [`MS8/sol.md`](MS8/sol.md)。
- **Predict-Then-Poke 实验**：故意在姿态控制器里关掉四元数半球符号检查，给一个仅差 $2^\circ$ 但符号相反的 $-q_d$，在仿真里亲眼看手腕猛甩一整圈“自残”，再用一行符号翻转彻底根治。

#### `MS9`：`MuJoCo` 7 轴 `OpenArm` 三维 6D 任务空间阻抗控制 + 动力学一致零空间（~5h）
- **最终达成的效果**：在 `clarkmac-mini` 的 `MuJoCo` 中跑起**工业级 7 轴 `OpenArm` `1 kHz` 三维 6D 柔顺位姿控制器**——夹爪一面沿空间利萨如/圆弧轨迹精准保持指向靶心，一面通过动力学一致零空间投影 $N_\tau = I - J^T\bar J^T$ 大幅摆肘避障且指尖轨迹误差 `< 1 mm`；挂载 `1.5 kg` 偏心水壶零下垂，遭遇未知刚性桌面碰撞自动柔顺顺应。
- **核心直觉**：把 `MS3`（零空间）+ `MS7`（笛卡尔阻抗）+ `MS8`（`SE(3)` 姿态误差）升级为完整的 Khatib 操作空间动力学体系：
  $$
  \tau = J_a(q)^T \mathcal{F}_{\text{task}} + \hat c(q,\dot q) + \hat g(q) + \Big(I - J_a(q)^T \bar J_a(q)^T\Big)\tau_0, \qquad \bar J_a = M^{-1} J_a^T \Lambda
  $$
  彻底分清为什么力矩级零空间必须用惯量加权的 $\bar J_a^T$ 而绝不能照搬运动学伪逆 $J^\dagger$。
- **教学大纲与配套材料**：详见 [`MS9/README.md`](MS9/README.md)（`O1–O5` 大纲，精读 Khatib 1987 OSC 经典论文、MR Ch.8 §8.1–8.6 & Ch.11 及 MuJoCo `mj_fullM`/`qfrc_bias` 接口规范）与核心讲义 [`MS9/notes.md`](MS9/notes.md)。
- **动手构建**：实现 $\Lambda_\lambda(q)$ 阻尼操作空间惯量、$\bar J(q)$ 动力学一致零空间投影器与 6D `SE(3)` 位姿阻抗控制器，完成 7 轴 `OpenArm` 偏心负载与零空间解耦验证。
- **配套考题与答案**：独立完成 [`MS9/exam.md`](MS9/exam.md)（8 题共 100 分，含 $\bar J$ 最小动能 KKT 证明、运动学零空间加速度泄漏手算、误乘 $J_s^T$ 寄生力矩计算与 `MuJoCo` `qfrc_bias` 反号双倍重力砸台排错），核对 [`MS9/sol.md`](MS9/sol.md)。
- **Predict-Then-Poke 实验**：将零空间投影从动力学一致 $\bar J$ 故意退回几何伪逆 $J^\dagger$ 并激发肘部大幅正弦摆动，用 `Rerun` 对比指尖寄生抖动幅度暴增十倍以上的鲜明物理证据。

#### `MS10`：打通 `LeRobot Episode` 闭环：桌面 `2R` 真机拖动示教 → `Mac Studio` 训策略 → 真机回灌（~6h）
- **最终达成的效果**：双机协同彻底跑通真机视觉-动作具身闭环！在 `clarkmac-mini` 实现单调时钟严格因果对齐的 `LeRobotDataset`（Parquet + 短 GOP MP4）管线，开零刚度重力补偿 **15 分钟丝滑录完 40 条 `2R` 真机推积木示教**；`1.5 秒` 内网同步至 `clarkmac-studio`（M5 Ultra 256GB）训出轻量 **ACT / Diffusion Policy**，拉回 `clarkmac-mini` 以 `50 Hz` 指数时序集成驱动底层 `1 kHz` 阻抗环——**松开双手，亲眼看着你的 `2R` 真机自己看摄像头、顺滑绕开干扰、自主把积木推进靶心（成功率 `≥ 80%`）**，并完成开源 Final Project 构型与 BOM 冻结！
- **核心直觉**：看透单步 MSE 行为克隆“多模态条件期望撞柱”与“异步相机未来数据泄漏”两大死穴；掌握 Action Chunking 指数时序集成 $w_i = e^{-mi}$、接触富力任务的虚拟目标穿透编码 $\Delta z_d = -F_{\text{des}}/k_n$，以及 `50 Hz` 策略推理线程与 `1 kHz` CAN 力控守护线程的无锁解耦架构。
- **教学大纲与配套材料**：详见 [`MS10/README.md`](MS10/README.md)（`O1–O6` 大纲，精读 Zhao et al. RSS 2023 *ACT*、Chi et al. RSS 2023 *Diffusion Policy*、Physical Intelligence *$\pi_0$* [`openpi`][24] 与 [`LeRobot`][13] 数据规范）及核心讲义 [`MS10/notes.md`](MS10/notes.md)。
- **动手构建**：实现 `dataset/episode.py`（曝光中点回溯因果同步）、录制 40 条真机示教、在 `clarkmac-studio` 完成训练并编写 `control/policy_runner.py` 完成真机闭环验收。
- **配套考题与答案**：独立完成收官大考 [`MS10/exam.md`](MS10/exam.md)（8 题共 100 分，涵盖多模态均值坍缩证明、Temporal Ensembling 手算、虚拟穿透标签重构、UVC 27ms 滞后未来泄漏定量剖析、球腕 6-DoF vs 4-DoF 不可达证明与 `OpenScoop` `< 5g` 电流差分称重设计），核对 [`MS10/sol.md`](MS10/sol.md)。
- **Predict-Then-Poke 实验**：做三组震撼对照——① 绕障双峰示教下 MSE MLP 笔直撞柱 vs ACT/Diffusion 果断绕行；② 关掉 `Temporal Ensembling` 听分块交界处电机“咔哒”电流尖峰 + 动态拨偏积木实时重追；③ 故意注入 `+80ms` 未来关节角泄漏复现“离线 Loss 满分、真机一动不动”经典陷阱。

---

## 3. 桌面真机首次上电 10 步铁律（`MS4` 必过门槛，严禁跳步）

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

代码建议建在独立子目录 `code/`（或平级 `robotics_lab/`），从 `MS1` 到 `MS10` 渐进长出，不提前建空壳：

```text
robotics_lab/
  pyproject.toml                  # uv 管理：numpy, scipy, mujoco, pin, rerun-sdk, pyserial, pyarrow, pytest
  src/robotics_lab/
    kinematics/
      planar.py                   # MS1-MS3: Planar2R, Planar3R, DLS, Nullspace, Ellipsoids
      spatial.py                  # MS8: SO(3)/SE(3) exp/log, Adjoint, POE, Js vs Jb
    actuation/
      sizing.py                   # MS4: N* gear sweep, thermal/back-EMF calc, MIT bit-packer
      dm_can.py                   # MS4-MS7: macOS /dev/cu.usbmodem* 1kHz Damiao MIT driver + watchdog
    control/
      trajectory.py               # MS5: Trapezoid & S-curve profiles
      sysid.py                    # MS5: Least-squares (I, b, tau_c, mgl) identification
      impedance.py                # MS6-MS9: Joint impedance, 2D OSC, 6D SE(3) OSC + nullspace
      policy_runner.py            # MS10: 50Hz Temporal Ensembling <-> 1kHz CAN lock-free runner
    sim/
      models/                     # arm2r.xml, arm3r.xml, openarm_7dof/
      runner.py                   # MuJoCo interactive viewer & perturbation harness
    dataset/
      episode.py                  # MS10: LeRobot-compatible Parquet/MP4 causal episode recorder
  tests/                          # Golden tests against Pinocchio & MuJoCo (< 1e-6)
```

---

## 5. Final Project 开源收官项目规划：低成本零 CNC 真力控机械臂与爆款视频

完成 `MS1–MS10` 后，以**「填补全球开源社区 `¥800 刚性玩具舵机臂 SO-101` 与 `¥7,000+ 定制 CNC 七轴 OpenArm` 之间的真空带」**为目标，开源一套人人可在家复现的低成本真力控（QDD MIT 阻抗）机械臂，并配套一期解决真实痛点的爆款视频与本套费曼教程。

### 5.1 开源可复现的三条硬件设计铁律
1. **绝对零 CNC 非标机加工**：全部关节连接座采用家用 3D 打印（`PETG / PLA-CF`，内置导风散热槽），连杆直接采购淘宝标准定长 **Ø20mm 碳纤维圆管**，任何拥有桌面 3D 打印机的玩家一晚即可打出全套结构件。
2. **QDD 与串行舵机的物理分工（基于反射惯量 $N^2 I_m$ 与球腕解耦）**：
   - **QDD（$N \approx 6\text{–}10$）vs 舵机（$N \approx 200\text{–}350$）**：QDD 反射惯量小三个数量级、内置 `10–20 kHz` 三相电流采样 FOC 与 `1 kHz` CAN/CAN-FD MIT 力控接口，具备双向机械透明性与无传感器外力估计能力；舵机无真实转矩环且不可背驱，但胜在极轻（`~55 g`）、便宜（`~¥115`）且断电摩擦自锁。
   - **自由度与构型选项（直接由桌面 2 颗 `DM-J4310` 升舱）**：
     - **极简 4-DoF 圆柱构型（~¥1,900）**：`底座旋转 J1 + 大臂 J2 + 小臂 J3 + 腕俯仰 J4`（可选 `+1` 舵机夹爪）。结构最简，但锁死了 `Roll = 0` 且偏航角绑定底座径向 $\theta = \operatorname{atan2}(y,x)$（仅限径向直进直出，详见 [`MS10/exam.md`](MS10/exam.md) Q7 严格证明）。
     - **球腕解耦真 6-DoF 构型（消除径向死角的完全体 $SE(3)$）**：利用工业臂经典的**位置/姿态球腕解耦**——前 3 轴（腰、肩、肘）用 **3 颗主力 QDD** 承担 90% 重力负载与三维接触力阻抗 $\tau = J_v^T F$；后 3 轴短力臂球腕（`J4, J5, J6`）可选 **混动方案（3 颗高精金属齿总线舵机，整机 ~¥2,100）** 或 **纯血全 QDD 方案（3 颗轻量 `RS00`/微型 QDD，整机 ~¥3,400，支持完整 6D 旋量柔顺阻抗）**。
3. **传感器极简主义（用力控算法替代昂贵传感器）**：
   - **外置独立传感器仅 1～2 个（< ¥200）**：1 颗 `1080p` 全局快门广角 RGB 摄像头（如 `OV9782`；依靠末端阻抗触底柔顺顺应省去 ¥1,500 深度相机）+ 猫砂场景选配 1 颗 ¥15 `24GHz` 毫米波活体微动雷达（防猫在场误启动硬件锁）。
   - **零成本复用电机内置传感器**：充分挖掘每颗 QDD 内置的双 14-bit 磁编码器（免外部归零限位开关）、相电流采样 $i_q$（经 $\hat F_{\text{ext}} = (J^T)^\# (\tau_{\text{meas}} - \tau_g - \tau_{\text{fric}})$ 充当三维接触力传感器与 `< 5g` 差分电子秤，见 [`MS10/exam.md`](MS10/exam.md) Q8 核算）及双 NTC 温感。

### 5.2 首发爆款视频切入点候选（二选一，共用同一套开源臂底座）
- **候选 A（极客圈高复现自繁殖闭环）：`PrintPal` —— 3D 打印机无人值守力控换盘 & 远程救炒面手**  
  直击数百万拓竹/Prusa 玩家半夜等换盘与上班怕炒面痛点（观众 100% 自备 3D 打印机，看完当晚即可打印复现）；核心展示 **大力掀起磁吸 PEI 钢板 + 平面阻抗盲插靠齐热床后方双限位块（容忍 `±1 cm` 视觉误差）+ 本地 VLM 识别局部拉丝推送到 `PeKoi` 手机端 3 秒揪除废件**。
- **候选 B（大众破圈千万播放题材）：`OpenScoop` —— 零卡猫风险的敞口猫砂盆力控铲屎 + 尿闭称重预警官**  
  直击封闭滚筒自动猫砂盆“卡猫事故 + 软便糊壁”痛点，直接摆在 ¥30 普通敞口大砂盆旁工作；核心展示 **法向 `3N` 恒力贴盆底弧面滑铲 + `6Hz` 手腕正弦筛砂 + 重力矩残差无传感器实时称尿团克数（接入 `PeKoi` 推送公猫尿闭早期医疗预警）+ 碰嫩豆腐不碎的原生碰撞安全**。

---

## 6. 已验证权威参考资料索引

- **核心教材与公开课**：[Lynch & Park *Modern Robotics* 预印本][1] · [MR 官网视频与习题解][9] · [Craig *Introduction to Robotics*][2] · [Featherstone *Rigid Body Dynamics Algorithms*][3] · [Siciliano *Robotics*][8] · [Stanford CS223A (Khatib)][10] · [Yoshikawa (1985) 可操作度论文][7]
- **原生仿真、动力学与具身学习软件栈**：[`uv`][20] · [`MuJoCo`][12] · [`Pinocchio`][14] · [`NxRLab/ModernRobotics`][11] · [`robotics-toolbox-python`][15] · [`Rerun`][21] · [`PlotJuggler`][16] · [`Hugging Face LeRobot`][13] · [`Physical Intelligence openpi`][24] · [ROS 2 Jazzy][6] · [`ros2_control`][19]
- **开源准直驱执行器与真机参考**：[`OpenArm` 7-DoF 力控臂][22] · [`openarm_can` 达妙通信库][23] · [SimpleFOC][5] · [Oriental Motor 选型手册][4] · [CubeMars][17] · [MyActuator][18]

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
