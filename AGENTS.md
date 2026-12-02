# AGENTS.md — robotics_learn

个人机器人学与具身智能实战项目，**不是教条式生产代码库**。第一语言：中文；数学符号、代码标识符、协议字段与工具名保留英文。

---

## 1. 学习哲学（Feynman × 小 Milestone 虚实闭环）

> *"Study hard what interests you the most in the most undisciplined, irreverent and original manner possible."* — Richard Feynman

- **拒绝凑工时与慢反馈流水线**：全线拆解为 **10 个 4～6 小时独立闭环的小 Milestone（`MS1`–`MS10`，核心研习+构建合计 `50h`；每级 75–90 分钟闭卷考另计）**，每个里程碑都以一个可见、可玩、可定量证伪的**最终达成效果（Completion Outcome）**收口。
- **Day-1 虚实双线并进**：从 `MS1` 当天起就在 `clarkmac-mini` 上原生跑通 `MuJoCo` 交互仿真，并同步下单 **24V 达妙 `DM-J4310-2EC × 2` 准直驱力控实验台**（`MS4–MS5` 单关节测试台 → `MS6–MS7` 竖直 `2R` 力控真机 → `MS10` 真机拖动示教与策略回灌 → 后续 100% 零损耗拆入 7 轴 `OpenArm` 或开源 Final Project 力控臂）。
- **三角反馈闭环（保留硬核做题！）**：每个 `MSk/` 子目录统一通过三件事验收：
  1. **Code + Golden 交叉验证**：与 `Pinocchio` / `ModernRobotics` / `MuJoCo` 数值对账误差 `< 1e-6`（运动学 `< 1e-8`），`pytest` 全绿；
  2. **100 分制闭卷考卷（`MSk/exam.md` + `MSk/sol.md`）**：每卷 8 道精悍手推/计算/排错题（限时 75–90 分钟，`≥ 75 分` 达标），抓出符号、量纲、坐标架与硬件边界陷阱；
  3. **预测—破坏物理实验（Predict-Then-Poke）**：先在纸上定量预测奇异点、母线过压、采样延迟或相机时间泄漏的后果，再在 MuJoCo 或真机上亲手推一把验证。

---

## 2. 学习者画像与双机算力分工

- **学术与工程背景**：University of Edinburgh AI Master、EE 本科、8 年行业经验。
- **核心强项**：MPC / RL 接近 PhD 水平、PID 专家级、凸优化与经典/现代控制理论扎实——**严禁铺垫入门微积分、基础线性代数或玩具级 PID 概念**，推导可直接从变分/KKT 对偶、李群/李代数与谱分解切入。
- **需补齐短板**：硬件与机电工程（EE 本科毕业后约十年未碰硬件）——**减速比反射惯量、热包络 $\tau_{\text{rms}}$、再生制动反电动势泄放、隔离 CAN-FD 通信、上电安规、库仑/Stribeck 摩擦辨识与传感器时序同步必须讲透物理机理与工程细节**。
- **长期目标**：通用机器人学刚体/力控底座 → 现代具身智能（ACT / Diffusion Policy / VLA）→ 开源低成本零 CNC 真力控机械臂与破圈科普视频。
- **双机协同原生环境**：
  - **桌面实时控制与仿真机（本机 `clarkmac-mini`，Apple M4 · 16GB）**：采用 **100% 原生 macOS 极简栈**（`uv` + `MuJoCo` + `Pinocchio` + 原生 `/dev/cu.usbmodem*` 隔离 USB-CDC 转 CAN-FD `1 kHz` 直控 + `Rerun` / `PlotJuggler` + `LeRobotDataset` Parquet/MP4）。
  - **训练与大模型算力主机（内网 `clarkmac-studio`，Apple M5 Ultra · 256GB）**：承担 `MS10+` 模仿学习（ACT / Diffusion / Flow-Matching）与 VLA 模型训练及重负载推理。

---

## 3. `MS1`–`MS10` 演进主线与四件套总览（合计 50h）

详细硬件 BOM、10 步安全首电规程与开源收官规划以主计划 [`milestones_plan.md`](milestones_plan.md) 为单一事实来源：

| 幕次 | 目录 | 学时 | 完成后最终达成的核心效果 | 代码落点 (`robotics_lab/`) | 四件套入口 |
| :---: | :---: | :---: | :--- | :--- | :--- |
| **第一幕**<br/>平面几何与奇异性 | [`MS1/`](MS1/README.md) | `4h` | 原生 `mujoco.viewer` 首帧同屏；2R 几何/POE 双法 `<1e-12`、闭式双分支 IK `<1e-8` 零 `NaN`；完成硬件下单 | `kinematics/planar.py`<br/>`sim/models/arm2r.xml` | [大纲](MS1/README.md) · [讲义](MS1/notes.md) · [FAQ](MS1/faq.md)<br/>[考卷](MS1/exam.md) · [答案](MS1/sol.md) |
| 同上 | [`MS2/`](MS2/README.md) | `4h` | 解析/差分/`mj_jacSite` 雅可比对账 `<1e-8`；速度/力/14-bit 误差三椭圆同屏；近奇异施力实测 | `kinematics/planar.py` | [大纲](MS2/README.md) · [讲义](MS2/notes.md)<br/>[考卷](MS2/exam.md) · [答案](MS2/sol.md) |
| 同上 | [`MS3/`](MS3/README.md) | `5h` | 3R 冗余臂 Push-Through DLS 防爆速 + Nullspace 限位规避，实现“指尖钉死不动、肘部自由摆动” | `kinematics/planar.py`<br/>`sim/models/arm3r.xml` | [大纲](MS3/README.md) · [讲义](MS3/notes.md)<br/>[考卷](MS3/exam.md) · [答案](MS3/sol.md) |
| **第二幕**<br/>24V 真机力控炼金术 | [`MS4/`](MS4/README.md) | `5h` | $N^*$ 减速比、$\tau_{\text{rms}}$ 温升与母线泄放核算；走完 10 步限流安规跑通 `1 kHz` 达妙 MIT 通信与虚拟阻尼 | `actuation/sizing.py`<br/>`actuation/dm_can.py` | [大纲](MS4/README.md) · [讲义](MS4/notes.md)<br/>[考卷](MS4/exam.md) · [答案](MS4/sol.md) |
| 同上 | [`MS5/`](MS5/README.md) | `6h` | 零相位滤波 OLS 辨识单摆 $(I,b,\tau_c,mgr)$ 对齐 MuJoCo `<5%`；S-Curve 抗饱和；零刚度失重悬停与起摆倒立 | `control/sysid.py`<br/>`control/trajectory.py` | [大纲](MS5/README.md) · [讲义](MS5/notes.md)<br/>[考卷](MS5/exam.md) · [答案](MS5/sol.md) |
| 同上 | [`MS6/`](MS6/README.md) | `5h` | 双电机菊花链拼装竖直 `2R` 真机，全工作空间零刚度拖动悬停；测绘采样与通信延迟下的最大稳定刚度 $K_{\max}$ | `control/impedance.py` | [大纲](MS6/README.md) · [讲义](MS6/notes.md)<br/>[考卷](MS6/exam.md) · [答案](MS6/sol.md) |
| 同上 | [`MS7/`](MS7/README.md) | `5h` | 免 IK 二维操作空间阻抗（造任意倾角虚拟滑槽）+ 广义动量/电流残差无传感器测力，贴海绵恒力 `3 N` 擦拭 | `control/impedance.py` | [大纲](MS7/README.md) · [讲义](MS7/notes.md)<br/>[考卷](MS7/exam.md) · [答案](MS7/sol.md) |
| **第三幕**<br/>三维 `SE(3)` 与具身闭环 | [`MS8/`](MS8/README.md) | `5h` | 全定义域稳定 `SO(3)/SE(3)` 指数对数与四元数半球对齐；7 轴 `OpenArm` 与 `Pinocchio` 雅可比对账 `<1e-8` | `kinematics/spatial.py` | [大纲](MS8/README.md) · [讲义](MS8/notes.md)<br/>[考卷](MS8/exam.md) · [答案](MS8/sol.md) |
| 同上 | [`MS9/`](MS9/README.md) | `5h` | MuJoCo 7 轴 `OpenArm` 三维 6D 柔顺位姿跟踪 + $\Lambda(q)$ 动力学一致零空间摆肘 + `1.5 kg` 偏心水壶零下垂 | `control/impedance.py`<br/>`sim/models/openarm_7dof/` | [大纲](MS9/README.md) · [讲义](MS9/notes.md)<br/>[考卷](MS9/exam.md) · [答案](MS9/sol.md) |
| 同上 | [`MS10/`](MS10/README.md) | `6h` | `30Hz` UVC 与 `1kHz` CAN 因果对齐采 40 条真机示教 → `Studio` 训 ACT/Diffusion → `50Hz` 时序集成回灌推块（`≥80%`） | `dataset/episode.py`<br/>`control/policy_runner.py` | [大纲](MS10/README.md) · [讲义](MS10/notes.md)<br/>[考卷](MS10/exam.md) · [答案](MS10/sol.md) |

---

## 4. 仓库目录与代码生长结构

```text
robotics_learn/
├── AGENTS.md                        本文件（协作契约、学习者画像、目录规范与已锁定工程决策）
├── milestones_plan.md               主计划（单一事实来源）：MS1-MS10 路线图、达成效果、硬件 BOM、
│                                    10 步安全首电规程、代码结构与开源 Final Project 规划 [1]-[24]
├── MS1/ … MS10/                     十个里程碑独立教学包（取代旧版 module1/ 命名）
│   ├── README.md                    ## 0. 最终达成的效果 + Mermaid 依赖图 + 大纲与精读章节 + 实验 Checklist
│   ├── notes.md                     高密度参考知识点讲义与核心公式推导 + 硬件/仿真避坑速查表
│   ├── exam.md                      8 题 / 100 分闭卷考题 + 出题意图（严禁混放任何答案或提示性结论）
│   ├── sol.md                       经 Python 脚本验算的完整参考答案 + 逐问评分要点 + 达标线解读
│   ├── faq.md                       （按需生长，见 MS1/faq.md）费曼式跨章节好奇心深挖笔记
│   └── assets/                      （按需生长，见 MS1/assets/）本地配图与实验波形截图
├── robotics_lab/                    （随 MS1 启动用 uv init 渐进生长，不提前建空壳）macOS 原生实验代码仓
├── research/                        具身智能产品化与整机硬件前期调研归档
│   ├── home-laundry-robot-hardware-and-architecture-research-2026-11-25.md
│   └── laundry-robot-3d-blueprints-and-tradeoff-report-2026-11-25.html
├── archive/
│   └── month1_plan_v1_202607.md     旧版 100h 线性教纲归档（已修正 2R FK y 分量笔误，保留备查）
└── books/                           本地教材 PDF（.gitignore 忽略大文件，子目录内走 ../books/ 引用）
    ├── Modern Robotics.pdf          主教材（Lynch & Park，简称 MR）
    └── Introduction to Robotics Mechanics and Control.pdf  辅助教材（Craig）
```

---

## 5. 已锁定工程与硬件决策（除非用户主动提出，禁止重开讨论）

1. **纯 macOS 原生技术栈**：在 `clarkmac-mini` 上坚持 `uv + MuJoCo + Pinocchio + pyserial(/dev/cu.usbmodem*) + Rerun/PlotJuggler + LeRobotDataset`；**不使用** Ubuntu 虚拟机、**不折腾** ROS 2 配置八股、**不用** Isaac Sim / Gazebo / MoveIt。
2. **桌面硬件选型锁死**：`2 × 24V 达妙 DM-J4310-2EC`（双编码器，10:1 QDD，原生 MIT 模式）+ 枚举为 `/dev/cu.usbmodem*` 的隔离 USB-CDC 转 CAN-FD 模块（禁买纯 `gs_usb` SocketCAN 模块）+ `30V/10A` 带 OCP 硬件过流切断电源 + **`24V` 再生制动泄放模块（Brake Chopper）** + `IEC 60204-1 Category 0` 物理急停开关。
3. **开源 Final Project 路线锁死**：定位填补“百元刚性玩具舵机臂 SO-101”与“七千元 CNC OpenArm”之间的开源真空带——坚持**零 CNC 机加工（全 3D 打印结构件 + 标准 Ø20mm 碳纤维管）**、**球腕解耦真 6-DoF 力控构型**（对比 4-DoF 圆柱臂不可达性）、**零六维力传感器（靠达妙 QDD 相电流残差实现三维接触力感知与 `< 5g` 匀速微抬差分称重）**，首发爆款视频聚焦 `PrintPal`（3D 打印机力控换盘救炒面）或 `OpenScoop`（敞口猫砂盆恒力铲屎 + 公猫尿闭预警）。

---

## 6. 关键质量红线与数学/格式约定（改动必查）

1. **数学、流形限位与物理仿真一致性**：
   - 平面机械臂（`MS1–MS7`）默认工作在**竖直 $xy$ 平面**（$+x$ 水平向右，$+y$ 竖直向上，重力沿 $-y$，转轴沿 $+z$，$q_1=0$ 为水平伸直）；涉及控制极性分析时严格区分编码器方向、输出力矩方向与零位偏置（注意水平零位下 $\cos(-q)=\cos q$ 为偶函数）；
   - **角度回绕 vs 有限机械行程**：`wrap_to_pi` 仅用于无界连续圆流形 $S^1$ 或 IK 主值规范化；凡带硬限位柱/线束约束的有限行程关节 $[q_{\min}, q_{\max}] \subsetneq (-\pi, \pi]$，位置控制误差必须取区间差 $e = q_d - q$，严禁跨禁区回绕冲撞硬限位；
   - **MuJoCo MJCF 建模与读取规范**：MJCF XML 解析默认 `angle="degree"`（编译后运行时数组为弧度），手写 XML 首行必须显式写 `<compiler angle="radian"/>`；所有含 `<joint>` 的活动刚体必须配带正质量/惯量的 `<geom>` 或 `<inertial>`（满足 `> mjMINVAL` 编译要求，即便仅调 `mj_kinematics`）；读取 site 坐标统一用命名访问器 `data.site("ee").xpos` 与三维向量比对（严禁误写 `data.site_xpos[:2]` 切错 site 索引维）；
   - 三维机械臂（`MS8–MS9`）严格区分 Space Frame $\{s\}$、Body Frame $\{b\}$ 与末端世界对齐系 `{a}`（`LOCAL_WORLD_ALIGNED`），并在所有跨库接口处显式标注 **MR 旋量顺序 $[\omega;\ v]$ vs `Pinocchio`/`MuJoCo` 顺序 $[v;\ \omega]$**；
   - 达妙底层执行操作空间控制（OSC）时，必须将电机硬件 MIT 位置刚度设为 `kp_mit = 0`（防止关节刚度与笛卡尔刚度双重叠加锁死）。
2. **考卷、预测实验与题解防剧透铁律**：
   - `MSk/exam.md` 只准出现题目背景、可运行模型/代码与 `**出题意图**`，**严禁泄漏任何答案数值、待证公式或排错题的具体 Bug 位置**；`README.md` 的 `Predict-Then-Poke` 在 `Predict` 步只留预测槽位，严禁同段直接给出待测数值；
   - 每套 `exam.md` 总分及 `sol.md` 各题 `**评分要点**` 小分之和必须严格等于 **`100 分`**；任何数值计算题或仿真代码片段修改后，**必须先运行独立 Python / MuJoCo 脚本实测验算通过**再落盘。
3. **真机安全门禁不妥协**：
   - 凡编写 `MS4–MS7` 及 `MS10` 真机电机控制脚本，代码中**必须强制包含**：① 软件力矩饱和钳位 `clip(tau, -tau_max, tau_max)`；② 单步目标跳变/最大角速度看门狗（超限立即发失能或切纯阻尼）；③ `100 ms` 上层心跳超时保护；
   - 首次上电前必须逐项核验 [`milestones_plan.md`](milestones_plan.md) §3 的 **10 步安全首电规程**（拆连杆光轴测极性、`OCP = 0.50 A`、Brake Chopper 在位）。
4. **Markdown / GFM 与引用规范**：
   - 相对路径含空格（如 [`books/Modern%20Robotics.pdf`](books/Modern%20Robotics.pdf)）必须做 `%20` 转义；
   - Mermaid 图仅用受支持类型（如 `flowchart LR`），含特殊字符的节点标签必须加英文双引号 `id["..."]` 且**禁止使用 `<br/>` 等 HTML 标签**；行内 LaTeX 公式避免 `](` 紧邻（改写为 `] (`）以防触发 GFM 链接误解析；
   - 外链必须真实可访问（优先复用 `milestones_plan.md` 底部已验证的 `[1]–[24]`）；无稳定直链的学术论文给出完整 `作者 (年份), "标题", 会议/期刊`，**严禁编造 URL 或 DOI**。

---

## 7. 给 Agent 的陪练与协作提示

- **陪学单个 `MSk` 时**：先带用户对齐 `MSk/README.md` 的最终达成效果与 `O1..On` 节奏；阅读材料优先指路本地 `books/` 下 MR 与 Craig 的精确小节。
- **闭卷自测与批改时**：在用户贴出自己的手算过程或答案前，只做概念澄清，**绝不提前翻看或透露 `MSk/sol.md` 结果**；批改时严格对照 `sol.md` 评分细则给出得分、错因诊断（特别是正负号、参考系、单位换算）及是否放行进入下一 Milestone。
- **沉淀好奇心追问**：当用户针对某处物理直觉或数学定理展开深度追问（如自由度奇异、旋量对偶、扩散策略多峰收敛等），仿照 [`MS1/faq.md`](MS1/faq.md) 的费曼式风格将其增补进对应目录的 `MSk/faq.md`。
- **全局改动联动检查**：若调整任一 Milestone 的工时、文件名或核心公式约定，须同步核对 [`milestones_plan.md`](milestones_plan.md)、本文件 `AGENTS.md` 以及对应 `MSk/{README,notes,exam,sol}.md` 的交叉引用完整性。
