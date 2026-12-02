# AGENTS.md — robotics_learn

个人机器人学习与实验项目，**不是生产代码库**。第一语言：中文；公式符号、代码标识符、工具名保留英文。

## 学习哲学（Feynman × 小 Milestone 闭环）

> *"Study hard what interests you the most in the most undisciplined, irreverent and original manner possible."* — Richard Feynman

- **拒绝教务处式凑工时与死板流水线**：拆解为 **10 个 3～6 小时可见、可玩、可证伪的小 Milestone（`MS1`–`MS10`）**。
- **虚实双线并进**：从 `MS1` 起就在 Mac mini 原生跑通 `MuJoCo` 交互仿真；同步在桌面配置 **24V 达妙 `DM-J4310-2EC × 2` 准直驱力控实验台**（单关节测试台 → 竖直 `2R` 实体力控臂 → 后续 100% 无损拆入 `OpenArm` 或开源 Final Project 力控臂），让每一个控制律都能亲手掰转子感受物理反馈。
- **三角反馈闭环（保留做题！）**：每个小 Milestone 必须通过三件事收口：
  1. **Code + Golden 交叉验证**（`Pinocchio` / `roboticstoolbox` / `MuJoCo` 数值对账 `< 1e-6`，`pytest` 全绿）；
  2. **100 分制配套考卷（`MSk/exam.md` + Python 验算标准答案 `MSk/sol.md`）**：做题是抓出符号、量纲与坐标系陷阱的核心反馈源，绝不砍掉；
  3. **预测—破坏物理小实验（Predict-Then-Poke）**：先定量预测奇异点、饱和、延迟或刚度超限会发生什么，再在 MuJoCo 或真机上亲手推一把验证。

## 学习者画像

- 背景：University of Edinburgh AI 方向 Master、EE 本科、8 年行业经验
- 强项：MPC/RL 接近 PhD 水平、PID 专家级、凸优化、本科控制理论——**不要讲入门控制、基础微积分/线代铺垫**
- 短板：硬件/机电——EE 本科毕业后约十年没碰，**执行器物理边界、母线反电动势保护、CAN 通信、上电安规、摩擦/惯量辨识要讲透细节**
- 长期目标：通用机器人学扎实底座 → 具身智能（VLA / Robot Agent）与低成本真力控开源机械臂
- 双机协同环境：
  - **案头主力机（本机 `clarkmac-mini`，Apple M4 · 16GB）**：**100% 原生 macOS 极简栈**（`uv` + `MuJoCo` + `Pinocchio` + 原生 `/dev/cu.usbmodem*` USB-CDC 转 CAN-FD 直控电机 + `Rerun` / `PlotJuggler` + `LeRobot` Parquet），**不跑笨重的 Ubuntu 虚拟机与 ROS 2 配置八股**。
  - **算力主机（内网 `clarkmac-studio`，Apple M5 Ultra · 256GB）**：承担 `MS10+` 行为克隆（ACT / Diffusion Policy）与 VLA 训练/推理。

## 演进主线（MS1 → MS10）

- **第一幕（`MS1`–`MS3`）：平面几何、奇异性与冗余零空间（`2R/3R` + MuJoCo Day-1 交互 + 下单桌面硬件）**
- **第二幕（`MS4`–`MS7`）：单关节与竖直 `2R` 真机力控炼金术（选型/上电安规 → System-ID → 阻抗控制 → 二维 OSC 虚拟墙）**
- **第三幕（`MS8`–`MS10`）：跨入三维 `SE(3)` 空间机械臂与 `LeRobot` 具身策略闭环（`SO(3)` 姿态误差 → 7 轴 `OpenArm` 6D OSC → `2R` 真机示教回灌 & 开源 Final Project）**

## 文件索引与 `MS1`–`MS10` 标准目录模板

```text
robotics_learn/
├── AGENTS.md                        本文件（协作契约、学习者画像与目录规范）
├── milestones_plan.md               主计划（单一事实来源）：MS1-MS10 全景路线、最终达成效果、
│                                    24V 达妙桌面 BOM、10 步安全首电规程与开源 Final Project 方案
├── MS1/                             Milestone 1：C-Space 流形、2R 双法 FK/IK 与 MuJoCo 首帧同屏
│   ├── README.md                    最终达成效果 + 知识依赖图 + 教学大纲与必读材料 + 实验 Checklist
│   ├── notes.md                     参考知识点速查与核心推导讲义（含工程避坑表）
│   ├── exam.md                      100 分制配套考题 + 出题意图（严禁混放答案）
│   ├── sol.md                       经脚本数值验算的完整参考答案 + 评分细则 + 达标解读
│   ├── faq.md                       费曼式概念深挖笔记（MR Ch.2 自由度、秩-零度定理与重合关节）
│   └── assets/                      配图资源
├── MS2/                             Milestone 2：Jacobian 谱结构、奇异退化、虚功静力学与力/速度椭圆
├── MS3/                             Milestone 3：3R 冗余臂、DLS 阻尼伪逆防爆速与 Nullspace 零空间投影
├── MS4/                             Milestone 4：减速比 N* 选型、QDD 物理分水岭与 10 步限流安全首电
├── MS5/                             Milestone 5：真机单摆 System-ID、摩擦建模、S-Curve 与无重力悬停
├── MS6/                             Milestone 6：竖直 2R 力控真机拼装、拉格朗日重力前馈与离散阻抗边界
├── MS7/                             Milestone 7：2R 真机操作空间控制（OSC）、虚拟弹簧墙与无传感器称重
├── MS8/                             Milestone 8：SO(3)/SE(3) 对数姿态误差、四元数双覆盖与 Space/Body 雅可比
├── MS9/                             Milestone 9：MuJoCo 7 轴 OpenArm 6D 柔顺阻抗、Λ(q) 与动力学一致零空间
├── MS10/                            Milestone 10：LeRobot Episode 管线、拖动示教、Action Chunking 与开源收官
│   └── (MS2..MS10 均严格包含 README.md, notes.md, exam.md, sol.md 四件套，可按需追加 faq.md)
├── research/                        具身智能产品化与整机硬件前期调研归档
│   ├── home-laundry-robot-hardware-and-architecture-research-2026-11-25.md
│   └── laundry-robot-3d-blueprints-and-tradeoff-report-2026-11-25.html
├── archive/
│   └── month1_plan_v1_202607.md     旧版 100h 教纲归档（已修正 2R FK 公式笔误，保留备查）
└── books/                           本地教材 PDF（.gitignore 忽略大文件，本地引用走 ../books/ 相对路径）
    ├── Modern Robotics.pdf          主教材（Lynch & Park，下称 MR）
    └── Introduction to Robotics Mechanics and Control.pdf  辅助（Craig）
```

## 关键约定（改动时必须保持）

1. **子目录四件套契约**：每个 `MSk/` 必须包含 `README.md`（首节必写 `## 0. 最终达成的效果` + 教学大纲与精确到章节的阅读材料）、`notes.md`（高密度参考知识点讲义）、`exam.md`（100 分制题目 + 出题意图，**绝不放答案**）、`sol.md`（手工/Python 脚本双重验算答案 + 评分要点）。
2. **数学与坐标系一致性**：平面臂默认竖直平面工作（重力沿 $-y$）；三维 `SE(3)` 严格区分 Space Frame $\{s\}$ 与 Body Frame $\{b\}$，并显式提醒 MR 旋量顺序 $[\omega;\ v]$ 与 Pinocchio/MuJoCo 顺序 $[v;\ \omega]$ 的转换差异。
3. **硬件安全红线不妥协**：**上电限流（OCP）、24V/48V 再生制动能量泄放模块（Brake Chopper）、隔离 CAN 防共地烧口、物理急停（IEC 60204-1 Category 0）与机械硬限位先于软件限位**属于物理底线。
4. **引用纪律**：外链必须真实可访问（HTTP 200 验证后再写入）；找不到稳定链接的文献给完整作者、年份与标题供检索，**严禁编造 DOI/URL**。
