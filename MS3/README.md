# Milestone 3（MS03）：3R 冗余机械臂、DLS 阻尼最小二乘防爆速、Nullspace 零空间投影与关节限位规避

> 本里程碑隶属主计划 [`../milestones_plan.md`](../milestones_plan.md) 第一幕收官阶段（`MS03`，预计总投入 **5.0h**），承接 `MS01`（`2R` 双分支闭式 IK）与 `MS02`（雅可比奇异值谱与速度/力椭圆对偶），并为第三幕 `MS09`（7 轴 `OpenArm` 三维 `SE(3)` 6D 任务空间阻抗 + 零空间避障）奠定微分冗余分解母版。
> 配套材料：核心公式与严格推导速查见 [notes.md](notes.md)，闭卷随堂考卷（100 分制，不含答案）见 [exam.md](exam.md)，手工与脚本双重核验参考答案及评分标准见 [sol.md](sol.md)。
> 本地核心教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 **MR**）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本里程碑全部 5 小时闭环后，你将在案头主力机 `clarkmac-mini`（macOS 原生 `uv` + `MuJoCo` + `Pinocchio` 极简栈）上跑通并亲手验证以下三个可观测、可量化的工程终态：

1. **MuJoCo 零空间「钉死指尖、双肘跳舞」实时交互（Self-Motion Manifold 可视化）**
   在原生 `MuJoCo` 交互视口中加载三连杆平面臂 `arm3r.xml`（例如 $l_1 = 0.20\text{ m},\ l_2 = 0.18\text{ m},\ l_3 = 0.12\text{ m}$，任务维数 $m=2$，关节维数 $n=3$，冗余度 $n-m=1$）。启动闭环逆运动学（CLIK）钉死末端坐标 $(x^*, y^*)$，同时向零空间投影算子 $P = I_3 - J^\dagger J$ 注入正弦姿态偏置或关节限位排斥负梯度 $\dot q_0 = -k\nabla H(q)$。你将肉眼看到：**末端红球死死焊在靶心纹丝不动（位置跟踪残差 $\|p(q) - p^*\|_2 < 10^{-4}\text{ m}$），而肩、肘、腕三个关节沿着一维自运动流形大幅度柔顺摆动，一旦某关节逼近机械限位角即自动发生内部构型弹开**。
2. **穿越工作空间外边界「零爆速、零 `NaN`」平滑退让**
   在视口中用鼠标拖拽目标靶心，故意匀速飞出最大可达半径 $R_{\max} = l_1 + l_2 + l_3 = 0.50\text{ m}$（强迫机械臂穿越全伸直退化奇异流形 $q_2 = q_3 = 0$）：
   - 切换至精确 Moore-Penrose 伪逆（$\lambda = 0$）：当 $\sigma_{\min}(J) \to 0$ 时，增益 $1/\sigma_{\min} \to \infty$，关节角速度范数瞬间突破 $10^4\text{ rad/s}$，手臂抽搐炸飞并吐出 `NaN`；
   - 切换至自适应阻尼最小二乘（Adaptive DLS）：奇异方向谱增益按 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2} \to 0$ 软关断，整条 3R 臂平顺拉直并安静指向界外靶心，全程关节角速度严格受控在峰值包络 $\|\dot q\|_2 \le \frac{\|v_{\text{cmd}}\|_2}{2\lambda}$ 以内；把靶心拖回可达圆内瞬间，零延迟恢复亚毫米级精准跟踪。
3. **工业级 `Planar3R` 核心算子库与 `Pinocchio` 黄金单测全绿**
   产出 `src/robotics_lab/kinematics/planar.py` 中的 `Planar3R` 完整实现（含 $O(m^3)$ 低维对偶形式 `dls_pinv`、`clik_step`、精确/阻尼双模式 `nullspace_projector` 与 `joint_limit_gradient`）。随机采样 100 组关节角，与中心有限差分及 [`Pinocchio`](https://github.com/stack-of-tasks/pinocchio) 的正运动学与空间/平面雅可比做黄金对账，Frobenius 范数误差 `< 1e-6`，`pytest` 一键全绿。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["平面 3R 正运动学与 J(q) (2x3)"] --> B["列初等变换秩判据 (全共线奇异)"]
    A --> C["最小范数 QP 与 Moore-Penrose 右伪逆 J†"]
    B --> D["SVD 奇异谱视角: 1/σ_i 发散机理"]
    C --> D
    D --> E["Tikhonov 正则化与 DLS 阻尼伪逆 J#"]
    E --> F["Push-Through 对偶恒等式: O(m³) vs O(n³)"]
    E --> G["自适应阻尼律 λ(w) 与 σ_min 判据"]
    E --> H["Newton-Raphson 步长失控 vs 速度级 CLIK"]
    C --> I["精确零空间投影 P = I - J†J (幂等与正交)"]
    I --> J["梯度投影次级任务: 关节限位规避 -k∇H(q)"]
    E --> K["DLS 零空间泄漏 Δv = λ²(JJᵀ+λ²I)⁻¹J dq₀"]
    J --> L["MuJoCo 3R 钉尖摆肘 + 越界抗饱和闭环"]
    K --> L
    H --> L
    G --> L
```

> **调试铁律**：先用中心有限差分与 `Pinocchio` 锁死 $J(q) \in \mathbb{R}^{2\times 3}$ 的符号正确性，再验 $J^\dagger$ 与精确投影 $J P = 0$，最后打开 $\lambda > 0$ 观察阻尼与零空间泄漏之间的定量权衡。如果 $J(q)$ 某一列正负号写反，CLIK 与零空间投影会同时变成正反馈发散源。

---

## 2. 教学大纲与子目标总览（合计 5.0h）

| 模块编号 | 子目标名称 | 学时 | 核心代码/笔记产出 | 量化验收标准 |
| :---: | :--- | --: | :--- | :--- |
| **M3.1** | 3R 微分运动学、秩亏几何判据与右伪逆 $J^\dagger$ | 0.75h | `Planar3R.fk` / `jacobian` / `pinv` | 随机 100 组 $q$ 与有限差分及 `Pinocchio` 误差 `< 1e-6`；非奇异区 $\|J J^\dagger - I_2\|_F < 10^{-12}$ |
| **M3.2** | Tikhonov 变分推导、Push-Through 降维与自适应 DLS | 1.25h | `dls_pinv` + 自适应 $\lambda(\sigma_{\min})$ | 验证 $(J^TJ+\lambda^2 I_n)^{-1}J^T = J^T(JJ^T+\lambda^2 I_m)^{-1}$ 误差 `< 1e-12`；越界奇异区 $\|\dot q\|_2 \le \|v\|_2/(2\lambda)$ |
| **M3.3** | 位置级 Newton-Raphson 过冲剖析 vs 速度级 CLIK 纠偏 | 0.75h | `nr_ik_solve` / `clik_step` | 圆周轨迹跟踪消除开环欧拉漂移，稳态跟踪误差 `< 1e-4 m`，离散步满足 $0 < k_p \Delta t \le 1$ |
| **M3.4** | 精确零空间投影、DLS 泄漏定理与关节限位梯度规避 | 1.25h | `nullspace_projector` / `joint_limit_gradient` | 精确伪逆下 $\|JP\|_F < 10^{-12}$、$\|P^2-P\|_F < 10^{-12}$；次级任务将越界风险关节推离限位且末端漂移受控 |
| **M3.5** | MuJoCo 实时交互压测、Pinocchio 对账与随堂闭卷考 | 1.00h | `arm3r.xml` + `tests/test_ms3.py` + 自测批改 | 完成 3 组 Predict-Then-Poke 物理实验；`pytest` 全绿；[exam.md](exam.md) 闭卷 ≥ 80 分 |

> **时间分配细目**：核心文献与推导阅读 `1.2h` + 原生代码实现与 `MuJoCo` 交互实验 `2.3h` + 闭卷手算 [exam.md](exam.md) 与对照 [sol.md](sol.md) 复盘 `1.5h` = **5.0h**。

---

## 3. 各理论模块学习目标与必读材料详解

你的背景是 **MPC / 凸优化接近 PhD 水平**，因此诸如二次规划 KKT 条件、Tikhonov 岭回归求导这类基础优化推导无需任何铺垫，阅读时直接切入**多刚体运动学奇异几何、矩阵求逆维度复杂度、谱阻尼导致的零空间泄漏以及离散时间闭环抗漂移**这四个机器人学专属痛点。

### M3.1 平面 3R 微分运动学与 Moore-Penrose 伪逆几何（0.75h）
- **核心问题**：当关节数 $n=3$ 大于笛卡尔位置任务维数 $m=2$ 时，$\dot x = J(q)\dot q$ 是欠定线性方程组。如何从几何列空间判定何时 $\operatorname{rank} J < 2$？最小关节动能/最小二乘速度范数解 $\dot q = J^T(JJ^T)^{-1}v$ 在关节空间中对应哪一个正交子空间？
- **必读材料与选读理由**：
  - **MR Ch.5 §5.1–5.3 & Ch.6 §6.2**（本地 `../books/Modern Robotics.pdf`）：快速对齐多连杆雅可比列向量的几何构造与伪逆记号体系。
  - **Craig Ch.5 §5.3–5.7**（本地 `../books/Introduction to Robotics Mechanics and Control.pdf`）：对照平面开链几何雅可比逐列偏导写法。
  - **阅读取舍（What to skip）**：跳过基础拉格朗日乘子法推导最小范数解的教材铺垫；重点自己动手用初等列变换证明「平面 3R 位置雅可比降秩当且仅当 $q_2 \in \{0,\pi\}$ **且** $q_3 \in \{0,\pi\}$（三杆全共线）」，注意它与 2R 臂只要 $q_2 \in \{0,\pi\}$ 即奇异的本质区别（见 [notes.md](notes.md) §1）。

### M3.2 Tikhonov 正则化、Push-Through 恒等式与自适应阻尼 DLS（1.25h）
- **核心问题**：精确伪逆在奇异邻域将微小笛卡尔残差放大 $1/\sigma_{\min}$ 倍引发执行器速度饱和甚至飞车。引入阻尼 $\lambda$ 后，如何在冗余臂（$m < n$）中利用对偶恒等式把每次控制周期的矩阵求逆从 $n\times n$ 降到 $m\times m$？为什么固定常数 $\lambda$ 在工程上不好用，而用 Yoshikawa 可操作度 $w$ 做自适应阈值在高维/各向异性机构中又会踩坑？
- **必读材料与选读理由**：
  - **Nakamura, Y., & Hanafusa, H. (1986)**, *"Inverse kinematic solutions with singularity robustness for robot manipulator control"*, ASME Journal of Dynamic Systems, Measurement, and Control, 108(3), 163–171（按完整标题检索）：SR-Inverse（即 DLS）的开山原典，首次提出基于可操作度阈值 $w_0$ 的分段自适应阻尼律 $\lambda^2(w)$，直击“常态零阻尼保精度、近奇异开阻尼保速度有界”的核心思想。
  - **Wampler, C. W. (1986)**, *"Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods"*, IEEE Transactions on Systems, Man, and Cybernetics, 16(1), 93–101：与 Nakamura 同年独立提出 DLS，从数值条件数与阻尼最小二乘阻尼因子物理量纲角度给出了极其透彻的工程分析。
  - **Chiaverini, S., Siciliano, B., & Egeland, O. (1994)**, *"Review of the damped least-squares inverse kinematics with experiments on an industrial robot manipulator"*, IEEE Transactions on Control Systems Technology, 2(2), 123–134：点破了 $w = \prod \sigma_i$ 被大奇异值掩盖小奇异值的缺陷，论证了基于最小奇异值估计 $\sigma_{\min}(J)$ 触发各向同性/选择性阻尼的优越性。
  - **阅读取舍（What to skip）**：两篇 1986 论文中针对 80 年代定点微处理器算力限制所做的近似三角函数简化全部跳过；重点精读 SVD 滤波曲线 $g(\sigma) = \frac{\sigma}{\sigma^2+\lambda^2}$ 极值分析与自适应 $\lambda$ 连续性条件。

### M3.3 位置级 Newton-Raphson 迭代 vs 速度级 CLIK 闭环防漂移（0.75h）
- **核心问题**：离线求单点逆解用多步 Newton-Raphson / Levenberg-Marquardt 迭代；但在 `1 kHz` 实时轨迹控制（或后续接收 VLA 模型的笛卡尔增量动作）中，为什么不能只积开环 $\dot q = J^\# \dot p_d$？位置反馈增益 $K_p$ 在前向欧拉离散化下的稳定边界在哪里？
- **必读材料与选读理由**：
  - **MR Ch.6 §6.2–6.3**（本地 `../books/Modern Robotics.pdf`）：掌握数值 Newton-Raphson IK 算法流程，以及速度级反馈补偿 $\dot q = J^\dagger(\dot x_d + K_p e)$（即 CLIK）消除积分漂移的机制。
  - **Siciliano et al. (2009)**, *[Robotics: Modelling, Planning and Control](https://link.springer.com/book/10.1007/978-1-84628-642-1)*, Ch.3 §3.7（Closed-Loop Inverse Kinematics Algorithms）：系统梳理一阶微分 CLIK 在连续与离散时间下的误差收敛率与奇异鲁棒性。
  - **阅读取舍（What to skip）**：跳过 Siciliano Ch.3 中基于雅可比转置 $J^T K_p e$ 的纯运动学攀爬法证明（你将在 `MS07` 从物理虚功与无源性角度直接掌握真正的笛卡尔阻抗 $\tau = J^T F$，比纯运动学伪弹簧深刻得多）。

### M3.4 零空间投影算子、DLS 泄漏定理与关节限位梯度投影（1.25h）
- **核心问题**：如何利用冗余自由度一边保持指尖纹丝不动、一边优化肘部构型远离机械死限或障碍物？当主任务为了防奇异把 $J^\dagger$ 换成阻尼伪逆 $J^\#$ 时，次级任务为什么会“漏”进主任务导致指尖晃动？泄漏量与 $\lambda^2$ 的精确代数关系是什么？
- **必读材料与选读理由**：
  - **[Stanford SEE CS223A: Introduction to Robotics](https://see.stanford.edu/Course/CS223A)**（Oussama Khatib 主讲，Redundancy & Nullspace 相关讲次）：本地两本教材（MR 与 Craig）对冗余零空间投影着墨极少，Khatib 公开课是把任务分层（Task Prioritization）与零空间姿态控制讲得最具物理美感的权威资源。
  - **Liégeois, A. (1977)**, *"Automatic supervisory control of the configuration and behavior of multibody mechanisms"*, IEEE Transactions on Systems, Man, and Cybernetics, 7(12), 868–871：梯度投影法 $\dot q = J^\dagger v + (I - J^\dagger J)(-k \nabla H(q))$ 及关节中点二次型势函数 $H(q)$ 的原始出处。
  - **阅读取舍（What to skip）**：Khatib 讲义中涉及质量矩阵加权的动力学一致伪逆 $\bar J = M^{-1} J^T \Lambda$ 先记下形式即可，完整推导留在第三幕 `MS09` 处理 7 轴高速动态耦合时彻底展开；本里程碑聚焦运动学几何投影 $P = I - J^\dagger J$ 与阻尼近似投影 $P_{\text{DLS}} = I - J^\# J$ 的谱差异。

### M3.5 交叉验证与黄金基准库（1.00h）
- **[Pinocchio](https://github.com/stack-of-tasks/pinocchio)** / **[Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python)** / **[NxRLab/ModernRobotics](https://github.com/NxRLab/ModernRobotics)**：任选 `Pinocchio`（推荐，C++ 底层极快且 `MS08–MS09` 必用）或 `roboticstoolbox` 构建等效平面 3R 模型，对 FK 与 Jacobian 做随机采样黄金验证。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

> **费曼实验准则**：在敲回车运行仿真前，**必须先在纸上写下你的定量预测数值**，再亲手破坏条件观察物理现象是否与数学方程严丝合缝。

### 实验 1：飞越外边界奇异流形——定量抓捕峰值关节角速度
1. **设定**：3R 臂连杆 $l_1 = 0.20\text{ m}, l_2 = 0.18\text{ m}, l_3 = 0.12\text{ m}$（$R_{\max} = 0.50\text{ m}$），初始位形 $q(0) = (0.2, 0.6, -0.4)\text{ rad}$，令目标点从 $(0.35, 0.0)\text{ m}$ 以恒定速度 $0.20\text{ m/s}$ 沿 $+x$ 直线飞向不可达点 $(0.70, 0.0)\text{ m}$，CLIK 设 $v_{\text{cmd}} = \operatorname{clip}(K_p e, \|v_{\text{cmd}}\|_2 \le 0.40\text{ m/s})$。
2. **先预测（Predict）**：
   - 当固定阻尼设为 $\lambda = 0.05\text{ m}$ 且 $\|v_{\text{cmd}}\|_2$ 被钳位在 $0.40\text{ m/s}$ 时，手臂在跨越 $r \to 0.50\text{ m}$（最小奇异值 $\sigma_2$ 从 $>0.1$ 连续跌落穿过 $\sigma_2 = \lambda = 0.05$ 直至 $0$）的过程中，$\|\dot q\|_2$ 会在何时达到峰值？理论最坏上界 $\frac{\|v_{\text{cmd}}\|_2}{2\lambda}$ 等于多少 $\text{rad/s}$？全伸直停在边界上（$\sigma_2 = 0$，残差纯径向 $u_2$ 方向）时稳态 $\dot q$ 等于多少？
3. **再破坏（Poke）**：分别跑 $\lambda = 0$（精确伪逆）、$\lambda = 0.05$（常数 DLS）与自适应 $\lambda(\sigma_{\min})$，绘出 $(t, \sigma_{\min}(t), \|\dot q(t)\|_2, \|e(t)\|_2)$ 四合一曲线，核对实测峰值是否精准落在 $\sigma_2 = \lambda$ 穿越瞬间且等于 $\frac{0.40}{2\times 0.05} = 4.0\text{ rad/s}$！

### 实验 2：钉死指尖摆双肘 & 零空间阻尼泄漏压测
1. **设定**：主任务目标速度 $v = (0, 0)^T$（搭配弱辅助纠偏或关掉 $K_p$ 纯测单步速度泄漏），分别在**腹地良态位形** $q_A = (0, \pi/2, -\pi/2)$ 与**近全伸直病态位形** $q_B = (0, 0.08, -0.05)$ 注入大幅正弦零空间激励 $\dot q_0(t) = [1.5\sin(2\pi t), -1.5\sin(2\pi t), 1.0\cos(2\pi t)]^T\text{ rad/s}$。
2. **先预测（Predict）**：对比投影算子写成 $P_{\text{exact}} = I - J^\dagger J$ 与 $P_{\text{DLS}} = I - J^\# J$（取 $\lambda = 0.08$）。用 [notes.md](notes.md) 中的泄漏公式 $\Delta v_{\text{leak}} = \lambda^2 (JJ^T + \lambda^2 I)^{-1} J \dot q_0$ 预测：在 $q_A$ 与 $q_B$ 处，$P_{\text{DLS}}\dot q_0$ 引发的指尖瞬时线速度漂移分别是什么量级？
3. **再破坏（Poke）**：在 MuJoCo 中直观对比两种位形下末端红球的晃动幅度，验证「近奇异区 $\sigma_2 \approx \lambda$ 时 $P_{\text{DLS}}$ 会把近一半的次级任务分量泄漏进主任务」这一反直觉陷阱。

### 实验 3：开环速度积分漂移 vs CLIK 离散稳定边界爆破
1. **设定**：令末端沿半径 $0.10\text{ m}$ 的圆周连续转 10 圈，采样周期 $\Delta t = 1\text{ ms}$（后测 $\Delta t = 10\text{ ms}$）。
2. **先预测（Predict）**：关掉位置反馈（$K_p = 0$，仅 $\dot q = J^\dagger \dot p_d$），10 圈后圆心会漂移吗？打开 $K_p = k_p I_2$，当 $\Delta t = 10\text{ ms}$ 时，前向欧拉单调收敛临界增益 $k_p = 1/\Delta t = 100\text{ s}^{-1}$ 与绝对稳定极限 $k_p = 2/\Delta t = 200\text{ s}^{-1}$ 越界后会看到什么波形？
3. **再破坏（Poke）**：在 $\Delta t = 10\text{ ms}$ 下依次把 $k_p$ 设为 `0`、`50`、`150`（拍频锯齿振荡收敛）、`205`（数值爆炸发散），复刻离散欧拉稳定域相变。

---

### 通关验收 Checklist

- [ ] `Planar3R.fk` 与 `Planar3R.jacobian` 对随机 100 组关节角与有限差分及 `Pinocchio` 误差 `< 1e-6`
- [ ] `dls_pinv` 采用 $m < n$ 低维对偶形式 $J^T(JJ^T + \lambda^2 I_m)^{-1}$ Cholesky/直接求解（禁止直接显式求 $n\times n$ 逆）
- [ ] MuJoCo 交互视口跑通「指尖钉死残差 `< 1e-4 m` + 双肘零空间大幅重排 + 关节限位自动弹开」
- [ ] 靶心飞出 $R_{\max}$ 不可达域时全程零 `NaN`、关节角速度严格受控有界，拖回工作空间自动恢复
- [ ] 完成上述 3 个 Predict-Then-Poke 实验并核对实测值与手算预测一致
- [ ] 独立闭卷限时 **90 分钟** 完成 [exam.md](exam.md)（8 题 100 分），对照 [sol.md](sol.md) 批改达到 **≥ 80 分** 后正式进入第二幕真机实战 `MS04`！
