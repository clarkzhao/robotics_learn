# MS02：Jacobian 谱结构、奇异退化、虚功静力学 $\tau = J^T F$、「速度椭圆 ↔ 力椭圆」对偶与编码器噪声传播

> **所属主计划**：[`../milestones_plan.md`](../milestones_plan.md) 第一幕 `MS02`（预计总学时 **~4h**）。
> **前置依赖**：已完成 `MS01`（`Planar2R.fk / ik` 与 `arm2r.xml` 首帧同屏对账 `< 1e-8`）。
> **本目录配套材料**：核心讲义与公式速查见 [notes.md](notes.md) ｜ 闭卷自测考题（100 分制，限时 75–90 min）见 [exam.md](exam.md) ｜ 手工验算参考答案与评分要点见 [sol.md](sol.md)。
> **本地教材**：[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)（Lynch & Park，下称 **MR**）、[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

如果说 `MS01` 解决了“机械臂在哪儿”，那么 `MS02` 解决的是现代力控与具身控制最核心的物理桥梁——**“关节角速度与电机力矩如何通过同一个雅可比矩阵 $J(q)$ 在笛卡尔空间呈正交倒数对偶”**。完成本 Milestone（约 4 小时）后，你将交付：

1. **三方黄金认证的微分运动学与静力学引擎**：在 `planar.py` 中补齐 `jacobian(q)`、`space_jacobian(q)`、`static_torque(q, F)`、`manipulability(q)`、`ellipsoids(q)` 与 `cartesian_error_cov(q, sigma_q)`。在随机 100 组位形下，解析雅可比与二阶中心有限差分（$\epsilon = 10^{-6}$）误差 $\|J_{\text{ana}} - J_{\text{fd}}\|_F < 10^{-8}$（严于 `< 1e-6` 验收红线），并与 MuJoCo 原生 `mujoco.mj_jacSite` 及 `Pinocchio` 对账误差 **`< 1e-8`**。
2. **「速度椭圆 ↔ 力椭圆 ↔ 编码器误差椭圆」同屏图谱与可操作度热力图**：运行可视化脚本生成两张出版级分析图：
   - `ms02_ellipsoid_duality.png`：在同一平面臂工作空间中，对正交态 $q=(0, \pi/2)$、近伸直奇异态 $q=(0, 0.05)$ 与严格各向同性态（$l_1 = \sqrt{2}l_2,\ q_2 = 3\pi/4$）同屏叠加绘制**速度椭圆（半轴 $\sigma_i$）**、**力椭圆（半轴 $1/\sigma_i$，长短轴严格垂直互换）**与 **14-bit 磁编码器误差椭圆**；
   - `ms02_manipulability_map.png`：展示配置空间 $T^2$ 与笛卡尔圆环上的 Yoshikawa 可操作度 $w(q) = l_1 l_2 |\sin q_2|$ 与条件数 $\kappa(J) = \sigma_1/\sigma_2$ 分布对比。
3. **MuJoCo 鼠标外力奇异按压实验台就绪**：在 `clarkmac-mini` 原生 `mujoco.viewer` 中把 `arm2r.xml` 摆成近伸直 $q = (0, 0.02\text{ rad})$，通过 `Ctrl + 右键` 分别沿径向（$+x$）和切向（$+y$）拖拽施力，终端/Rerun 实时打印 $\tau = J(q)^T F$ 并以达妙 `DM-J4310` 额定转矩 `3.5 N·m` 为红线告警，亲眼见证同一幅值外力在两个正交方向上产生 **超 100 倍** 的电机电流负荷反差。

---

## 1. 知识依赖图

本模块是后续两条主干线的共同分水岭：① 向右进入 `MS03` 的阻尼最小二乘（DLS）逆运动学与零空间投影（依赖 $J$ 的奇异值谱 $\sigma_i$ 与 $\ker(J)$）；② 向下直通 `MS07/MS09` 的无逆解操作空间阻抗控制 $\tau = J(q)^T F_{\text{task}} + \tau_g(q)$ 及无力传感器接触力估计 $\hat F_{\text{ext}} = (J^T)^\# \Delta\tau$。

```mermaid
flowchart LR
    O1["O1: 解析点雅可比 vs 空间雅可比 Js 与三方对账"] --> O2["O2: det J = l₁l₂ sin q₂ 与四个基本子空间"]
    O1 --> O3["O3: 虚功原理 δW = 0 与静力学对偶 τ = JᵀF"]
    O2 --> O4["O4: SVD 谱分解、速度/力椭圆对偶与各向同性设计"]
    O3 --> O4
    O4 --> O5["O5: Yoshikawa 可操作度 w(q) 与 14-bit 编码器误差传播"]
```

---

## 2. 教学大纲与子目标总览（合计 4.0h）

| # | 子目标 | 学时 | 产出 | 验收标准 |
| :---: | :--- | --: | :--- | :--- |
| **O1** | 解析/几何 Jacobian 推导、空间 $J_s$ 转换与三方对账 | 0.75h | `Planar2R.jacobian` + `test_ms02.py` | $\|J_{\text{ana}} - J_{\text{fd}}\|_F < 10^{-6}$，与 `mj_jacSite` 误差 `< 1e-8` |
| **O2** | 奇异性代数 $\det J = l_1 l_2 \sin q_2$ 与四子空间物理图景 | 0.75h | [notes.md](notes.md) §2 复核 + 奇异子空间单测 | 不查书说出 $q_2=0$ 时 $\operatorname{Im}(J)$ 速度盲区与 $\ker(J^T)$ 骨骼死点方向 |
| **O3** | 虚功原理静力学 $\tau = J^T F$ 与近奇异施力实验 | 0.75h | `static_torque(q, F)` + MuJoCo 施力脚本 | 独立由虚功推出 $\tau = J^T F$，理清主动出力与外力平衡符号约定 |
| **O4** | SVD 谱分解、「速度椭圆 ↔ 力椭圆」对偶与各向同性构型 | 1.00h | `ms02_ellipsoid_duality.png` | 证明半轴 $\sigma_i \leftrightarrow 1/\sigma_i$ 正交反转，解出 $\kappa(J)=1$ 的连杆比 $\sqrt{2}$ |
| **O5** | Yoshikawa 可操作度 $w(q)$ 盲区与编码器量化噪声传播 | 0.75h | `ms02_manipulability_map.png` + 协方差评估 | 洞悉 $w(q)$ 三大局限，算清 `14-bit` 磁编正逆向误差传播规律 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. 解析点雅可比 $\partial p/\partial q$、空间雅可比 $J_s(q)$ 与有限差分对账（0.75h）

- **学习目标**：
  - 通过链式求导与叉乘几何法 $\hat{z} \times (p_{\text{ee}} - p_{\text{joint},i})$ 两种视角瞬写平面 `2R`（乃至任意 $n$R）末端线速度雅可比 $J(q) \in \mathbb{R}^{2\times 2}$。
  - **打通全书最易踩坑的坐标架转换**：弄懂为什么 MR 的 $6\times n$ 空间雅可比 $J_s(q)$ 算出的线速度分量 $v_s$ 是**过世界系原点的假想刚体点速度**，必须经过 $v_{\text{ee}} = v_s + \omega_s \times p_{\text{ee}}$ 才能与 MuJoCo `mj_jacSite` 的 `jacp` 及解析偏导 $\partial p/\partial q$ 对齐！
  - 从数值分析角度理解中心有限差分步长 $\epsilon^* \sim \epsilon_{\text{mach}}^{1/3} \approx 6\times 10^{-6}$ 的截断误差 vs 舍入相消权衡。
- **阅读材料与推荐理由**：
  - **主读**：Craig Ch.5 §5.1–5.3 & §5.7（速度传播与解析偏导雅可比），[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)；对照 MR Ch.5 §5.1.1（Space Jacobian $J_s(q)$ 的螺旋轴伴随变换定义），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)。理由：你手写二维代码用 Craig 的点偏导最直接，而调 `Pinocchio` / `ModernRobotics` 读回的是旋量 $J_s$，两套语言必须在 `MS02` 当场对齐。
  - **视频**：[Stanford CS223A](https://see.stanford.edu/Course/CS223A)（Oussama Khatib）Jacobian 讲次前半段。
  - **明确跳过**：三维球腕 6×6 符号雅可比分块化简技巧与三维伴随矩阵 $\operatorname{Ad}_{T_{sb}}$ 的完整李代数证明（留到 `MS08` 专门精讲）。
- **验收标准**：随机 100 组 $q$，解析 `jacobian(q)` 与中心差分误差 `< 1e-8`，与 `mj_jacSite` 前两行误差 `< 1e-8`（记住调 `mj_jacSite` 前必调 `mj_kinematics`！）。

### O2. 奇异性分析 $\det J = l_1 l_2 \sin q_2$ 与四个基本子空间（0.75h）

- **学习目标**：
  - 利用三角差角恒等式三行证出 $\det J(q) = l_1 l_2 \sin q_2$，并从几何刚体旋转解释为什么行列式完全独立于基座肩关节角 $q_1$（$J(q_1, q_2) = R_z(q_1) J(0, q_2)$）。
  - 将 Gilbert Strang 线性代数四个基本子空间映射到机械臂物理实体：列空间 $\operatorname{Im}(J)$（瞬时可达末端速度方向）、零空间 $\ker(J)$（末端不动关节自运动）、行空间 $\operatorname{Im}(J^T)$（电机有效出力子空间）、左零空间 $\ker(J^T) = \operatorname{Im}(J)^\perp$（**连杆骨骼结构硬顶死点方向**）。
- **阅读材料与推荐理由**：
  - **主读**：MR Ch.5 §5.3（Singularity Analysis），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)；Craig Ch.5 §5.8（Singularities）。
  - **明确跳过**：并联闭链机构（Stewart 平台 / Delta 臂）的约束雅可比奇异分类（MR §5.5，不在本串联臂课程主线内）。
- **验收标准**：给定任意奇异位形 $(q_1, 0)$ 或 $(q_1, \pi)$，脱稿写出 $\operatorname{Im}(J)$ 与 $\ker(J^T)$ 的单位基向量。

### O3. 虚功原理与静力学对偶 $\tau = J(q)^T F$（0.75h）

- **学习目标**：
  - 从准静态无摩擦虚功守恒 $\delta W = \tau^T \delta q - F^T \delta x = 0$（对任意虚位移 $\delta q$ 成立）一行导出 $\tau = J(q)^T F$。
  - **严格区分工程正负号语义**：分清“控制指令让机械臂末端向环境主动施力 $F_{\text{cmd}}$ 所需电机力矩 $\tau = +J^T F_{\text{cmd}}$”（`MS07` OSC 虚拟墙公式）与“外部环境向末端施加扰动力 $F_{\text{ext}}$ 时维持静平衡所需电机抗衡力矩 $\tau_{\text{hold}} = -J^T F_{\text{ext}}$”之间的正负号对应。
- **阅读材料与推荐理由**：
  - **主读**：MR Ch.5 §5.2（Statics of Open Chains），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)；Craig Ch.5 §5.9（Static Forces in Manipulators）。理由：两书分别从功率守恒 $\tau^T \dot q = \mathcal{F}^T \mathcal{V}$ 与逐连杆牛顿-欧拉静力递推给出证明，双视角互证可彻底焊死符号直觉。
- **验收标准**：对桌面真机参数 $l_1=0.20\text{ m}, l_2=0.15\text{ m}$，口算 $q=(0, 0)$ 伸直态承受 $20\text{ N}$ 径向力与切向力时的电机力矩，并在 MuJoCo 中复现。

### O4. SVD 谱结构、「速度椭圆 ↔ 力椭圆」正交对偶与各向同性设计（1.00h）

- **学习目标**：
  - 对 $J = U\Sigma V^T$ 严格推导：单位关节速度球 $\|\dot q\|_2 \le 1$ 映射为任务空间速度椭圆 $\sum_i (u_i^T \dot x / \sigma_i)^2 \le 1$（半轴 $\sigma_i$）；单位关节力矩球 $\|\tau\|_2 \le 1$ 映射为任务空间出力椭圆 $\sum_i (u_i^T F / \sigma_i^{-1})^2 \le 1$（半轴 $1/\sigma_i$）。
  - 吃透**长短轴正交翻转铁律**：最敏捷的速度主轴 $u_1$（对应最大奇异值 $\sigma_1$）必然是最虚弱的出力短轴（$1/\sigma_1$）；奇异退化方向 $\sigma_2 \to 0$ 速度归零，出力半轴 $1/\sigma_2 \to \infty$ 撑爆为无限长平行带。
  - **独立推导出经典机构学明珠——各向同性（Isotropic）2R 机械臂设计准则**：破除“等长连杆 $90^\circ$ 各向同性”的错觉（实为黄金分割条件数 $\kappa = \phi^2 \approx 2.618$），由 $J^T J = c I_2$ 解出唯一严格各向同性条件 $l_1 / l_2 = \sqrt{2}$ 且 $q_2 = \pm 3\pi/4$。
- **阅读材料与推荐理由**：
  - **主读**：MR Ch.5 §5.4（Manipulability：Velocity and Force Ellipsoids），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)。理由：MR 用二次型矩阵 $(JJ^T)^{-1}$ 与 $JJ^T$ 对称对比速度椭圆与力椭圆，记号极度干净，非常适合有凸优化功底的读者一气呵成读完。
  - **拓展经典文献**：Salisbury & Craig (1982), *"Articulated Hands: Force Control and Kinematic Issues"*（提出条件数 $\kappa(J) = 1$ 各向同性机构优化准则的开山之作，按标题检索了解背景即可）。
  - **视频**：[Northwestern MR 官网](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) Ch.5.4 Manipulability Lightboard 视频。
- **验收标准**：成功绘制 `ms02_ellipsoid_duality.png`，图中力椭圆与速度椭圆主轴肉眼可见严格正交且长短互易；手算通过等长 $90^\circ$ 位形的奇异值 $\phi$ 与 $\phi^{-1}$。

### O5. Yoshikawa 可操作度 $w(q)$ 盲区与 14-bit 编码器噪声传播（0.75h）

- **学习目标**：
  - 掌握 Yoshikawa 可操作度 $w(q) = \sqrt{\det(J J^T)} = \prod_i \sigma_i$，理解其正比于速度椭圆体积/面积的几何意义，同时清醒认识其三大工程局限（掩盖条件数病态、$\ell_2$ 球失配真实电机独立转矩盒约束 $\|\tau\|_\infty \le \tau_{\max}$、三维 $SE(3)$ 线速度/角速度量纲混合非不变性）。
  - 推导关节编码器误差一阶传播 $\delta x \approx J(q)\delta q$ 与随机协方差映射 $\Sigma_x = J(q)\Sigma_q J(q)^T$。
  - **破除奇异点误差反直觉迷思**：搞清楚为什么接近伸直奇异点（$q_2 \to 0$）时，**正向**编码器位置量化误差上界 $\|J\delta q\|_2 \le \sigma_1 \epsilon_q$ 仅温和增大约 $38\%$（绝不爆炸！），而真正以 $1/\sin q_2$ 灾难性发散的是椭圆长短轴比 $\kappa(J)$ 与**逆向**笛卡尔反馈修正量 $\delta q = J^{-1}\delta x$！
- **阅读材料与推荐理由**：
  - **主读原始论文**：[Yoshikawa (1985), *Manipulability of Robotic Mechanisms*](https://tsuneo-yoshikawa.my.coocan.jp/PDF-of-Papers/1985-EP2.pdf)（The International Journal of Robotics Research，全文仅 7 页，推导清澈见底，必读经典原文！）。
  - **对照**：本目录 [notes.md](notes.md) §5（`DM-J4310` `14-bit` 磁编量化协方差与正逆误差传播专题）。
- **验收标准**：定量算出 `14-bit` 编码器在 $q=(0,\pi/2)$ 与 $q=(0,0.05)$ 处的末端定位精度微米级数值及逆向噪声放大倍数。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 实验 A：近奇异径向硬抗 vs 切向爆表（`DM-J4310` 过载边界预演）
1. **Predict（先手算预测）**：取 $l_1 = 0.20\text{ m},\ l_2 = 0.15\text{ m}$，将手臂摆在近全伸直位形 $q = (0,\ 0.02\text{ rad})$（偏离死点仅 $1.15^\circ$）。手算预测：
   - 沿水平径向 $+x$ 挂一个 $2\text{ kg}$ 重物拉拽（约 $F_x = 20\text{ N}$）时，肩关节电机 `J1` 需要出多少 $\text{N·m}$ 的力矩？
   - 改为沿竖直切向 $+y$ 施加同样的 $20\text{ N}$ 外力时，肩关节电机 `J1` 需要出多少 $\text{N·m}$ 的力矩？对照达妙 `DM-J4310-2EC` 的**额定连续转矩 `3.5 N·m`**，哪一个工况会让电机迅速发热过载保护？两者肩关节负担相差多少倍？
2. **Poke（MuJoCo 交互实测）**：打开你的 MuJoCo 交互脚本，锁定关节在 $(0, 0.02)$，用 `Ctrl + 右键` 分别水平往外拽与垂直往上拽末端红球，观察终端实时滚动的 `tau = J.T @ F` 柱状条——感受“骨骼承力零能耗”与“长力臂切向瞬间顶满电机红线”的震撼对比（这正是人类提重物时手臂自然伸直下垂、绝不平举半屈肘的生物力学本质！）。

### 实验 B：14-bit 编码器蒙特卡洛散点云与误差椭圆同屏验证
1. **Predict（先预测散点形状）**：在 $q_B = (0, 0.05\text{ rad})$ 处，向两个关节角独立注入均匀分布在 $[-\Delta q/2, +\Delta q/2]$（$\Delta q = 2\pi / 2^{14}$）内的 5,000 组量化噪声样本，经精确非线性 `fk(q + dq)` 投射到笛卡尔平面。预测这团散点云是沿径向（$x$ 轴）拉长，还是沿切向（$y$ 轴）拉长成一个近乎扁平的薄片？它的外包络形状与 $2\times 2$ 矩阵球映射椭圆有什么细微差别（提示：平行四边形 Zonotope vs 椭圆）？
2. **Poke（绘图验证）**：跑出散点图叠加上解析误差椭圆 $\Sigma_x = J \Sigma_q J^T$，亲眼看到在近伸直态下径向不确定度坍缩到亚微米级（甚至出现二阶圆弧弯曲 `banana distribution`），而切向散布宽达百微米级。

---

### MS02 通关验收 Checklist

- [ ] **解析雅可比与有限差分对账**：随机 100 组 $q$ 满足 `norm(J_ana - J_fd, 'fro') < 1e-6`（双精度中心差分典型值 `< 1e-9`）
- [ ] **跨引擎黄金对账**：`Planar2R.jacobian(q)` 与 MuJoCo `mj_jacSite`（及 `Pinocchio` 或 `ModernRobotics` 转换后点雅可比）误差 `< 1e-8`
- [ ] **对偶图谱生成**：输出 `ms02_ellipsoid_duality.png`（含正交态、近奇异态、$\kappa=1$ 各向同性态的速度/力/误差椭圆）与 `ms02_manipulability_map.png`
- [ ] **MuJoCo 奇异施力验证**：完成近伸直态径向/切向施力对比实验，数据与手算 $\tau = J^T F$ 完全吻合
- [ ] **闭卷自测达标**：独立完成 [exam.md](exam.md)（限时 75–90 分钟），对照 [sol.md](sol.md) 批改得分 **≥ 80 分**（最低准入线 ≥ 75 分）
