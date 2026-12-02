# Milestone 9 考题集：操作空间动力学、动力学一致零空间与三维 6D 柔顺阻抗控制

> 配套学习目标见 [README.md](README.md)，核心讲义见 [notes.md](notes.md)；**参考答案与评分要点见 [sol.md](sol.md)——请先闭卷独立手推做题，再核对答案。**
> 全卷 8 题共 **100 分**，建议**限时 90 分钟闭卷自测**，≥ 75 分达标。
> 题目融合 Lynch & Park《Modern Robotics》Ch.8/Ch.11 风格、Stanford CS 223A / CS 327A（Oussama Khatib）操作空间控制经典考题及 `MuJoCo` / 7 轴 `OpenArm` 工程实战排错题。全卷统一采用 MR 六维旋量顺序 $\mathcal{V} = [\omega;\ v]$、$\mathcal{F} = [m;\ f]$。

## 出题总览

| 题号 | 分值 | 对应子目标 | 类型 | 风格来源 |
| :--- | --: | :--- | :--- | :--- |
| Q1 | 12 | `O1+O2` | 严格证明 | Khatib (1987) / Modern Robotics Ch.8 |
| Q2 | 14 | `O2` | 证明+机理分析 | Stanford CS 223A / Khatib 零空间专题 |
| Q3 | 16 | `O2` | 完整数值计算 | Stanford CS 327A 冗余动力学改编 |
| Q4 | 14 | `O3` | 证明+三维计算 | Modern Robotics Ch.3/Ch.11 + Caccavale (1999) |
| Q5 | 14 | `O4` | 三维静力学计算 | 7 轴 `OpenArm` 偏心载荷工程题 |
| Q6 | 10 | `O2` | 奇异极限+计算 | 操作空间正则化工程分析 |
| Q7 | 10 | `O4` | 代码排错+定量预测 | `MuJoCo` C/Python 动力学接口实战 |
| Q8 | 10 | `O3+O5` | 架构权衡分析 | 现代 VLA / 具身底层柔顺控制设计 |

---

## Q1. 操作空间惯量 $\Lambda(q)$ 与动力学一致广义逆 $\bar J(q)$ 的变分证明（12 分，O1+O2）

**题目**

设 $n$ 自由度串联机械臂的质量矩阵 $M(q) \in \mathbb{R}^{n\times n}$ 对称正定（$M(q) = M(q)^T \succ 0$），任务空间雅可比 $J(q) \in \mathbb{R}^{m\times n}$（$m < n$）在当前位形行满秩（$\operatorname{rank}(J(q)) = m$）。定义操作空间惯量矩阵与动力学一致广义逆为：

$$
\Lambda(q) = \big(J(q) M(q)^{-1} J(q)^T\big)^{-1}, \qquad \bar J(q) = M(q)^{-1} J(q)^T \Lambda(q)
$$

1. 证明矩阵 $J(q) M(q)^{-1} J(q)^T \in \mathbb{R}^{m\times m}$ 必对称正定（从而 $\Lambda(q)$ 存在且对称正定），并验证右逆恒等式 $J(q)\bar J(q) = I_m$。
2. 给定任务空间期望速度 $v \in \mathbb{R}^m$，构造带等式约束的瞬时动能最小化问题：
   $$
   \min_{\dot q \in \mathbb{R}^n}\ \frac{1}{2}\dot q^T M(q)\dot q \qquad \text{s.t.} \qquad J(q)\dot q = v
   $$
   利用拉格朗日乘子法（KKT 条件）严格证明：$\dot q^* = \bar J(q) v$ 是该问题的唯一全局最优解，并求出对应的最小动能值 $\mathcal{K}^*(v)$，说明这赋予了 $\Lambda(q)$ 怎样的物理意义。

**出题意图**

从你最熟悉的凸二次规划（QP）对偶视角切入操作空间动力学，一次性打通 $M(q) \succ 0$、$\Lambda(q)$ 可逆性与 $\bar J(q)$ 的能量最优物理本质——避免把 $\bar J(q)$ 当成死记硬背的矩阵凑项公式。

---

## Q2. 力矩零空间无扰动定理证明：$\bar J(q)$ vs 运动学伪逆 $J^\dagger(q)$（14 分，O2）

**题目**

考虑自由空间多刚体动力学 $M(q)\ddot q + c(q, \dot q) + g(q) = \tau$，在重力与科氏力已理想补偿且当前 $\dot q = 0$ 的瞬态下，关节加速度满足 $\ddot q = M(q)^{-1}\tau$，任务空间瞬时加速度为 $\ddot x = J(q)\ddot q$（设 $J \in \mathbb{R}^{m\times n}$ 行满秩，$m < n$）。

1. 若次级姿态调节力矩 $\tau_0 \in \mathbb{R}^n$ 通过动力学一致力矩投影算子 $N_\tau(q) = I_n - J(q)^T \bar J(q)^T$ 注入（即 $\tau_{\text{null}} = N_\tau(q)\tau_0$），严格证明：
   - $N_\tau(q)$ 是幂等投影算子（$N_\tau^2 = N_\tau$）；
   - 对**任意** $\tau_0 \in \mathbb{R}^n$，其产生的任务空间瞬时加速度严格满足 $\ddot x_{\text{null}} = J(q) M(q)^{-1} \tau_{\text{null}} = 0$。
2. 某工程师直接把 `MS03` 的速度级零空间公式照搬到力矩环，写出两种常见错误代码：
   - **错误写法 A（未转置）**：$\tau_{\text{wrong,A}} = \big(I_n - \bar J(q) J(q)\big)\tau_0$；
   - **错误写法 B（运动学伪逆替代）**：$\tau_{\text{wrong,B}} = \big(I_n - J(q)^T J^\dagger(q)^T\big)\tau_0$，其中 $J^\dagger = J^T(JJ^T)^{-1}$。
   请分别从代数上说明写法 A 为什么连矩阵对称性/子空间结构都是错的，并推导写法 B 产生的任务空间寄生加速度 $\ddot x_{\text{leak}}$ 表达式；指出 $M(q)$ 满足什么极端条件时写法 B 才偶然不产生泄漏，解释为什么真实 7 轴机械臂绝不满足该条件。

**出题意图**

这是冗余力控机械臂面试与实战排错的头号分水岭：彻底区分速度零空间 $I - \bar J J \subset \ker(J)$ 与力矩零空间 $I - J^T\bar J^T \subset \ker(J M^{-1})$ 的对偶转置关系，从代数根源看穿运动学投影如何通过惯量差异把肘部动作泄漏成指尖剧震。

---

## Q3. 冗余系统 $\Lambda(q)$、$\bar J(q)$ 与零空间加速度泄漏精确数值手算（16 分，O2）

**题目**

考虑一个三关节平面冗余系统（$n = 3,\ m = 2$），在某工作位形下的任务雅可比矩阵 $J(q)$ 与关节空间质量矩阵 $M(q)$（近端第 1、2 关节惯量大，远端第 3 腕关节惯量轻）分别为：

$$
J = \begin{bmatrix} 1 & 0 & 1 \\ 0 & 1 & 1 \end{bmatrix}\ (\text{单位：m/rad}), \qquad
M = \begin{bmatrix} 2 & 0 & 0 \\ 0 & 2 & 0 \\ 0 & 0 & 1 \end{bmatrix}\ (\text{单位：kg}\cdot\text{m}^2)
$$

1. 精确手算操作空间惯量矩阵 $\Lambda(q) = (J M^{-1} J^T)^{-1}$ 与动力学一致广义逆 $\bar J(q) = M^{-1} J^T \Lambda(q)$（写出分数或精确小数），并验证 $J\bar J = I_2$。
2. 计算运动学 Moore-Penrose 伪逆 $J^\dagger = J^T(JJ^T)^{-1}$。当期望末端速度为 $v = (1,\ 1)^T\text{ m/s}$ 时，分别计算 $\dot q_{\text{dyn}} = \bar J v$ 与 $\dot q_{\text{kin}} = J^\dagger v$ 及其各自的瞬时动能 $\mathcal{K} = \frac{1}{2}\dot q^T M \dot q$，从物理上解释两者的关节速度分配差异。
3. 设机械臂静止且无主任务指令，现对第 3 关节施加远离限位的次级姿态恢复力矩 $\tau_0 = (0,\ 0,\ 3)^T\text{ N}\cdot\text{m}$：
   - 计算经**运动学零空间**投影后的力矩 $\tau_{\text{kin}} = (I_3 - J^T J^{\dagger T})\tau_0$，并求它激发的真实末端瞬时泄漏加速度 $\ddot x_{\text{leak}} = J M^{-1}\tau_{\text{kin}}$；
   - 计算经**动力学一致零空间**投影后的力矩 $\tau_{\text{dyn}} = (I_3 - J^T \bar J^T)\tau_0$，并求它激发的真实末端瞬时加速度 $\ddot x_{\text{dyn}} = J M^{-1}\tau_{\text{dyn}}$。

**出题意图**

把 Q1、Q2 的抽象矩阵定理落地为精确的一位小数手算对账：亲手算出运动学投影在仅 `3 N·m` 腕部偏置下凭空踹出的末端加速度数值，建立对惯量加权分配与动力学解耦不可磨灭的定量直觉。

---

## Q4. 三维 `SE(3)` 6D 位姿阻抗计算与空间雅可比 $J_s^T$ 错配陷阱（14 分，O3）

**题目**

设 7 轴机械臂末端在世界系 $\{s\}$ 下的当前位姿为 $p = (0.40,\ 0.20,\ 0.30)^T\text{ m}$、当前姿态为绕世界 $Z$ 轴旋转 $+90^\circ$：

$$
R = R_z(\pi/2) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

期望静态目标位姿为 $p_d = (0.45,\ 0.15,\ 0.32)^T\text{ m}$、期望姿态为 $R_d = R_z(\pi/2)\, R_x(\pi/3)$（其中 $R_x(\pi/3)$ 表示绕局部 $X$ 轴旋转 $+60^\circ$）。当前机械臂静止（$\dot q = 0,\ \dot p_d = 0,\ \omega_d = 0$）。在末端世界对齐参考系 `{a}`（`LOCAL_WORLD_ALIGNED`）下设定对角刚度矩阵：

$$
K_p = \operatorname{diag}(400,\ 400,\ 800)\ \text{N/m}, \qquad K_o = \operatorname{diag}(30,\ 30,\ 15)\ \text{N}\cdot\text{m/rad}
$$

1. 证明旋转对数映射的伴随变换性质：对任意 $R, R_d \in SO(3)$（相对转角 $<\pi$），有 $R\operatorname{vee}\!\big(\log(R^T R_d)\big) = \operatorname{vee}\!\big(\log(R_d R^T)\big)$。
2. 计算体坐标系下的轴角姿态误差 $e_{R,b} = \operatorname{vee}(\log(R^T R_d))$、世界轴向姿态误差 $e_{R,w} = R\, e_{R,b}$，以及 `{a}` 系下的完整六维阻抗指令旋量 $\mathcal{F}_a = \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}$（数值保留 4 位小数）。
3. 若编写代码时误将 $\mathcal{F}_a = \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}$ 直接左乘**基座空间雅可比转置** $J_s(q)^T$（即计算 $\tau_{\text{bug}} = J_s(q)^T \mathcal{F}_a$ 而非 $J_a(q)^T \mathcal{F}_a$），请利用 $J_s = \begin{bmatrix} I & 0 \\ [p] & I \end{bmatrix} J_a$ 推导出此时实际作用在末端点 $p$ 上的等效三维力矩 $m_{\text{eff}}$，并代入本题数值算出多出来的寄生力矩向量（保留 2 位小数）。

**出题意图**

检验三维 `SE(3)` 控制中最隐蔽也最致命的坐标架配对铁律：既要熟练计算 `SO(3)` 相对旋转对数误差，又要从虚功/伴随变换定量看清误用 `SpaceJacobian` 为什么会让平移误差凭空拧歪手腕。

---

## Q5. 7 轴机械臂抓取偏心水壶的 6D 静力旋量与关节补偿力矩（14 分，O4）

**题目**

7 轴 `OpenArm` 夹爪水平悬停抓取一把装满水的偏心长嘴水壶，总质量 $m_{\text{load}} = 1.5\text{ kg}$，取重力加速度 $g = 9.8\text{ m/s}^2$（世界系重力方向沿 $-Z_s$）。当前末端工具坐标系 $\{b\}$ 的 $Z_b$ 轴竖直朝下、$X_b$ 轴沿世界 $+X_s$ 朝前，即旋转矩阵为：

$$
R_{sb} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}
$$

在工具体坐标系 $\{b\}$ 中测得水壶总质心相对手腕法兰原点的偏移矢量为 $r_b = (0.12,\ -0.09,\ 0.10)^T\text{ m}$。

1. 求水壶质心相对手腕原点在世界坐标轴向（`{a}` 系）下的偏移矢量 $\vec r = R_{sb} r_b$ 及其水平偏心力臂长度 $\sqrt{r_x^2 + r_y^2}$。
2. 按 MR 旋量顺序 $\mathcal{F} = [m;\ f]$，计算水壶重力施加在手腕原点上的 6D 外载荷静力旋量 $\mathcal{F}_{\text{load}} = \begin{bmatrix} \vec r \times (m_{\text{load}}\vec g) \\ m_{\text{load}}\vec g \end{bmatrix}$，以及机械臂为实现零下垂所需的补偿旋量 $\mathcal{F}_{\text{comp}} = -\mathcal{F}_{\text{load}}$（精确到小数点后 3 位）。
3. 设当前位形下，`{a}` 系雅可比 $J_a(q)$（前 3 行角速度、后 3 行线速度）中第 2 关节（肩俯仰，轴沿 $+Y_s$，距手腕水平后方 $0.45\text{ m}$）、第 4 关节（肘俯仰，轴沿 $+Y_s$，距手腕水平后方 $0.25\text{ m}$）与第 6 关节（腕横滚，轴过手腕原点沿 $+X_s$）对应的列向量分别为：
   $$
   J_{a,2} = \begin{bmatrix} 0 \\ 1 \\ 0 \\ 0 \\ 0 \\ -0.45 \end{bmatrix}, \qquad
   J_{a,4} = \begin{bmatrix} 0 \\ 1 \\ 0 \\ 0 \\ 0 \\ -0.25 \end{bmatrix}, \qquad
   J_{a,6} = \begin{bmatrix} 1 \\ 0 \\ 0 \\ 0 \\ 0 \\ 0 \end{bmatrix}
   $$
   利用 $\Delta\tau_i = J_{a,i}^T \mathcal{F}_{\text{comp}}$ 计算这三个关节所需叠加的静态补偿力矩，并用初等静力学“总水平力臂 $\times$ 重力”独立复核你的计算结果。

**出题意图**

把抽象六维旋量静力学与朴素物理力臂直觉严丝合缝地统一起来：验证在任意三维偏心抓取下，$\tau = -J_a^T \mathcal{F}_{\text{load}}$ 如何自动合成平移托举力与抗倾覆扭矩。

---

## Q6. 近奇异位形下 $\Lambda(q)$ 的退化极限与阻尼正则化 $\Lambda_\lambda(q)$（10 分，O2）

**题目**

考虑二自由度平面局部切片（$n=2, m=2$），当机械臂接近伸直奇异位形时，质量矩阵与任务雅可比分别为：

$$
M = \begin{bmatrix} 2.0 & 0 \\ 0 & 0.5 \end{bmatrix}\ \text{kg}\cdot\text{m}^2, \qquad
J(\epsilon) = \begin{bmatrix} 1.0 & 0 \\ 0 & \epsilon \end{bmatrix}\ \text{m/rad}\quad (\epsilon > 0\text{ 为奇异邻域小量})
$$

1. 推导无阻尼操作空间惯量矩阵 $\Lambda(\epsilon) = (J(\epsilon) M^{-1} J(\epsilon)^T)^{-1}$ 的解析对角表达式；分析当 $\epsilon \to 0^+$ 时两个方向有效质量 $\Lambda_{11}, \Lambda_{22}$ 的极限，并解释为什么奇异方向有效质量趋于无穷大在物理上是合理的，但在全动力学解耦控制律 $\mathcal{F} = \Lambda(\epsilon)\ddot x_{\text{cmd}}$ 中却会引发数值灾难。
2. 引入阻尼正则化 $\Lambda_\lambda(\epsilon) = \big(J(\epsilon) M^{-1} J(\epsilon)^T + \lambda^2 I_2\big)^{-1}$。取 $\epsilon = 0.02$、$\lambda = 0.10$，计算无阻尼 $\Lambda(0.02)$ 与阻尼版 $\Lambda_\lambda(0.02)$ 的具体数值（保留 2 位小数）及两者的矩阵条件数 $\kappa(\cdot) = \lambda_{\max}/\lambda_{\min}$。

**出题意图**

澄清一个极易混淆的物理与数值悖论：运动学伪逆 $J^{-1}$ 发散对应“无穷大关节速度”，而操作空间惯量 $\Lambda(q)$ 发散对应“刚体骨骼轴向无穷大表观质量”——理解 $\Lambda_\lambda(q)$ 如何把条件数压缩两个数量级以上。

---

## Q7. `MuJoCo` 7 轴 OSC 控制器代码排错与首帧动力学预测（10 分，O4）

**题目**

某同学在 `MuJoCo` 中为 7 轴 `OpenArm`（`nv = 7`）编写了一段纯重力补偿 + 6D 阻抗控制代码，刚取消仿真暂停键，机械臂瞬间以极大加速度向下猛砸穿透桌面并报维度异常（假设先把第 4 行改通编译后运行）：

```python
def step_osc_buggy(model, data, site_id, f_cmd, m_cmd):
    # Bug 候选区：
    M = data.qM.reshape(model.nv, model.nv)          # Line A
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    J = np.vstack([jacp, jacr])                      # Line B
    wrench_mr = np.concatenate([m_cmd, f_cmd])       # Line C: [m_x, m_y, m_z, f_x, f_y, f_z]
    tau = J.T @ wrench_mr - data.qfrc_bias           # Line D
    data.ctrl[:] = tau
```

1. 逐一揪出上述代码中的 **3 处严重 Bug**，说明每一处的底层出错原因，并写出正确的替换代码。
2. 针对 `Line D` 的符号错误：设机械臂初始水平静止（$\dot q = 0$），且令 `f_cmd = 0, m_cmd = 0`。写出此时 `MuJoCo` 前向动力学求解的关节角加速度 $\ddot q(0)$ 与真实重力矩 $g(q)$ 的关系式，并求出第一帧末端竖直方向的瞬时加速度（以重力加速度 $g = 9.81\text{ m/s}^2$ 表示）。

**出题意图**

全部来自真实 `MuJoCo` 新手踩坑率最高的三处代码现场：稀疏压缩质量矩阵 `qM`、平移/旋转雅可比堆叠错位、以及把方程左端偏置力 `-data.qfrc_bias` 当重力补偿导致双倍重力加速砸台。

---

## Q8. 具身控制架构辨析：无惯量重塑刚度型 OSC vs 全反馈线性化计算力矩法（10 分，O3+O5）

**题目**

在为 `MS10` 视觉运动策略（如 `50 Hz` 输出目标位姿块的 ACT / Diffusion Policy / $\pi_0$）设计 `1 kHz` 底层 `SE(3)` 跟踪器时，有两种经典控制律方案：

- **方案 I（全动力学惯量重塑 OSC）**：
  $$\tau_{\text{I}} = J_a^T \hat\Lambda(q)\big(\ddot x_d + K_x e_x + D_x \dot e_x\big) + J_a^T \hat\mu(q,\dot q) + \hat g(q)$$
- **方案 II（无源刚度映射 + 重力前馈 + $\bar J$ 零空间投影）**：
  $$\tau_{\text{II}} = J_a^T \big(K_x e_x + D_x \dot e_x\big) + \hat c(q,\dot q) + \hat g(q) + \big(I - J_a^T \bar J_a^T\big)\tau_0$$

请从以下三个工程维度深入对比两套方案，说明为什么现代具身智能真机几乎一致选择 **方案 II**：
1. **未知刚性环境接触与力传感器依赖**（当末端在未安装手腕六维力传感器、且估计质量矩阵存在 $\pm 20\%$ 误差时撞上坚硬桌面，无源性 Passivity 如何表现？）；
2. **对上层神经网络 `20–50 Hz` 离散目标跳变（非光滑 $\ddot x_d$）的容忍度**；
3. **方案 II 既然在主任务放弃了乘 $\hat\Lambda(q)$，为什么在冗余零空间项中仍然值得保留 $\bar J_a(q)$？**

**出题意图**

作为连接古典机器人动力学（`MS09`）与现代具身策略学习（`MS10`）的收官压轴思考题，考察在模型不确定性、无六维力传感器低成本硬件与神经网络离散动作块输入下的系统级控制架构判断力。
