# Milestone 9：MuJoCo 7 轴 OpenArm 三维 6D 全姿态柔顺阻抗控制、操作空间动力学 Λ(q) 与动力学一致零空间投影

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第三幕 `MS09`（约 5h）的理论、工程实现与验收展开。
> 核心公式速查与深度讲义见 [notes.md](notes.md)；配套考题见 [exam.md](exam.md)（100 分制，不含答案），手算验算答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone 后，你将在案头主力机 `clarkmac-mini`（macOS 原生 `MuJoCo` + `Pinocchio`）上点亮**现代通用 7 轴人形力控臂的终极底层控制脊髓**：

1. **7 轴 `OpenArm` 三维 6D 全位姿轨迹跟踪**：加载开源 [`OpenArm`](https://github.com/enactic/openarm) 7-DoF 模型，无需任何关节空间逆运动学（Zero Joint-IK），直接由 `1 kHz` 三维 `SE(3)` 操作空间阻抗控制器驱动夹爪末端在三维空间匀速描画半径 $R_{\text{traj}} = 0.12\text{ m}$、频率 $0.5\text{ Hz}$ 的空间圆轨迹，同时将工具坐标系 $Z_b$ 轴死死锁定竖直朝下（姿态稳态跟踪误差 `< 1.5°`，位置稳态跟踪误差 `< 4 mm`）。
2. **全臂柔顺抗冲击（Mouse Impulse Perturbation）**：在 `MuJoCo` 交互视口中按住 `Ctrl + 右键` 对手腕或大臂施加瞬时 `15–25 N` 脉冲外力拉拽时，机械臂像人类手臂一样顺从退让、无力矩尖峰震颤，松开鼠标后沿临界阻尼流形在 `0.4 s` 内丝滑回弹至目标 6D 轨迹。
3. **动力学一致零空间避障摆肘（Zero Task-Acceleration Leakage）**：在桌面上放置虚拟障碍球（或给第 3/4 关节注入正弦姿态偏置力矩 $\tau_0$），通过 Khatib **动力学一致广义逆** $\bar J(q) = M(q)^{-1} J(q)^T \Lambda(q)$ 构造力矩零空间投影算子 $N^T(q) = I - J(q)^T \bar J(q)^T$，使肘部大幅度主动避让障碍的同时，指尖不发生惯性耦合抖动（自由空间解耦测试下瞬时任务空间寄生加速度 $\|\ddot x_{\text{null}}\|_2 < 10^{-6}\text{ m/s}^2$，显著优于几何伪逆 $I - J^T J^{\dagger T}$）。
4. **直通具身智能（Embodied AI）的执行器契约**：你将彻底看懂为什么 Physical Intelligence [`openpi`](https://github.com/Physical-Intelligence/openpi)（$\pi_0$）、Diffusion Policy 与 ACT 的神经网络从不直接输出 `1 kHz` 电机电流，而是以 `20–50 Hz` 吐出三维目标位姿块 $(p_d, R_d)$ 喂给本节写出的 6D `SE(3)` 阻抗控制器——**上层生成式大模型负责多模态语义与几何规划，本节的 6D OSC + 零空间投影负责物理无源性（Passivity）、接触顺应与毫秒级抗扰**。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["MS03: 运动学伪逆 J† · 速度级零空间 I - J#J"] --> D["动力学一致广义逆 J̄(q) · 力矩零空间 I - JᵀJ̄ᵀ"]
    B["MS07: 平面 2D OSC · τ = Jᵀ(Kx·ex + Dx·ėx) + g(q)"] --> E["三维 6D SE(3) 位姿阻抗 · Kp(pd - p) + Ko·R·vee(log(RᵀRd))"]
    C["MS08: SO(3) 对数映射 · Space Js vs Body Jb vs Ja"] --> E
    F["多刚体动力学方程 · M(q)q̈ + c(q,q̇) + g(q) = τ + JᵀFext"] --> G["操作空间有效惯量 · Λ(q) = (J M⁻¹ Jᵀ)⁻¹"]
    G --> D
    F --> H["RNEA / CRBA 高效求解 · Pinocchio 与 MuJoCo mj_fullM / qfrc_bias"]
    D --> I["7轴 OpenArm 1kHz 闭环控制器 · 6D 柔顺跟踪 + 偏心补偿 + 零空间避障"]
    E --> I
    H --> I
    I --> J["MS10: Visuomotor Policy · 50Hz Action Chunking 底层接口"]
```

依赖铁律：**先验证 `MuJoCo` 的 `qfrc_bias` 零刚度失重悬停（排除正负号陷阱）→ 再对齐 `LOCAL_WORLD_ALIGNED` 雅可比与 6D 弹簧阻尼旋量顺序 → 最后挂载 $\Lambda(q)$ 与 $\bar J(q)$ 力矩零空间投影**。切勿在重力补偿与旋量轴序未过单测前直接联调 7 轴全闭环。

---

## 2. 教学大纲与子目标总览（合计 5.0h）

| # | 子目标 | 学时 | 核心产出 | 验收标准 |
| :--- | :--- | --: | :--- | :--- |
| `O1` | 多刚体动力学结构与 RNEA/CRBA | `1.0h` | [notes.md](notes.md) §1 推导复核 | 理解 $M(q) \succ 0$ 黎曼度量物理根源、QDD 反射惯量对条件数的改善，以及 $O(n)$ RNEA 与 $O(n^2)$ CRBA 分工 |
| `O2` | 操作空间惯量 $\Lambda(q)$ 与动力学一致广义逆 $\bar J(q)$ | `1.25h` | `operational_space.py`（`lambda_matrix`, `dyn_pinv`, `nullspace_torque_proj`） | 随机位形满足 $\|J\bar J - I_6\|_F < 10^{-10}$，且力矩零空间瞬时任务加速度 $\|J M^{-1} N^T \tau_0\|_2 < 10^{-10}$ |
| `O3` | 三维 6D `SE(3)` 位姿柔顺阻抗与坐标架配对 | `1.25h` | `impedance.py`（`se3_pose_impedance`） | 严格配对 `LOCAL_WORLD_ALIGNED` 雅可比 $J_a$ 与世界轴向旋量 $[m_{\text{cmd}}; f_{\text{cmd}}]$，与体坐标形式数值等价 `< 1e-10` |
| `O4` | 偏心负载 6D 静力补偿与 `MuJoCo` 动力学接口防坑 | `0.75h` | `payload_comp.py` + `mujoco_dyn_bridge.py` | 正确调用 `mj_fullM` 与 `+data.qfrc_bias`；挂载 `1.5 kg` 偏心负载静态位置下垂显著消除 |
| `O5` | 7 轴 `OpenArm` 空间画圆 + 零空间避障联调 | `0.75h` | `sim/openarm_6d_osc.py` + `tests/test_ms09_osc.py` | 空间圆弧跟踪 + 锁死 $Z_b$ 朝下 + 鼠标脉冲推拉柔顺回弹 + `pytest` 黄金对账全绿 |

---

## 3. 各理论模块学习目标与必读材料详解

### `O1`. 多刚体拉格朗日动力学与 RNEA / CRBA 算法分工（1.0h）

**学习目标**：你有深厚的凸优化与 MPC 功底，无需重推冗长的欧拉-拉格朗日偏导链条，请直接从**流形上的动能黎曼度量**与**计算复杂度结构**切入多刚体方程：

$$
M(q)\ddot q + c(q, \dot q) + g(q) = \tau + J(q)^T \mathcal{F}_{\text{ext}}
$$

- **对称正定质量矩阵 $M(q) = M(q)^T \succ 0$**：由总动能 $\mathcal{K}(q, \dot q) = \frac{1}{2}\dot q^T M(q)\dot q > 0$（$\forall \dot q \neq 0$）严格保证。重点衔接 `MS04` 硬件直觉：对于达妙 `DM-J4310` 等准直驱（QDD）电机，转子反射惯量 $N_i^2 I_{m,i}$ 直接叠加在 $M(q)$ 对角元上——适度的反射惯量既为 $M(q)$ 提供一致正定下界（改善小腕部连杆导致的病态条件数 $\kappa(M)$），又远小于传统谐波减速器（$N=100$ 时 $M(q)$ 退化为近似恒定对角阵，但也彻底丧失了反向可驱性与碰撞透明性）。
- **无源性（Passivity）与科氏矩阵斜对称性**：写成 $c(q, \dot q) = C(q, \dot q)\dot q$（按 Christoffel 符号构造）时，$\dot M(q) - 2C(q, \dot q)$ 为反对称矩阵，满足 $x^T(\dot M - 2C)x = 0$。这正是无惯量重塑型 `SE(3)` 阻抗控制器无需精确知道 $C(q,\dot q)$ 也能保证闭环李雅普诺夫渐近稳定的物理地基。
- **算法分工（拒绝符号展开求导！）**：7 轴机械臂的符号版 $M(q)$ 展开有数万项三角函数，现代工程绝不用符号求导，而是采用递推刚体动力学算法：
  - **RNEA（Recursive Newton-Euler Algorithm，$O(n)$）**：给定 $(q, \dot q, \ddot q_{\text{ref}})$，前向递推速度/加速度、反向递推内力旋量，单次 $O(n)$ 算出逆动力学偏置项 $h(q, \dot q) = c(q, \dot q) + g(q)$（对应 `Pinocchio` 的 `pin.rnea(model, data, q, v, np.zeros(nv))` 与 `MuJoCo` 的 `data.qfrc_bias`）。
  - **CRBA（Composite Rigid Body Algorithm，$O(n^2)$）**：把子树看作复合刚体，高效组装稠密对称正定矩阵 $M(q)$（对应 `pin.crba` 与 `MuJoCo` 内部 `data.qM` + `mj_fullM`）。

**必读材料与取舍**：
- **主读**：MR Ch.8 §8.1–§8.3（拉格朗日方程、$M(q)$ 构造与 Christoffel 符号斜对称证明）及 §8.4–§8.6（单刚体空间惯量矩阵 $\mathcal{G}_b$ 与 Newton-Euler 递推 RNEA），见本地 `../books/Modern Robotics.pdf`。*(你熟悉变分法，§8.1 过一遍记号即可，重点精读 §8.2 的多连杆结构性质与 §8.5 的旋量版 RNEA。)*
- **进阶参考**：Roy Featherstone (2008), *[Rigid Body Dynamics Algorithms](https://link.springer.com/book/10.1007/978-1-4899-7560-7)* (Springer) Ch.5 (RNEA) & Ch.6 (CRBA) —— 了解 [`Pinocchio`](https://github.com/stack-of-tasks/pinocchio) 与 [`MuJoCo`](https://github.com/google-deepmind/mujoco) 底层 C/C++ 内核的工业标准实现，只看算法输入输出契约与复杂度，无需手写空间代数底层。

---

### `O2`. 操作空间动力学 $\Lambda(q)$ 与动力学一致广义逆 $\bar J(q)$（1.25h）

**学习目标**：打通从关节空间动力学到任务空间（笛卡尔/操作空间）动力学的桥梁，彻底搞懂为什么冗余力控臂不能直接套用 `MS03` 的运动学 Moore-Penrose 伪逆 $J^\dagger$。

- **操作空间有效惯量矩阵 $\Lambda(q) = \left(J(q) M(q)^{-1} J(q)^T\right)^{-1}$**：回答一个极具物理画面感的问题——**当你拿一把锤子在末端沿单位方向 $\hat u$ 敲击机械臂指尖时，你在指尖感受到的等效质量是多少？** 答案是 $(\hat u^T \Lambda(q)^{-1} \hat u)^{-1}$！接近伸直奇异位形时，径向表观质量趋于 $+\infty$（骨架硬顶）。
- **动力学一致广义逆 $\bar J(q) = M(q)^{-1} J(q)^T \Lambda(q)$**：
  1. 速度级意义：在满足 $J(q)\dot q = v$ 的无穷多组冗余关节速度中，$\dot q^* = \bar J(q) v$ 是**唯一最小化瞬时动能 $\frac{1}{2}\dot q^T M(q)\dot q$** 的加权最小范数解（自动多调动轻巧手腕、少折腾沉重肩肘）。
  2. 力矩级意义（**全章最核心考点**）：冗余机械臂的次级力矩（避障、远离关节限位、保持舒适肘高）通过 $\tau_{\text{null}} = \left(I - J^T \bar J^T\right)\tau_0$ 注入时，产生的瞬时末端加速度 $\ddot x_{\text{null}} = J M^{-1} \tau_{\text{null}} \equiv 0$！反之，若误用运动学零空间投影 $\left(I - J^T J^{\dagger T}\right)\tau_0$，由于真实机械臂 $M(q) \neq cI$（肩部惯量比腕部大一到两个数量级且含非对角耦合项），$M^{-1}$ 会将零空间力矩扭出 $\ker(J)$，导致肘部一动就把末端轨迹踢歪！
- **奇异鲁棒阻尼化**：当 7 轴臂逼近运动学奇异面（$\sigma_{\min}(J) \to 0$）时，$J M^{-1} J^T$ 病态不可逆，工程实现采用 Tikhonov 阻尼正则化 $\Lambda_\lambda(q) = \left(J M^{-1} J^T + \lambda^2 I\right)^{-1}$。

**必读材料**：
- **主读 1**：MR Ch.8 §8.8（Task-Space Dynamics），本地 `../books/Modern Robotics.pdf`。简洁给出 $\Lambda(q)\ddot x + \eta(q,\dot q) = \mathcal{F}$ 的推导框架。
- **主读 2（奠基经典论文）**：Oussama Khatib (1987), *"A Unified Approach for Motion and Force Control of Robot Manipulators: The Operational Space Formulation"*, IEEE Journal on Robotics and Automation, Vol. RA-3, No. 1, pp. 43–53（按完整标题检索阅读，重点精读 Section II 操作空间方程与 Appendix 中广义逆唯一定理的证明——证明仅半页纸，堪称机器人学史上最优雅的线性代数推导之一）。
- **视频辅读**：[Stanford SEE CS223A](https://see.stanford.edu/Course/CS223A)（Khatib 本人亲授 Operational Space Control 讲次）。

---

### `O3`. 三维 6D `SE(3)` 位姿柔顺阻抗与坐标架严格配对（1.25h）

**学习目标**：将 `MS07` 的二维平移弹簧与 `MS08` 的 `SO(3)` 李代数姿态误差融合为完整 6D 空间柔顺控制器，并消灭**旋转误差坐标架与雅可比参考系错位**这一头号工程杀手。

在末端原点与世界坐标轴平行的混合参考系 $\{a\}$（即 `Pinocchio` 的 `LOCAL_WORLD_ALIGNED`、或 `MuJoCo` 在末端 `site_xpos` 处求出的几何雅可比 $J_a(q) = \begin{bmatrix} J_\omega \\ J_v \end{bmatrix}$）下，6D 阻抗指令力旋量（沿用 MR 旋量顺序 $\mathcal{F}_a = [m_{\text{cmd}};\ f_{\text{cmd}}]$）为：

$$
\mathcal{F}_a = \begin{bmatrix} m_{\text{cmd}} \\ f_{\text{cmd}} \end{bmatrix}
= \begin{bmatrix}
K_o \, R \operatorname{vee}\!\big(\log(R^T R_d)\big) + D_o (\omega_d - \omega) \\
K_p (p_d - p) + D_p (\dot p_d - \dot p)
\end{bmatrix}
$$

总关节控制力矩（无惯量重塑刚度型 + 动力学前馈 + 动力学一致零空间姿态调节）：

$$
\tau = J_a(q)^T \mathcal{F}_a + \hat h(q, \dot q) + \Big(I - J_a(q)^T \bar J_a(q)^T\Big)\tau_0
$$

- 彻底推通 [notes.md](notes.md) §4 中的伴随恒等式 $R\operatorname{vee}(\log(R^T R_d)) = \operatorname{vee}(\log(R_d R^T))$，理解为什么体坐标系下的对数误差左乘 $R$ 后恰好对齐世界轴向角速度雅可比 $J_\omega$；
- 弄清 $J_b$（Body）、$J_a$（`LOCAL_WORLD_ALIGNED`）与 $J_s$（Space 基座原点）三者的精确转换，警惕直接用 $J_s^T$ 左乘 $\mathcal{F}_a$ 产生 $-p \times f_{\text{cmd}}$ 寄生力矩的致命 Bug。

**必读材料**：
- **主读**：复盘本地 MR Ch.3 §3.2–3.3（对数映射与伴随映射 $\operatorname{Ad}_T$）+ MR Ch.11 §11.3–§11.4（运动/力混合控制与阻抗控制基础），结合本目录 [notes.md](notes.md) §4 的完整三维几何阻抗配对推导。
- **扩展参考（选读）**：Fabrizio Caccavale, Ciro Natale, Bruno Siciliano, Luigi Villani (1999), *"Six-DOF Impedance Control Based on Angle/Axis Representations"*, IEEE Transactions on Robotics and Automation, Vol. 15, No. 2, pp. 289–300（现代工业臂与 Franka / OpenArm 6D 几何阻抗的标准出处）。

---

### `O4`. 偏心负载 6D 静力补偿与 `MuJoCo` 动力学接口防坑（0.75h）

**学习目标**：解决真实具身操作（端水壶、拿电钻、铲湿猫砂）中的偏心重力下垂问题，并摸透 `MuJoCo` C/Python API 的三个反直觉细节：

1. **偏心负载静力旋量**：质量 $m$ 的重物质心相对手腕参考点偏移 $\vec r$ 时，不仅产生竖直重力 $m\vec g$，还对腕部产生倾覆力矩 $\vec r \times (m\vec g)$，必须合成完整 6D 静力旋量 $\mathcal{F}_{\text{load}} = [\vec r \times m\vec g;\ m\vec g]$ 并注入前馈补偿 $\tau_{\text{load}} = -J_a^T \mathcal{F}_{\text{load}}$。
2. **`MuJoCo` 三大必考防坑点**：
   - `data.qfrc_bias` 位于动力学方程左端 $M\ddot q + \texttt{qfrc\_bias} = \tau$，重力补偿必须加 **`+data.qfrc_bias`**（写负号等于两倍重力砸桌！）；
   - `data.qM` 是稀疏压缩一维数组（长度 `model.nM`），严禁 `reshape`，必须调 `mujoco.mj_fullM(model, M, data.qM)`；
   - `mujoco.mj_jac` 分别填充平移 `jacp` 与旋转 `jacr`，与 MR 顺序 $[\omega; v]$ 拼装时必须将 `jacr` 置于前 3 行、`jacp` 置于后 3 行（或统一采用 `[f; m]` 与 `[jacp; jacr]`，全仓严禁混用）。

---

### `O5`. 7 轴 `OpenArm` 闭环集成与具身 VLA 接口对齐（0.75h）

**学习目标**：在 `clarkmac-mini` 上将 `O1–O4` 封装为模块化的 `SE3ImpedanceController`，对接 [`OpenArm`](https://github.com/enactic/openarm) 模型跑通空间圆弧跟踪、外力脉冲扰动与零空间避障，并用 `Pinocchio` 对 `M(q)`、$h(q,\dot q)$、$J_a(q)$、$\Lambda(q)$ 与 $\bar J(q)$ 完成 `< 1e-6` 黄金单测交叉验证，为 `MS10` 接入 `50 Hz` 视觉策略做好零摩擦准备。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 物理预测—破坏实验（Predict-Then-Poke）

在动手运行脚本前，必须在纸上写下你的定量预测，再进 `MuJoCo` 亲手推一把证伪：

1. **实验一：`qfrc_bias` 符号反转灾难（仿真里炸总比真机上炸好！）**
   - **Predict**：将 7 轴 `OpenArm` 水平伸展静置（$\dot q = 0$），设 $K_p = K_o = 0$。若错误写出 `data.ctrl[:] = -data.qfrc_bias`，松开暂停键的第一帧，末端向哪个方向加速？初始竖直加速度是多少 $\text{m/s}^2$？
   - **Poke**：在仿真中分别运行 `+data.qfrc_bias`（观察全工作空间失重悬浮）与 `-data.qfrc_bias`（观察 `-19.62 m/s²` 双倍重力瞬间砸穿台面），把 `tau_ff = +qfrc_bias` 刻进肌肉记忆。
2. **实验二：运动学零空间 vs 动力学一致零空间「甩肘踢指尖」对决**
   - **Predict**：固定末端目标位姿 $(p_d, R_d)$，同时把笛卡尔刚度暂时关小（$K_p = 20\text{ N/m}$，突出开环动力学耦合效应），向零空间注入高频大幅摆肘力矩 $\tau_0 = 8\sin(6\pi t)\, e_3$。预测对比 `mode="kinematic"`（$I - J^T J^{\dagger T}$）与 `mode="dynamic"`（$I - J^T \bar J^T$）下末端指尖位置抖动幅值之比。
   - **Poke**：同屏或先后运行两种投影算子，用 `Rerun` / `PlotJuggler` 画出 $\|p(t) - p_d\|_2$ 曲线——亲眼见证运动学投影下肘部剧烈甩动如何通过惯量矩阵把指尖拉偏数厘米，而切换至 $\bar J$ 投影瞬间指尖稳如磐石！
3. **实验三：各向异性 6D 柔顺刚度调音（水平豆腐脑 vs 垂直刚性锁）**
   - **Predict**：设平移刚度 $K_p = \operatorname{diag}(30, 30, 1200)\text{ N/m}$，旋转刚度 $K_o = \operatorname{diag}(80, 80, 2)\text{ N·m/rad}$。用鼠标在水平面推夹爪、向下压夹爪、掰弯工具 $Z_b$ 倾角、以及绕工具自身 $Z_b$ 轴拧转夹爪，预测哪两个自由度软如弹簧、哪四个自由度硬如铁钳？
   - **Poke**：在 `MuJoCo` 视口逐方向拖拽与扭转夹爪——这就是 `Final Project`（`PrintPal` 平面盲插对位热床限位块、`OpenScoop` 恒力贴猫砂盆底滑铲）最核心的物理原语！

### 通关验收 Checklist

- [ ] `Pinocchio` vs `MuJoCo` 交叉验证：随机采样 50 组 `OpenArm` 关节角，`mj_fullM` 与 `pin.crba` 误差 `< 1e-6`，`qfrc_bias` 与 `pin.rnea` 误差 `< 1e-6`
- [ ] 代数契约单测：`J @ J_bar` 与 $I_6$ 误差 `< 1e-10`；任意 $\tau_0 \in \mathbb{R}^7$ 下 $\|J M^{-1}(I - J^T \bar J^T)\tau_0\|_2 < 1e-10$
- [ ] 近奇异保护单测：将 `OpenArm` 伸直至 $\sigma_{\min}(J) < 10^{-3}$，验证阻尼版 $\Lambda_\lambda(q)$ 条件数有界且关节力矩无 `NaN` / 数值爆炸
- [ ] 偏心负载验证：在夹爪末端偏移 `15 cm` 处挂载 `1.5 kg` 刚体球，开启 $\mathcal{F}_{\text{load}}$ 前馈前后静态位置误差从 `> 20 mm` 降至 `< 1 mm`
- [ ] 交互演示达标：7 轴空间圆弧跟踪 + 锁死工具 $Z_b$ 朝下 + 承受鼠标外力脉冲顺滑恢复 + 零空间避障全程稳定
- [ ] 闭卷完成 [exam.md](exam.md)（建议限时 **90 分钟**），对照 [sol.md](sol.md) 批改达到 **≥ 75 分**后再进入 `MS10`
