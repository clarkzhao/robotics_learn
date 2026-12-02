# Milestone 8 随堂考题集：SO(3)/SE(3) 李群姿态误差、四元数双覆盖与 Pinocchio 雅可比对账

> 配套学习目标见 [README.md](README.md)，公式速查见 [notes.md](notes.md)；**参考答案与评分要点见 [sol.md](sol.md)——严禁边看答案边做题，请先限时 90 分钟独立手算作答！**
> 全卷 8 题共 **100 分**，≥ 75 分达标通关。
> 记号约定：未特别声明时，6D 运动旋量 $\mathcal{V} = (\omega, v)^T$ 与力旋量 $\mathcal{F} = (m, f)^T$ 采用《Modern Robotics》角量在前序；四元数显式采用标量在前 `wxyz` 序 $q = (w, x, y, z)$。题目改编自 Lynch & Park《Modern Robotics》Ch.3–5、Craig Ch.2/5、Mayhew et al. (2011) 及 `Pinocchio` × 7 轴 `OpenArm` 工程实战。

## 出题总览

| 题号 | 分值 | 对应子目标 | 类型 | 考察核心 |
| :--- | --: | :--- | :--- | :--- |
| Q1 | 10 | O1 | 推导 + 概念辨析 | ZYX 欧拉角角速度映射 $E(\Phi)$、万向节锁退化与流形坐标卡奇异性本质 |
| Q2 | 14 | O1 | 证明 + 边界手算 | Rodrigues 公式证明与 `log_so3` 在 $\theta = \pi$ 含对角零元矩阵上的主元提取 |
| Q3 | 14 | O2 | 证明 + 定量事故 | 四元数 $S^3 \to SO(3)$ 双覆盖证明与符号翻转手腕力矩跳变及峰值过载计算 |
| Q4 | 12 | O3 | 闭式计算 + 数值分析 | `SE(3)` 螺旋运动 `exp_se3` / `log_se3` 双向计算与 $\theta = \pi$ 余切消奇异写法 |
| Q5 | 12 | O3 + O4 | 证明 + 力旋量换系 | 机械功率不变量推出 $\mathcal{F}_b = \operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s$、$\tau = J_s^T\mathcal{F}_s = J_b^T\mathcal{F}_b$ 及手算 |
| Q6 | 14 | O3 + O4 | 空间三维机构手推 | 3-DoF 三维肩肘机构 POE 正运动学、$J_s(q)$ 与 $J_b(q)$ 完整手算与几何校验 |
| Q7 | 14 | O5 | 跨框架转换实战 | MR `[\omega; v]` vs `Pinocchio` `[v; \omega]` 三种模式转换与 `WORLD` 转腕甩圈事故 |
| Q8 | 10 | O5 | 工程架构 + 测试设计 | 7 轴 `OpenArm` URDF 自动提取 POE 螺旋轴算法与千组随机黄金对账测试矩阵 |

---

## Q1. 欧拉角万向节锁（Gimbal Lock）推导与奇异性本质辨析（10 分，O1）

**题目**

工业界常见的 ZYX 欧拉角（Yaw-Pitch-Roll）将旋转矩阵参数化为 $R(\psi, \theta, \phi) = R_z(\psi) R_y(\theta) R_x(\phi)$。

1. 利用刚体角速度叠加法则（首轴绕空间 $z$ 轴转 $\dot\psi$，次轴绕旋转后的中间 $y'$ 轴转 $\dot\theta$，末轴绕二次旋转后的 $x''$ 轴转 $\dot\phi$），推导世界坐标系角速度 $\omega_s = E(\psi, \theta, \phi) \begin{bmatrix} \dot\psi & \dot\theta & \dot\phi \end{bmatrix}^T$ 中的 $3\times 3$ 映射矩阵 $E(\psi, \theta, \phi)$，并计算其行列式 $\det E$。
2. 当俯仰角 $\theta = +\frac{\pi}{2}$ 时：
   - 求出 $\ker E$ 的一维零空间基向量，说明哪两个欧拉角速率发生了物理退化耦合；
   - 此时哪个世界坐标系方向的瞬时角速度无法由有限的 $(\dot\psi, \dot\theta, \dot\phi)$ 表达？
3. 从流形角度简述：本题中的“欧拉角奇异性”与 `MS02/MS07` 中的“机械臂雅可比运动学奇异性（如肘部伸直 $q_2 = 0$）”在物理本质上有何根本区别？能否通过换一套三参数欧拉角（如 ZYZ）在整个 $SO(3)$ 上彻底消灭奇异点？

**出题意图**

彻底断绝在三维 6D 控制器里写 `kp * (rpy_des - rpy_now)` 的念头，并分清“数学坐标纸撕裂（Chart Singularity）”与“物理机构卡死（Mechanism Singularity）”的本质界限。

---

## Q2. Rodrigues 公式证明与 `log_so3` 在 $\theta = \pi$ 处的选主元精确提取（14 分，O1）

**题目**

1. 设单位转轴 $\hat\omega \in \mathbb{R}^3$ 满足 $\|\hat\omega\|_2 = 1$。验证 $[\hat\omega]^2 = \hat\omega\hat\omega^T - I_3$ 与 $[\hat\omega]^3 = -[\hat\omega]$，并从矩阵指数无穷级数 $\exp([\hat\omega]\theta) = \sum_{k=0}^\infty \frac{\theta^k}{k!}[\hat\omega]^k$ 出发，严格推导出 Rodrigues 旋转公式：
   $$
   \exp([\hat\omega]\theta) = I_3 + \sin\theta\,[\hat\omega] + (1 - \cos\theta)\,[\hat\omega]^2
   $$
2. 给定如下 $3\times 3$ 实矩阵：
   $$
   R = \frac{1}{25}\begin{bmatrix}
   -25 & 0 & 0 \\
   0 & -7 & 24 \\
   0 & 24 & 7
   \end{bmatrix}
   $$
   - 检验 $R$ 是否属于 $SO(3)$，并求出其对应的旋转角 $\theta \in [0, \pi]$；
   - 说明为什么常规对数公式 $[\xi] = \frac{\theta}{2\sin\theta}(R - R^T)$ 在该矩阵上彻底失效；
   - 进一步说明：若在 $\theta = \pi$ 分支中偷懒固定选取 $R + I_3$ 的第 1 列除以 $\sqrt{2(1 + R_{11})}$，在这个矩阵上又会发生什么致命错误？请按**最大对角元选主元法则** $k = \arg\max_i R_{ii}$ 完整手算出指数坐标 $\xi = \log_{SO(3)}(R)$（是否存在另一组等价解？），最后将求得的 $\xi$ 代回 Rodrigues 公式验证 $\exp([\xi]) = R$。

**出题意图**

这是一道专门猎杀半吊子 `log_so3` 实现的试金石好题：这个精心构造的有理数矩阵同时满足 $\theta = \pi$（使 $R - R^T = 0$）且 $1 + R_{11} = 0$（专杀固定取第一列的偷懒代码！）。亲手算通它，你写的 `spatial.py` 将坚不可摧。

---

## Q3. 四元数双覆盖拓扑证明与符号翻转手腕狂甩力矩定量计算（14 分，O2）

**题目**

采用标量在前 `wxyz` 单位四元数 $q = (w, \mathbf{v}) \in S^3$（$w \in \mathbb{R}, \mathbf{v} \in \mathbb{R}^3, w^2 + \|\mathbf{v}\|_2^2 = 1$）。

1. 已知单位四元数到旋转矩阵的映射为 $R(w, \mathbf{v}) = (w^2 - \mathbf{v}^T\mathbf{v})I_3 + 2\mathbf{v}\mathbf{v}^T + 2w[\mathbf{v}]$。请同时从**代数二次齐次性**与**轴角半角公式 $\theta \mapsto \theta + 2\pi$** 两个视角，严格解释为什么对径点 $q$ 与 $-q$ 表示完全相同的三维物理姿态。
2. 设 7 轴 `OpenArm` 手腕当前处于单位零姿态 $q = (1, 0, 0, 0)$，期望姿态为绕世界/物体 $+z$ 轴正向微转 $\delta\theta = +6^\circ$（即 $\frac{\pi}{30}\text{ rad} \approx 0.10472\text{ rad}$）。设三维姿态比例刚度矩阵为各向同性 $K_R = 25\,I_3\text{ N·m/rad}$，物体系误差四元数定义为 $q_e = q^{-1} \otimes q_d = (w_e, \mathbf{v}_e)$。
   若上游视觉或 IK 模块恰好输出了南半球等价四元数 $q_d^- = (-\cos 3^\circ,\ 0,\ 0,\ -\sin 3^\circ)$（已知 $\sin 3^\circ \approx 0.052336,\ \cos 3^\circ \approx 0.998630$）：
   - 分别计算以下三种姿态误差律在 $t = 0$ 初始时刻输出的恢复力矩向量 $\tau_R \in \mathbb{R}^3$（保留 4 位小数）：
     ① **未加符号保护的朴素律**：$\tau_{\text{naive}} = 2 K_R \mathbf{v}_e$；
     ② **最短测地线四元数律**：$\tau_{\text{fix}} = 2 K_R \operatorname{sgn}_+(w_e)\mathbf{v}_e$；
     ③ **精确对数映射律**：$\tau_{\text{log}} = K_R \operatorname{vee}\big(\log(R(q)^T R(q_d^-))\big)$。
   - 在未加符号保护的朴素律 ① 驱动下，手腕最初朝哪个方向加速旋转？在它被迫反向绕行 $354^\circ$ 途中，经过物理姿态差 $\theta_{\text{err}} = 180^\circ$ 时，理论比例力矩模长 $\|\tau_{\text{naive}}\|_2$ 会飙升到多少 $\text{N·m}$？（对比手腕达妙 `DM-J4310` 峰值力矩上限 `12.5 N·m` 评价其后果！）

**出题意图**

把抽象的代数拓扑同态 $SU(2)/\{\pm I\} \cong SO(3)$ 转化为触目惊心的工程数字：仅仅漏掉一行内积符号判断，一个原本只需 `+2.62 N·m` 顺转 $6^\circ$ 的温柔微调，瞬间变成 `-2.62 N·m` 反向发车、并在半途飙出 `50.0 N·m`（顶死电机 `12.5 N·m` 峰值限流！）狂甩一整圈的毁灭性事故。

---

## Q4. $SE(3)$ 螺旋运动指数映射 `exp_se3` 与对数映射 `log_se3` 闭式计算（12 分，O3）

**题目**

在空间系 $\{s\}$ 中给定一条螺旋运动轴 $\mathcal{S} = (\omega, v)^T \in \mathbb{R}^6$：转轴方向平行于 $+z_s$，即 $\omega = (0, 0, 1)^T$；螺旋轴穿过水平面点 $p_0 = (0.2, 0, 0)^T\text{ m}$，且有限螺距（pitch）为 $h = \frac{0.1}{\pi}\text{ m/rad}$，故线速度分量为 $v = -\omega \times p_0 + h\omega = \big(0,\ -0.2,\ \frac{0.1}{\pi}\big)^T$。

1. 设刚体沿该螺旋轴旋转角度 $\theta = \frac{\pi}{2}\text{ rad}$：
   - 计算 $3\times 3$ 耦合传递矩阵 $G(\theta) = I_3\theta + (1 - \cos\theta)[\omega] + (\theta - \sin\theta)[\omega]^2$ 在 $\theta = \frac{\pi}{2}$ 处的精确矩阵；
   - 求出刚体齐次变换矩阵 $T = \exp\big([\mathcal{S}]\frac{\pi}{2}\big) = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix} \in SE(3)$ 的精确数值，并用“绕点 $(0.2, 0, 0)$ 逆时针转 $90^\circ$ 同时沿 $+z$ 上升 $h\theta$”的几何直觉核对平移向量 $p$。
2. 现仅给你第 1 问求出的矩阵 $T = (R, p)$，请按 `log_se3(T)` 的标准步骤（先求 $\xi = \log_{SO(3)}(R)$，再求 $G^{-1}(\theta)p$ 或 $V^{-1}(\xi)p$）逆向算回 $\mathcal{S}\theta = (\xi, \eta)^T$，验证与原输入严格一致。
3. 在编写通用 `log_se3(T)` 代码计算系数 $D(\theta) = \frac{1}{\theta^2}\big(1 - \frac{\theta}{2}\cot\frac{\theta}{2}\big)$ 时，为什么严禁把 $\frac{1}{2}\cot\frac{\theta}{2}$ 等价改写为三角恒等式 $\frac{1 + \cos\theta}{2\sin\theta}$？计算 $\theta = \pi$ 时 $D(\pi)$ 的精确值。

**出题意图**

训练 $SE(3)$ 旋转与平移非平凡耦合（$p \neq v\theta$，而是 $G(\theta)v$！）的双向手算能力，并抓出 `log_se3` 在 $\theta = \pi$ 处最隐蔽的第二个 `0/0` 三角函数编码陷阱。

---

## Q5. 伴随映射 $\operatorname{Ad}_T$、力旋量功率对偶证明与静力换系手算（12 分，O3+O4）

**题目**

1. 设末端坐标系相对基座系的位姿为 $T_{sb} = (R_{sb}, p_{sb}) \in SE(3)$，已知空间运动旋量与物体运动旋量满足 $\mathcal{V}_s = \operatorname{Ad}_{T_{sb}}\mathcal{V}_b$，且空间雅可比与物体雅可比满足 $J_s(q) = \operatorname{Ad}_{T_{sb}(q)} J_b(q)$。
   - 利用“刚体瞬时机械功率在任何参考系下测量均相等”（即对任意运动旋量 $\mathcal{V}_b \in \mathbb{R}^6$，恒有 $\mathcal{F}_s^T \mathcal{V}_s = \mathcal{F}_b^T \mathcal{V}_b$），严格证明力旋量换系定律：
     $$
     \mathcal{F}_b = \operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s
     $$
   - 进一步证明：无论工程师在物体坐标系还是空间坐标系计算关节力矩，所得结果恒等：$\tau = J_b(q)^T \mathcal{F}_b = J_s(q)^T \mathcal{F}_s$。
2. 设某时刻 `OpenArm` 末端位姿为 $R_{sb} = R_z(\pi/2) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$，末端位置为 $p_{sb} = (0.4,\ 0.2,\ 0.5)^T\text{ m}$。末端夹爪在其局部坐标系 $\{b\}$ 下受到一个过 `{b}` 原点、纯粹沿 $+x_b$ 方向的 `10 N` 外力（无局部力偶矩），即 $\mathcal{F}_b = (0, 0, 0,\ 10, 0, 0)^T$（单位：$[\text{N·m};\ \text{N}]$）。
   - 计算空间基座系 $\{s\}$ 下的 6D 力旋量 $\mathcal{F}_s = (m_s, f_s)^T$；
   - 物理直觉核验：明明夹爪尖端只受纯力、没有力矩（$m_b = 0$），为什么换到空间系 $\{s\}$ 后平白冒出了高达数牛米的非零力矩分量 $m_s \neq 0$？

**出题意图**

彻底打通运动旋量（协变向量，左乘 $\operatorname{Ad}_T$）与力旋量（余切对偶向量，左乘 $\operatorname{Ad}_T^{-T}$）的几何对偶性，消除“末端纯力为什么在基座系变成力+力矩”的概念困惑。

---

## Q6. 三维 3-DoF 肩肘空间机构 POE 正运动学与 $J_s(q)$ vs $J_b(q)$ 完整手推（14 分，O3+O4）

**题目**

考虑抽取自 7 轴人形臂前 3 个主承载轴的三维空间 `3R` 机构（基座系 $\{s\}$ 原点在底座中心，$+z_s$ 竖直向上）：
- 零位构型（$q_1 = q_2 = q_3 = 0$）下，整条手臂竖直向下悬垂，末端坐标系 $\{b\}$ 与 $\{s\}$ 姿态对齐（$R_M = I_3$）：
  - 关节 1（腰旋转）：转轴沿 $+z_s$，穿过原点 $(0, 0, 0)^T$；
  - 关节 2（肩俯仰）：转轴沿 $+y_s$，位于肩高点 $(0, 0, d_1)^T$，其中 $d_1 = 0.30\text{ m}$；
  - 关节 3（肘俯仰）：转轴沿 $+y_s$，位于肘点 $(0, 0, d_1 - l_1)^T$，其中大臂长 $l_1 = 0.25\text{ m}$；
  - 末端原点：位于肘点正下方小臂长 $l_2 = 0.25\text{ m}$ 处，即零位坐标为 $(0, 0, d_1 - l_1 - l_2)^T$。

1. 写出零位齐次变换矩阵 $M \in SE(3)$ 以及三个关节在空间系下的螺旋轴 $\mathcal{S}_1, \mathcal{S}_2, \mathcal{S}_3 \in \mathbb{R}^6$（注意右手叉乘 $-\omega_i \times p_i$ 的正负号！）。
2. 当机械臂运动到位形 $q = (0,\ \pi/2,\ 0)^T$（腰不转、肩绕 $+y_s$ 抬起 $90^\circ$、肘伸直）时：
   - 由 $T_{sb}(q) = e^{[\mathcal{S}_1]q_1} e^{[\mathcal{S}_2]q_2} e^{[\mathcal{S}_3]q_3} M$ 求出当前末端位姿 $T_{sb}(q) = (R_{sb}, p_{sb})$，并用三维几何画图直觉验证末端落在了 $+x_s$ 半轴还是 $-x_s$ 半轴；
   - 完整手算此刻的 $6\times 3$ 空间雅可比矩阵 $J_s(q)$。
3. 利用伴随关系 $J_b(q) = \operatorname{Ad}_{T_{sb}(q)}^{-1} J_s(q)$（或物体螺旋轴递推法）求出此刻的 $6\times 3$ 物体雅可比矩阵 $J_b(q)$，并解释 $J_b(q)$ 第 2 列线速度分量 $(0, 0, 0)$ 或 $(-0.50, 0, 0)$ 的直接物理含义。

**出题意图**

二维平面练得再熟，不亲手推一遍真三维异面正交轴（$z$-$y$-$y$）的叉乘符号与伴随递推，写代码时右手螺旋方向十有八九会翻车（比如把绕 $+y$ 把 $-z$ 转到 $-x$ 错想成 $+x$！）。

---

## Q7. MR `[\omega; v]` vs `Pinocchio` `[v; \omega]` 三种坐标系转换与转腕甩圈事故计算（14 分，O5）

**题目**

在某一时刻，7 轴 `OpenArm` 末端相对世界系的位姿为：

$$
R_{sb} = R_z(\pi/2) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad
p_{sb} = \begin{bmatrix} 0.3 \\ 0.4 \\ 0.2 \end{bmatrix}\ \text{m}
$$

你手写的 `spatial.py`（按 MR `[\omega; v]` 序）算得物体雅可比矩阵 $J_b^{\text{MR}}(q)$ 的第 $k$ 列为：

$$
J_{b,k}^{\text{MR}} = \begin{bmatrix} \omega_{b,k} \\ v_{b,k} \end{bmatrix} = \begin{bmatrix} 0 \\ 1 \\ 0 \\[3pt] 0.2 \\ 0 \\ -0.1 \end{bmatrix}
$$

1. 写出 $6\times 6$ 上下块翻转置换矩阵 $\Pi$，并分别精确计算出 `Pinocchio` 在以下三种参考系枚举下，`pin.computeFrameJacobian` 返回矩阵第 $k$ 列的 6 维数值向量（注意 `Pinocchio` 统一采用线速度在上、角速度在下 `[v; \omega]` 序！）：
   - ① `pin.ReferenceFrame.LOCAL`；
   - ② `pin.ReferenceFrame.LOCAL_WORLD_ALIGNED`；
   - ③ `pin.ReferenceFrame.WORLD`。
2. **经典工程事故定量复盘**：假设工程师希望末端夹爪尖端**钉死在当前空间位置 $p_{sb} = (0.3, 0.4, 0.2)^T\text{ m}$ 原地不动**（即期望夹爪真实线速度 $\dot p_{\text{des}} = (0, 0, 0)^T\text{ m/s}$），同时绕世界竖直轴纯自转 $\omega_{s,\text{des}} = (0, 0, 2.0)^T\text{ rad/s}$。
   该工程师拼装了 6 维任务指令向量 $u_{\text{cmd}} = (0, 0, 0,\ 0, 0, 2.0)^T$，却在调用 `Pinocchio` 时手滑传了 `pin.ReferenceFrame.WORLD`（即解算了 $J_{\text{pin}}^{\text{WORLD}}\dot q = u_{\text{cmd}}$）。假设机械臂非奇异且精确跟踪了该关节速度 $\dot q$，求此刻夹爪尖端**实际发生的物理平移线速度向量 $\dot p_{\text{actual}} \in \mathbb{R}^3$ 及其速率 $\|\dot p_{\text{actual}}\|_2$**！用一句话描述你在 `MuJoCo` 屏幕里会看到什么惊悚画面。

**出题意图**

本题直击全套课程第三幕含金量最高的实战痛点：把 MR 教材、`Pinocchio` 三种枚举与 `MuJoCo` 雅可比彻底拧成一块铁板，亲手算出 `1.00 m/s` 的错误甩臂线速度，让你永远不会犯错用 `pin.WORLD` 控制末端平移的低级 Bug。

---

## Q8. `OpenArm` 7 轴 URDF 自动提取 POE 参数与千组黄金对账测试矩阵设计（10 分，O5）

**题目**

1. 当我们拿到 7 轴 `OpenArm` 的官方 URDF 文件并加载进 `Pinocchio`（`model = pin.buildModelFromUrdf(...)`）后，无需手工量取 CAD 图纸即可自动提取全套空间 POE 参数 $(M, \{\mathcal{S}_1, \dots, \mathcal{S}_7\})$：请写出在零位配置 $q = \mathbf{0} \in \mathbb{R}^7$ 下执行一次正运动学后，如何由末端坐标系位姿及各旋转关节坐标系位姿 $(R_{s,i}, p_{s,i})$ 与局部关节转轴向量 $a_i^{\text{local}} \in \mathbb{R}^3$ 计算出零位矩阵 $M$ 和空间螺旋轴 $\mathcal{S}_i = (\omega_i, v_i)^T$。
2. 在编写 `test_spatial_openarm.py` 对比你手写的 $T_{\text{ours}}(q)$ 与黄金基准 $T_{\text{pin}}(q) \in SE(3)$ 时，为什么应当断言李代数误差范数 $\|\log_{SE(3)}(T_{\text{pin}}^{-1} T_{\text{ours}})\|_2 < 10^{-7}$，而**绝不应该**把旋转矩阵转成欧拉角去断言 $\|\text{euler}(R_{\text{pin}}) - \text{euler}(R_{\text{ours}})\|_2 < 10^{-7}$？
3. 设计不少于 **8 个高价值单元测试用例**（以表格列出：用例名、测试输入、断言判据、覆盖的数学边界/工程坑点），完整守护 `spatial.py` 与 `OpenArm` 对账套件。

**出题意图**

把手工推导扩展到任意复杂 7 轴/人形构型的自动化流水线，并掌握在弯曲李群流形上度量位姿误差与构造完备契约测试的工业级方法论。
