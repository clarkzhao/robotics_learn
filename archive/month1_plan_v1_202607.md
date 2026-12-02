
下面这个大纲按 **100 小时** 设计。它不是面向初学者的“机器人入门课”，而是面向你这种 **University of Edinburgh AI 方向 master、EE 本科、8 年行业经验、懂本科控制理论、MPC/RL 接近 PhD 水平、PID 专家级、convex optimization master 水平** 的项目制训练。

长期目标是具身智能机器人研发，但本月的定位是 **带具身智能接口的机器人系统校准月**：本体（几何、执行器、安全）这条腿扎扎实实补，同时每个 artifact 的出口都对准 learning pipeline——日志是 episode、仿真是 MuJoCo、控制器是 OSC/impedance。

第一个月的核心目标不是把六轴机械臂装完，而是完成：

```text
数学主线：2R/3R 机械臂运动学、Jacobian、奇异性、静力映射、DLS IK、轨迹生成
工程主线：单关节电机/减速器/负载建模、选型、datasheet 对照、安全阈值
软件主线：Python kinematics/sizing/simulation 库 + ROS 2/URDF/rosbag 最小闭环
硬件主线：准备可诊断的单关节测试台，而不是直接全臂联调
具身接口主线：MuJoCo 仿真验证 + LeRobot 兼容 episode 数据格式 + OSC/impedance 控制器
```

---

# 0. 第一个月学习目标

到第 100 小时结束，你应该能独立完成以下事情：

1. 对 2R/3R 平面臂推导并实现 FK、IK、Jacobian、奇异性、manipulability、DLS IK 与 nullspace joint-limit avoidance，并用成熟库做交叉验证。
2. 用虚功原理推导 `τ = JᵀF`，并能解释为什么接近奇异位形时“位置/力”的能力会退化；由此直接拼出 operational space control 控制律。
3. 对机械臂某一关节做电机、减速器、编码器、驱动、电源、热限制、限流和保险丝的初步 sizing，并对照 2-3 款真实产品 datasheet 验证。
4. 实现 trapezoidal 轨迹生成，并能把轨迹、PID+前馈、anti-windup、饱和、编码器量化、背隙、延迟、日志放进同一个仿真；额外实现 OSC 与 joint-space impedance 控制；S-curve 作为加分项。
5. 用 Python 写出可测试的 `robot_math` 库（kinematics、sizing、simulation、episode 等模块）。
6. 用 ROS 2 + URDF/RViz 建出一个最小 2R/3R arm model，并能记录 `joint_states`、command、error。
7. 把同一只 2R 臂放进 MuJoCo，与解析 FK、TF 做三方数值对照。
8. 定义 episode 数据格式（observations/actions/timestamps/metadata，对齐 LeRobot dataset），仿真与 ROS 轨迹都能导出为该格式。
9. 输出一份 `Month-1 Design Review`：包括数学推导、代码结果、BOM 候选清单、风险表、安全阈值、日志 schema、下月硬件实验计划。

本月刻意不做 LLM agent、不做 RL 训练、不做机器狗、不做移动底盘，也不直接全量复刻六轴臂；不引入 Isaac 全家桶（需要 NVIDIA GPU，第三个月做 RL 时再评估）。你已经会 MPC/RL/优化，这个月最重要的是把 **机器人几何、执行器物理、硬件安全、实验可诊断性** 补起来，同时把数据与控制接口接到 learning pipeline 上。

---

# 0.5 开工前置决策

**Linux 环境**：主力机是 macOS，ROS 2 需要 Linux。开工前定死方案，预留 3-4h 搭建 buffer（计入 Module 5 的 12h ROS 预算，提前到 W1 执行）：

```text
首选：独立 Linux 机器（第二个月接电机驱动器时 USB/CAN 直通最稳）
次选：Apple Silicon 上 UTM/Parallels 跑 Ubuntu 24.04 ARM64 VM（官方 arm64 deb 可用）
备选：Docker on macOS（RViz GUI 体验差，只作兜底）
```

注意 MuJoCo 在 macOS 原生可用（`pip install mujoco`），纯 Python 的 kinematics/sizing/simulation 与 Module 6 不依赖 Linux 环境；只有 Module 5 的 ROS 部分必须在 Linux 里做。

**采购节点**：电机/驱动器/减速器交期通常 1-4 周，而第二个月就要上单关节测试台。BOM 候选清单在 Module 3 末段（第 45-50 小时）冻结并下单长交期件；`safety_factor: 2.0` 足以覆盖早期下单的 sizing 不确定性。不要等到月末 BOM 定稿才买。

---

# 1. 权威教材/论文/文档清单

主教材用 **Lynch & Park, Modern Robotics**，但只做定向阅读，不做线性刷书。它的优势是用 POE、Lie group、Jacobian、twist/wrench 统一机械臂运动学和控制，适合你的数学背景；官方也提供了书籍与课程资源。([hades.mech.northwestern.edu][1])

辅助教材用 **Craig, Introduction to Robotics: Mechanics and Control**（[Pearson][2]）和 **Siciliano et al., Robotics: Modelling, Planning and Control**（[Springer][8]）。Craig 更接近传统工业机器人 DH/坐标系表达；Siciliano 覆盖机械建模、规划与控制，是经典研究生级机器人教材。

动力学算法暂时只读 Featherstone 的前导材料。Featherstone 的 **Rigid Body Dynamics Algorithms** 以 6D spatial vector notation 系统处理刚体动力学，是以后做全身控制、机器狗、移动操作、人形机器人时非常重要的基础；但第一个月只需要知道它的视角，不必深挖 ABA/CRBA。([Springer][3])

执行器 sizing 读 Oriental Motor 的 motor sizing calculation。它给出了实际工程里如何从负载转矩、加速转矩、惯量、速度曲线反推电机和减速器规格。注意它偏步进/伺服选型，对 BLDC 准直驱（QDD）路线覆盖不足——这个盲点用真实 datasheet 对照来补：CubeMars AK 系列、MyActuator RMD-X（QDD 是具身机器人/机器狗的主流执行器路线）。([Oriental Motor][4], [CubeMars][17], [MyActuator][18])

FOC/电机控制恢复手感可以读 SimpleFOC。SimpleFOC 是面向 BLDC 和步进电机的开源 FOC 库，官方说明其目标是提供 torque、velocity、position control，并支持常见 MCU、驱动器和传感器组合；对应 JOSS 论文也可作为引用入口。([Simple FOC][5])

软件栈定死 **ROS 2 Jazzy + Ubuntu 24.04**，本月不评估其他版本：Lyrical Luth（2026-05-22 发布，支持到 2031-05）虽是最新 LTS 但生态尚未跟进——截至本计划修订时，MoveIt 2 官方二进制仍只覆盖 Jazzy/Rolling（Ubuntu 24.04）与 Humble（22.04）；Jazzy 支持到 2029-05；Kilted 2026-11 即 EOL，不使用。ros2_control 官方文档说明硬件接口通过 URDF 描述并抽象为硬件组件/接口。([ROS Docs][6], [ROS Docs][10], [MoveIt][11])

本月不用 MoveIt：2R/3R 平面臂不需要运动规划库，留到后续月份。

仿真用 **MuJoCo**：`pip install mujoco`，macOS/Linux 原生可用，可加载 URDF，是 robot learning 社区事实标准。([MuJoCo][12])

交叉验证用 **roboticstoolbox-python**（首选，平面臂建模几行代码）或 **Pinocchio**（为后续月份的动力学打基础）。([roboticstoolbox][15], [Pinocchio][14])

数据格式对齐 **LeRobot dataset**（parquet 结构的 episode 数据，第三个月 BC/Diffusion Policy 直接用）。([LeRobot][13])

日志可视化用 **PlotJuggler**，rosbag/CSV 通吃。([PlotJuggler][16])

论文只读两篇：Yoshikawa 1985 manipulability 和 Paul/Shimano/Mayer 1981 kinematic control equations。前者给出 manipulability measure，是理解奇异性、dexterity 和轨迹质量的核心（[Tsuneo Yoshikawa][7]）；后者是经典工业机械臂运动学求解文献，按标题检索即可。

---

# 2. 100 小时总分配

| 模块       |  小时 | 主题                                            | 产出                                                      |
| -------- | --: | --------------------------------------------- | ------------------------------------------------------- |
| Module 1 | 15h | 几何建模：2R/3R FK/IK/Jacobian、DLS、nullspace       | `arm2r.py`、`arm3r.py`、推导笔记、workspace 图、交叉验证测试                 |
| Module 2 | 15h | 静力学、manipulability、奇异性、误差传播                   | manipulability/condition heatmap、`τ=JᵀF` 推导、误差椭圆        |
| Module 3 | 20h | 执行器/减速器 sizing、datasheet 对照、安全阈值、日志 schema | motor sizing notebook、BOM 候选+下单、power-on checklist、risk table |
| Module 4 | 20h | 轨迹生成、单关节+2R 仿真、PID+前馈、OSC、impedance、可诊断日志  | `trajectory.py`、`controllers.py`、`joint_sim.py`、仿真报告、system-ID 计划 |
| Module 5 | 18h | ROS 2/URDF 最小机械臂模型（12h）+ 月度设计评审（6h，月末执行）   | ROS package、rosbag/logging demo、Month-1 Design Review     |
| Module 6 | 12h | MuJoCo 三方验证 + episode 数据管线                   | MuJoCo 对照结果、episode schema、`rosbag_to_episode.py`         |

设计原则：M2 的数学是你的强项，压缩阅读但保留全部 artifact；M3 保留全部安全硬门槛，BOM 从“详细规格”降级为“候选清单+月中下单”；M4 内部换血——PID 不深挖（你是专家），省下的时间给 OSC/impedance；M5 砍掉 MoveIt、mock 硬件直接用 GenericSystem。

---

# 3. Module 1：几何建模、2R/3R 与 DLS IK（15h）

## 学习目标

你要把机械臂从“多个电机拼起来的东西”重新抽象为：

```text
configuration q ∈ Q
forward map f: Q → SE(3)
differential map J(q): q_dot → spatial/body twist
```

本模块不把 2R 当成长期学习对象。2R 用来校准推导和测试；3R planar、DLS IK、nullspace secondary objective 才是本模块的有效难度。

## 阅读

必读：

* Modern Robotics Chapter 2：只看 configuration space 的定义与例子。([hades.mech.northwestern.edu][1])
* Modern Robotics Chapter 3：只看 SE(2)/SE(3)、twist 的表达，不做全章习题。
* Modern Robotics Chapter 4 前半：forward kinematics。
* Craig Chapter 2/3：坐标变换与 DH 表达，对照 POE 思路。([Pearson][2])

选读：

* Siciliano Chapter 2：kinematics。
* Paul/Shimano/Mayer 1981：看工业机械臂解析 IK 的风格，不需要完全复现。

## 数学任务

对 2R 平面臂：

$$
p(q)=
\begin{bmatrix}
l_1\cos q_1+l_2\cos(q_1+q_2)\\
l_1\sin q_1+l_2\sin(q_1+q_2)
\end{bmatrix}
$$

完成：

$$
J(q)=
\frac{\partial p}{\partial q}
=
\begin{bmatrix}
-l_1\sin q_1-l_2\sin(q_1+q_2) & -l_2\sin(q_1+q_2)\\
l_1\cos q_1+l_2\cos(q_1+q_2) & l_2\cos(q_1+q_2)
\end{bmatrix}
$$

并推导：

$$
\det J = l_1l_2\sin q_2
$$

所以奇异位形是：

$$
q_2 = 0,\pi
$$

也就是两根杆完全伸直或完全折叠。

对 3R planar arm，至少实现：

$$
p(q)=
\begin{bmatrix}
l_1\cos q_1+l_2\cos(q_1+q_2)+l_3\cos(q_1+q_2+q_3)\\
l_1\sin q_1+l_2\sin(q_1+q_2)+l_3\sin(q_1+q_2+q_3)
\end{bmatrix}
$$

以及：

$$
\dot q =
(J^TJ+\lambda^2I)^{-1}J^Tv
+
\left(I-J^\#J\right)\dot q_0
$$

其中 $$J^\#=(J^TJ+\lambda^2I)^{-1}J^T$$，$$\dot q_0$$ 用于 joint-limit avoidance 或 posture bias。这里的重点不是解析 IK，而是把 redundancy resolution 的接口写清楚。

## Coding 任务

建立 repo：

```text
robot_arm_month1/
  pyproject.toml
  src/
    robot_math/
      se2.py
      arm2r.py
      arm3r.py
      plotting.py
  tests/
    test_arm2r.py
    test_arm3r.py
    test_cross_validation.py
  notebooks/
    01_workspace_and_jacobian.ipynb
  reports/
    derivations.md
```

实现：

```python
class Planar2R:
    def fk(self, q): ...
    def ik(self, p, elbow: str): ...
    def jacobian(self, q): ...
    def manipulability(self, q): ...
    def finite_difference_jacobian(self, q, eps=1e-6): ...

class Planar3R:
    def fk(self, q): ...
    def jacobian(self, q): ...
    def dls_ik_step(self, q, v, lam=1e-2): ...
    def nullspace_projector(self, q, lam=1e-2): ...
    def joint_limit_gradient(self, q): ...
```

交叉验证（低成本高收益）：安装 roboticstoolbox-python 或 Pinocchio，在 `test_cross_validation.py` 里做 golden-value 对照——同一组 `q`，你的 FK/Jacobian 与成熟库数值一致。这类测试能立刻抓出符号和坐标系约定错误，而这类错误会污染后面所有模块。([roboticstoolbox][15], [Pinocchio][14])

验收：

* FK/IK round-trip error `< 1e-8`，边界点除外。
* Analytic Jacobian 与 finite difference Jacobian 误差 `< 1e-6`。
* 与 roboticstoolbox/Pinocchio 的 FK/Jacobian 交叉验证一致。
* 3R DLS 在非奇异区域能收敛到目标位置，接近奇异点时 joint velocity 不爆炸。
* nullspace 项能改变 posture，但不显著破坏 primary end-effector task。
* 画出 workspace（heatmap 类分析图统一归 Module 2）。

---

# 4. Module 2：静力学、奇异性、manipulability 与误差传播（15h）

## 学习目标

你要从控制工程视角理解一个核心事实：

```text
机械臂的几何条件数决定了末端速度、末端力、编码器误差、轨迹跟踪误差如何被放大。
```

这比“会算 IK”重要得多。本模块数学对你不难，压缩阅读时间，但全部 artifact 照交。

## 阅读

必读：

* Modern Robotics Chapter 5：velocity kinematics and statics。
* Yoshikawa 1985 manipulability paper。([Tsuneo Yoshikawa][7])

选读：

* Siciliano 的 differential kinematics 相关章节。
* Featherstone Chapter 1/2：只看 spatial vector notation 的思想。([Springer][3])

## 数学任务

用虚功原理推导：

$$
\delta W = F^T \delta x = \tau^T \delta q
$$

而：

$$
\delta x = J(q)\delta q
$$

所以：

$$
\tau = J(q)^T F
$$

然后推导 2R 平面臂的 manipulability：

$$
w(q)=\sqrt{\det(JJ^T)}
$$

对于 2R：

$$
w(q)=|l_1l_2\sin q_2|
$$

所以最大 manipulability 在：

$$
q_2=\pm \frac{\pi}{2}
$$

这条结论非常重要：机械臂不是越伸直越好。完全伸直时 workspace 看起来远，但 dexterity 和某些方向的速度/力控制能力最差。

## Coding 任务

扩展 `Planar2R`：

```python
def velocity_ellipse(self, q): ...
def condition_number(self, q): ...
def force_to_joint_torque(self, q, F): ...
def encoder_noise_to_task_cov(self, q, sigma_q): ...
```

输出 4 组图：

1. manipulability heatmap：颜色为 `w(q)`，叠加 workspace 边界。
2. condition number heatmap。
3. 至少 5 个位形的 velocity ellipse。
4. 给定编码器噪声 $$\Sigma_q=\sigma^2I$$，末端协方差：

$$
\Sigma_x = J\Sigma_qJ^T
$$

至少 5 个位形的误差椭圆。

验收：

* 能解释为什么某些点“能到但不好用”。
* 能把奇异性、误差放大、末端力能力统一到 Jacobian 的谱性质上。

---

# 5. Module 3：执行器、减速器与单关节 sizing（20h）

## 学习目标

这一模块对应你最久没碰的硬件短板，是本月的重心之一。你需要把一个关节建模为：

```text
电机 → 减速器/同步带 → 关节 → 连杆/负载 → 编码器/限位/驱动/电源
```

目标不是买最贵的电机，而是能在买件前说清楚：负载 envelope、电流/热限制、速度约束、减速器效率、背隙/刚度、保险丝、急停链路、日志字段和测试阈值。

## 阅读

必读：

* Oriental Motor motor sizing calculations：重点看 load torque、acceleration torque、inertia、safety factor。注意它对 BLDC 准直驱路线覆盖不足。([Oriental Motor][4])
* Modern Robotics Chapter 8 前半：dynamics 的基本形式。
* SimpleFOC 文档：理解 FOC、BLDC/stepper、position/velocity/torque control 的工程接口。([Simple FOC][5])
* CubeMars AK 系列 / MyActuator RMD-X 的真实 datasheet（额定/峰值转矩、kv、重量、内置驱动与编码器、通信接口）。([CubeMars][17], [MyActuator][18])

选读：

* Featherstone 前两章：如果你想提前把空间刚体动力学视角建立起来。([Springer][3])

## 数学任务

对单关节，输出端模型先写成：

$$
\begin{aligned}
\tau_{out}
&=
I_{out}\ddot q
+ b\dot q
+ \tau_c\operatorname{sgn}(\dot q)
+ \tau_g(q)
+ \tau_{external}
\end{aligned}
$$

减速比为 $$N=\omega_m/\omega_q$$，效率为 $$\eta$$。电机侧近似需要：

$$
\tau_m
=
\frac{\tau_{out}}{\eta N}
+ I_m N\ddot q
$$

如果忽略速度约束，只看加速度工况，会出现经典 trade-off：

$$
\tau_m(N)=\frac{A}{N}+BN
$$

其中：

$$
A=\frac{I_{out}\ddot q+\tau_g+\tau_{external}}{\eta},
\quad
B=I_m\ddot q
$$

于是无约束最优减速比满足：

$$
N^*=\sqrt{\frac{A}{B}}
$$

这个推导很优雅，也很实用：减速比不是越大越好。减速比增大可以降低负载反射到电机侧的转矩，但会增加电机转子自身加速项，并限制输出速度。这也是 QDD（低减速比、可背驱、力控友好）与谐波/摆线（高减速比、高精度、不可背驱）取舍的定量基础。

## Coding 任务

做一个 `motor_sizing.ipynb`：

输入 YAML：

```yaml
joint:
  name: elbow
  link_length_m: 0.25
  link_mass_kg: 0.8
  payload_kg: 0.5
  com_distance_m: 0.125
  max_joint_speed_rad_s: 2.0
  max_joint_acc_rad_s2: 8.0
  reducer_efficiency: 0.72
  safety_factor: 2.0

motor:
  rotor_inertia_kg_m2: 1.5e-5
  max_speed_rpm: 3000
  peak_torque_Nm: 0.8
  continuous_torque_Nm: 0.25
```

输出：

* worst-case gravity torque；
* acceleration torque；
* required peak motor torque vs gear ratio；
* required RMS torque over one trapezoid trajectory；
* motor speed constraint；
* current limit and thermal risk estimate；
* encoder resolution and quantization impact；
* feasible gear ratio interval；
* recommended gear ratio；
* safety margin；
* logging schema（字段定义；Module 6 对齐 episode 格式）。

**datasheet 对照（2-3h）**：选 2-3 款真实产品（如 CubeMars AK60/AK70、MyActuator RMD-X8、Dynamixel XM 系列），把你的 sizing 结果对一遍 datasheet：需求转矩/速度是否落在额定与峰值 envelope 内、内置编码器分辨率、驱动接口（CAN/MIT 模式/位置模式）、重量与成本。输出对照表，并写清执行器路线取舍：QDD vs 谐波/摆线 vs 成品舵机。

**采购冻结**：按 0.5 节，第 45-50 小时冻结 `bom_candidates.csv` 并下单长交期件；sizing 后续可继续迭代。

验收：

* 至少 sweep `N ∈ [5, 150]`。
* 画出 torque-speed feasibility plot。
* 报告里明确写出：最危险姿态、最大静态转矩、最大动态转矩、推荐减速比、连续运行风险、限流值、保险丝规格、急停切断对象。
* datasheet 对照表：至少 2 款真实产品，结论是可买/不可买及理由。
* 输出 `configs/joint_elbow.yaml`、`reports/bom_candidates.csv`、`reports/power_on_checklist.md`、`reports/logging_schema.md`。

---

# 6. Module 4：轨迹生成、单关节仿真与控制闭环（20h）

## 学习目标

你已经非常熟 PID，所以这里不训练 PID 本身。重点是两件事：

1. 真实硬件上控制器必须和轨迹、饱和、前馈、anti-windup、限流、延迟、量化、背隙、热限制、日志和可诊断性一起考虑。
2. 补上 modern manipulation 控制接口：operational space control 与 impedance control。VLA/diffusion policy 底层执行器通常就是这类控制器，这是 classical 与 embodied 的真正衔接点。

## 阅读

必读：

* Modern Robotics Chapter 9：trajectory generation。
* Siciliano 轨迹规划相关章节。
* SimpleFOC position/velocity/torque control 相关文档。([Simple FOC][5])

只读概念（0 工时，不实现）：Whole Body Control 的 task priority / nullspace / contact constraint 思想。

## 数学任务

实现一维点到点轨迹。

对于距离：

$$
D=|q_f-q_0|
$$

速度限制 $$v_{max}$$，加速度限制 $$a_{max}$$。

若：

$$
D \geq \frac{v_{max}^2}{a_{max}}
$$

则为 trapezoidal profile：

$$
t_a=\frac{v_{max}}{a_{max}},
\quad
t_c=\frac{D-\frac{v_{max}^2}{a_{max}}}{v_{max}},
\quad
T=2t_a+t_c
$$

否则为 triangular profile：

$$
t_a=\sqrt{\frac{D}{a_{max}}},
\quad
T=2t_a
$$

S-curve 可以作为扩展，要求至少说明它相对 trapezoid 的意义：减少 jerk，降低机械振动、同步带冲击和末端晃动。

**Operational space control（OSC）**：把 Module 2 的 $$\tau=J^TF$$ 和 Module 3 的重力项直接拼起来：

$$
\tau = J(q)^T\left(K_p(x_d-x)+K_d(\dot x_d-\dot x)\right) + \tau_g(q)
$$

零新数学，但控制对象从关节空间变成任务空间——learning policy 输出的末端 delta 通常交给这种控制器执行。

**Joint-space impedance control**：

$$
\tau = K(q_d-q) + D(\dot q_d-\dot q) + \tau_g(q)
$$

与位置控制的区别：刚度 $$K$$ 不再越大越好，而是按交互需求调；外力推臂时臂表现柔顺，撤力后回位。这是接触任务（抓取、装配、人机交互）的基础。

## Coding 任务

实现：

```text
src/robot_math/
  trajectory.py
  controllers.py
  joint_sim.py
```

`trajectory.py`：

```python
class TrapezoidProfile:
    def sample(self, t):  # returns q, qd, qdd
        ...
```

`controllers.py`：

```python
class PIDFFController:
    def compute(self, q, qd, q_ref, qd_ref, qdd_ref, dt): ...

class OperationalSpaceController:
    def compute(self, q, qd, x_ref, xd_ref, dt): ...

class JointImpedanceController:
    def compute(self, q, qd, q_ref, qd_ref, dt): ...
```

`joint_sim.py`：

```python
class SingleJointPlant:
    def step(self, u, dt): ...

class Planar2RPlant:
    # OSC/impedance 实验用，复用 Module 1 的 FK/Jacobian 与 A4 的 τ_g
    def step(self, tau, dt): ...
```

分工：单关节 plant 承载 PID/饱和/anti-windup/轨迹对比实验；2R plant 承载 OSC/impedance 实验（单关节没有任务空间，做不了 OSC 末端跟踪）。

仿真模型至少包含：

$$
I\ddot q + b\dot q + \tau_c\tanh(\dot q/\epsilon) + \tau_g(q) = \tau_{cmd}
$$

控制器：

$$
\begin{aligned}
\tau_{cmd}
&=
K_p(q_d-q)
+ K_d(\dot q_d-\dot q)
+ K_i\int(q_d-q)dt
+ I\ddot q_d
+ b\dot q_d
+ \tau_g(q_d)
\end{aligned}
$$

必须加入：

* torque saturation；
* velocity saturation；
* anti-windup；
* encoder quantization；
* sample time；
* command delay；
* optional backlash/deadzone；
* per-step logging（字段对齐 Module 6 的 episode schema）。

验收：

* 同一个目标位置，比较 step command vs trapezoid command。
* 输出 tracking error、peak torque、settling time、overshoot、saturation ratio、energy/current proxy。
* 至少一张图显示“轨迹规划比暴力阶跃更保护硬件”。
* OSC 实验：2R plant 跟踪一条末端直线轨迹，对比 OSC 与 joint-space PD 的末端误差形态。
* Impedance 实验：仿真中对 2R plant 施加外力，臂表现柔顺；撤力后回到目标 posture。出一张“刚度 K 大小对交互行为影响”的对比图。
* 输出 system-ID 计划：如何用单关节实验估计 $$I,b,\tau_c$$ 和重力项。

---

# 7. Module 5：ROS 2 / URDF 最小机械臂模型 + 月度设计评审（18h）

## 学习目标

本模块不是深入 ROS，而是把你前面的数学模型变成机器人软件系统能识别的模型：

```text
URDF link/joint
TF tree
joint_states
RViz visualization
ros2_control mock interface
```

环境按 0.5 节的前置决策执行：ROS 2 Jazzy + Ubuntu 24.04，在独立 Linux 机器或 ARM64 VM 里搭建，不评估其他版本（版本论证见第 1 节）。

时间分配：12h ROS + 6h 月度设计评审。执行顺序：ROS 部分（第 70-82 小时）→ Module 6（第 82-94 小时）→ 设计评审（第 94-100 小时），保证评审覆盖全部 artifact（含 MuJoCo 与 episode）。

## 阅读

必读：

* ROS 2 Jazzy installation/tutorials。([ROS Docs][9])
* URDF basics。
* ros2_control hardware interface types（重点看 `mock_components/GenericSystem`）。([ros2_control][19])

## Coding 任务

建立 ROS workspace：

```text
ros2_ws/
  src/
    arm2r_description/
      urdf/
        arm2r.urdf.xacro
      launch/
        display.launch.py
      rviz/
        arm2r.rviz
    arm2r_control_mock/
      src/
      config/
```

最低验收：

* RViz 中能看到 2R arm。
* `joint_state_publisher_gui` 能拖动两个关节（注意：拖动用 `_gui` 版本，基础包不带滑条）。
* TF tree 正确。
* link 长度与 Python 模型一致。
* 关节方向与 Python FK 一致。
* 提供一个 Python node，发布一条 Module 4 生成的 `trajectory_msgs/JointTrajectory`。
* 用 rosbag2 记录 `joint_states`、command、tracking error 或等价调试 topic，用 PlotJuggler 打开抽查曲线。([PlotJuggler][16])
* RViz 截图和 Python FK plot 对得上。
* URDF 里补全 `<inertial>` 与 visual/collision 几何（primitive 即可），Module 6 导入 MuJoCo 要用。

扩展验收：

* 用 ros2_control 的 `mock_components/GenericSystem` 配置 mock 硬件（不自己写 hardware interface）。
* 让 `joint_trajectory_controller` 执行轨迹。
* 不要求接真硬件。

---

# 8. Module 6：MuJoCo 三方验证 + episode 数据管线（12h）

## 学习目标

这是本月唯一的纯增量模块，把前面所有 artifact 接到 learning pipeline：

```text
同一只 2R 臂，三种表示交叉验证：
解析 Python（Module 1/2）
URDF + ROS 2（Module 5）
MuJoCo（本模块）

同一份数据格式，两种来源导出：
仿真日志（Module 4）
rosbag（Module 5）
→ episode dataset（对齐 LeRobot）
```

第三个月的 BC/Diffusion Policy 直接消费这个格式；Month 2 真机数据也进这个格式。

## Coding 任务（6h + 4h + 2h）

**MuJoCo 验证（6h）**：

* `pip install mujoco`（环境见 0.5 节）。([MuJoCo][12])
* 把 Module 5 的 URDF 导入 MuJoCo（需 `<inertial>` 与几何补全；必要时另写一份 MJCF）。
* 回放 Module 4 生成的梯形轨迹，记录关节与末端轨迹。
* 三方对照：同一组 `q`，解析 FK、TF 数据、MuJoCo FK 数值一致（容差 `< 1e-6`；RViz 截图作定性对照）。
* 输出 `notebooks/05_mujoco_validation.ipynb`。

**Episode schema（4h）**：

定义并文档化：

```python
RobotEpisode:
    observations   # joint_positions, joint_velocities, （后续月份加 images）
    actions        # joint_position_commands / torque_commands
    timestamps     # 统一时钟
    metadata       # joint config hash, controller params, dt
```

* 对齐 LeRobot dataset 格式（parquet 结构的 episode + metadata）。([LeRobot][13])
* 升级 `reports/logging_schema.md`：Module 3/4 的日志字段直接是 episode 字段的子集。

**转换脚本（2h）**：

* 仿真侧：`episode.py` 的 logger 直接落盘 episode。
* ROS 侧：`scripts/rosbag_to_episode.py`，rosbag2 → episode dataset。
* `datasets/` 下产出至少一条仿真 episode + 一条 ROS episode。
* 写一个最小 dataloader 验证两条 episode 都能被读取。

验收：

* MuJoCo 回放与解析 FK 一致，三方对照图放进 design review。
* 仿真与 ROS 两条轨迹导出为同一 episode 格式。
* dataloader 能读取并画出轨迹曲线。

---

# 9. 100 小时执行节奏

不要平均用力。你已经有足够数学和控制基础，时间应该向硬件约束、可诊断性和设计评审倾斜：

| 模块       |  小时 | 阅读/推导 | Coding/仿真 | 工程设计/安全 | 报告/复盘 |
| -------- | --: | ----: | --------: | -------: | ----: |
| Module 1 | 15h |    4h |        8h |       1h |    2h |
| Module 2 | 15h |    4h |        7h |       2h |    2h |
| Module 3 | 20h |    2h |        6h |      10h |    2h |
| Module 4 | 20h |    2h |       12h |       3h |    3h |
| Module 5 | 18h |    2h |        7h |       3h |    6h |
| Module 6 | 12h |    1h |        9h |       1h |    1h |

你要避免“读了很多但没有 artifact”。每个模块结束必须有代码、图、公式或设计计算、报告四件东西。Module 3 还必须额外有安全阈值和日志 schema。

各模块按顺序执行的累计时间：M1 0-15h，M2 15-30h，M3 30-50h，M4 50-70h，M5 ROS 部分 70-82h，M6 82-94h，设计评审 94-100h。

## 周里程碑

| 周 | 小时区间 | 末态检查点 |
| -- | ------- | -------- |
| W1 | 0-25h | Module 1 完成（含交叉验证）；Module 2 manipulability heatmap 出图；Linux 环境搭好（工时计入 Module 5） |
| W2 | 25-50h | Module 2 完成；Module 3 完成；**BOM 候选清单冻结，长交期件下单**（第 45-50 小时） |
| W3 | 50-75h | Module 4 完成（含仿真报告与 OSC/impedance 实验）；ROS 部分开工 |
| W4 | 75-100h | ROS 部分完成（≈82h）；Module 6 完成（≈94h）；Design Review（94-100h） |

## 降级方案（时间不够时的砍单顺序）

1. S-curve（本来就是加分项）。
2. ros2_control GenericSystem 扩展项（最低验收不受影响）。
3. MuJoCo 三方对照降级为单向验证（只验证 MuJoCo FK ≈ 解析 FK，B5 相应失分）。
4. OSC/impedance 两个实验保留一个（保 OSC，它直接服务 VLA 接口；B4 相应失分）。
5. 不砍：3R nullspace（难点+考点）、episode 格式（硬门槛）、风险表、power-on checklist。

降级不影响第 15 节的硬性门槛（门槛本身就是按最低可接受状态写的），但对应 rubric 题目正常失分，降级路径下 A 等（85+）实际不可达。

---

# 10. 第一个月总交付物

第 100 小时结束时，repo 应该长这样：

```text
robot_arm_month1/
  README.md
  pyproject.toml

  .github/
    workflows/
      ci.yml                 # 自动跑 pytest

  src/
    robot_math/
      se2.py
      arm2r.py
      arm3r.py
      plotting.py
      trajectory.py
      controllers.py         # PIDFF + OSC + impedance
      joint_sim.py           # 单关节 + 2R plant
      motor_sizing.py
      mujoco_sim.py
      episode.py             # RobotEpisode schema + dataloader

  tests/
    test_arm2r.py
    test_arm3r.py
    test_trajectory.py
    test_motor_sizing.py
    test_cross_validation.py

  configs/
    joint_elbow.yaml

  notebooks/
    01_workspace_and_jacobian.ipynb
    02_manipulability_and_error.ipynb
    03_motor_sizing.ipynb
    04_single_joint_sim.ipynb
    05_mujoco_validation.ipynb

  scripts/
    rosbag_to_episode.py

  datasets/
    sim_episode_001/
    ros_episode_001/

  reports/
    derivations.md
    month1_design_review.md
    bom_candidates.csv
    risk_register.md
    power_on_checklist.md
    logging_schema.md
    system_id_plan.md

  ros2_ws/
    src/
      arm2r_description/
      arm2r_control_mock/
```

`month1_design_review.md` 必须包含：

1. 2R FK/IK/Jacobian 推导。
2. manipulability 与 singularity 分析。
3. `τ=JᵀF` 推导与 OSC 控制律。
4. 单关节 sizing 计算与 datasheet 对照表。
5. 推荐电机/减速器/驱动/电源参数区间与执行器路线取舍（QDD vs 高减速比）。
6. 轨迹生成与单关节/2R 仿真结果（含 OSC/impedance 实验）。
7. ROS 2 URDF 截图。
8. rosbag/logging demo 与 episode 导出样例。
9. MuJoCo 三方对照结果。
10. 下月单关节测试台计划。
11. top-10 风险表，每项必须包含 mitigation、detection、pass/fail criterion。
12. 第一次上电流程，必须包含限流、速度、角度、温升、急停（含 stop category）、保险丝和机械限位阈值。

---

# 11. 月度设计评审 Rubric

建议形式：**约 6 小时 design review + artifact audit**，在所有模块完成之后执行（第 94-100 小时），工时计入 Module 5，不额外增加总工时。
原因是你不是在准备闭卷考试，而是在训练真实工程能力。评审包含理论推导、coding、仿真、工程设计、安全计划和可复现性。下面的题目不是额外长时考试，而是检查第一个月 artifact 是否真的达标。

总分 100：

```text
理论推导：45
Coding：35
工程设计：15
表达与可复现性：5
```

---

## Part A：理论推导题，45 分

### A1. 2R 机械臂运动学、IK 与奇异性，10 分

给定：

$$
p(q)=
\begin{bmatrix}
l_1\cos q_1+l_2\cos(q_1+q_2)\\
l_1\sin q_1+l_2\sin(q_1+q_2)
\end{bmatrix}
$$

要求：

1. 推导 closed-form IK。
2. 明确 elbow-up / elbow-down 两个分支。
3. 推导 Jacobian。
4. 证明：

$$
\det J = l_1l_2\sin q_2
$$

5. 解释 $$q_2=0,\pi$$ 时机械意义是什么。

优秀答案应包含 law of cosines：

$$
\cos q_2 =
\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2}
$$

以及：

$$
q_1 =
\operatorname{atan2}(y,x)
-
\operatorname{atan2}(l_2\sin q_2,l_1+l_2\cos q_2)
$$

---

### A2. Manipulability 与速度椭圆，8 分

定义：

$$
w(q)=\sqrt{\det(JJ^T)}
$$

要求：

1. 对 2R 机械臂证明：

$$
w(q)=|l_1l_2\sin q_2|
$$

2. 求最大 manipulability 的 $$q_2$$。
3. 用 SVD 解释速度椭圆主轴和奇异值的关系。
4. 解释为什么 $$w$$ 大不等于“所有任务都好”，还需要看任务方向。

优秀答案应指出：

$$
J=U\Sigma V^T
$$

单位关节速度球：

$$
|\dot q|\leq 1
$$

映射成任务空间速度椭圆：

$$
\dot x^T (JJ^T)^{-1}\dot x\leq 1
$$

椭圆半轴长度为 $$\sigma_1,\sigma_2$$。

---

### A3. 虚功原理、力/力矩映射与 OSC，7 分

要求从：

$$
\delta W = F^T\delta x = \tau^T\delta q
$$

推导：

$$
\tau=J^TF
$$

然后回答：

1. 当 $$J$$ 接近奇异时，某些方向的末端速度能力如何变化？
2. 某些方向的末端抗力能力如何变化？
3. 为什么“机械臂伸得很直时按压某些方向很硬，另一些方向很弱”？
4. 利用 $$\tau=J^TF$$ 写出 operational space control 控制律 $$\tau=J^T(K_p e+K_d\dot e)+\tau_g(q)$$，说明它相对 joint-space PD 的意义，以及为什么 learning policy 的末端 delta 输出适合交给 OSC 执行。

优秀答案应该把速度椭圆和力椭圆的对偶性说清楚。若忽略关节力矩上限细节，可以说明速度方向能力由 $$J$$ 的奇异值决定，而给定关节力矩约束下的末端力能力与 $$J^{-T}$$ 相关。

---

### A4. 重力矩推导，7 分

给定 2R 机械臂（**假设臂在竖直平面内运动**，重力沿 $$-y$$；若做水平面臂则重力项为零，需能说明这个区别）：

* link 1 mass $$m_1$$，质心距离 joint 1 为 $$r_1$$；
* link 2 mass $$m_2$$，质心距离 joint 2 为 $$r_2$$；
* payload mass $$m_p$$，位于 link 2 末端。

要求用势能：

$$
V(q)=mgy
$$

推导：

$$
\tau_g(q)=\frac{\partial V}{\partial q}
$$

写出 $$\tau_{g1}, \tau_{g2}$$。

优秀答案应得到类似：

$$
V =
m_1g r_1\sin q_1
+
m_2g\left(l_1\sin q_1+r_2\sin(q_1+q_2)\right)
+
m_pg\left(l_1\sin q_1+l_2\sin(q_1+q_2)\right)
$$

所以：

$$
\begin{aligned}
\tau_{g1}
&=
g\left[
m_1r_1\cos q_1
+ m_2(l_1\cos q_1+r_2\cos(q_1+q_2))
+ m_p(l_1\cos q_1+l_2\cos(q_1+q_2))
\right]
\end{aligned}
$$

$$
\begin{aligned}
\tau_{g2}
&=
g\left[
m_2r_2\cos(q_1+q_2)
+ m_pl_2\cos(q_1+q_2)
\right]
\end{aligned}
$$

---

### A5. 减速比 trade-off，8 分

单关节输出端需要：

$$
\tau_{out}=I_{out}\ddot q+\tau_g
$$

电机转子惯量 $$I_m$$，减速比 $$N$$，效率 $$\eta$$。

要求推导电机侧 torque：

$$
\tau_m(N)
=
\frac{I_{out}\ddot q+\tau_g}{\eta N}
+ I_mN\ddot q
$$

并求无约束最优 $$N^*$$。

优秀答案：

$$
\tau_m(N)=\frac{A}{N}+BN
$$

$$
N^*=\sqrt{\frac{A}{B}}
$$

其中：

$$
A=\frac{I_{out}\ddot q+\tau_g}{\eta},
\quad
B=I_m\ddot q
$$

然后必须说明现实中还要满足：

$$
\omega_m=N\omega_q\leq \omega_{m,max}
$$

以及 motor torque-speed envelope、热限制、backlash、效率、刚度、成本等约束，并能用这个框架解释 QDD（低 $$N$$）与谐波/摆线（高 $$N$$）路线取舍。

---

### A6. Damped least squares IK，5 分

要求证明：

$$
\min_{\dot q}
|J\dot q-v|_2^2+\lambda^2|\dot q|_2^2
$$

的解为：

$$
\dot q =
(J^TJ+\lambda^2I)^{-1}J^Tv
$$

并用 SVD 解释为什么它在奇异点附近比 Moore-Penrose pseudoinverse 稳定。

优秀答案应写出增益：

$$
\frac{\sigma_i}{\sigma_i^2+\lambda^2}
$$

而 pseudoinverse 的增益是：

$$
\frac{1}{\sigma_i}
$$

所以当 $$\sigma_i\to0$$ 时，DLS 不会爆炸。

---

# 12. Part B：Coding 题，35 分

## B1. `Planar2R` / `Planar3R` 运动学库，10 分

实现：

```python
class Planar2R:
    def fk(self, q: np.ndarray) -> np.ndarray: ...
    def ik(self, p: np.ndarray, elbow: str = "up") -> np.ndarray: ...
    def jacobian(self, q: np.ndarray) -> np.ndarray: ...
    def manipulability(self, q: np.ndarray) -> float: ...
    def dls_ik_step(self, q, v, lam=1e-2): ...

class Planar3R:
    def fk(self, q: np.ndarray) -> np.ndarray: ...
    def jacobian(self, q: np.ndarray) -> np.ndarray: ...
    def dls_ik_step(self, q, v, lam=1e-2): ...
    def nullspace_projector(self, q, lam=1e-2): ...
    def joint_limit_gradient(self, q): ...
```

测试要求：

1. FK/IK round trip。
2. Analytic Jacobian vs finite difference。
3. singularity detection。
4. DLS IK 在奇异点附近不爆炸。
5. 3R nullspace objective 能改变 posture，且不显著破坏末端主任务。
6. 与 roboticstoolbox-python / Pinocchio 的 golden-value 交叉验证。

必须提交：

```text
tests/test_arm2r.py
tests/test_arm3r.py
tests/test_cross_validation.py
notebooks/01_workspace_and_jacobian.ipynb
```

---

## B2. Manipulability 与误差传播可视化，5 分

生成：

1. manipulability heatmap；
2. condition number heatmap；
3. 至少 5 个位形的 velocity ellipse；
4. 至少 5 个位形的 encoder-noise induced task-space covariance ellipse。

要求在报告中解释：

$$
\Sigma_x=J\Sigma_qJ^T
$$

并说明哪个区域适合精细操作。

---

## B3. Motor sizing notebook，6 分

写一个 notebook，输入 joint/link/motor/reducer 参数，输出：

* worst-case gravity torque；
* output acceleration torque；
* motor-side torque vs gear ratio；
* motor speed vs gear ratio；
* current/thermal feasibility；
* encoder quantization effect；
* feasible gear ratio interval；
* recommended gear ratio；
* safety margin；
* logging schema（字段定义；Module 6 对齐 episode 格式）。

必须包含参数 sweep 图。

必须包含 datasheet 对照表：至少 2 款真实产品（如 CubeMars AK / MyActuator RMD-X / Dynamixel），结论是可买/不可买及理由。

建议函数签名：

```python
def gravity_torque_2r(params, q):
    ...

def required_motor_torque(tau_out, qdd, N, eta, Im):
    ...

def sweep_gear_ratio(params, N_min=5, N_max=150):
    ...
```

---

## B4. 轨迹生成与单关节仿真，9 分

实现 trapezoidal profile：

```python
class TrapezoidProfile:
    def __init__(self, q0, qf, vmax, amax): ...
    def sample(self, t):  # q, qd, qdd
        ...
```

实现 plant：

```python
class SingleJointPlant:
    def __init__(self, I, b, tau_c, q0=0.0, qd0=0.0): ...
    def step(self, tau_cmd, dt): ...

class Planar2RPlant:
    # OSC/impedance 实验用，复用 Module 1 的 FK/Jacobian 与 A4 的 τ_g
    def step(self, tau_cmd, dt): ...
```

实现控制器：

```python
class PIDFFController:
    def compute(self, q, qd, q_ref, qd_ref, qdd_ref, dt): ...

class OperationalSpaceController:
    def compute(self, q, qd, x_ref, xd_ref, dt): ...

class JointImpedanceController:
    def compute(self, q, qd, q_ref, qd_ref, dt): ...
```

PID/轨迹对比实验在单关节 plant 上进行；OSC/impedance 实验在 2R plant 上进行。

比较两种输入：

```text
case 1: step command
case 2: trapezoid trajectory
```

输出：

* tracking error；
* peak torque；
* overshoot；
* settling time；
* torque saturation ratio；
* anti-windup behavior；
* command/current/temperature proxy log；
* OSC 末端直线跟踪实验（对比 joint-space PD）；
* impedance 柔顺实验（外力推/撤力回位，刚度 K 对比）；
* plots。

通过标准：

```text
仿真稳定
单位测试通过
图表可复现
报告能解释为什么轨迹生成降低机械冲击
报告能说明 OSC/impedance 各自适用的任务类型
```

---

## B5. MuJoCo 验证与 episode 数据管线，5 分

实现：

1. URDF（或 MJCF）导入 MuJoCo，回放 Module 4 的梯形轨迹。
2. 三方对照：解析 FK / TF / MuJoCo FK 数值一致（容差 `< 1e-6`）。
3. `RobotEpisode` schema（observations/actions/timestamps/metadata），对齐 LeRobot dataset 格式。
4. `scripts/rosbag_to_episode.py`：rosbag2 → episode dataset；仿真侧由 `episode.py` 直接落盘。
5. `datasets/` 下至少一条仿真 episode + 一条 ROS episode。

通过标准：

```text
dataloader 能读取两种来源的 episode
格式文档在 logging_schema.md 中完整
三方对照图进入 design review
```

---

# 13. Part C：工程设计题，15 分

## C1. 单关节测试台方案，8 分

你要设计一个单关节测试台，至少包含：

```text
电机
减速器/同步带
输出轴
轴承座
编码器
负载盘/可调负载
限位开关
急停
驱动器
电源
保险丝
日志接口
```

提交：

1. 结构草图或 CAD 截图。
2. 电气连接图。
3. 风险表。
4. 测试计划。
5. 日志字段定义。
6. 安全阈值表。
7. 执行器路线取舍说明（QDD vs 谐波/摆线 vs 成品舵机，结合 datasheet 对照）。

风险表至少包含：

```text
过流
过热
编码器方向反
限位失效
电源压降
线束拉扯
驱动器保护
机械卡死
负载脱落
急停无效
```

风险表每一行必须包含：

```text
risk
cause
effect
prevention
detection
test
pass/fail criterion
```

---

## C2. 安全与测试计划，7 分

写出第一个硬件上电流程：

```text
1. 不接电机，只测电源输出
2. 接驱动，不使能
3. 接电机，限流最低
4. 空载低速转动
5. 验证编码器方向
6. 验证限位
7. 验证急停
8. 小幅位置闭环
9. 加负载
10. 连续运行温升测试
```

必须说明每一步的 pass/fail criterion，并写成表格：

```text
step
precondition
action
limits
expected observation
pass criterion
fail action
logged signals
```

最低阈值要求：

```text
首次使能电流限制
首次运动最大角度
首次运动最大速度
驱动器温升上限
电机外壳温升上限
电源电压跌落上限
E-stop 是否硬切 drive enable（说明所属 IEC 60204-1 stop category；桌面单关节建议 Category 0 立即断电，并给理由）
机械限位是否先于软件限位保护
编码器方向验证方法
日志采样频率
```

---

# 14. Part D：表达与可复现性，5 分

要求：

* `README.md` 里能一键说明如何跑测试。
* CI：GitHub Actions 自动跑 pytest。
* 所有 notebook 可从头运行。
* 所有公式符号一致。
* 所有图有标题、单位、坐标轴。
* 所有参数来自 YAML/JSON，不要散落在代码里。
* 报告中明确区分 assumption、measurement、calculation、decision。
* rosbag 或 CSV 日志能复现一条仿真/ROS 轨迹。
* 至少一条仿真轨迹 + 一条 ROS 轨迹导出为同一 episode 格式，dataloader 可读取。

---

# 15. 设计评审通过标准

我建议设四级：

```text
A 等：85+
可以进入下月真实单关节硬件调试。

B 等：70~84
可以继续，但下月前必须补齐 sizing 或仿真薄弱项。

C 等：60~69
不要买全套 CNC；先把数学/仿真/安全方案补完。

<60
说明第一个月 artifact 不足，继续做 2R + 单关节，不进入六轴。
```

硬性门槛（按最低可接受状态设定，降级执行时也不放宽）：

```text
Planar2R FK/IK/Jacobian 单元测试必须通过
Planar3R DLS/nullspace 单元测试必须通过
roboticstoolbox/Pinocchio 交叉验证必须通过
motor sizing notebook 必须有参数 sweep + datasheet 对照
轨迹仿真必须能复现
风险表必须完整
power-on checklist 必须包含数值阈值与 stop category 说明
logging schema 必须 episode 兼容
MuJoCo FK 与解析 FK 一致
仿真与 ROS 轨迹均能导出为 episode dataset
```

只要这些硬性门槛没过，不建议进入真实单关节上电；单关节上电没过，更不建议进入全臂装配。

---

# 16. 第一个月之后的衔接

第二个月应该进入：

```text
真实单关节测试台（上电流程实战 + system-ID + 背隙/温升/重复定位）
→ 2R 小臂实体
→ 相机标定 / AprilTag
→ ROS 2 joint state 与真机数据打通
→ 真机数据直接进 episode 格式
```

第三个月：

```text
teleop 数据采集
→ Behavior Cloning / Diffusion Policy（LeRobot，直接消费本月 episode 格式）
→ MuJoCo 里做策略评估
→ RL fine-tuning 备选（届时再评估 Isaac Lab，需要 GPU 环境）
```

第四个月及以后：

```text
VLA / robot agent
底层控制器直接复用 Module 4 的 OSC/impedance
```

也就是说，第一个月是 **带具身智能接口的机器人系统校准月**：本体这条腿扎实补，每个 artifact 的出口同时对准 learning pipeline。它的价值不是“学完很多知识”，而是让你从第二个月开始不再盲目买件、盲目调 PID、盲目装全臂，并且从第三个月开始数据、仿真、控制接口全部现成。

[1]: https://hades.mech.northwestern.edu/images/7/7f/MR.pdf?utm_source=chatgpt.com "MODERN ROBOTICS - Mech"
[2]: https://www.pearson.com/en-us/subject-catalog/p/introduction-to-robotics-mechanics-and-control/P200000003304/9780137848744?srsltid=AfmBOoqSd16GM2jiK69_Uq3-3D6dVIjebsxJZuw19ySxjcDoOgZ10Suv&utm_source=chatgpt.com "Introduction to Robotics: Mechanics and Control - Pearson"
[3]: https://link.springer.com/book/10.1007/978-1-4899-7560-7?utm_source=chatgpt.com "Rigid Body Dynamics Algorithms | Springer Nature Link"
[4]: https://www.orientalmotor.com/technology/motor-sizing-calculations.html?utm_source=chatgpt.com "Motor Sizing Calculations"
[5]: https://simplefoc.com/?utm_source=chatgpt.com "SimpleFOC"
[6]: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html?utm_source=chatgpt.com "Ubuntu (deb packages) - Jazzy documentation"
[7]: https://tsuneo-yoshikawa.my.coocan.jp/PDF-of-Papers/1985-EP2.pdf?utm_source=chatgpt.com "Manipulability of"
[8]: https://link.springer.com/book/10.1007/978-1-84628-642-1?utm_source=chatgpt.com "Robotics: Modelling, Planning and Control - Springer Nature"
[9]: https://docs.ros.org/en/jazzy/Installation.html?utm_source=chatgpt.com "Installation — ROS 2 Documentation: Jazzy documentation"
[10]: https://docs.ros.org/en/kilted/Releases/Release-Lyrical-Luth.html "Lyrical Luth — ROS 2 Documentation"
[11]: https://moveit.ai/install-moveit2/binary/ "MoveIt 2 Binary Install"
[12]: https://github.com/google-deepmind/mujoco "MuJoCo"
[13]: https://github.com/huggingface/lerobot "LeRobot"
[14]: https://github.com/stack-of-tasks/pinocchio "Pinocchio"
[15]: https://github.com/petercorke/robotics-toolbox-python "Robotics Toolbox for Python"
[16]: https://github.com/facontidavide/PlotJuggler "PlotJuggler"
[17]: https://www.cubemars.com/ "CubeMars"
[18]: https://www.myactuator.com/ "MyActuator"
[19]: https://control.ros.org/ "ros2_control documentation"
