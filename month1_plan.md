
下面这个大纲按 **100 小时** 设计。它不是面向初学者的“机器人入门课”，而是面向你这种 **University of Edinburgh AI 方向 master、EE 本科、8 年行业经验、懂本科控制理论、MPC/RL 接近 PhD 水平、PID 专家级、convex optimization master 水平** 的项目制训练。

第一个月的核心目标不是把六轴机械臂装完，而是完成：

```text
数学主线：2R/3R 机械臂运动学、Jacobian、奇异性、静力映射、DLS IK、轨迹生成
工程主线：单关节电机/减速器/负载建模、选型、测试、日志、安全阈值
软件主线：Python kinematics/sizing/simulation 库 + ROS 2/URDF/rosbag 最小闭环
硬件主线：准备可诊断的单关节测试台，而不是直接全臂联调
```

---

# 0. 第一个月学习目标

到第 100 小时结束，你应该能独立完成以下事情：

1. 对 2R/3R 平面臂推导并实现 FK、IK、Jacobian、奇异性、manipulability、DLS IK 与 nullspace joint-limit avoidance。
2. 用虚功原理推导 `τ = JᵀF`，并能解释为什么接近奇异位形时“位置/力”的能力会退化。
3. 对机械臂某一关节做电机、减速器、编码器、驱动、电源、热限制、限流和保险丝的初步 sizing。
4. 实现 trapezoidal 轨迹生成，并能把轨迹、PID+前馈、anti-windup、饱和、编码器量化、背隙、延迟、日志放进同一个仿真；S-curve 作为加分项。
5. 用 Python 写出可测试的 `arm_kinematics`、`motor_sizing` 与 `joint_sim` 小库。
6. 用 ROS 2 + URDF/RViz 建出一个最小 2R/3R arm model，并能记录 `joint_states`、command、error。
7. 输出一份 `Month-1 Design Review`：包括数学推导、代码结果、BOM 草案、风险表、安全阈值、日志 schema、下月硬件实验计划。

本月刻意不做 LLM agent、不做 RL、不做机器狗、不做移动底盘，也不直接全量复刻六轴臂。你已经会 MPC/RL/优化，这个月最重要的是把 **机器人几何、执行器物理、硬件安全、实验可诊断性** 补起来。

---

# 1. 权威教材/论文/文档清单

主教材用 **Lynch & Park, Modern Robotics**，但只做定向阅读，不做线性刷书。它的优势是用 POE、Lie group、Jacobian、twist/wrench 统一机械臂运动学和控制，适合你的数学背景；官方也提供了书籍与课程资源。([hades.mech.northwestern.edu][1])

辅助教材用 **Craig, Introduction to Robotics: Mechanics and Control** 和 **Siciliano et al., Robotics: Modelling, Planning and Control**。Craig 更接近传统工业机器人 DH/坐标系表达；Siciliano 覆盖机械建模、规划与控制，是经典研究生级机器人教材。([Pearson][2])

动力学算法暂时只读 Featherstone 的前导材料。Featherstone 的 **Rigid Body Dynamics Algorithms** 以 6D spatial vector notation 系统处理刚体动力学，是以后做全身控制、机器狗、移动操作、人形机器人时非常重要的基础；但第一个月只需要知道它的视角，不必深挖 ABA/CRBA。([Springer][3])

执行器 sizing 读 Oriental Motor 的 motor sizing calculation。它给出了实际工程里如何从负载转矩、加速转矩、惯量、速度曲线反推电机和减速器规格。([Oriental Motor][4])

FOC/电机控制恢复手感可以读 SimpleFOC。SimpleFOC 是面向 BLDC 和步进电机的开源 FOC 库，官方说明其目标是提供 torque、velocity、position control，并支持常见 MCU、驱动器和传感器组合；对应 JOSS 论文也可作为引用入口。([Simple FOC][5])

软件栈建议使用 ROS 2 Jazzy + MoveIt 2 + ros2_control，前提是本月环境以 Ubuntu 24.04 为主。注意截至 2026-06-08，ROS 2 Lyrical Luth 已经是最新 LTS；Jazzy 是仍受支持、生态更保守的旧 LTS，适合第一个月降低环境变量。ROS 2 Jazzy 官方文档支持 Ubuntu 24.04 的 deb 安装；MoveIt 2 binary installation 也覆盖 Jazzy on Ubuntu 24.04；ros2_control 官方文档说明硬件接口通过 URDF 描述并抽象为硬件组件/接口。([ROS Docs][6], [ROS Docs][10], [MoveIt][11])

论文只读两篇：Yoshikawa 1985 manipulability 和 Paul/Shimano/Mayer 1981 kinematic control equations。前者给出 manipulability measure，是理解奇异性、dexterity 和轨迹质量的核心；后者是经典工业机械臂运动学求解文献。([Tsuneo Yoshikawa][7])

---

# 2. 100 小时总分配

| 模块       |  小时 | 主题                                            | 产出                                                      |
| -------- | --: | --------------------------------------------- | ------------------------------------------------------- |
| Module 1 | 15h | 几何建模：2R/3R FK/IK/Jacobian、DLS、nullspace       | `arm2r.py`、`arm3r.py`、推导笔记、workspace 图                 |
| Module 2 | 20h | 静力学、manipulability、奇异性、误差传播                   | manipulability/condition heatmap、`τ=JᵀF` 推导、误差椭圆        |
| Module 3 | 25h | 执行器/减速器 sizing、热/电流/速度 envelope、安全阈值、日志 schema | motor sizing notebook、BOM v0、power-on checklist、risk table |
| Module 4 | 20h | 轨迹生成、单关节仿真、PID+前馈+anti-windup+饱和+可诊断日志       | `trajectory.py`、`joint_sim.py`、仿真报告、system-ID 计划        |
| Module 5 | 20h | ROS 2/URDF 最小机械臂模型 + 月度设计评审                    | ROS package、rosbag/logging demo、Month-1 Design Review     |

---

# 3. Module 1：几何建模、2R/3R 与 DLS IK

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

* Modern Robotics Chapter 2：只看 configuration space 的定义与例子。
* Modern Robotics Chapter 3：只看 SE(2)/SE(3)、twist 的表达，不做全章习题。
* Modern Robotics Chapter 4 前半：forward kinematics。
* Craig Chapter 2/3：坐标变换与 DH 表达，对照 POE 思路。([hades.mech.northwestern.edu][1])

选读：

* Siciliano Chapter 2：kinematics。
* Paul/Shimano/Mayer 1981：看工业机械臂解析 IK 的风格，不需要完全复现。([Springer][8])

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

验收：

* FK/IK round-trip error `< 1e-8`，边界点除外。
* Analytic Jacobian 与 finite difference Jacobian 误差 `< 1e-6`。
* 3R DLS 在非奇异区域能收敛到目标位置，接近奇异点时 joint velocity 不爆炸。
* nullspace 项能改变 posture，但不显著破坏 primary end-effector task。
* 画出 workspace。
* 画出 manipulability heatmap。

---

# 4. Module 2：静力学、奇异性、manipulability 与误差传播

## 学习目标

你要从控制工程视角理解一个核心事实：

```text
机械臂的几何条件数决定了末端速度、末端力、编码器误差、轨迹跟踪误差如何被放大。
```

这比“会算 IK”重要得多。

## 阅读

必读：

* Modern Robotics Chapter 5：velocity kinematics and statics。
* Yoshikawa 1985 manipulability paper。([hades.mech.northwestern.edu][1])

选读：

* Siciliano 的 differential kinematics 相关章节。
* Featherstone Chapter 1/2：只看 spatial vector notation 的思想。([Springer][8])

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

输出 3 张图：

1. workspace heatmap：颜色为 `w(q)`。
2. condition number heatmap。
3. 给定编码器噪声 $$\Sigma_q=\sigma^2I$$，末端协方差：

$$
\Sigma_x = J\Sigma_qJ^T
$$

画出若干位置的误差椭圆。

验收：

* 能解释为什么某些点“能到但不好用”。
* 能把奇异性、误差放大、末端力能力统一到 Jacobian 的谱性质上。

---

# 5. Module 3：执行器、减速器与单关节 sizing

## 学习目标

这一模块是本月最该加重的部分。你需要把一个关节建模为：

```text
电机 → 减速器/同步带 → 关节 → 连杆/负载 → 编码器/限位/驱动/电源
```

目标不是买最贵的电机，而是能在买件前说清楚：负载 envelope、电流/热限制、速度约束、减速器效率、背隙/刚度、保险丝、急停链路、日志字段和测试阈值。

## 阅读

必读：

* Oriental Motor motor sizing calculations：重点看 load torque、acceleration torque、inertia、safety factor。([Oriental Motor][4])
* Modern Robotics Chapter 8 前半：dynamics 的基本形式。
* SimpleFOC 文档：理解 FOC、BLDC/stepper、position/velocity/torque control 的工程接口。([Simple FOC][5])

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

这个推导很优雅，也很实用：减速比不是越大越好。减速比增大可以降低负载反射到电机侧的转矩，但会增加电机转子自身加速项，并限制输出速度。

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
* logging schema。

验收：

* 至少 sweep `N ∈ [5, 150]`。
* 画出 torque-speed feasibility plot。
* 报告里明确写出：最危险姿态、最大静态转矩、最大动态转矩、推荐减速比、连续运行风险、限流值、保险丝规格、急停切断对象。
* 输出 `configs/joint_elbow.yaml`、`reports/bom_v0.csv`、`reports/power_on_checklist.md`、`reports/logging_schema.md`。

---

# 6. Module 4：轨迹生成、单关节仿真与控制闭环

## 学习目标

你已经非常熟 PID，所以这里不训练 PID 本身。重点是：真实硬件上控制器必须和轨迹、饱和、前馈、anti-windup、限流、延迟、量化、背隙、热限制、日志和可诊断性一起考虑。

## 阅读

必读：

* Modern Robotics Chapter 9：trajectory generation。
* Siciliano 轨迹规划相关章节。
* SimpleFOC position/velocity/torque control 相关文档。([hades.mech.northwestern.edu][1])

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

## Coding 任务

实现：

```text
src/robot_math/
  trajectory.py
  joint_sim.py
```

`trajectory.py`：

```python
class TrapezoidProfile:
    def sample(self, t):  # returns q, qd, qdd
        ...
```

`joint_sim.py`：

```python
class SingleJointPlant:
    def step(self, u, dt): ...
```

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
* per-step logging。

验收：

* 同一个目标位置，比较 step command vs trapezoid command。
* 输出 tracking error、peak torque、settling time、overshoot、saturation ratio、energy/current proxy。
* 至少一张图显示“轨迹规划比暴力阶跃更保护硬件”。
* 输出 system-ID 计划：如何用单关节实验估计 $$I,b,\tau_c$$ 和重力项。

---

# 7. Module 5：ROS 2 / URDF 最小机械臂模型 + 月度设计评审

## 学习目标

本模块不是深入 ROS，而是把你前面的数学模型变成机器人软件系统能识别的模型：

```text
URDF link/joint
TF tree
joint_states
RViz visualization
ros2_control mock interface
```

如果本月使用 Ubuntu 24.04，ROS 2 Jazzy 是合适的保守起点；如果你新开 Ubuntu 26.04 环境，可以评估 ROS 2 Lyrical。这里不把 ROS 版本本身作为学习重点，目标是把前面 Python 模型、URDF、joint state、trajectory command、日志打通。([ROS Docs][6], [ROS Docs][10], [MoveIt][11])

## 阅读

必读：

* ROS 2 Jazzy installation/tutorials。
* URDF basics。
* ros2_control hardware interface types。
* MoveIt 2 getting started。([ROS Docs][9])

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
* joint_state_publisher 能拖动两个关节。
* TF tree 正确。
* link 长度与 Python 模型一致。
* 关节方向与 Python FK 一致。
* 提供一个 Python node，发布一条 Module 4 生成的 `trajectory_msgs/JointTrajectory`。
* 用 rosbag2 记录 `joint_states`、command、tracking error 或等价调试 topic。
* RViz 截图和 Python FK plot 对得上。

扩展验收：

* 用 ros2_control 写一个 mock hardware interface。
* 让 `joint_trajectory_controller` 执行轨迹。
* 不要求接真硬件。

---

# 8. 100 小时执行节奏

不要平均用力。你已经有足够数学和控制基础，时间应该向硬件约束、可诊断性和设计评审倾斜：

| 模块       |  小时 | 阅读/推导 | Coding/仿真 | 工程设计/安全 | 报告/复盘 |
| -------- | --: | ----: | --------: | -------: | ----: |
| Module 1 | 15h |    4h |        8h |       1h |    2h |
| Module 2 | 20h |    6h |        9h |       2h |    3h |
| Module 3 | 25h |    3h |        7h |      12h |    3h |
| Module 4 | 20h |    2h |       12h |       3h |    3h |
| Module 5 | 20h |    2h |        8h |       4h |    6h |

你要避免“读了很多但没有 artifact”。每个模块结束必须有代码、图、公式或设计计算、报告四件东西。Module 3 还必须额外有安全阈值和日志 schema。

---

# 9. 第一个月总交付物

第 100 小时结束时，repo 应该长这样：

```text
robot_arm_month1/
  README.md
  pyproject.toml

  src/
    robot_math/
      se2.py
      arm2r.py
      arm3r.py
      trajectory.py
      joint_sim.py
      motor_sizing.py

  tests/
    test_arm2r.py
    test_arm3r.py
    test_trajectory.py
    test_motor_sizing.py

  configs/
    joint_elbow.yaml

  notebooks/
    01_workspace_and_jacobian.ipynb
    02_manipulability_and_error.ipynb
    03_motor_sizing.ipynb
    04_single_joint_sim.ipynb

  reports/
    derivations.md
    month1_design_review.md
    bom_v0.csv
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
3. `τ=JᵀF` 推导。
4. 单关节 sizing 计算。
5. 推荐电机/减速器/驱动/电源参数区间。
6. 轨迹生成与单关节仿真结果。
7. ROS 2 URDF 截图。
8. rosbag/logging demo。
9. 下月单关节测试台计划。
10. top-10 风险表，每项必须包含 mitigation、detection、pass/fail criterion。
11. 第一次上电流程，必须包含限流、速度、角度、温升、急停、保险丝和机械限位阈值。

---

# 10. 月度设计评审 Rubric

建议形式：**20 小时 design review + artifact audit**，包含在 Module 5 的 20 小时内，不额外增加总工时。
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

### A3. 虚功原理与力/力矩映射，7 分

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

优秀答案应该把速度椭圆和力椭圆的对偶性说清楚。若忽略关节力矩上限细节，可以说明速度方向能力由 $$J$$ 的奇异值决定，而给定关节力矩约束下的末端力能力与 $$J^{-T}$$ 相关。

---

### A4. 重力矩推导，7 分

给定 2R 机械臂：

* link 1 mass $$m_1$$，质心距离 joint 1 为 $$r_1$$；
* link 2 mass $$m_2$$，质心距离 joint 2 为 $$r_2$$；
* payload mass $$m_p$$，位于 link 2 末端；
* 重力沿 $$-y$$ 方向。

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

以及 motor torque-speed envelope、热限制、backlash、效率、刚度、成本等约束。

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

# 11. Part B：Coding 题，35 分

## B1. `Planar2R` / `Planar3R` 运动学库，12 分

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

必须提交：

```text
tests/test_arm2r.py
tests/test_arm3r.py
notebooks/01_workspace_and_jacobian.ipynb
```

---

## B2. Manipulability 与误差传播可视化，6 分

生成：

1. workspace 图；
2. manipulability heatmap；
3. condition number heatmap；
4. 至少 5 个位形的 velocity ellipse；
5. 至少 5 个位形的 encoder-noise induced task-space covariance ellipse。

要求在报告中解释：

$$
\Sigma_x=J\Sigma_qJ^T
$$

并说明哪个区域适合精细操作。

---

## B3. Motor sizing notebook，7 分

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
* logging schema。

必须包含参数 sweep 图。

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

## B4. 轨迹生成与单关节仿真，10 分

实现 trapezoidal profile：

```python
class TrapezoidProfile:
    def __init__(self, q0, qf, vmax, amax): ...
    def sample(self, t):  # q, qd, qdd
        ...
```

实现单关节 plant：

```python
class SingleJointPlant:
    def __init__(self, I, b, tau_c, q0=0.0, qd0=0.0): ...
    def step(self, tau_cmd, dt): ...
```

实现控制器：

```python
class PIDFFController:
    def compute(self, q, qd, q_ref, qd_ref, qdd_ref, dt): ...
```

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
* plots。

通过标准：

```text
仿真稳定
单位测试通过
图表可复现
报告能解释为什么轨迹生成降低机械冲击
```

---

# 12. Part C：工程设计题，15 分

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
E-stop 是否硬切 drive enable
机械限位是否先于软件限位保护
编码器方向验证方法
日志采样频率
```

---

# 13. Part D：表达与可复现性，5 分

要求：

* `README.md` 里能一键说明如何跑测试。
* 所有 notebook 可从头运行。
* 所有公式符号一致。
* 所有图有标题、单位、坐标轴。
* 所有参数来自 YAML/JSON，不要散落在代码里。
* 报告中明确区分 assumption、measurement、calculation、decision。
* rosbag 或 CSV 日志能复现一条仿真/ROS 轨迹。

---

# 14. 设计评审通过标准

我建议设三级：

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

硬性门槛：

```text
Planar2R FK/IK/Jacobian 单元测试必须通过
Planar3R DLS/nullspace 单元测试必须通过
motor sizing notebook 必须有参数 sweep
轨迹仿真必须能复现
风险表必须完整
power-on checklist 必须包含数值阈值
logging schema 必须完整
```

只要这些硬性门槛没过，不建议进入真实单关节上电；单关节上电没过，更不建议进入全臂装配。

---

# 15. 第一个月之后的衔接

第二个月应该进入：

```text
真实单关节测试台
→ 电机/驱动/编码器闭环
→ 背隙、温升、重复定位测试
→ 2R 小臂实体
→ ROS 2 joint state 与真机数据打通
```

也就是说，第一个月是 **mathematical and engineering calibration month**。它的价值不是“学完很多知识”，而是让你从第二个月开始不再盲目买件、盲目调 PID、盲目装全臂。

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
