# Milestone 8（MS08）：跨过 2D→3D 最大鸿沟：SO(3)/SE(3) 对数姿态误差、四元数双覆盖陷阱、Space vs Body Jacobian 与 7 轴 OpenArm Pinocchio 对账

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第三幕开篇里程碑 `MS08`（预计学时 ~5h）。
> 核心知识点与公式速查见 [notes.md](notes.md)；配套随堂考题（100 分制，不含答案）见 [exam.md](exam.md)；手工验算参考答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

在二维平面里，角度是交换阿贝尔群 $SO(2) \cong S^1$，姿态误差可以直接相减 $e_\theta = \theta_d - \theta$；一旦踏入三维空间，**非交换弯曲流形 $SO(3)$ 的几何陷阱、四元数的双覆盖拓扑以及不同动力学引擎相反的 6D 旋量序**，是吞噬无数控制与 RL 工程师的百慕大三角。完成本 Milestone 后，你将一次性趟平所有暗礁，交付三项硬核成果：

1. **零黑盒、全边界数值稳定的手写李群运动学内核 `spatial.py`**：
   不依赖 `SciPy` 或任何外部变换库，用约 220 行纯 `NumPy` 写出工业级精度的 `SO(3)/SE(3)` 核心算子：`skew`, `vee`, `exp_so3`（Rodrigues 指数映射）, `log_so3`（覆盖 $\theta \to 0$ 泰勒消奇异与 $\theta = \pi$ 对称秩 1 矩阵 $R + I = 2\hat\omega\hat\omega^T$ 精确选主元提取轴向，彻底消灭 `0/0 = NaN`！）, `exp_se3`, `log_se3`, `adjoint`, `poe_fk_space`, `poe_fk_body`, `jacobian_space`, `jacobian_body` 以及带最短测地线保护的四元数姿态误差 `quat_orientation_error`。
2. **7 轴开源力控臂 `OpenArm` × `Pinocchio` 1,000 组随机位形黄金对账 `< 1e-7`**：
   加载全球主流达妙 QDD 开源 7 轴人形机械臂 [`OpenArm`](https://github.com/enactic/openarm) 官方 URDF，自动从零位构型提取 $M \in SE(3)$ 与 7 条空间螺旋轴 $\{\mathcal{S}_1, \dots, \mathcal{S}_7\}$。在全配置空间 $q \in [-\pi, \pi]^7$ 随机采样 **1,000 组关节角**：
   - 你的 `poe_fk_space(q)`、`poe_fk_body(q)` 与 [`Pinocchio`](https://github.com/stack-of-tasks/pinocchio) 正运动学的李代数测地线残差 $\|\log_{SE(3)}(T_{\text{pin}}^{-1} T_{\text{ours}})\|_2 < 10^{-7}$（双精度实测达 `~1e-15`）；
   - 写清置换算子 $\Pi$ 与参考系变换，将你按 MR `[\omega; v]` 序求出的 $J_b(q), J_s(q)$ 无缝对齐到 `Pinocchio` 的 `[v; \omega]` 序三种枚举模式（`LOCAL`、`WORLD`、`LOCAL_WORLD_ALIGNED`），1,000 组 `6 × 7` 雅可比矩阵逐元素最大误差 **`< 1e-7`**，`pytest` 一键全绿！
3. **亲手复现并一行代码终结「四元数双覆盖 $360^\circ$ 手腕疯甩事故」**：
   在 `MuJoCo` 视口中运行 7 轴 `OpenArm` 手腕姿态控制器：故意输入与当前姿态物理夹角仅差 $2^\circ$、但标量部反号的对径四元数 $-q_d$（`dot(q_d, q) < 0`），亲眼目睹未加保护的控制器沿着 $358^\circ$ 大圆反向猛甩手腕撞向关节限位；随后打开最短测地线符号对齐 `if np.dot(q_d, q) < 0: q_d = -q_d`，验证手腕仅平滑微转 $2^\circ$ 即纹丝合缝锁死目标！

---

## 1. 知识依赖图

```mermaid
flowchart LR
    Euler["欧拉角相减之殇\n万向节锁 det E = −cos θ = 0"] --> SO3["O1 so(3) 李代数\nRodrigues exp_so3 与全定义域 log_so3"]
    SO3 --> Quat["O2 SU(2) → SO(3) 2:1 双覆盖\nq 与 −q 等价 & 360° 狂甩修复"]
    SO3 --> SE3["O3 se(3) 螺旋运动\nexp_se3 / log_se3 与 Ad_T"]
    SE3 --> POE["O3 7轴 POE 正运动学\nSpace 形式 vs Body 形式"]
    POE --> Jac["O4 6D 几何雅可比与力旋量对偶\nJ_s = Ad_Tsb J_b & F_b = Ad_Tsbᵀ F_s"]
    Jac --> Rosetta["O5 工业界最大暗坑 Rosetta Stone\nMR [ω; v] vs Pinocchio [v; ω]\nLOCAL / WORLD / LOCAL_WORLD_ALIGNED"]
    Quat --> Golden["7轴 OpenArm × Pinocchio\n1000 组随机位形 < 1e-7 对账"]
    Rosetta --> Golden
```

---

## 2. 教学大纲与子目标总览（合计 5.0h）

| # | 子目标 | 学时 | 产出物 | 量化验收标准 |
| :--- | :--- | --: | :--- | :--- |
| **O1** | 欧拉角奇异性解剖、`exp_so3` 与全定义域 `log_so3` | 1.0h | `spatial.py` (`SO(3)` 模块) | 覆盖 $\theta = 0$、随机角、$\theta = \pi$（含轴分量含零情形）往返误差 `< 1e-14` |
| **O2** | 四元数 $S^3 \to SO(3)$ 双覆盖拓扑与最短测地线误差 | 1.0h | `quat_orientation_error` + 仿真对比 | 对 $\pm q_d$ 输出严格相同的物理力矩方向，消除 $360^\circ$ unwinding 反转 |
| **O3** | `SE(3)` 指数/对数映射、伴随矩阵 $\operatorname{Ad}_T$ 与 POE | 1.0h | `spatial.py` (`SE(3)` & POE 模块) | Space POE 与 Body POE 位姿差 `< 1e-14`；`log_se3(exp_se3(ξ))` 全角度闭合 |
| **O4** | Space vs Body 雅可比与 6D 力旋量功率对偶 | 1.0h | `jacobian_space`, `jacobian_body` | 严格满足 $J_s = \operatorname{Ad}_{T_{sb}} J_b$，且与李群中心差分雅可比误差 `< 1e-7` |
| **O5** | `Pinocchio` 旋量序/三坐标系转换与 `OpenArm` 千组对账 | 1.0h | `tests/test_spatial_openarm.py` | 7 轴 `OpenArm` URDF 1,000 组随机 $q$ FK 与三种 Frame Jacobian 误差 `< 1e-7` |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. 为什么三维姿态控制必须抛弃欧拉角相减？（1.0h）

**核心目标**：从微分几何流形视角彻底分清“图表奇异性（Chart Singularity）”与“机构奇异性（Kinematic Singularity）”，掌握 $\mathfrak{so}(3)$ 指数与对数映射的全部边界细节。

- 任何三参数欧拉角（如 ZYX Roll-Pitch-Yaw）本质上都试图用平直 $\mathbb{R}^3$ 去铺满紧致弯曲流形 $SO(3)$——就像墨卡托世界地图在南北极必然撕裂一样，俯仰角 $\theta = \pm\pi/2$ 时雅可比映射 $\omega_s = E(\Phi)\dot\Phi$ 行列式 $\det E = -\cos\theta = 0$（万向节锁 Gimbal Lock）。更致命的是，在大姿态偏差下 $\Phi_d - \Phi$ 既不沿刚体最短旋转轴，还会随世界坐标系人为朝向而扭曲轨迹！
- 在流形上定义姿态误差的唯一正道是**相对旋转矩阵在切空间 $\mathfrak{so}(3)$ 上的对数映射**：物体坐标系误差 $e_{R,b} = \operatorname{vee}(\log(R^T R_d))$（或世界系误差 $e_{R,s} = R\,e_{R,b} = \operatorname{vee}(\log(R_d R^T))$）。

**必读材料**：
- 主读：MR Ch.3 §3.1–3.2（Rotation Matrices, Angular Velocities, Exponential Coordinate Representation of Rotation），`../books/Modern Robotics.pdf`。重点精读 §3.2.3 ` Matrix Logarithm of Rotations` 的三个条件分支！
- 对照：Craig Ch.2 §2.8 & Ch.5 §5.8（Euler Angles & Analytic Jacobian），`../books/Introduction to Robotics Mechanics and Control.pdf`——快速看清欧拉角角速度转换矩阵在 $\pm 90^\circ$ 退化的代数根源。
- 配套视频：[Northwestern MR 官网](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) Ch.3 Lightboard 短视频。

### O2. 四元数双覆盖陷阱与 Unwinding 灾难（1.0h）

**核心目标**：看懂单位四元数三维球面 $S^3 \cong SU(2)$ 到 $SO(3) \cong \mathbb{R}P^3$ 的 **2 对 1 拓扑同态覆盖（Double Cover）**，彻底杜绝实机手腕 $360^\circ$ 狂甩事故。

- **两个层面的物理隐患**：
  1. **字序约定分裂暗坑**：`MuJoCo` 默认采用标量在前 `wxyz` $(w, x, y, z)$，而 `Pinocchio`（`SE3ToXYZQUAT`）、`SciPy`（`Rotation.as_quat()`）与 ROS 默认采用标量在后 `xyzw` $(x, y, z, w)$！跨库传参不写显式后缀（如 `q_wxyz`）必炸无疑。
  2. **南北半球反号陷阱（Unwinding Phenomenon）**：由于 $q$ 与 $-q$ 编码完全相同的三维旋转矩阵 $R(q) = R(-q)$，当视觉姿态估计（如 FoundationPose）、IK 求解器或轨迹插值跨越赤道吐出与当前 $q$ 内积为负的 $-q_d$ 时，若控制律盲目取虚部 $\mathbf{v}_e = \operatorname{vec}(q^{-1} \otimes q_d)$，误差角 $\theta_e/2$ 会从 $1^\circ$ 突变为 $179^\circ$（$\sin 179^\circ > 0$ 但旋转轴反号！），逼迫机械臂往反方向硬拧 $358^\circ$！

**必读材料**：
- 主读：MR Appendix B（Other Representations of Rotations: Unit Quaternions），`../books/Modern Robotics.pdf`。
- 经典控制理论文献：Christopher G. Mayhew, Ricardo G. Sanfelice, & Andrew R. Teel (2011), *"Quaternion-Based Hybrid Control for Robust Global Attitude Tracking"*, IEEE Transactions on Automatic Control, Vol. 56, No. 11, pp. 2555–2566（按标题检索；从拓扑学高度解释为什么光滑连续状态反馈在紧致无界流形 $SO(3)$ 上不存在全局渐近稳定平衡点，以及符号翻转/混合迟滞控制如何消除 Unwinding）。

### O3 & O4. `SE(3)` 螺旋运动、伴随变换 $\operatorname{Ad}_T$ 与 Space/Body 雅可比（2.0h）

**核心目标**：用Chasles-Mozzi 螺旋定理统一旋转与平移，掌握无需繁琐局部连杆坐标系编号的 **POE（Product of Exponentials）正运动学**与 **Space/Body 雅可比对偶**。

- **一句点破新手最大迷思**：MR 空间旋量 $\mathcal{V}_s = (\omega_s, v_s)^T$ 中的线速度分量 $v_s$ **绝不是末端夹爪中心在世界系里的移动速度 $\dot p_{sb}$**！它是“假想把刚体无限延伸到覆盖世界原点 $\{s\}$ 时，此刻恰好经过世界原点的那个刚体点的瞬时线速度”：$v_s = \dot p_{sb} + p_{sb} \times \omega_s$。只有彻底吃透这句话，你在 O5 对接 `Pinocchio` 与 `MuJoCo` 时才不会掉进百年大坑！

**必读材料**：
- 主读：MR Ch.3 §3.3（Homogeneous Transformation Matrices, Twists, Wrenches, Adjoint $\operatorname{Ad}_T$）、Ch.4 §4.1–4.2（POE Formula in Space and Body Frame）、Ch.5 §5.1–5.2（Space Jacobian $J_s$, Body Jacobian $J_b$, Static Wrench Mapping），`../books/Modern Robotics.pdf`。
- 代码对照：[NxRLab/ModernRobotics](https://github.com/NxRLab/ModernRobotics)（阅读其 `core.py` 函数签名与测试用例，但自己独立用清晰向量化风格实现 `spatial.py`，包含 MR 原版库未精细加固的 $\theta = \pi$ 主元选取逻辑）。

### O5. 工业界头号暗坑扫雷：MR vs `Pinocchio` / `MuJoCo` 坐标系与旋量序大一统（1.0h）

**核心目标**：打通教科书（MR）与高性能 C++ 刚体动力学引擎（[`Pinocchio`](https://github.com/stack-of-tasks/pinocchio) / [`MuJoCo`](https://github.com/google-deepmind/mujoco)）之间的**旋量上下块顺序**与**参考系枚举**映射，在 7 轴 [`OpenArm`](https://github.com/enactic/openarm) 上完成千组随机位形自动对账。

- **陷阱一（6 维向量上下半区颠倒）**：MR 全书采用角速度/力矩在上、线速度/力在下 `[\omega; v]` / `[m; f]`；而 **Pinocchio（Featherstone 空间代数传统）采用线速度/力在上、角速度/力矩在下 `[v; \omega]` / `[f; m]`**！两者之间差一个 $6\times 6$ 块交换置换阵 $\Pi = \begin{bmatrix} 0 & I_3 \\ I_3 & 0 \end{bmatrix}$。
- **陷阱二（`Pinocchio` 三种 ReferenceFrame 的物理语义天差地别）**：
  - `pin.ReferenceFrame.LOCAL`：等价于块交换后的 MR 物体雅可比 $\Pi J_b^{\text{MR}}(q)$，输出 `[v_b; \omega_b]`；
  - `pin.ReferenceFrame.WORLD`：等价于块交换后的 MR 空间雅可比 $\Pi J_s^{\text{MR}}(q)$，上半部是反直觉的世界原点伴随线速度 $v_s = \dot p + p \times \omega_s$；
  - `pin.ReferenceFrame.LOCAL_WORLD_ALIGNED`（与 `MuJoCo` 的 `mj_jacSite(jacp, jacr)` 完全一致！）：上半部是**夹爪中心真实的平移速度 $\dot p$**，下半部是世界系角速度 $\omega_s$，即 `[\dot p; \omega_s]`！做三维笛卡尔直觉控制（`MS09`）时，`LOCAL` 与 `LOCAL_WORLD_ALIGNED` 最顺手，而把 `[\dot p_{\text{des}}; \omega_{s,\text{des}}]` 误喂给 `WORLD` 是导致“让夹爪原地转手腕，结果整条机械臂绕底座画半米大圈”的罪魁祸首！

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 三个必做 Predict-Then-Poke 实验

1. **实验一：四元数符号翻转手腕 $360^\circ$「自残狂甩」现场复现与一行治愈**
   - **设置**：在 `MuJoCo` 中加载 7 轴 `OpenArm`，手腕处于零姿态 $q = (1, 0, 0, 0)$（`wxyz` 序）。写一个最简关节力矩姿态跟踪器 $\tau = J_\omega^T K_R e_R - D\dot q$，先令 $e_R = 2\mathbf{v}_e$（不检查 $w_e$ 符号），喂入绕 $z$ 轴仅转 $+2^\circ$ 的负代表元 $q_d^- = (-\cos 1^\circ, 0, 0, -\sin 1^\circ)$。
   - **先预测**：① 第一拍算出的力矩符号是 $+z$ 还是 $-z$？② 当手腕被反向推到误差 $180^\circ$ 时，比例误差模长 $\|2\mathbf{v}_e\|$ 会飙升到初始值的多少倍？
   - **再动手 Poke**：运行仿真亲眼见证手腕沿反方向猛甩整整 $358^\circ$（若设有关节限位则直接哐当撞死在限位柱上！）；随后加上 `if np.dot(q_d, q) < 0: q_d = -q_d`，看着它安静优雅地顺转 $2^\circ$ 停稳。
2. **实验二：专杀朴素 `log_so3` 的 $\theta = \pi$ 对角零元刺客测试**
   - **设置**：构造绕斜轴 $\hat\omega = (0, 0.6, 0.8)^T$ 旋转精确 $180^\circ$ 的矩阵 $R_\pi = \operatorname{diag}(-1, -0.28, 0.28) + \text{off-diag}$（见 `exam.md` Q2）。
   - **先预测**：① $R_\pi - R_\pi^T$ 等于多少？朴素公式 $\frac{\theta}{2\sin\theta}(R - R^T)$ 会吐出什么？② 若进入 $\theta = \pi$ 分支后偷懒固定取第 1 列除以 $\sqrt{2(1+R_{11})}$，由于 $1 + R_{11} = 0$，又会发生什么？
   - **再动手 Poke**：用该矩阵单步调试你的 `log_so3`，验证主元选取 $k = \arg\max_i R_{ii}$ 如何稳稳挑出第 3 列并以 `< 1e-15` 精度还原 $\hat\omega\pi$。
3. **实验三：`pin.WORLD` vs `pin.LOCAL_WORLD_ALIGNED` 原地转腕大画圈事故**
   - **设置**：令 `OpenArm` 夹爪停在基座前方 $p_{sb} = (0.4, 0.3, 0.2)\text{ m}$ 处，给期望运动指令：夹爪位置锁死不动（线速度为 $0$），仅绕世界竖直轴自转 $\omega_s = (0, 0, 2)\text{ rad/s}$。
   - **先预测**：若误把 `V_cmd = [0, 0, 0, 0, 0, 2]` 当作 `pin.WORLD` 旋量乘进 `J_world` 伪逆，夹爪尖端第一瞬间会以多大的线速度朝哪个方向飞出去？
   - **再动手 Poke**：在 `MuJoCo` 中切换 `WORLD` 与 `LOCAL_WORLD_ALIGNED` 跑 1 秒钟，亲眼对比“夹爪像圆规一样绕着机器人底座大甩一圈”与“指尖钉死在空中原地拧螺丝”的震撼反差！

---

### 通关验收 Checklist

- [ ] `spatial.py` 全部算子（`exp_so3`, `log_so3`, `exp_se3`, `log_se3`, `adjoint`, `poe_fk_space/body`, `jacobian_space/body`, `quat_orientation_error`）实现完毕，零外部变换库依赖。
- [ ] 边界单测全绿：覆盖 $\theta = 0$、$\theta = 10^{-9}$、随机角、$\theta = \pi - 10^{-7}$、精确 $\theta = \pi$（依次令 $\hat\omega$ 落在坐标轴及斜轴）。
- [ ] 加载 7 轴 `OpenArm` URDF，与 `Pinocchio` 跑通 **1,000 组随机关节角** FK 与三种 Frame（`LOCAL` / `WORLD` / `LOCAL_WORLD_ALIGNED`）Jacobian 对账，全量误差 **`< 1e-7`**。
- [ ] 在 `MuJoCo` 中完成四元数符号翻转对比实验与 `WORLD` vs `LWA` 转腕对比实验。
- [ ] 独立闭卷完成 [exam.md](exam.md)（8 题共 100 分，限时 90 分钟），对照 [sol.md](sol.md) 批改达到 **≥ 75 分**。
