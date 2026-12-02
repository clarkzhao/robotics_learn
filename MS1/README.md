# MS01：C-Space 流形、2R 双法正运动学（几何法 + POE）、闭式双分支 IK 与 MuJoCo 首帧同屏对账

> **所属主计划**：[`../milestones_plan.md`](../milestones_plan.md) 第一幕 `MS01`（预计总学时 **~4h**）。
> **本目录配套材料**：核心讲义与公式速查见 [notes.md](notes.md) ｜ 闭卷自测考题（100 分制，限时 75–90 min）见 [exam.md](exam.md) ｜ 手工验算参考答案与评分要点见 [sol.md](sol.md) ｜ 费曼式概念深挖笔记见 [faq.md](faq.md)。
> **本地教材**：[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)（Lynch & Park，下称 **MR**）、[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone（约 4 小时心流冲刺）后，你将彻底打通从李群流形符号到 macOS 原生三维物理引擎的第一条高精度闭环：

1. **双法正运动学与消相消高精度闭式 IK 模块就绪**：在 `clarkmac-mini` 上使用 `uv` 初始化 `robotics_lab` 原生 Python 仓库，完成 `src/robotics_lab/kinematics/planar.py` 中的 `Planar2R` 类——几何三角法 `fk(q)` 与空间旋量指数积 `fk_poe(q)` 在随机 1,000 组关节角下逐点误差 `< 1e-12`；采用半角消相消因式分解的闭式双分支逆解 `ik(p, branch="down"|"up")` 在整个可达集（含等长连杆近原点微扰区如 $p=(1.25\times 10^{-8}, 0)\text{ m}$）round-trip 误差严格满足 $\|f_{\text{fk}}(f_{\text{ik}}(p)) - p\|_2 < 10^{-8}\text{ m}$（实测 `< 1e-15 m`），且对内圆死区、外圆越界与圆环边界浮点摄动（$|\cos q_2| = 1 + 10^{-16}$）做到 **100% 契约化分类处置，零静默 `NaN` 泄漏**。
2. **Mac mini 原生 `mujoco.viewer` 首帧同屏与三维全分量黄金对账**：手写一份不到 30 行的 `arm2r.xml`（MJCF，显式声明 `<compiler angle="radian"/>`，对齐竖直工作平面 $xy$、重力沿 $-y$、转轴沿 $+z$），执行 `uv run python -m mujoco.viewer` 原生弹出 60 FPS 交互窗口；同一组关节角下，你的解析 `[x, y, 0.0]`、MuJoCo `mj_kinematics` 输出的三维 `data.site("ee").xpos` 与 `Pinocchio` / `NxRLab/ModernRobotics` 黄金参考值三维欧氏误差严格 **`< 1e-8 m`**（同时锁死平面内精度与平面外 `z = 0` 零偏移），`pytest` 全绿通过。
3. **流形与工作空间对比图产出**：运行脚本生成 `ms01_cspace_vs_workspace.png`——左面板展示展开后的二维环面 $T^2 \cong [-\pi, \pi)^2$ 及奇异分界线 $q_2 \in \{0, \pm\pi\}$ 如何将配置空间切分为 `elbow-down` 与 `elbow-up` 两个连通分支；右面板展示笛卡尔圆环工作空间（$R_{\min} = |l_1 - l_2|$ 至 $R_{\max} = l_1 + l_2$）及同一目标点 $p^*$ 对应的镜像双肘构型。
4. **桌面准直驱硬件包完成下单（消除物流等待空窗）**：对照 [`../milestones_plan.md`](../milestones_plan.md) 第 1 节 BOM，当天完成 **达妙 `DM-J4310-2EC`（24V）× 2 + macOS 原生 `/dev/cu.usbmodem*` 隔离 USB-CDC 转 CAN-FD 模块 + `30V/10A` 带 OCP 数控稳压电源 + `24V` 再生制动泄放模块（Brake Chopper）+ Category 0 蘑菇头急停开关 + `2040` 型材与 `200 mm` 连杆** 下单。快递在途的 2～3 天刚好刷完 `MS01–MS03`，`MS04` 拆箱即上电。

---

## 1. 知识依赖图

平面 `2R` 绝非玩具，而是后续所有模块（`MS02` 雅可比力对偶、`MS06/07` 真机重力补偿与二维 OSC、`MS08` 三维 `SE(3)` 空间臂）的**坐标架校准基准器**。任何右手螺旋符号或父子局部系约定在此处跑偏，后续控制环上电即飞车。

```mermaid
flowchart LR
    O1["O1: C-Space 流形 T² 与刚体群 SO(3)/SE(3)/SE(2)"] --> O2["O2: 2R 双法正运动学 (几何法 + 空间 POE)"]
    O2 --> O3["O3: 闭式双分支 IK 与定义域防御契约"]
    O2 --> O4["O4: MJCF 局部坐标树与 MuJoCo 首帧对账"]
    O3 --> O4
```

> **推进铁律**：严格单向验证——先用 `fk_poe` 校验几何 `fk`，再用已验证的 `fk` 做 `ik` 的 round-trip 闭环测试，最后与 MuJoCo `mj_kinematics` 对齐三维坐标轴极性。

---

## 2. 教学大纲与子目标总览（核心研习+构建 4.0h；闭卷通关考另计 75–90 min）

> **学时口径说明**：下表 `O1–O4` 合计 **4.0h** 为阅读、推导、编码与 MuJoCo 实验时间；完成全部构建后，建议单独预留 **75–90 分钟**闭卷完成 [exam.md](exam.md) 作为进入 `MS02` 的通关门禁（亦可将对应题目穿插在各子目标后随堂练习）。全流程推荐用同一个**折角基准姿态 $q_{\text{cal}} = (\pi/2,\ -\pi/2)$**（对 $l_1=0.20\text{ m}, l_2=0.15\text{ m}$，第一杆竖直向上、第二杆水平向右，末端位姿为 $(0.15,\ 0.20,\ 0)\text{ m},\ \phi = 0$）一镜到底串起手绘草图、几何 FK、空间 POE、IK `elbow-up` 分支与 MuJoCo 读数核验。

| # | 子目标 | 学时 | 产出 | 验收标准 |
| :---: | :--- | --: | :--- | :--- |
| **O1** | C-Space 流形拓扑、有限行程区间与刚体群 $SO(3)/SE(3)/SE(2)$ | 0.75h | [notes.md](notes.md) §1–2 复核 + `is_so3(R)` | 区分无界 $S^1$ 回绕与有限机械行程 $[q_{\min}, q_{\max}]$ 路径选择；机械检验 $R^T R = I, \det R = +1$ |
| **O2** | 2R 双法正运动学（平面几何法 vs 空间 POE） | 1.00h | `Planar2R.fk` + `Planar2R.fk_poe` | 折角基准态手算一致；$e^{[S_1]q_1}e^{[S_2]q_2}M$ 推导等价，随机采样双法误差 `< 1e-12` |
| **O3** | 2R 消相消闭式双分支 IK 与定义域防御契约 | 1.25h | `Planar2R.ik` + `ms01_cspace_vs_workspace.png` | 全可达域（含等长臂近原点微扰）round-trip `< 1e-8`，双肘分支完备，越界显式拒绝且零 `NaN` |
| **O4** | MJCF 建模、MuJoCo 三维对账与一期硬件下单 | 1.00h | `arm2r.xml` + `tests/test_ms01.py` + 硬件订单 | `[x, y, 0]` 与 `data.site("ee").xpos` 三维误差 `< 1e-8`，`pytest` 全绿，完成下单 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. C-Space 流形拓扑、有限机械行程与刚体位姿群 $SO(3)/SE(3)/SE(2)$（0.75h）

- **学习目标**：
  - 从拓扑与硬件约束双视角区分两类关节空间：① **无滑环限制的连续旋转关节**（流形为 $S^1 = \mathbb{R}/2\pi\mathbb{Z}$，最短测地残差必须用 `wrap_to_pi(q_d - q)` 避免跨 $\pm\pi$ 狂甩一圈）；② **带硬限位柱或线束约束的有限行程关节**（如桌面台架 $[-150^\circ, +150^\circ]$，自由配置空间退化为可缩闭区间 $I \subset \mathbb{R}$——此时**严禁盲目对控制误差调 `wrap_to_pi`**，否则从 $+145^\circ$ 去 $-145^\circ$ 会输出 $+70^\circ$ 正向冲撞 $+150^\circ$ 硬限位柱，必须走区间内唯一合法路径 $e = q_d - q = -290^\circ$！）。
  - 掌握旋转群 $SO(3)$ 的两条代数充要条件（正交性 $R^T R = I$ 消去 6 个自由度，行列式 $\det R = +1$ 排除镜像反射手性翻转）以及齐次变换群 $SE(3)$ 的分块求逆公式 $T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}$。
  - 明确平面刚体运动群 $SE(2)$ 嵌入三维 $SE(3)$ 的项目统一约定：工作平面为竖直 $xy$ 平面（$+x$ 水平向右，$+y$ 竖直向上，重力 $\vec g = (0, -g, 0)^T$），旋转轴沿 $+z$（垂直纸面向外）。
- **阅读材料与推荐理由**：
  - **主读**：MR Ch.2 §2.1–2.2（C-space 自由度与拓扑）、Ch.3 §3.1–3.3.1（$SO(3)$ 与齐次变换矩阵 $T \in SE(3)$），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)。理由：全套课程与 `Pinocchio` 代码严格统一采用 MR 记号体系，从第一天杜绝符号混用；选看 MR §2.8 习题 2.25、2.27（[Northwestern MR 官网](https://hades.mech.northwestern.edu/index.php/Modern_Robotics)提供官方解答）。
  - **速览对照**：Craig Ch.2 §2.1–2.4，[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)。理由：15 分钟熟悉传统工程文献中的左上标/左下标坐标系记法（如 ${}^A_B R$），读论文不卡壳。
  - **视频**：[Northwestern MR 官网](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) Ch.2 & Ch.3.1 Lightboard 短视频（1.5x 倍速）。
  - **明确跳过**：MR Ch.2 §2.4 Pfaffian 非完整约束（移动底盘专属，机械臂暂不用）、Ch.3 §3.2.3 三维一般轴指数对数细节与附录 B 单位四元数（留到 `MS08` 跃迁三维 `SE(3)` 时集中攻克）。
- **验收标准**：给定任意 $3\times 3$ 实矩阵，能在 10 秒内判定是否属于 $SO(3)$；不调 `np.linalg.inv` 手写出 `se3_inv(T)`；准确说出 $l_1 > l_2$ 与 $l_1 = l_2$ 时 2R 可达工作空间内外边界对应的物理构型。

### O2. 2R 双法正运动学：平面几何法 vs 空间旋量指数积 POE（1.00h）

- **学习目标**：
  - 用平面三角几何直接写出末端位置 $p(q) = [l_1\cos q_1 + l_2\cos(q_1+q_2),\ l_1\sin q_1 + l_2\sin(q_1+q_2)]^T$ 与末端姿态角 $\phi = q_1 + q_2$。
  - 用 MR 空间形式指数积（POE in Space Form）独立写出零位矩阵 $M \in SE(3)$ 与零位空间螺旋轴 $S_1 = (0,0,1,\,0,0,0)^T$、$S_2 = (0,0,1,\,0,-l_1,0)^T$，通过 $T(q) = e^{[S_1]q_1} e^{[S_2]q_2} M$ 展开严格证明与几何法逐项恒等。
  - 理解为什么现代机器人库（`Pinocchio`、`MuJoCo`）底层偏爱 POE/关节局部旋量而非传统四参数 DH（无需凑公垂线、连杆微倾标定时无奇异跳变）。
- **阅读材料与推荐理由**：
  - **主读**：MR Ch.3 §3.3.2（刚体螺旋运动指数映射 $e^{[S]\theta}$）+ Ch.4 §4.1（空间形式 POE 公式），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)。理由：POE 只需标定零位全局构型 $M$ 与各关节轴空间线矢量，直观到“看一眼机械臂零位草图就能默写 FK”，是后续 `MS08` 7 轴 `OpenArm` 建模的直接地基。
  - **选读备查**：Craig Ch.3 §3.2–3.4 与 MR 附录 C（Denavit-Hartenberg 参数对照）。理由：仅需看懂工业 URDF/旧论文里的 Standard DH vs Modified DH 差异，**绝不浪费时间刷繁琐的 6 轴 DH 建系手工大题**。
  - **代码参考**：[NxRLab/ModernRobotics](https://github.com/NxRLab/ModernRobotics) 中的 `FKinSpace` 实现。
- **验收标准**：`Planar2R.fk(q)` 与 `Planar2R.fk_poe(q)` 在 1,000 组随机 $q \in [-\pi, \pi)^2$ 上最大绝对偏差 `< 1e-12`；亲手推通 $v_2 = -\omega_2 \times (l_1, 0, 0)^T = (0, -l_1, 0)^T$ 的负号来源。

### O3. 2R 消相消闭式双分支 IK 与不可达域防御契约（1.25h）

- **学习目标**：
  - 由三角形余弦定理导出 $\cos q_2 = \frac{x^2+y^2-l_1^2-l_2^2}{2l_1 l_2}$，同时洞察其在**等长连杆近原点微扰区**（如 $l_1=l_2=1\text{ m},\ p=(1.25\times 10^{-8}, 0)\text{ m}$）的 IEEE-754 双精度灾难性有效数字抵消（$r^2 - 2l^2$ 舍入为精确 `-2.0` 导致回代误差超标 `> 1e-8 m`），掌握基于半角和差积因式分解（Kahan 公式，等长时退化为 $r = 2l\cos(q_2/2)$）与双参数 `atan2` 的全定义域高精度双分支解算：
    $$
    |q_2| = 2\operatorname{atan2}\!\Big(\sqrt{\max\big(0,\ (l_1+l_2-r)(l_1+l_2+r)\big)},\ \sqrt{\max\big(0,\ (r-|l_1-l_2|)(r+|l_1-l_2|)\big)}\Big), \quad
    q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(l_2\sin q_2,\ l_1 + l_2\cos q_2)
    $$
  - 理清右手系下 $q_2 \ge 0$（`elbow-down`）与 $q_2 \le 0$（`elbow-up`）的几何对称性（用折角基准点 $p=(0.15, 0.20)$ 核验 `up` 分支精确还原 $q=(\pi/2, -\pi/2)$），以及连续轨迹跟踪为何严禁无状态跳变分支。
  - 建立严密的**三级定义域工程契约**：① 严格越界（$r > l_1+l_2+\epsilon_{\text{tol}}$ 或 $r < |l_1-l_2|-\epsilon_{\text{tol}}$）显式返回失败状态/抛异常；② 圆环边界浮点容差带安全钳位；③ 等长连杆 $l_1 = l_2$ 精确落在原点 $r = 0$ 时的无穷多解退化分支专门接管（固定 $q_1 = q_{\text{ref}},\ q_2 = \pm\pi$）。
- **阅读材料与推荐理由**：
  - **主读**：Craig Ch.4 §4.1–4.4（代数法与几何法闭式 IK、`atan2` 象限稳定性），[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)。理由：Craig 对闭式多解分支与三角代换的工程细节讲得极透，配合 [notes.md](notes.md) §4 的半角消相消补丁可直接写出工业级求解器。
  - **对照**：MR Ch.6 §6.1（解析逆运动学简述），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)；补充题参考 [MIT OCW 2.12](https://ocw.mit.edu/courses/2-12-introduction-to-robotics-fall-2005/) 平面机构运动学习题。
  - **明确跳过**：6R 一般构型 Pieper 准则与高次多项式消元法（现代 7 轴具身机械臂走 `MS03` 的阻尼伪逆数值 IK 或解析球腕解耦，不手推 16 次多项式）。
- **验收标准**：可达域内随机点及等长近原点微扰点 `p = (1.25e-8, 0)` 对双分支均满足 $\|f_{\text{fk}}(f_{\text{ik}}(p)) - p\|_2 < 10^{-8}$；单元测试完整覆盖外超界、内空洞、内外边界微扰、等长近原点与精确原点折叠。

### O4. MJCF 局部坐标树、MuJoCo 三维对账与硬件下单（1.00h）

- **学习目标**：
  - 彻底分清 **POE 全局零位描述** 与 **MuJoCo MJCF（及 URDF）父子嵌套局部坐标系相对描述** 的差异：`link2` 的 `pos="l1 0 0"` 相对于 `link1` 原点，`ee` site 的 `pos="l2 0 0"` 相对于 `link2` 原点；并掌握两个 MJCF 铁律：① XML `<compiler>` 默认 `angle="degree"`（编译后运行时数组统一为弧度），首行务必显式声明 `<compiler angle="radian"/>`；② 任何带 `<joint>` 的活动刚体必须通过 `<geom>` 或 `<inertial>` 赋予大于 `mjMINVAL` 的正质量与惯量，否则模型编译直接报错。
  - 吃透右手螺旋定则（Right-Hand Rule）在三维仿真器中的极性映射：为什么在 $xy$ 竖直平面配 `gravity="0 -9.81 0"` 与 `axis="0 0 1"` 能与二维解析公式零转换对齐，而在默认 $xz$ 平面误写 `axis="0 1 0"` 会导致竖直坐标反号。
  - 跑通 macOS 原生 `mujoco.viewer` 与三维全分量对账脚本（注意用命名访问器 `data.site("ee").xpos` 与三维向量 `[x, y, 0.0]` 比对，避免误写 `data.site_xpos[:2]` 切错 site 个数维度！），并完成一期桌面硬件下单。
- **阅读材料与推荐理由**：
  - **主读**：[MuJoCo 官方开源仓](https://github.com/google-deepmind/mujoco)、[MuJoCo XML Reference (`compiler angle`)](https://mujoco.readthedocs.io/en/stable/XMLreference.html#compiler-angle)（重点查阅 `<compiler>`、`<body>`、`<joint>`、`<site>`）及本目录 [notes.md](notes.md) §5。
  - **对照**：[Pinocchio](https://github.com/stack-of-tasks/pinocchio) 或 [robotics-toolbox-python](https://github.com/petercorke/robotics-toolbox-python) 快速建模文档，作为独立第三方的黄金校验源；[`../milestones_plan.md`](../milestones_plan.md) 第 1 节硬件选型表。
  - **明确跳过**：MuJoCo 接触求解器参数（`solref`/`solimp`）、肌腱（tendon）与网格碰撞体导入（`MS01` 只做纯运动学骨架与视觉胶囊体对齐）。
- **验收标准**：`python -m mujoco.viewer` 流畅拖拉两个关节滑块——先以折角校准位形 $q = (\pi/2,\ -\pi/2)$ 目视与读数双核对（此时第一杆竖直向上、第二杆水平向右，`data.site("ee").xpos` 应精确落在 `(0.15, 0.20, 0.0) m`），再跑 1,000 组随机关节角验证 `np.linalg.norm(np.append(arm.fk(q), 0.0) - data.site("ee").xpos) < 1e-8`；完成一期桌面硬件下单。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 实验 A：内圆死区最小距离预测与 IEEE-754 边界/近原点浮点突刺实验
1. **Predict（运行代码前，先手算填满以下预测记录行）**：设连杆参数取桌面真机同量级的 $l_1 = 0.20\text{ m},\ l_2 = 0.15\text{ m}$。
   - 预测工作空间内外半径与死区点 $p_1 = (0.02,\ 0.01)\text{ m}$ 的最近可达距离：
     `R_min = ____ m | R_max = ____ m | 指尖距 p1 的理论最小欧氏距离 d_min = ____ m | ik(p1) 预期返回 = ____`
   - 预测外边界浮点微扰点 $p_2$（令 $\|p_2\|_2 = R_{\max} + 2\times 10^{-16}\text{ m}$，模拟上游旋转矩阵双精度舍入漂移）喂给裸 `math.acos(c2)` 与 `np.arccos(c2)` 时的不同行为；
   - 预测将连杆改为等长 $l_1 = l_2 = 1.0\text{ m}$ 后，把合法可达近原点 $p_3 = (1.25\times 10^{-8},\ 0.0)\text{ m}$ 喂给朴素余弦定理公式 `c2 = (x² + y² - l1² - l2²) / (2·l1·l2)` 时算出的 `c2` 浮点值与 round-trip 位置误差。
2. **Poke（运行代码与 Viewer 实测核验）**：
   - 在 `mujoco.viewer` 中把小臂完全折叠（$q_2 = \pi$）并转动肩角使指尖正对 $p_1$，读取 `data.site("ee").xpos` 实测指尖到 $p_1$ 的剩余距离，与你的手算预测值逐位比对；
   - 先临时换用朴素余弦定理与无容差 `acos`，亲眼复现 $p_2$ 触发 `ValueError` / `nan` 以及 $p_3$ 因有效数字抵消导致回环误差突破 `1e-8 m` 门槛的现象，再切回你的半角消相消 + 三级防御契约确认全部 `< 1e-15 m` 通过。

### 实验 B：MJCF 转轴右手螺旋极性反号实验与真机控制极性辨析
1. **Predict（先用右手螺旋手算）**：假设把 `arm2r.xml` 放在 MuJoCo 默认重力 `gravity="0 0 -9.81"` 的 $xz$ 竖直平面内，连杆沿 $+x$ 延伸，且把两个关节转轴设为 `axis="0 1 0"`。右手大拇指指向 $+y$，四指弯曲方向从 $+x$ 转向哪里？预测当 $q = (\pi/6,\ \pi/3)$ 时末端世界系竖直坐标 $Z$ 的正负号与数值。
2. **Poke（MuJoCo 视口验证与真机极性推演）**：在 `mujoco.viewer` 中加载该配置并把 `qpos` 推到 $(+0.5236, +1.0472)$，亲眼确认机械臂没有向上抬起、反而翻转扎向地板下方（$Z < 0$）！
   > **延伸到 `MS04` 真机上电的严谨极性分析（切忌混为一谈）**：在本课“水平向右为零位”约定下，单杆重力矩补偿为偶函数 $\tau_g(q) = mgl\cos q$（满足 $\cos(-q) = \cos q$），涉及控制时必须把三类极性/零点错误严格拆开看：① **仅编码器读数反号**（$\hat q = -q$，力矩正方向未反）：单杆偶函数 $\cos(-q)$ 虽不变号，但位置/阻尼反馈 $k_p(q_d - \hat q) - k_d\dot{\hat q}$ 会立即变成指数发散的正反馈飞车（见 `MS04` Q6）；② **一体化 QDD 电机整轴装反**（编码器 $\hat q = -q$ 与物理输出力矩 $\tau_{\text{phys}} = -\tau_{\text{cmd}}$ 同步反向）：由于 $\cos(-q) = +\cos q$ 不变号，电机在右半平面全程输出向下的顺重力助推力矩 $-mgl\cos q$，造成“双倍重力砸台”；③ **零点标定偏置错误**（如在竖直下垂态误执行置零使零位偏移 $90^\circ$，或把下垂奇函数 $\sin q$ 与 $\cos q$ 混用）：此时跨过铅垂线后重力前馈直接反号变成向上弹射助推器！

---

### MS01 通关验收 Checklist

- [ ] **双法正运动学互证**：折角基准态 $q=(\pi/2, -\pi/2)$ 手算对账无误；`Planar2R.fk` 与 `Planar2R.fk_poe` 在 1,000 组随机输入下误差 `< 1e-12`
- [ ] **消相消闭式 IK 双分支与回环精度**：随机内部点及等长近原点微扰点 `p = (1.25e-8, 0)` 对双分支均满足 `norm(fk(ik(p)) - p) < 1e-8`
- [ ] **防御式定义域契约**：外超界、内空洞显式返回 `None`/抛异常；边界 `1e-12` 浮点微扰安全收敛；$l_1=l_2$ 精确原点折叠有明确定义且测试全覆盖
- [ ] **MuJoCo 原生三维同屏对账**：`arm2r.xml` 显式声明 `<compiler angle="radian"/>`，在 Mac mini 原生弹出 `mujoco.viewer`；`np.append(fk(q), 0.0)` 与 `data.site("ee").xpos` 三维欧氏误差 `< 1e-8`，并与 `Pinocchio` 或 `ModernRobotics` 对账一致
- [ ] **双空间图谱落盘**：成功生成 `ms01_cspace_vs_workspace.png`
- [ ] **桌面硬件下单完毕**：核对 CDC 转 CAN-FD、OCP 电源、**24V 制动泄放模块** 与物理急停无遗漏
- [ ] **闭卷自测达标**：独立限时 75–90 分钟完成 [exam.md](exam.md)，对照 [sol.md](sol.md) 严格批改得分 **≥ 80 分**（最低准入线 ≥ 75 分）
