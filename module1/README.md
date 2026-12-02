# Module 1：几何建模、2R/3R 与 DLS IK — 学习目标详解

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第一幕 `MS01–MS03` 的理论与题库展开（原旧版归档见 [`../archive/month1_plan_v1_202607.md`](../archive/month1_plan_v1_202607.md)）。
> 配套考题：题目与出题意图见 [exam.md](exam.md)，参考答案与评分要点见 [sol.md](sol.md)。
> 本地书籍：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 模块定位

2R 平面臂不是学习对象，而是**校准工具**：它简单到所有结果都能手算验证，又完整包含机械臂几何建模的全部核心概念。真正的有效难度在 3R 冗余臂、DLS IK 与 nullspace 次级任务上。

本模块结束时产出的 `arm2r.py` / `arm3r.py` 会被后续所有模块复用：Module 2 的静力学、Module 4 的 2R plant、Module 6 的 MuJoCo 三方对照，全部建立在这套 FK/Jacobian 之上。符号或坐标系约定在这里出错，会污染整个月。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["配置空间 q ∈ Q"] --> B["位姿表达 SE(2)/SE(3)"]
    B --> C["正运动学 FK<br/>几何法 + POE"]
    C --> D["逆运动学 IK<br/>闭式解 + 分支"]
    C --> E["Jacobian J(q)"]
    E --> F["奇异性分析<br/>det J = l₁l₂ sin q₂"]
    E --> G["DLS 迭代 IK"]
    F --> G
    G --> H["Nullspace 投影<br/>I − J#J"]
    H --> I["关节限位规避<br/>posture bias"]
```

依赖关系是严格单向的：**IK 的正确性依赖 FK，DLS 的正确性依赖 Jacobian，nullspace 的正确性依赖 DLS**。学习和调试都按这个顺序推进，不要在 FK 未验证前写 IK。

---

## 2. 子目标总览（合计 15h）

| # | 子目标 | 学时 | 产出 | 验收标准 |
| --- | --- | --: | --- | --- |
| O1 | 配置空间与位姿表达 | 2h | `derivations.md` §1 | 能区分 C-space 与 workspace，能用 SO(3) 两约束检验旋转矩阵 |
| O2 | 2R 正运动学 | 2h | `Planar2R.fk` + 推导 | 几何法与 POE 两种推导结果一致，并与库对照 |
| O3 | 2R 逆运动学 | 3h | `Planar2R.ik` | round-trip `< 1e-8`，双分支正确，不可达/边界妥善处理 |
| O4 | Jacobian | 3h | `Planar2R.jacobian` | 解析 J 与有限差分误差 `< 1e-6` |
| O5 | 奇异性分析 | 1h | 推导笔记 | 由 det J 推出奇异位形，并说明丢失的速度方向 |
| O6 | 3R 臂与 DLS IK | 2.5h | `Planar3R.dls_ik_step` | 非奇异区收敛，奇异附近关节速度不爆炸 |
| O7 | Nullspace 与关节限位 | 1h | `nullspace_projector` + `joint_limit_gradient` | 次级任务改变 posture 且不破坏主任务 |
| O8 | 工程化与交叉验证 | 0.5h | `tests/` 全套 | CI 通过，与 roboticstoolbox/Pinocchio 数值一致 |

时间分配与主计划一致：阅读/推导 4h，Coding 8h，工程设计 1h，报告/复盘 2h（O2-O7 的推导笔记计入阅读/推导，测试与绘图计入 Coding）。

---

## 3. 子目标详述

### O1. 配置空间与位姿表达（2h）

**目标**：把"机械臂的状态"严格化为配置空间中的点，为后续所有映射定义定义域。

- C-space、DOF 的定义；2R 平面臂的 C-space 拓扑是 $T^2 = S^1 \times S^1$（不是 $\mathbb{R}^2$），关节限位使其成为 $T^2$ 的子集。
- 旋转矩阵的两个约束：$R \in SO(3) \iff R^TR = I$ 且 $\det R = +1$。齐次变换矩阵 $T \in SE(3)$ 的分块结构。
- SE(2) 作为平面情形的简化：$(x, y, \theta)$。

**材料与理由**：

- 主读：MR Ch.2 §2.1–2.3、§2.5（§2.4 Pfaffian/非完整约束略读，知道定义即可）+ Ch.3 前三节（SO(3)、SE(3)、齐次变换），`../books/Modern Robotics.pdf`。理由：全月所有推导与代码沿用 MR 的记号体系，符号从源头统一，避免后期换算。习题选做 §2.8 的 2.24–2.27、2.29（Grübler 计数、2R/3R 的 C-space 与 workspace，MR 官网有官方解答）。
- 对照：Craig Ch.2（spatial descriptions and transformations），`../books/Introduction to Robotics Mechanics and Control.pdf`。理由：同一内容的传统讲法，30 分钟过完即可，不做题。
- 视频：[Northwestern MR 官网](https://hades.mech.northwestern.edu/index.php/Modern_Robotics)的 Ch.2/3 配套 Lightboard 视频。理由：作者本人逐节讲解且免费；你已会的内容 1.5 倍速过即可。
- 取舍：Ch.3 的指数坐标细节与四元数（附录 B）先跳过，O2 用到再回看。

**验收**：给一个矩阵，能机械地检验它是否为合法旋转；能说明 2R 臂"关节空间是环面、workspace 是圆环"这一区别。

### O2. 2R 正运动学（2h）

**目标**：用两种方法独立推出 FK，并证明它们一致。

几何法（三角）：

$$
p(q)=
\begin{bmatrix}
l_1\cos q_1+l_2\cos(q_1+q_2)\\
l_1\sin q_1+l_2\sin(q_1+q_2)
\end{bmatrix}
$$

POE 法：写出空间系下的 screw axes $S_1 = (0,0,1,\,0,0,0)$、$S_2 = (0,0,1,\,0,-l_1,0)$ 与零位矩阵 $M$，由

$$
T(q) = e^{[S_1]q_1} e^{[S_2]q_2} M
$$

展开后应得到完全相同的末端位置，且姿态为 $R_z(q_1+q_2)$。

**材料与理由**：

- 主读：MR Ch.4 §4.1（POE 空间形式 FK），`../books/Modern Robotics.pdf`。理由：本模块要求"几何法 + POE 两法互证"，这是 POE 的出处；后续读 Pinocchio/MuJoCo 源码也都是这套表示。
- 对照：Craig Ch.3（DH 参数与 FK），`../books/Introduction to Robotics Mechanics and Control.pdf`。理由：DH 是 URDF 和工业文献的"方言"，必须看得懂；但只读方法，不做 DH 大题。
- 速查：MR 附录 C（Denavit-Hartenberg Parameters）。理由：官方给出 DH 与 POE 的对照关系，两法互证时直接查。
- 视频：MR 官网 Ch.4 配套视频。

**验收**：`fk()` 对 10 组随机 $q$ 与手写数值一致；`derivations.md` 里两种推导并排给出。

### O3. 2R 逆运动学（3h）

**目标**：推出闭式 IK 并正确处理全部退化情形。

由余弦定理：

$$
\cos q_2 =
\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2},
\qquad
q_1 =
\operatorname{atan2}(y,x)
-
\operatorname{atan2}(l_2\sin q_2,\;l_1+l_2\cos q_2)
$$

分支与可达性决策：

```mermaid
flowchart TD
    P["输入目标点 p = (x, y)"] --> R["r = sqrt(x² + y²)"]
    R --> C1{"r > l1 + l2 ?"}
    C1 -->|"是"| X["不可达<br/>返回失败标志"]
    C1 -->|"否"| C2{"r < abs(l1 − l2) ?"}
    C2 -->|"是"| X
    C2 -->|"否"| C3{"r = l1 + l2<br/>或 r = abs(l1 − l2) ?"}
    C3 -->|"是"| O["唯一解<br/>q2 = 0 或 π"]
    C3 -->|"否"| T["双解<br/>elbow-up / elbow-down"]
    T --> Q["q1 = atan2(y,x) − atan2(l2·sin q2, l1 + l2·cos q2)"]
```

工程要求：不可达时返回明确的失败标志（`None`/异常/status enum），**不允许**静默返回 `acos` 定义域外的垃圾值；边界点（$|\cos q_2| = 1 \pm \epsilon$）单独处理。

**材料与理由**：

- 主读：Craig Ch.4（inverse manipulator kinematics），`../books/Introduction to Robotics Mechanics and Control.pdf`。理由：对封闭解的代数法/几何法、**多解分支与 `atan2` 象限问题**讲得最细——这正是 `ik(p, elbow)` 实现中最容易写错的地方，Craig 的例题可直接当模板。
- 对照：MR Ch.6 §6.1（解析 IK），`../books/Modern Robotics.pdf`。理由：POE 视角下的同一结果，快速对照即可。
- 习题：[MIT OCW 2.12](https://ocw.mit.edu/courses/2-12-introduction-to-robotics-fall-2005/) 的 kinematics 习题。理由：平面机构 IK 题量足、带考试题，作为 exam.md Q4/Q5 之外的补充。

**验收**：round-trip `norm(fk(ik(p)) - p) < 1e-8`（可达区域内随机采样）；两个分支各自经 FK 验证；不可达与边界用例进入测试。

### O4. Jacobian（3h）

**目标**：推出并验证微分映射 $J(q) = \partial p / \partial q$。

$$
J(q)=
\begin{bmatrix}
-l_1\sin q_1-l_2\sin(q_1+q_2) & -l_2\sin(q_1+q_2)\\
l_1\cos q_1+l_2\cos(q_1+q_2) & l_2\cos(q_1+q_2)
\end{bmatrix},
\qquad
\det J = l_1l_2\sin q_2
$$

`finite_difference_jacobian(q, eps=1e-6)` 用中心差分实现，作为解析 J 的独立校验。

**材料与理由**：

- 主读：Craig Ch.5 前半（Jacobians: velocities），`../books/Introduction to Robotics Mechanics and Control.pdf`。理由：$\partial p/\partial q$ 几何雅可比讲得最直接，与 `jacobian()` 实现一一对应。
- 对照：MR Ch.5 §5.1（space Jacobian 的 screw 推导），`../books/Modern Robotics.pdf`。理由：理解 screw 版与几何版雅可比的关系（伴随变换），读思想、不背公式——Pinocchio 返回的是前者，你自己实现的是后者。
- 视频：[Stanford CS223A](https://see.stanford.edu/Course/CS223A)（Khatib）Jacobian 讲次。理由：把"雅可比是线性映射、列空间是瞬时能力"讲得最透，为 O7 冗余分解铺垫。

**验收**：随机 20 组 $q$，$\|J_{ana} - J_{fd}\|_F < 1e-6$；det 公式与数值行列式一致。

### O5. 奇异性分析（1h）

**目标**：把 $\det J = 0$ 从代数结论翻译成物理语言。

- 奇异位形 $q_2 = 0$（全伸直）与 $q_2 = \pi$（全折叠）。
- $q_2 = 0$ 时 $J$ 的两列平行，$\operatorname{rank} J = 1$，列空间只剩切线方向 $\Rightarrow$ 径向速度瞬时不可达。
- 对偶面：$\tau = J^TF$ 在奇异位形下，径向力产生零关节力矩（结构承压），切向力最费力——为 Module 2 的力椭圆埋点。

**材料与理由**：

- 主读：Craig Ch.5 后半（singularities + static forces），`../books/Introduction to Robotics Mechanics and Control.pdf`。理由：速度损失与静力对偶在同一章内闭环讲完，正好衔接 Module 2 的 $\tau=J^TF$。
- 对照：MR Ch.5 中 statics/manipulability 相关小节。理由：熟悉 MR 的记号表述，Module 2 主读 MR Ch.5 时不陌生。
- 说明：Yoshikawa 1985 原文按主计划留给 Module 2，这里不提前读。

**验收**：能在不查笔记的情况下说明"为什么全伸直时末端既不能沿径向加速、又能无穷大地抗径向压力"。

### O6. 3R 臂与 DLS IK（2.5h）

**目标**：从"解方程"转向"解优化"，处理冗余与病态。

3R 平面臂 FK 见主计划。DLS 步：

$$
\dot q =
\underbrace{(J^TJ+\lambda^2I)^{-1}J^T}_{J^\#}\,v
$$

- 理解它是 $\min_{\dot q} \|J\dot q - v\|^2 + \lambda^2\|\dot q\|^2$ 的解（证明留给考题 Q7）。
- SVD 视角：增益 $\sigma_i/(\sigma_i^2+\lambda^2)$ 在 $\sigma_i \to 0$ 时趋于 0 而非爆炸。
- $\lambda$ 的 trade-off：大 → 平滑但跟踪滞后；小 → 接近 Moore-Penrose、病态。

**材料与理由**：

- 主读：MR Ch.6 §6.2（Newton-Raphson 数值 IK），`../books/Modern Robotics.pdf`。理由：迭代 IK 框架的出处，exam Q8 的计算流程即按此；本地可获取。
- 原文：Nakamura & Hanafusa (1986) "Inverse kinematic solutions with singularity robustness for robot manipulator control" 与 Wampler (1986) "Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods"，按标题检索即可。理由：DLS 在两本本地教材里着墨很少，原始论文各约 10 页反而最快；读构造动机与 $\lambda$ 的解释，不纠结记号。
- 选读：Siciliano Ch.3（differential kinematics，含冗余与 DLS 的系统推导）。理由：非本地书，图书馆或网络能找到就作为补充，找不到不影响完成本目标。

**验收**：目标点序列（含穿越奇异邻域）下关节速度范数有界；非奇异区收敛到容差内。

### O7. Nullspace 与关节限位（1h）

**目标**：利用 3R 臂 1 维冗余度做次级任务。

$$
\dot q = J^\# v + \left(I - J^\#J\right)\dot q_0,
\qquad
\dot q_0 = -k\,\nabla H(q),
\quad
H(q)=\frac{1}{2}\sum_i\left(\frac{q_i-\bar q_i}{\Delta_i}\right)^2
$$

$H$ 为关节限位代价（$\bar q_i$ 为限位中点，$\Delta_i$ 为半行程）。理解精确伪逆下 $P^2=P$、$JP=0$（考题 Q9），以及 DLS 下这些性质只近似成立。

**材料与理由**：

- 主看：[Stanford CS223A](https://see.stanford.edu/Course/CS223A)（Khatib）冗余与 operational space 相关讲次。理由：nullspace/posture 讲得最透的公开资源；本地两本书几乎不覆盖冗余分解（Craig 不讲，MR 只提伪逆），这一块必须外援。
- 文字补充：Siciliano Ch.3（redundancy resolution），非本地，可选。
- 边界：本月只要求掌握 $P = I - J^\dagger J$ 的代数性质与 exam Q9/Q10 难度；OSC 的完整内容留到 Module 4，不提前展开。

**验收**：零空间运动可测地改变 elbow posture，末端位置漂移在容差内。

### O8. 工程化与交叉验证（0.5h）

**目标**：用成熟库给全部手写实现上保险。

- `test_cross_validation.py`：同一组 $q$，本库 FK/Jacobian 与 roboticstoolbox-python（或 Pinocchio）的 golden value 一致。
- 所有测试进 CI（GitHub Actions），README 一键可跑。

**材料与理由**：

- [roboticstoolbox-python](https://github.com/petercorke/robotics-toolbox-python) / [Pinocchio](https://github.com/stack-of-tasks/pinocchio) 官方文档。理由：golden value 来源；平面臂建模各几行代码，成本极低。
- [NxRLab/ModernRobotics](https://github.com/NxRLab/ModernRobotics)（MR 官方代码库）。理由：函数与 MR 书章节一一对应（`FKinSpace`、`SpaceJacobian` 等），可作为第二个独立对照源；注意它走 screw/POE 表示，对照前先想清楚坐标约定。

**验收**：交叉验证测试通过；新 clone 环境下 `pytest` 全绿。

---

## 4. 公开课程与免费题库（汇总）

| 资源 | 链接 | 用途 |
| --- | --- | --- |
| Northwestern MR 官网 | [hades.mech.northwestern.edu](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) | 免费 preprint PDF、Lightboard 视频、教学 slides；**practice exercises 与 2017-2020 首尔大学考题均带解答**，是 exam.md 之外的现成刷题库 |
| Coursera: Modern Robotics Specialization | [coursera.org](https://www.coursera.org/specializations/modernrobotics) | 可 audit 免费旁听视频与理解题；graded 作业要付费，不必买 |
| MIT OCW 2.12 Introduction to Robotics | [ocw.mit.edu](https://ocw.mit.edu/courses/2-12-introduction-to-robotics-fall-2005/) | 讲义 + 习题 + 考试；平面/空间运动学部分作第二套习题 |
| Stanford SEE CS223A（Khatib） | [see.stanford.edu](https://see.stanford.edu/Course/CS223A) | 视频课；Jacobian、冗余、operational space 讲次服务 O4/O7 与 Module 4 |
| MR 官方代码库 | [GitHub: NxRLab/ModernRobotics](https://github.com/NxRLab/ModernRobotics) | 章节对照函数，交叉验证第二来源 |

---

## 5. 模块验收 Checklist（与主计划对齐）

- [ ] FK/IK round-trip `< 1e-8`（边界点除外）
- [ ] 解析 Jacobian vs 有限差分 `< 1e-6`
- [ ] 与 roboticstoolbox/Pinocchio 交叉验证一致
- [ ] 3R DLS 非奇异区收敛，奇异附近速度不爆炸
- [ ] Nullspace 项改变 posture 且不显著破坏主任务
- [ ] workspace 图出图（heatmap 类分析图归 Module 2）
- [ ] `derivations.md`：FK（两法）、IK、Jacobian、det、DLS、nullspace 全部推导

完成后用 [exam.md](exam.md) 自测（**限时 2.5h**），再对照 [sol.md](sol.md) 批改：**≥ 70 分视为达标**；未达标的题回到对应子目标（每题标注了 O 编号）重修，再进入 Module 2。
