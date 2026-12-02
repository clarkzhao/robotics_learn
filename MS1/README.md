# MS01：C-Space 流形、2R 双法正运动学（几何法 + POE）、闭式双分支 IK 与 MuJoCo 首帧同屏对账

> **所属主计划**：[`../milestones_plan.md`](../milestones_plan.md) 第一幕 `MS01`（预计总学时 **~4h**）。
> **本目录配套材料**：核心讲义与公式速查见 [notes.md](notes.md) ｜ 闭卷自测考题（100 分制，限时 75–90 min）见 [exam.md](exam.md) ｜ 手工验算参考答案与评分要点见 [sol.md](sol.md) ｜ 费曼式概念深挖笔记见 [faq.md](faq.md)。
> **本地教材**：[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)（Lynch & Park，下称 **MR**）、[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

完成本 Milestone（约 4 小时心流冲刺）后，你将彻底打通从李群流形符号到 macOS 原生三维物理引擎的第一条高精度闭环：

1. **双法正运动学与防御式闭式 IK 模块就绪**：在 `clarkmac-mini` 上使用 `uv` 初始化 `robotics_lab` 原生 Python 仓库，完成 `src/robotics_lab/kinematics/planar.py` 中的 `Planar2R` 类——几何三角法 `fk(q)` 与空间旋量指数积 `fk_poe(q)` 在随机 1,000 组关节角下逐点误差 `< 1e-12`；闭式双分支逆解 `ik(p, branch="down"|"up")` 在可达圆环内部随机采样 round-trip 误差 $\|f_{\text{fk}}(f_{\text{ik}}(p)) - p\|_2 < 10^{-8}\text{ m}$，且对内圆死区、外圆越界与圆环边界浮点摄动（$|\cos q_2| = 1 + 10^{-16}$）做到 **100% 契约化分类处置，零静默 `NaN` 泄漏**。
2. **Mac mini 原生 `mujoco.viewer` 首帧同屏与三方黄金对账**：手写一份不到 30 行的 `arm2r.xml`（MJCF，对齐竖直工作平面 $xy$、重力沿 $-y$、转轴沿 $+z$），执行 `uv run python -m mujoco.viewer` 原生弹出 60 FPS 交互窗口；同一组关节角下，你的解析 `Planar2R.fk(q)`、MuJoCo `mj_kinematics` 输出的 `data.site_xpos[:2]` 与 `Pinocchio` / `NxRLab/ModernRobotics` 黄金参考值欧氏误差严格 **`< 1e-8 m`**，`pytest` 全绿通过。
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

## 2. 教学大纲与子目标总览（合计 4.0h）

| # | 子目标 | 学时 | 产出 | 验收标准 |
| :---: | :--- | --: | :--- | :--- |
| **O1** | C-Space 流形拓扑与刚体位姿群 $SO(3)/SE(3)/SE(2)$ | 0.75h | [notes.md](notes.md) §1–2 复核 + `is_so3(R)` | 说清 $T^2$ 回绕误差陷阱；机械检验 $R^T R = I$ 且 $\det R = +1$ |
| **O2** | 2R 双法正运动学（平面几何法 vs 空间 POE） | 1.00h | `Planar2R.fk` + `Planar2R.fk_poe` | 几何法与 $e^{[S_1]q_1}e^{[S_2]q_2}M$ 推导等价，随机采样双法误差 `< 1e-12` |
| **O3** | 2R 闭式双分支 IK 与不可达域契约设计 | 1.25h | `Planar2R.ik` + `ms01_cspace_vs_workspace.png` | 可达域 round-trip `< 1e-8`，双肘分支完备，越界显式拒绝且零 `NaN` |
| **O4** | MJCF 建模、MuJoCo 同屏对账与一期硬件下单 | 1.00h | `arm2r.xml` + `tests/test_ms01.py` + 硬件订单 | `fk(q)` 与 `mj_kinematics` `site_xpos` 误差 `< 1e-8`，`pytest` 全绿，完成下单 |

---

## 3. 各理论模块学习目标与必读材料详解

### O1. C-Space 流形拓扑与刚体位姿群 $SO(3)/SE(3)/SE(2)$（0.75h）

- **学习目标**：
  - 从优化与状态估计视角区分关节配置流形 $Q = T^2 = S^1 \times S^1$ 与欧氏平面 $\mathbb{R}^2$：理解为什么关节角误差不能裸写 $q_d - q$，而必须在商空间 $\mathbb{R}/2\pi\mathbb{Z}$ 上做测地线包裹（`wrap_to_pi`）。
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

### O3. 2R 闭式双分支 IK 与不可达域防御契约（1.25h）

- **学习目标**：
  - 由三角形余弦定理导出 $\cos q_2 = \frac{x^2+y^2-l_1^2-l_2^2}{2l_1 l_2}$，掌握基于 $\sin q_2 = \pm\sqrt{1 - \cos^2 q_2}$ 与双参数 `atan2(y, x)` 的全象限精确分支解算：
    $$
    q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(l_2\sin q_2,\ l_1 + l_2\cos q_2)
    $$
  - 理清右手系下 $q_2 > 0$（`elbow-down`，大臂在基座-末端连线顺时针侧、小臂逆时针折回）与 $q_2 < 0$（`elbow-up`）的几何对称性，以及在控制器跟踪连续轨迹时为何严禁无状态随机跳变分支。
  - 建立严密的**三级定义域工程契约**：① 严格越界 $|c_2| > 1 + \epsilon_{\text{tol}}$ 显式返回失败状态/抛异常；② 圆环边界浮点容差带 $1 < |c_2| \le 1 + \epsilon_{\text{tol}}$（如 $\epsilon_{\text{tol}} = 10^{-12}$）安全钳位至 $\pm 1$；③ 等长连杆 $l_1 = l_2$ 折叠回原点 $(0,0)$ 时的无穷多解退化分支专门接管，避免 `atan2(0, 0)` 未定义行为。
- **阅读材料与推荐理由**：
  - **主读**：Craig Ch.4 §4.1–4.4（代数法与几何法闭式 IK、`atan2` 象限稳定性），[`../books/Introduction to Robotics Mechanics and Control.pdf`](../books/Introduction%20to%20Robotics%20Mechanics%20and%20Control.pdf)。理由：Craig 对闭式多解分支与三角代换的工程细节讲得比任何教材都透彻，可直接映射为代码分支树。
  - **对照**：MR Ch.6 §6.1（解析逆运动学简述），[`../books/Modern Robotics.pdf`](../books/Modern%20Robotics.pdf)；补充题参考 [MIT OCW 2.12](https://ocw.mit.edu/courses/2-12-introduction-to-robotics-fall-2005/) 平面机构运动学习题。
  - **明确跳过**：6R 一般构型 Pieper 准则与高次多项式消元法（现代 7 轴具身机械臂走 `MS03` 的阻尼伪逆数值 IK 或解析球腕解耦，不手推 16 次多项式）。
- **验收标准**：可达域内随机点对 `elbow-down` 与 `elbow-up` 分别验证 $\|f_{\text{fk}}(f_{\text{ik}}(p)) - p\|_2 < 10^{-8}$；单元测试完整覆盖外超界、内空洞、内外圆边界微扰及等长原点折叠。

### O4. MJCF 局部坐标树、MuJoCo 首帧同屏与硬件下单（1.00h）

- **学习目标**：
  - 彻底分清 **POE 全局零位描述** 与 **MuJoCo MJCF（及 URDF）父子嵌套局部坐标系相对描述** 的差异：`link2` 的 `pos="l1 0 0"` 相对于 `link1` 原点，`ee` site 的 `pos="l2 0 0"` 相对于 `link2` 原点。
  - 吃透右手螺旋定则（Right-Hand Rule）在三维仿真器中的极性映射：为什么在 $xy$ 竖直平面配 `gravity="0 -9.81 0"` 与 `axis="0 0 1"` 能与二维解析公式零转换对齐，而在默认 $xz$ 平面误写 `axis="0 1 0"` 会导致竖直坐标全盘反号。
  - 跑通 macOS 原生 `mujoco.viewer` 与自动化对账脚本，并核对一期桌面硬件采购单关键防坑项（CDC 串口 CAN-FD、OCP 数控电源、24V 制动泄放模块）。
- **阅读材料与推荐理由**：
  - **主读**：[MuJoCo 官方开源仓与 MJCF XML Reference](https://github.com/google-deepmind/mujoco)（重点查阅 `<body>`、`<joint>`、`<site>` 与 `<option gravity=...>` 字段定义）及本目录 [notes.md](notes.md) §5。
  - **对照**：[Pinocchio](https://github.com/stack-of-tasks/pinocchio) 或 [robotics-toolbox-python](https://github.com/petercorke/robotics-toolbox-python) 快速建模文档，作为独立第三方的黄金校验源；[`../milestones_plan.md`](../milestones_plan.md) 第 1 节硬件选型表。
  - **明确跳过**：MuJoCo 接触求解器参数（`solref`/`solimp`）、肌腱（tendon）与网格碰撞体导入（`MS01` 只做纯运动学骨架与视觉胶囊体对齐）。
- **验收标准**：`python -m mujoco.viewer` 流畅拖拉两个关节滑块——先以折角校准位形 $q = (\pi/2,\ -\pi/2)$ 目视与读数双核对（此时第一杆竖直向上、第二杆水平向右，指尖 `site_xpos` 应精确落在 $(0.15,\ 0.20,\ 0)\text{ m}$），再跑 20 组随机关节角验证 `np.linalg.norm(arm.fk(q) - data.site_xpos[ee_id][:2]) < 1e-8`；完成一期桌面硬件下单。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 实验 A：内圆死区最小距离预测与 IEEE-754 边界浮点突刺实验
1. **Predict（先在纸上定量预测）**：设连杆参数取桌面真机同量级的 $l_1 = 0.20\text{ m},\ l_2 = 0.15\text{ m}$。手算可达圆环外径 $R_{\max} = 0.35\text{ m}$、内圆空洞半径 $R_{\min} = 0.05\text{ m}$。预测向 `ik()` 输入以下三个点时 $\cos q_2$ 的精确值或符号趋势，并手算指尖到死区目标点 $p_1$ 的**理论最小欧氏距离** $d_{\min} = |l_1 - l_2| - \|p_1\|_2$：
   - $p_1 = (0.02,\ 0.01)\text{ m}$（落在基座附近空洞内，$\|p_1\|_2 = \sqrt{5}\times 10^{-2} \approx 0.02236\text{ m}$，预测最近还差 $0.02764\text{ m}$）；
   - $p_2 = (0.35,\ 0.0)\text{ m}$ 经旋转变换 $R_z(\pi/3)$ 再转回后产生的浮点误差点（令 $\|p_2\|_2 = 0.35 + 2\times 10^{-16}\text{ m}$，模拟上游轨迹规划器在圆环外边界处的双精度舍入漂移）；
   - 若将连杆改为等长 $l_1 = l_2 = 0.20\text{ m}$，输入 $p_3 = (0.0,\ 0.0)\text{ m}$。
2. **Poke（运行代码与 Viewer 实测破坏）**：在 `mujoco.viewer` 中把小臂完全折叠（$q_2 = \pi$）并转动肩角对准 $p_1$，读取 `site_xpos` 实测剩余距离核对 $0.02764\text{ m}$；随后在代码中先注释掉边界容差带钳位与原点特判，直接跑裸 `math.acos(c2)` 与 `math.atan2(y, x)`，亲眼观察 $p_2$ 如何因为 `c2 = 1.0000000000000004` 直接炸出 `ValueError: math domain error`（或在 NumPy 中静默吐出 `nan` 污染整条轨迹），再启用你的三级防御契约验证全部干净通过。

### 实验 B：MJCF 转轴右手螺旋极性反号实验（真机飞车预演）
1. **Predict（先用右手螺旋手算）**：假设把 `arm2r.xml` 放在 MuJoCo 默认重力 `gravity="0 0 -9.81"` 的 $xz$ 竖直平面内，连杆沿 $+x$ 延伸，且随手把两个关节转轴写成正方向 `axis="0 1 0"`。右手大拇指指向 $+y$（垂直屏幕向里），四指弯曲方向从 $+x$ 转向哪里？预测当 $q = (\pi/6,\ \pi/3)$ 时末端在世界系下的竖直坐标 $Z$ 是正还是负？
2. **Poke（MuJoCo 视口验证）**：在 `mujoco.viewer` 中加载该错误配置并把 `qpos` 推到 $(+0.5236, +1.0472)$，亲眼看着机械臂没有向上抬起、反而一头扎进地板以下（$Z < 0$）！**记住这一幕**：到了 `MS04` 桌面真机首次上电第 4 步，如果电机编码器正方向与你的动力学模型右手系反号，重力补偿项 $\tau_g \propto \cos q$ 就会在跨过零位后变成正反馈助推器，瞬间引发飞车。

---

### MS01 通关验收 Checklist

- [ ] **双法正运动学互证**：`Planar2R.fk`（几何法）与 `Planar2R.fk_poe`（空间旋量指数积）在 1,000 组随机输入下误差 `< 1e-12`
- [ ] **闭式 IK 双分支与回环精度**：可达圆环内部随机采样对 `elbow-down` 与 `elbow-up` 均满足 `norm(fk(ik(p)) - p) < 1e-8`
- [ ] **防御式定义域契约**：外超界、内空洞显式报错/返回 `None`；圆环边界 `1e-12` 浮点微扰安全收敛；$l_1=l_2$ 原点折叠奇异有明确定义且测试全覆盖
- [ ] **MuJoCo 原生同屏对账**：`arm2r.xml` 在 Mac mini 原生弹出 `mujoco.viewer`，`fk(q)` 与 `mj_kinematics` 的 `site_xpos[:2]` 误差 `< 1e-8`，并与 `Pinocchio` 或 `ModernRobotics` 库对账一致
- [ ] **双空间图谱落盘**：成功生成 `ms01_cspace_vs_workspace.png`
- [ ] **桌面硬件下单完毕**：核对 CDC 转 CAN-FD、OCP 电源、**24V 制动泄放模块** 与物理急停无遗漏
- [ ] **闭卷自测达标**：独立完成 [exam.md](exam.md)（限时 75–90 分钟），对照 [sol.md](sol.md) 严格批改得分 **≥ 80 分**（最低准入线 ≥ 75 分）
