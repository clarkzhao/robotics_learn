# Module 1 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md)（题目与出题意图）。**请先限时 2.5h 自测，再对照本文件批改。**达标线解读在文末。

---

## Q1. 配置空间与 workspace 的区别（6 分，O1）

**参考答案**

1. C-space 为二维环面 $T^2 = S^1 \times S^1$：每个关节角度都是周期变量（$q_i$ 与 $q_i + 2\pi$ 是同一位形），而 $\mathbb{R}^2$ 没有这种周期拓扑。把 C-space 当 $\mathbb{R}^2$ 处理会在角度回绕（wrapping）时出错，例如 $q = (2\pi - \epsilon)$ 与 $q = \epsilon$ 在环面上相邻、在 $\mathbb{R}^2$ 上相距近 $2\pi$。
2. 外边界 $r = l_1 + l_2$ 对应 $q_2 = 0$（两杆共线全伸直，$q_1$ 任意）；内边界 $r = l_1 - l_2$ 对应 $q_2 = \pi$（全折叠，$q_1$ 任意）。

**评分要点**：拓扑写对（3 分，只写"二维"不给分）；两个边界各 1.5 分，须同时给出位形与半径。

---

## Q2. 旋转矩阵的合法性检验（6 分，O1）

**参考答案**

1. $R \in SO(3) \iff R^TR = I$（列向量标准正交）且 $\det R = +1$。
2. 不是。$B^TB = I$ 成立，但 $\det B = -1$，它是关于 $xz$ 平面的**反射**，改变手性（把右手系变成左手系），不属于 $SO(3)$。
3. 是。$(R_1R_2)^T(R_1R_2) = R_2^TR_1^TR_1R_2 = I$，且 $\det(R_1R_2) = \det R_1 \det R_2 = 1$。即 $SO(3)$ 对乘法封闭（构成群）。

**评分要点**：充要条件 2 分（漏 $\det=+1$ 扣 1 分）；第 2 问 2 分；第 3 问 2 分（须给出两个性质的验证，只答"是"给 1 分）。

---

## Q3. 2R 正运动学计算（8 分，O2）

**参考答案**

1. $\theta_1 = \pi/4$，$\theta_{12} = \pi/2$：

$$
p_x = \cos\tfrac{\pi}{4} + \cos\tfrac{\pi}{2} = \frac{\sqrt2}{2} + 0 \approx 0.7071,
\qquad
p_y = \sin\tfrac{\pi}{4} + \sin\tfrac{\pi}{2} = \frac{\sqrt2}{2} + 1 \approx 1.7071
$$

2. 存在。位置 FK 只约束两个坐标，2R 臂对同一末端位置一般有 elbow-up / elbow-down 两组解（本例 $r = \sqrt{0.5 + (1+\frac{\sqrt2}{2})^2} \approx 1.8478 < l_1+l_2 = 2$ 且 $> 0$，非边界，必为双解）。另一组解与该解关于基座到末端的连线镜像对称。

**评分要点**：数值 4 分（每坐标 2 分）；第 2 问 4 分（答出"另一 elbow 分支"2 分，给出双解判据或镜像解释 2 分）。

---

## Q4. 2R 闭式逆运动学与分支（10 分，O3）

**参考答案**

1. 由余弦定理：

$$
\cos q_2 = \frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2} = \frac{1+1-1-1}{2} = 0
\;\Rightarrow\;
q_2 = \pm\frac{\pi}{2}
$$

2. 对 $q_2 = +\pi/2$（取 elbow 分支一）：

$$
q_1 = \operatorname{atan2}(1,1) - \operatorname{atan2}\!\big(\sin\tfrac{\pi}{2},\; 1+\cos\tfrac{\pi}{2}\big)
= \frac{\pi}{4} - \operatorname{atan2}(1,1) = \frac{\pi}{4} - \frac{\pi}{4} = 0
$$

对 $q_2 = -\pi/2$：

$$
q_1 = \frac{\pi}{4} - \operatorname{atan2}(-1,1) = \frac{\pi}{4} + \frac{\pi}{4} = \frac{\pi}{2}
$$

3. FK 验证：

- $q = (0,\ \pi/2)$：$p_x = \cos 0 + \cos\frac{\pi}{2} = 1$，$p_y = \sin 0 + \sin\frac{\pi}{2} = 1$ ✓
- $q = (\pi/2,\ -\pi/2)$：$p_x = \cos\frac{\pi}{2} + \cos 0 = 1$，$p_y = \sin\frac{\pi}{2} + \sin 0 = 1$ ✓

（elbow 分支与 $q_2$ 符号的对应取决于约定，实现时固定一种并在文档中写明即可。）

**评分要点**：$q_2$ 双解 3 分（只给一个扣 2 分）；两个 $q_1$ 各 2 分（atan2 象限错误不给分）；FK 验证 3 分。

---

## Q5. 不可达目标的工程处理（6 分，O3）

**参考答案**

1. $r = 2.5 > l_1 + l_2 = 2$，超出外边界；等价地 $\cos q_2 = (6.25 - 2)/2 = 2.125 > 1$，无实数解。
2. 应返回**显式失败**（`None` / 异常 / status enum），理由：调用方必须能区分"无数学解"与"数值噪声"，静默 `NaN` 会把错误传播到下游控制器；投影到最近可达点属于"行为改变"，如需要应作为单独 API（如 `ik_nearest()`）而不是默认行为。
3. 断言：对 $r > l_1+l_2$ 与 $r < |l_1-l_2|$ 的输入均返回失败标志；对 $|\cos q_2| = 1 \pm \epsilon$ 的边界输入返回合法解且不产生 `NaN`。

**评分要点**：数学判据 2 分；设计选择 + 理由 2 分（言之成理即可，但必须出现"显式失败"语义）；测试断言 2 分。

---

## Q6. Jacobian、行列式与奇异的物理意义（10 分，O4+O5）

**参考答案**

1. 对 $p(q)$ 逐元求偏导即得

$$
J(q)=
\begin{bmatrix}
-l_1 s_1 - l_2 s_{12} & -l_2 s_{12}\\
l_1 c_1 + l_2 c_{12} & l_2 c_{12}
\end{bmatrix}
$$

$$
\det J = (-l_1 s_1 - l_2 s_{12})(l_2 c_{12}) - (-l_2 s_{12})(l_1 c_1 + l_2 c_{12})
= l_1l_2(s_{12}c_1 - s_1 c_{12}) = l_1l_2\sin q_2
$$

（用到 $s_{12}c_1 - c_{12}s_1 = \sin(q_1+q_2-q_1) = \sin q_2$。）

2. $\det J = 0 \iff q_2 = 0$（全伸直）或 $q_2 = \pi$（全折叠）。

3. $q_2 = 0$ 时

$$
J = \begin{bmatrix} -(l_1+l_2)s_1 & -l_2 s_1 \\ (l_1+l_2)c_1 & l_2 c_1 \end{bmatrix}
$$

两列平行，$\operatorname{rank} J = 1$，列空间 $= \operatorname{span}\{(-s_1, c_1)^T\}$，即**切线方向**。径向（$(c_1, s_1)$ 方向）速度瞬时不可达——全伸直的臂不能沿自身指向伸缩。

4. 取径向单位力 $F_r = (c_1, s_1)^T$：

$$
\tau = J^T F_r =
\begin{bmatrix} -(l_1+l_2)s_1c_1 + (l_1+l_2)c_1s_1 \\ -l_2 s_1 c_1 + l_2 c_1 s_1 \end{bmatrix}
= \begin{bmatrix} 0 \\ 0 \end{bmatrix}
$$

径向力**不需要任何关节力矩**即可抵抗（力沿杆轴由结构承压，相当于顶在柱子上推）。而切向单位力 $F_t = (-s_1, c_1)^T$ 给出 $\tau = (l_1+l_2,\ l_2)^T$，需两个关节同时出力。即：全伸直时径向"无限硬"、切向"最费力"。

**评分要点**：推导 3 分；奇异位形 1 分；列空间/不可达方向 3 分；力对偶分析 3 分（$\tau=0$ 结果 2 分，物理解读 1 分）。

---

## Q7. DLS IK 的变分推导与奇异值分析（10 分，O6）

**参考答案**

1. 目标函数 $\phi(\dot q) = (J\dot q - v)^T(J\dot q - v) + \lambda^2 \dot q^T\dot q$。对 $\dot q$ 求梯度并令其为零：

$$
\nabla \phi = 2J^T(J\dot q - v) + 2\lambda^2 \dot q = 0
\;\Rightarrow\;
(J^TJ + \lambda^2 I)\dot q = J^Tv
$$

$J^TJ + \lambda^2I$ 对称正定（$\lambda > 0$），可逆，故 $\dot q = (J^TJ+\lambda^2I)^{-1}J^Tv$。

2. Moore-Penrose 伪逆在奇异方向 $u_i$ 上的增益为 $1/\sigma_i$；DLS 的增益为

$$
g_i^{DLS} = \frac{\sigma_i}{\sigma_i^2 + \lambda^2}
$$

当 $\sigma_i \to 0$：伪逆增益 $\to \infty$（爆炸），DLS 增益 $\to 0$（自动关闭该方向）。增益关于 $\sigma_i$ 的最大值在 $\sigma_i = \lambda$ 处取得，为 $1/(2\lambda)$，有界。

3. 数值：伪逆 $1/0.01 = 100$；DLS $= 0.01/(0.0001 + 0.01) \approx 0.99$。代价：该奇异方向的指令速度被衰减约 $1 - \sigma^2/(\sigma^2+\lambda^2) \approx 99\%$，即**跟踪精度换有界性**——$\lambda$ 越大越平滑，滞后与稳态误差越大。

**评分要点**：推导 4 分；两种增益 + 极限分析 4 分；数值与代价说明 2 分。

---

## Q8. Newton-Raphson 迭代 IK 与步长失控（10 分，O6）

**参考答案**

1. 对残差 $e(q) = p^* - f(q)$ 做一阶展开：$q^{(k+1)} = q^{(k)} + J^{\dagger}(q^{(k)})\,e(q^{(k)})$（方阵时 $J^\dagger = J^{-1}$）。

2. $\theta_1 = 0.3$，$\theta_{12} = 0.6$：

$$
f(q^{(0)}) = (\cos 0.3 + \cos 0.6,\ \sin 0.3 + \sin 0.6) = (1.7807,\ 0.8602)
$$

$$
e = p^* - f = (-0.7807,\ 0.1398)
$$

$$
J = \begin{bmatrix} -0.8602 & -0.5646 \\ 1.7807 & 0.8253 \end{bmatrix},
\qquad
\det J \approx 0.2955\ (\approx \sin 0.3\ \checkmark)
$$

$$
\Delta q = J^{-1}e
= \frac{1}{0.2955}\begin{bmatrix} 0.8253 & 0.5646 \\ -1.7807 & -0.8602 \end{bmatrix}
\begin{bmatrix} -0.7807 \\ 0.1398 \end{bmatrix}
\approx \begin{bmatrix} -1.91 \\ 4.30 \end{bmatrix}\ \text{rad}
$$

3. 不正常：$\Delta q_2 \approx 4.3$ rad（$> \pi$），一步直接跨过整个关节行程，新点严重过冲，下一步大概率振荡或发散。在奇异邻域内 $\sigma_2 \to 0$，$J^{-1}$ 增益 $1/\sigma_2 \to \infty$，步长爆炸、方向被病态方向主导。

4. 对策（任答两个）：
   - **DLS**：用 $(J^TJ+\lambda^2I)^{-1}J^T$ 替换 $J^{-1}$，病态方向增益有界（见 Q7）；
   - **步长限制 / trust region**：裁剪 $\|\Delta q\|_\infty$ 或 $\|\Delta q\|_2$，等价于不相信局部线性模型在大邻域内成立；
   - **阻尼线搜索**：沿 $\Delta q$ 方向搜索使 $\|e\|$ 下降的步长；
   - **多初值重启**：对多解/坏条件区域提高命中率。

**评分要点**：公式 2 分；数值 4 分（$f$、$J$、det、$\Delta q$ 各 1 分，容差 $\pm 0.01$）；现象分析 2 分；对策 2 分。

---

## Q9. Nullspace 投影算子的代数性质（10 分，O7）

**参考答案**

1. 利用伪逆性质 $JJ^\dagger J = J$（即 $J^\dagger J$ 幂等）：

$$
P^2 = (I - J^\dagger J)(I - J^\dagger J) = I - 2J^\dagger J + J^\dagger(JJ^\dagger J) = I - J^\dagger J = P
$$

2. $JP = J - JJ^\dagger J = J - J = 0$。

3. $J\dot q = JJ^\dagger v + JP\dot q_0$。行满秩时 $JJ^\dagger = I_{2\times2}$，由 (2) 第二项为零，故 $J\dot q = v$，与 $\dot q_0$ 无关。$P$ 把任意关节速度投影到 $J$ 的零空间，只产生内部重配置（self-motion）。

4. 不再严格成立：$JJ^\# \neq I$ 且 $JP \neq 0$。SVD 下第 $i$ 个方向的泄漏量级为 $O\!\left(\lambda^2/(\sigma_i^2+\lambda^2)\right)$：远离奇异时（$\sigma_i \gg \lambda$）近似成立；接近奇异时（$\sigma_i \lesssim \lambda$）主任务本身已被 DLS 阻尼，次级任务也会泄漏进主任务。工程含义：验收标准必须写成"**不显著**破坏主任务"（容差制），而不是"零影响"；$\lambda$ 的选择同时决定主任务精度和零空间纯度。

**评分要点**：(1)(2) 各 2.5 分；(3) 3 分（须用行满秩条件）；(4) 2 分（答出"近似成立 + 容差制验收"）。

---

## Q10. 3R 臂的零空间向量与关节限位规避（10 分，O7）

**参考答案**

1. 累计角 $\theta_1 = 0$，$\theta_{12} = \pi/2$，$\theta_{123} = 0$。由 $J_{0j} = -\sum_{i\ge j}\sin\theta_{(i)}$，$J_{1j} = \sum_{i\ge j}\cos\theta_{(i)}$：

$$
J = \begin{bmatrix} -(0+1+0) & -(1+0) & -0 \\ (1+0+1) & (0+1) & 1 \end{bmatrix}
= \begin{bmatrix} -1 & -1 & 0 \\ 2 & 1 & 1 \end{bmatrix}
$$

2. 解 $Jn = 0$：$-n_1 - n_2 = 0 \Rightarrow n_2 = -n_1$；$2n_1 + n_2 + n_3 = 0 \Rightarrow n_3 = -n_1$。

$$
n = \frac{1}{\sqrt3}\begin{bmatrix} 1 \\ -1 \\ -1 \end{bmatrix}
$$

3. 验证：$-1\cdot1 + (-1)(-1) + 0\cdot(-1) = 0$ ✓；$2\cdot1 + 1\cdot(-1) + 1\cdot(-1) = 0$ ✓。沿 $n$ 的关节速度产生**零末端速度**——臂在原地改变 elbow 姿态（self-motion），末端钉死不动。
4. $\dot q_0 = -k\nabla H$，$\partial H/\partial q_3 = (q_3 - 0)/\Delta_3^2 = -\frac{\pi}{2}/\Delta_3^2 < 0$，故 $-\nabla H$ 的第 3 分量为正：需要 $q_3$ 增大（回中点）。$n$ 的第 3 分量为负，所以应选 $-n$ 方向（$+ \dot q_0$ 与 $-n$ 同号时零空间项 $P\dot q_0$ 使 $q_3$ 向中点恢复）。

**评分要点**：J 计算 3 分；零空间基 3 分；验证与物理解释 2 分；方向选择 2 分（结论对但无 $\nabla H$ 符号分析给 1 分）。

---

## Q11. POE 正运动学与几何法的一致性（8 分，O2）

**参考答案**

1. 两关节转轴均为 $\omega_i = (0,0,1)$。轴上取点：关节 1 过原点，关节 2 过 $(l_1, 0, 0)$。$v_i = -\omega_i \times (\text{轴上点})$：

$$
S_1 = (0,0,1,\ 0,0,0),
\qquad
S_2 = (0,0,1,\ 0,-l_1,0),
\qquad
M = \begin{bmatrix} I_{3\times3} & (l_1+l_2,\ 0,\ 0)^T \\ 0 & 1 \end{bmatrix}
$$

2. 逐步作用（平面旋转复合）：
   - $M$：末端位于 $(l_1+l_2, 0)$。
   - $e^{[S_2]q_2}$：绕关节 2 轴（过 $(l_1,0,0)$）转 $q_2$，末端到 $(l_1 + l_2\cos q_2,\ l_2\sin q_2)$，姿态 $R_z(q_2)$。
   - $e^{[S_1]q_1}$：绕基座轴转 $q_1$，位置向量左乘 $R_z(q_1)$：

$$
p = R_z(q_1)\begin{bmatrix} l_1 + l_2c_2 \\ l_2 s_2 \end{bmatrix}
= \begin{bmatrix} l_1c_1 + l_2(c_1c_2 - s_1s_2) \\ l_1s_1 + l_2(s_1c_2 + c_1s_2) \end{bmatrix}
= \begin{bmatrix} l_1c_1 + l_2c_{12} \\ l_1s_1 + l_2s_{12} \end{bmatrix}
$$

姿态 $R_z(q_1)R_z(q_2) = R_z(q_1+q_2)$，与几何法完全一致。∎

**评分要点**：screw axes 与 $M$ 4 分（$v_2$ 符号错扣 2 分）；展开与三角恒等式收拢 4 分。

---

## Q12. `Planar2R` 测试套件设计（6 分，O8）

**参考答案（示例，覆盖即得分）**

| 用例 | 输入 | 预期 | 覆盖点 |
| --- | --- | --- | --- |
| `test_fk_zero` | $q=(0,0)$ | $p=(l_1+l_2,\ 0)$ | 典型位形/零位 |
| `test_fk_quarter` | $q=(\pi/2,0)$ | $p=(0,\ l_1+l_2)$ | 典型位形 |
| `test_roundtrip_random` | 20 组随机可达 $p$ | $\|fk(ik(p))-p\| < 10^{-8}$ | round-trip 容差 |
| `test_ik_both_elbows` | 同一 $p$，`"up"`/`"down"` | 两解 FK 均达 $p$ 且 $q_2$ 异号 | elbow 双分支 |
| `test_ik_boundary_outer` | $r = l_1+l_2$ | 唯一解 $q_2 = 0$ | 可达边界 |
| `test_ik_unreachable` | $r = 2.5(l_1+l_2)$ | 返回失败标志，无 `NaN` | 不可达输入 |
| `test_jacobian_fd` | 20 组随机 $q$ | $\|J_{ana}-J_{fd}\|_F < 10^{-6}$ | 数值容差 |
| `test_singularity` | $q_2 = 0,\ \pi$ | $\det J \approx 0$，manipulability $=0$ | 奇异位形 |
| `test_cross_validation` | 10 组随机 $q$ | 与 roboticstoolbox FK/J 一致 | 交叉验证 |

**评分要点**：≥8 个用例 2 分；七类覆盖全 3 分（缺一类扣 0.5 分）；预期值具体可判定 1 分（写"结果正确"之类模糊断言不给分）。

---

## 附：达标线解读

| 分数段 | 含义 |
| --- | --- |
| ≥ 85 | 可直接进入 Module 2，且 Part A1/B1 实质已预演 |
| 70-84 | 可进入 Module 2，错题对应子目标本周内补 |
| < 70 | 不要进入 Module 2；从错得最多的 O 编号回炉（通常问题集中在 O3 分支处理或 O7 零空间直觉） |
