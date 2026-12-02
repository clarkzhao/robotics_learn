# MS03 参考讲义与核心公式速查：冗余微分运动学、DLS 谱正则化与零空间投影

> 配套导读见 [README.md](README.md)；闭卷考题见 [exam.md](exam.md)。本讲义略去基础微积分与凸优化入门铺垫，直接给出平面冗余臂到高维空间臂通用的严格矩阵推导、谱性质与工程边界。

---

## 1. 平面 3R 正运动学、解析雅可比与奇异位形列变换判据

设竖直平面内三连杆长度 $l_1, l_2, l_3 > 0$，相对关节角 $q = [q_1, q_2, q_3]^T \in T^3$，定义绝对累计角：

$$
\theta_1 = q_1, \qquad \theta_{12} = q_1 + q_2, \qquad \theta_{123} = q_1 + q_2 + q_3
$$

记 $c_1 = \cos\theta_1, s_1 = \sin\theta_1$（其余同理），末端笛卡尔位置映射 $f: T^3 \to \mathbb{R}^2$ 及解析位置雅可比 $J(q) = \frac{\partial f}{\partial q} \in \mathbb{R}^{2\times 3}$ 为：

$$
p(q) = \begin{bmatrix} l_1 c_1 + l_2 c_{12} + l_3 c_{123} \\ l_1 s_1 + l_2 s_{12} + l_3 s_{123} \end{bmatrix}, \qquad
J(q) = \begin{bmatrix}
-l_1 s_1 - l_2 s_{12} - l_3 s_{123} & -l_2 s_{12} - l_3 s_{123} & -l_3 s_{123} \\
\phantom{-}l_1 c_1 + l_2 c_{12} + l_3 c_{123} & \phantom{-}l_2 c_{12} + l_3 c_{123} & \phantom{-}l_3 c_{123}
\end{bmatrix}
$$

### 命题 1.1（平面 3R 位置奇异充要条件）
记 $J(q) = [j_1,\ j_2,\ j_3]$。施以不改变列空间的可逆初等列变换 $[j_1 - j_2,\ j_2 - j_3,\ j_3]$，得单杆切向向量组：

$$
u_1 = l_1\begin{bmatrix}-s_1 \\ c_1\end{bmatrix}, \qquad
u_2 = l_2\begin{bmatrix}-s_{12} \\ c_{12}\end{bmatrix}, \qquad
u_3 = l_3\begin{bmatrix}-s_{123} \\ c_{123}\end{bmatrix}
$$

由于 $\operatorname{span}(j_1, j_2, j_3) = \operatorname{span}(u_1, u_2, u_3)$ 且 $l_k > 0$，雅可比降秩（$\operatorname{rank} J(q) < 2$）当且仅当三个二维非零向量两两共线：

$$
\det[u_1,\ u_2] = l_1 l_2 \sin q_2 = 0 \quad \text{且} \quad \det[u_2,\ u_3] = l_2 l_3 \sin q_3 = 0
\iff q_2 \in \{0, \pi\} \ \land\ q_3 \in \{0, \pi\} \pmod{2\pi}
$$

> **关键物理直觉**：`2R` 臂只要肘关节伸直（$q_2 = 0$）立即丧失径向速度自由度；而在 `3R` 冗余臂中，即便 $q_2 = 0$，只要腕关节 $q_3 \notin \{0, \pi\}$，仍有 $\operatorname{rank} J = 2$（非奇异！）。唯有**三根连杆全部共线**（全伸直 $q_2=q_3=0$ 或共线折叠）时，`3R` 位置雅可比才退化为秩 $1$，丢失沿连杆共线轴的径向速度能力。

---

## 2. 欠定最小范数逆解与 Moore-Penrose 右伪逆 $J^\dagger$

对一般冗余系统 $\dot x = J(q)\dot q$（$J \in \mathbb{R}^{m\times n},\ m < n$），当 $J$ 行满秩（$\operatorname{rank} J = m$）时，$JJ^T \in \mathbb{R}^{m\times m}$ 对称正定。求解严格凸等式约束二次规划：

$$
\min_{\dot q \in \mathbb{R}^n} \frac{1}{2}\|\dot q\|_2^2 \quad \text{s.t.} \quad J\dot q = v
$$

由 KKT 条件 $\dot q + J^T \mu = 0,\ J\dot q = v$ 立即解得 $\mu = -(JJ^T)^{-1}v$，从而唯一全局最优解由 **Moore-Penrose 右伪逆**给出：

$$
\dot q^* = J^\dagger v, \qquad J^\dagger = J^T (J J^T)^{-1} \in \mathbb{R}^{n\times m}
$$

- **正交直和分解**：关节速度空间正交分解为行空间与零空间 $\mathbb{R}^n = \mathcal{R}(J^T) \oplus \mathcal{N}(J)$，且 $\mathcal{R}(J^\dagger) = \mathcal{R}(J^T) = \mathcal{N}(J)^\perp$。$J^\dagger v$ 是所有满足 $J\dot q = v$ 的可行解中唯一不含零空间冗余分量（$\perp \mathcal{N}(J)$）的解。
- **Penrose 四公理**（无论满秩与否，通过精简 SVD $J = U_r \Sigma_r V_r^T$ 定义的 $J^\dagger = V_r \Sigma_r^{-1} U_r^T$ 恒成立）：
  1. $J J^\dagger J = J$
  2. $J^\dagger J J^\dagger = J^\dagger$
  3. $(J J^\dagger)^T = J J^\dagger$（当 $\operatorname{rank} J = m$ 时，$J J^\dagger = I_m$）
  4. $(J^\dagger J)^T = J^\dagger J$
- **加权动能伪逆推广**：若最小化加权范数 $\frac{1}{2}\dot q^T W \dot q$（$W \succ 0$），则 $J_W^\dagger = W^{-1} J^T (J W^{-1} J^T)^{-1}$。当取 $W = M(q)$（机械臂惯量矩阵）时，即得第三幕 `MS09` Khatib 动力学一致伪逆 $\bar J = M^{-1} J^T (J M^{-1} J^T)^{-1}$。

---

## 3. Tikhonov 正则化（DLS）与 Push-Through 对偶降维恒等式

在奇异边界邻域，$\sigma_{\min}(J) \to 0$ 导致 $J^\dagger$ 无界发散；且当目标点不可达导致 $v \notin \mathcal{R}(J)$ 时，$J\dot q = v$ 无精确解。将硬约束松弛为无约束 Tikhonov 正则化（阻尼最小二乘，DLS）：

$$
\min_{\dot q \in \mathbb{R}^n} \phi(\dot q) = \|J\dot q - v\|_2^2 + \lambda^2 \|\dot q\|_2^2, \qquad \lambda > 0
$$

令梯度为零 $\nabla_{\dot q}\phi = 2(J^T J + \lambda^2 I_n)\dot q - 2 J^T v = 0$。因 $\lambda > 0 \implies J^T J + \lambda^2 I_n \succ 0$ 恒可逆（**与 $J$ 是否秩亏无关**），得原空间表达 $J^\# = (J^T J + \lambda^2 I_n)^{-1} J^T$。

### 定理 3.1（Push-Through 矩阵恒等式与计算复杂度抉择）
对任意实矩阵 $J \in \mathbb{R}^{m\times n}$ 及任意 $\lambda > 0$，恒有：

$$
J^\# \triangleq (J^T J + \lambda^2 I_n)^{-1} J^T = J^T (J J^T + \lambda^2 I_m)^{-1}
$$

**证明一（代数穿越法，三行证毕）**：
直接展开矩阵乘积结合律：

$$
(J^T J + \lambda^2 I_n) J^T = J^T J J^T + \lambda^2 J^T = J^T (J J^T + \lambda^2 I_m)
$$

因 $\lambda > 0$，$J^T J + \lambda^2 I_n \in \mathbb{R}^{n\times n}$ 与 $J J^T + \lambda^2 I_m \in \mathbb{R}^{m\times m}$ 均为严格对称正定矩阵（全部特征值 $\ge \lambda^2 > 0$）。在等式左侧左乘 $(J^T J + \lambda^2 I_n)^{-1}$、右侧右乘 $(J J^T + \lambda^2 I_m)^{-1}$，即证毕。$\blacksquare$

**证明二（完全 SVD 谱验证）**：
设完全奇异值分解 $J = U \Sigma V^T$（$U \in SO(m)^\pm, V \in SO(n)^\pm$ 正交），令 $p = \min(m,n)$，$\Sigma$ 前 $p$ 个对角元为 $\sigma_i \ge 0$。则：
- 左式 $= V(\Sigma^T \Sigma + \lambda^2 I_n)^{-1} \Sigma^T U^T$；
- 右式 $= V \Sigma^T (\Sigma \Sigma^T + \lambda^2 I_m)^{-1} U^T$。
两者中间的 $n\times m$ 稀疏对角块矩阵在第 $(i,i)$ 位置（$1 \le i \le p$）均为 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2}$，其余元素全为 $0$，故严格相等。$\blacksquare$

| 场景类别 | 维度关系 | 推荐求逆形式 | Cholesky 分解规模 | 典型机器人工程实例 |
| :--- | :---: | :--- | :---: | :--- |
| **冗余运动学控制** | $m < n$ | $J^T (J J^T + \lambda^2 I_m)^{-1} v$ | $O(m^3)$（如 $2^3$ 或 $6^3$） | 平面 3R（$2\times 3$）、7 轴臂 6D 控制（$6\times 7$）、28 自由度人形单手跟踪（$6\times 28$，省算力约 **100 倍**） |
| **超定参数辨识/标定** | $m > n$ | $(J^T J + \lambda^2 I_n)^{-1} J^T v$ | $O(n^3)$（如 $4^3$） | `MS05` 单关节 `5000` 个采样点辨识 `4` 个惯量摩擦参数（$5000\times 4$，避免构造 $5000\times 5000$ 稠密阵） |

---

## 4. SVD 奇异值滤波特性与自适应阻尼 $\lambda$ 设计

将期望速度按左奇异向量展开 $v = \sum_{i=1}^m (u_i^T v) u_i$，对比精确伪逆与 DLS 输出：

$$
\dot q_{\text{MP}} = \sum_{\sigma_i > 0} \underbrace{\frac{1}{\sigma_i}}_{g_{\text{MP}}(\sigma_i)} (u_i^T v) v_i, \qquad
\dot q_{\text{DLS}} = \sum_{i=1}^{\min(m,n)} \underbrace{\frac{\sigma_i}{\sigma_i^2 + \lambda^2}}_{g_{\text{DLS}}(\sigma_i)} (u_i^T v) v_i
$$

1. **三段渐近行为与全局有界峰值**：
   - 良态区（$\sigma_i \gg \lambda$）：$g_{\text{DLS}}(\sigma_i) \approx \frac{1}{\sigma_i}\left(1 - \frac{\lambda^2}{\sigma_i^2}\right) \approx g_{\text{MP}}(\sigma_i)$，几乎无精度损失；
   - 临界峰值点（求导 $\frac{dg_{\text{DLS}}}{d\sigma} = \frac{\lambda^2 - \sigma^2}{(\sigma^2 + \lambda^2)^2} = 0$）：在 **$\sigma_i = \lambda$** 处取得全局唯一极大值 **$g_{\max} = \frac{1}{2\lambda}$**；
   - 奇异退化区（$\sigma_i \ll \lambda \to 0$）：$g_{\text{DLS}}(\sigma_i) \approx \frac{\sigma_i}{\lambda^2} \to 0$，自动切断不可达奇异方向的无效挣扎。
   - **最坏关节速度上界**：对任意位形 $q$ 与任意输入 $v$，恒有谱范数上界 $\|J^\#\|_2 \le \frac{1}{2\lambda}$，故：
     $$
     \|\dot q_{\text{DLS}}\|_2 \le \frac{\|v\|_2}{2\lambda} \quad \Longrightarrow \quad \text{若硬件限速 } \|\dot q\|_2 \le V_{q,\max},\ \text{取 } \lambda \ge \frac{\|v\|_2}{2 V_{q,\max}} \text{ 即可保证绝对不超速}
     $$
2. **主任务速度跟踪衰减代价**：
   实际产生的末端速度为 $J\dot q_{\text{DLS}} = \sum_{i=1}^m \frac{\sigma_i^2}{\sigma_i^2 + \lambda^2}(u_i^T v)u_i$，第 $i$ 个奇异方向的相对速度损失率（残差占比）为：
   $$
   \frac{|u_i^T(v - J\dot q_{\text{DLS}})|}{|u_i^T v|} = 1 - \frac{\sigma_i^2}{\sigma_i^2 + \lambda^2} = \frac{\lambda^2}{\sigma_i^2 + \lambda^2}
   $$
3. **自适应阻尼律（消除常态滞后）**：
   - **Nakamura & Hanafusa (1986) 可操作度分段律**：令 $w(q) = \sqrt{\det(J J^T)} = \prod_{i=1}^m \sigma_i$，设定奇异邻域阈值 $w_0 > 0$ 与最大阻尼 $\lambda_0 > 0$：
     $$
     \lambda^2(w) = \begin{cases} \lambda_0^2 \left(1 - \dfrac{w}{w_0}\right)^2, & w < w_0 \\ 0, & w \ge w_0 \end{cases}
     $$
     在切换边界 $w = w_0$ 处 $\lambda(w_0) = 0$ 且一阶导数连续，避免关节加速度阶跃冲击。
   - **最小奇异值判据修正（Chiaverini et al., 1994）**：当 $m \ge 2$ 时，$w = \sigma_1 \sigma_2 \cdots \sigma_m$ 是所有奇异值的乘积（体积）。若 $\sigma_1$ 极大而 $\sigma_m \to 0$（如长臂某方向刚度极高、另一方向近奇异，或 6D 雅可比平移/旋转量纲未归一化），$w$ 可能依然大于 $w_0$ 从而**漏报奇异**！工业级实现应直接监控最小奇异值 $\sigma_{\min}(J) < \epsilon_\sigma$：
     $$
     \lambda^2(\sigma_{\min}) = \begin{cases} \lambda_0^2 \left[1 - \left(\dfrac{\sigma_{\min}}{\epsilon_\sigma}\right)^2\right], & \sigma_{\min} < \epsilon_\sigma \\ 0, & \sigma_{\min} \ge \epsilon_\sigma \end{cases}
     $$

---

## 5. 位置级 Newton-Raphson 迭代 vs 速度级 CLIK 闭环防漂移

1. **单目标离线求解（阻尼 Newton-Raphson / Levenberg-Marquardt）**：
   对非线性方程 $f(q) = p^*$ 在 $q^{(k)}$ 处一阶泰勒线性化 $f(q^{(k)} + \Delta q) \approx f(q^{(k)}) + J(q^{(k)})\Delta q = p^*$，定义残差 $e^{(k)} = p^* - f(q^{(k)})$：
   $$
   q^{(k+1)} = \operatorname{wrap}_{[-\pi,\pi]}\!\Big(q^{(k)} + \alpha_k J^\#(q^{(k)}) e^{(k)}\Big)
   $$
   > **工程防坑**：即便当前位形远离奇异（$\det J$ 不小），当初始残差 $\|e^{(0)}\|$ 较大时，局部切平面近似严重失真，全步长（$\alpha_k=1, \lambda=0$）常算出数弧度的荒谬跳变 $\Delta q$。必须搭配 **DLS 阻尼** 或 **最大步长信赖域裁剪**（若 $\|\Delta q\|_\infty > \Delta q_{\max}$，按比例缩放 $\Delta q \leftarrow \Delta q \cdot \frac{\Delta q_{\max}}{\|\Delta q\|_\infty}$）。
2. **连续轨迹实时跟踪（CLIK 闭环逆运动学）**：
   跟踪时变参考轨迹 $p_d(t)$ 时，若开环执行 $\dot q = J^\# \dot p_d$，欧拉离散截断误差 $O(\Delta t^2)$ 与近奇异区的 DLS 幅值衰减会随时间单向累积，导致末端轨迹越走越偏（Secular Drift）。引入比例误差注入：
   $$
   \dot q = J^\#(q)\Big(\dot p_d(t) + K_p \big(p_d(t) - f(q)\big)\Big) + P(q)\dot q_0, \qquad K_p = k_p I_m \succ 0
   $$
   - **连续时间指数收敛（良态区 $\lambda = 0, \operatorname{rank} J = m$）**：因 $J J^\dagger = I_m$ 且 $J P = 0$，对 $e(t) = p_d(t) - f(q(t))$ 求导得：
     $$
     \dot e = \dot p_d - J\dot q = \dot p_d - (\dot p_d + K_p e) = -K_p e \quad \Longrightarrow \quad e(t) = e^{-K_p t} e(0) \to 0
     $$
   - **前向欧拉离散化稳定域**：以周期 $\Delta t$ 执行 $q_{k+1} = q_k + \Delta t\,\dot q_k$，小误差一阶展开给出 $e_{k+1} \approx (I_m - \Delta t K_p) e_k$：
     - 渐近稳定充要条件：$|1 - k_p \Delta t| < 1 \iff \mathbf{0 < k_p < \frac{2}{\Delta t}}$；
     - 单调无超调/无拍频振荡条件：$0 \le 1 - k_p \Delta t < 1 \iff \mathbf{0 < k_p \le \frac{1}{\Delta t}}$（工程推荐取 $k_p \in \left[\frac{0.05}{\Delta t}, \frac{0.3}{\Delta t}\right]$，并对 $\|K_p e\|_2$ 施加最大笛卡尔纠偏速度饱和钳位 $v_{\text{corr,max}}$）。

---

## 6. 精确零空间投影、DLS 泄漏定理与关节限位梯度规避

### 6.1 精确 Moore-Penrose 零空间投影算子 $P = I_n - J^\dagger J$
当 $\operatorname{rank} J = m < n$ 时，通解写为 $\dot q = J^\dagger v + P \dot q_0$（$\dot q_0 \in \mathbb{R}^n$ 为任意次级任务期望角速度）：
- **对称正交投影性**：$P^T = I_n - (J^\dagger J)^T = P$，且 $P^2 = I_n - 2J^\dagger J + J^\dagger(J J^\dagger J) = I_n - J^\dagger J = P$；
- **严格主任务零干扰**：$J P = J - (J J^\dagger J) = 0 \implies J\dot q = J J^\dagger v + J P \dot q_0 = v$；
- **主次速度正交解耦**：$(J^\dagger v)^T (P \dot q_0) = v^T (J^\dagger)^T (I_n - J^\dagger J)\dot q_0 = v^T \big((J^\dagger)^T - (J^\dagger J J^\dagger)^T\big)\dot q_0 = 0$，故勾股定理成立：$\|\dot q\|_2^2 = \|J^\dagger v\|_2^2 + \|P\dot q_0\|_2^2$；
- **谱特征**：$P$ 的特征值仅含 $n - m$ 个 $1$（对应 $\mathcal{N}(J)$ 基）和 $m$ 个 $0$（对应 $\mathcal{R}(J^T)$ 基），迹 $\operatorname{tr}(P) = n - m$。

### 6.2 定理 6.1（DLS 近似零空间投影泄漏精确公式）
若直接将 $J^\dagger$ 替换为阻尼伪逆 $J^\# = J^T(JJ^T + \lambda^2 I_m)^{-1}$ 构造近似投影矩阵 $P_{\text{DLS}} \triangleq I_n - J^\# J$（$\lambda > 0$），则 $J P_{\text{DLS}} \neq 0$！次级任务 $\dot q_0$ 泄漏到末端任务空间的寄生线速度为：

$$
\Delta v_{\text{leak}} = J P_{\text{DLS}} \dot q_0 = \lambda^2 (J J^T + \lambda^2 I_m)^{-1} J \dot q_0
$$

（对应末端跟踪误差 $e = p_d - f(q)$ 导数的寄生扰动为 $\dot e_{\text{leak}} = -J P_{\text{DLS}}\dot q_0 = -\lambda^2 (JJ^T + \lambda^2 I_m)^{-1} J \dot q_0$。）

**严格推导**：
注意到 $J J^\# = J J^T (J J^T + \lambda^2 I_m)^{-1} = \big[(J J^T + \lambda^2 I_m) - \lambda^2 I_m\big] (J J^T + \lambda^2 I_m)^{-1} = I_m - \lambda^2 (J J^T + \lambda^2 I_m)^{-1}$，故：

$$
J P_{\text{DLS}} = J (I_n - J^\# J) = (I_m - J J^\#) J = \lambda^2 (J J^T + \lambda^2 I_m)^{-1} J \qquad \blacksquare
$$

**SVD 谱透视与幂等性丧失**：
在 $J = U\Sigma V^T$ 下，$J^\# J = V \operatorname{diag}\!\left(\frac{\sigma_1^2}{\sigma_1^2+\lambda^2}, \dots, \frac{\sigma_m^2}{\sigma_m^2+\lambda^2}, 0, \dots, 0\right) V^T$，从而：

$$
P_{\text{DLS}} = V \operatorname{diag}\!\left(\frac{\lambda^2}{\sigma_1^2+\lambda^2}, \dots, \frac{\lambda^2}{\sigma_m^2+\lambda^2}, \underbrace{1, \dots, 1}_{n-m}\right) V^T
$$

- 只要存在某个 $\sigma_i > 0$ 且 $\lambda > 0$，对角元 $\frac{\lambda^2}{\sigma_i^2 + \lambda^2} \in (0, 1)$ 既非 $0$ 也非 $1$，平方后严格变小，故 **$P_{\text{DLS}}^2 \neq P_{\text{DLS}}$**！
- 第 $i$ 个奇异方向的泄漏速度传递系数为 $\frac{\lambda^2 \sigma_i}{\sigma_i^2 + \lambda^2}$（在 $\sigma_i = \lambda$ 处达到最大速度泄漏增益 $\frac{\lambda}{2}$）。
- **工程抑制技巧**：① 采用自适应 $\lambda(\sigma_{\min})$ 使良态区 $\lambda = 0 \implies P_{\text{DLS}} = P_{\text{exact}}$ 零泄漏；② 近奇异时同步按 $(1 - \lambda^2/\lambda_0^2)$ 衰减次级任务增益 $k_{\text{null}}$，优先保主任务与限速稳定；③ 或用截断 SVD 构造正交零空间基 $P_{\text{SVD}} = I_n - \sum_{\sigma_i > \epsilon} v_i v_i^T$。

### 6.3 梯度投影法规避关节限位（Liégeois, 1977）
设第 $i$ 关节机械安全行程为 $[q_{i,\min}, q_{i,\max}]$，定义中点 $\bar q_i = \frac{q_{i,\max} + q_{i,\min}}{2}$ 与半行程 $\Delta_i = \frac{q_{i,\max} - q_{i,\min}}{2} > 0$。构造归一化二次型惩罚势函数：

$$
H(q) = \frac{1}{2} \sum_{i=1}^n \left(\frac{q_i - \bar q_i}{\Delta_i}\right)^2 \quad \Longrightarrow \quad
\dot q_0 = -k_{\text{null}} \nabla H(q), \quad [\nabla H(q)]_i = \frac{q_i - \bar q_i}{\Delta_i^2} \quad (k_{\text{null}} > 0)
$$

**约束流形极值性质**：在主任务锁死 $v = 0$ 时，$\dot q = -k_{\text{null}} P \nabla H(q)$，故势函数时间导数为：

$$
\frac{d H(q(t))}{dt} = \nabla H(q)^T \dot q = -k_{\text{null}} \nabla H(q)^T P^T P \nabla H(q) = -k_{\text{null}} \|P \nabla H(q)\|_2^2 \le 0
$$

即只要 $\nabla H(q) \notin \mathcal{R}(J^T)$（负梯度在零空间上有非零投影），$H(q)$ 必沿自运动流形严格单调下降，直至抵达主任务等式约束下的条件驻点 $P \nabla H(q^*) = 0$（等价于存在拉格朗日乘子 $\nu$ 使得 $\nabla H(q^*) = J(q^*)^T \nu$，与约束最优化一阶 KKT 条件完美闭合！）。
