# Milestone 8 知识点讲义与核心公式速查：SO(3)/SE(3) 李群运动学、四元数双覆盖与 Pinocchio 雅可比转换罗塞塔石碑

> 配套导读见 [README.md](README.md)；随堂试卷见 [exam.md](exam.md)；参考解答见 [sol.md](sol.md)。
> 记号约定：默认主公式沿用 Lynch & Park《Modern Robotics》（下称 MR）旋量序 `[\omega; v]`（角量在前、线量在后）；第 6 节专门给出与 `Pinocchio` / `MuJoCo` 线量在前 `[v; \omega]` 的精确转换矩阵。

---

## 1. 欧拉角相减为什么在三维空间彻底破产？

1. **非交换性与非测地线性**：$SO(2)$ 是交换群，而 $SO(3)$ 是非阿贝尔弯曲流形（$R_1 R_2 \neq R_2 R_1$）。欧拉角坐标差 $\Phi_d - \Phi$ 既不满足刚体坐标系无关性（Frame Indifference），其积分轨迹也不是 $SO(3)$ 上的最短大圆测地线。
2. **表示奇异性（万向节锁 Gimbal Lock）**：以工业常用的 ZYX 欧拉角 $R(\psi, \theta, \phi) = R_z(\psi) R_y(\theta) R_x(\phi)$ 为例，世界坐标系角速度 $\omega_s$（满足 $[\omega_s] = \dot R R^T$）与欧拉角速率的关系为：

$$
\omega_s = \underbrace{\begin{bmatrix}
0 & -\sin\psi & \cos\psi\cos\theta \\
0 & \cos\psi & \sin\psi\cos\theta \\
1 & 0 & -\sin\theta
\end{bmatrix}}_{E(\psi,\theta,\phi)}
\begin{bmatrix} \dot\psi \\ \dot\theta \\ \dot\phi \end{bmatrix},
\qquad \det E(\psi,\theta,\phi) = -\cos\theta
$$

当俯仰角 $\theta = \pm\frac{\pi}{2}$ 时，$\det E = 0$，第 1 列 $(0,0,1)^T$ 与第 3 列 $(0,0,\mp 1)^T$ 共线（首轴 $z$ 与末轴 $x''$ 在物理空间重合！）：不仅逆映射 $\dot\Phi = E^{-1}\omega_s$ 除零爆炸，而且瞬时丢失了垂直于 $(-\sin\psi, \cos\psi, 0)^T$ 与 $(0,0,1)^T$ 张成平面的那个水平旋转自由度。
> **核心区分**：万向节锁纯粹是**局部坐标卡（Chart）的数学退化**（如同地球仪经纬度在北极点经度无定义），此时机械臂物理关节完全可能处于远离奇异的黄金工作区！改用旋转矩阵对数映射或单位四元数即可 100% 根除表示奇异性。

---

## 2. $\mathfrak{so}(3)$ 李代数、`exp_so3` 与全定义域精确 `log_so3`

### 2.1 反对称算子与核心恒等式

对任意向量 $\omega = (\omega_x, \omega_y, \omega_z)^T \in \mathbb{R}^3$，定义反对称矩阵算子 $[\cdot]: \mathbb{R}^3 \to \mathfrak{so}(3)$ 及其逆算子 $\operatorname{vee}: \mathfrak{so}(3) \to \mathbb{R}^3$：

$$
[\omega] = \begin{bmatrix}
0 & -\omega_z & \omega_y \\
\omega_z & 0 & -\omega_x \\
-\omega_y & \omega_x & 0
\end{bmatrix}, \qquad
[\omega]p = \omega \times p, \qquad
R[\omega]R^T = [R\omega] \quad (\forall R \in SO(3))
$$

当 $\|\hat\omega\|_2 = 1$ 为单位转轴时，利用三重积公式 $\hat\omega \times (\hat\omega \times p) = (\hat\omega^T p)\hat\omega - p$ 立得幂次循环恒等式：

$$
[\hat\omega]^2 = \hat\omega\hat\omega^T - I_3, \qquad [\hat\omega]^3 = -[\hat\omega], \qquad [\hat\omega]^4 = -[\hat\omega]^2
$$

### 2.2 Rodrigues 指数映射 `exp_so3`（含 $\theta \to 0$ 泰勒分支）

给定指数坐标 $\xi = \hat\omega\theta \in \mathbb{R}^3$（$\theta = \|\xi\|_2 \ge 0$），将矩阵指数级数 $\exp([\xi]) = \sum_{k=0}^\infty \frac{1}{k!}[\xi]^k$ 按奇偶次幂合并即得 **Rodrigues 旋转公式**：

$$
\exp([\hat\omega]\theta) = I_3 + \sin\theta\,[\hat\omega] + (1 - \cos\theta)\,[\hat\omega]^2
$$

**工程无除零写法**：直接用未归一化的 $\xi$ 与 $[\xi] = \theta[\hat\omega]$ 表达，避免在 $\theta \to 0$ 时先算 $\xi/\theta$ 产生 `0/0`：

$$
\exp([\xi]) = I_3 + A(\theta)[\xi] + B(\theta)[\xi]^2, \qquad
\begin{cases}
A(\theta) = \dfrac{\sin\theta}{\theta} \approx 1 - \dfrac{\theta^2}{6} + \dfrac{\theta^4}{120} & (\theta < 10^{-6}) \\[8pt]
B(\theta) = \dfrac{1-\cos\theta}{\theta^2} \approx \dfrac{1}{2} - \dfrac{\theta^2}{24} + \dfrac{\theta^4}{720} & (\theta < 10^{-6})
\end{cases}
$$

### 2.3 对数映射 `log_so3(R)` 的三大数值区间（必考硬核细节！）

对任意合法 $R \in SO(3)$，由 $\operatorname{tr}(R) = 1 + 2\cos\theta$ 先做浮点越界钳位求出转角：

$$
c = \operatorname{clip}\!\left(\frac{\operatorname{tr}(R) - 1}{2},\ -1.0,\ +1.0\right), \qquad \theta = \arccos(c) \in [0, \pi]
$$

随后**必须严格分三段处理**：
1. **微小转角区（$\theta < 10^{-6}$）**：
   $\sin\theta \to 0$，利用 $\frac{\theta}{2\sin\theta} = \frac{1}{2}\big(1 + \frac{\theta^2}{6} + \frac{7\theta^4}{360} + \cdots\big)$ 直接展开：
   $$
   \xi = \frac{1}{2}\left(1 + \frac{\theta^2}{6}\right)\operatorname{vee}(R - R^T)
   $$
2. **常规转角区（$10^{-6} \le \theta < \pi - 10^{-5}$）**：
   由 $R - R^T = 2\sin\theta\,[\hat\omega]$ 直接提取反对称部：
   $$
   \xi = \frac{\theta}{2\sin\theta}\operatorname{vee}(R - R^T)
   $$
3. **半周奇异边界区（$\theta \to \pi$，即 $1 + \operatorname{tr}(R) \to 0$）**：
   当 $\theta = \pi$ 时，$\sin\pi = 0,\ \cos\pi = -1$，Rodrigues 公式退化为**对称矩阵**：
   $$
   R = I_3 + 2[\hat\omega]^2 = 2\hat\omega\hat\omega^T - I_3 \quad \Longrightarrow \quad R + I_3 = 2\hat\omega\hat\omega^T
   $$
   此时 $R - R^T = 0$，常规公式分子分母双双归零吐出 `NaN`！正确解法是从对称秩 1 外积矩阵 $M = R + I_3 = 2\hat\omega\hat\omega^T$ 提取轴向：注意到对角元满足 $M_{ii} = 1 + R_{ii} = 2\omega_i^2$，且因 $\omega_1^2 + \omega_2^2 + \omega_3^2 = 1$，**最大对角元必然满足 $\max_i (1 + R_{ii}) \ge \frac{2}{3} > 0$**！
   **选主元黄金法则**：取最大对角元下标 $k = \arg\max_{i \in \{1,2,3\}} R_{ii}$，直接读取 $R + I_3$ 的第 $k$ 列归一化：
   $$
   \hat\omega = \frac{1}{\sqrt{2(1 + R_{kk})}}\,(R + I_3)_{:, k}, \qquad \xi = \pi\hat\omega
   $$
   *(注：切勿偷懒写死取第 1 列 $k=1$！若转轴恰在 $yz$ 平面内 $\omega_1 = 0$，则 $1 + R_{11} = 0$，写死 $k=1$ 照样触发除零 `NaN`！另外在拓扑上 $+\pi\hat\omega$ 与 $-\pi\hat\omega$ 对应同一个 $180^\circ$ 旋转。)*

### 2.4 三维姿态跟踪误差的左不变与右不变形式

给定当前末端姿态 $R \in SO(3)$ 与期望姿态 $R_d \in SO(3)$：
- **物体坐标系姿态误差（Body-frame error，接 $J_b$ / `pin.LOCAL`）**：$e_{R,b} = \operatorname{vee}\big(\log(R^T R_d)\big) \in \mathbb{R}^3$；
- **世界坐标系姿态误差（World-frame error，接 $J_{\text{LWA}}$ / `MuJoCo`）**：由矩阵对数共轭恒等式 $R\log(R^T R_d)R^T = \log(R_d R^T)$，有
  $$
  e_{R,s} = R\,e_{R,b} = \operatorname{vee}\big(\log(R_d R^T)\big) \in \mathbb{R}^3
  $$

---

## 3. $SU(2)/S^3 \to SO(3)$ 四元数双覆盖陷阱与最短测地线律

### 3.1 约定声明与双覆盖证明

本文四元数显式记为标量在前 `wxyz`：$q = (w, \mathbf{v}) = \big(\cos\frac{\theta}{2},\ \hat\omega\sin\frac{\theta}{2}\big) \in S^3 \subset \mathbb{R}^4$，满足 $w^2 + \|\mathbf{v}\|_2^2 = 1$。*(工程对接提示：`MuJoCo` 为 `wxyz`；`Pinocchio` / `SciPy` 为 `xyzw`，读写时务必显式交换！)*

四元数对应的旋转矩阵为纯二次齐次映射：

$$
R(w, \mathbf{v}) = (w^2 - \mathbf{v}^T\mathbf{v})I_3 + 2\mathbf{v}\mathbf{v}^T + 2w[\mathbf{v}]
$$

**双覆盖定理（2-to-1 Double Cover）**：对任意 $q \in S^3$，将 $(w, \mathbf{v}) \mapsto (-w, -\mathbf{v})$ 代入上式，每一项（$w^2$、$\mathbf{v}^T\mathbf{v}$、$\mathbf{v}\mathbf{v}^T$、$w[\mathbf{v}]$）均含偶数个负号相乘，故恒有 **$R(-q) \equiv R(q)$**！从半角几何看，绕 $\hat\omega$ 转 $\theta + 2\pi$ 在三维物理空间回到原位，但半角 $\frac{\theta}{2} + \pi$ 使余弦和正弦同时反号：$q(\theta + 2\pi) = -q(\theta)$。因此 $SO(3) \cong S^3 / \{\pm 1\} \cong \mathbb{R}P^3$。

### 3.2 Unwinding $360^\circ$ 手腕疯甩机理与一行修复

设四元数汉密尔顿乘法为 $q_1 \otimes q_2 = (w_1 w_2 - \mathbf{v}_1^T\mathbf{v}_2,\ w_1\mathbf{v}_2 + w_2\mathbf{v}_1 + \mathbf{v}_1 \times \mathbf{v}_2)$，单位四元数逆为共轭 $q^{-1} = (w, -\mathbf{v})$。定义物体系误差四元数：

$$
q_e = q^{-1} \otimes q_d = (w_e, \mathbf{v}_e), \qquad w_e = q \cdot q_d = w w_d + \mathbf{v}^T\mathbf{v}_d = \cos\frac{\theta_e}{2}
$$

- **灾难现场**：假设当前 $q = (1, \mathbf{0})$，物理目标仅需绕 $+z$ 微转 $+6^\circ$（$q_d^+ = (\cos 3^\circ, 0, 0, \sin 3^\circ)$），但上游模块吐出了等价的南半球代表元 $q_d^- = -q_d^+ = (-\cos 3^\circ, 0, 0, -\sin 3^\circ)$。此时 $w_e = -\cos 3^\circ = \cos 177^\circ < 0$，$\mathbf{v}_e = (0, 0, -\sin 3^\circ)^T = (0, 0, -1)^T \sin 177^\circ$。若比例控制律漏写符号判断直接取 $\tau = 2 K_R \mathbf{v}_e$，初始力矩方向**完全反号**（朝 $-z$ 推），强迫手腕背离目标绕远路旋转整整 $354^\circ$，且途中经过误差 $180^\circ$（$\|\mathbf{v}_e\| = \sin 90^\circ = 1$）时爆发出 $2K_R$ 的恐怖峰值力矩！
- **最短测地线铁律（Shortest-Geodesic Rule）**：永远把误差四元数折叠回北半球 $w_e \ge 0$（对应 $|\theta_e| \le \pi$）：
  ```python
  # Both q and q_d are unit quaternions (either both wxyz or both xyzw; dot product is identical!)
  if np.dot(q_d, q) < 0.0:
      q_d = -q_d
  ```
  折叠后可取几何小角近似误差 $e_{R,b} = 2\mathbf{v}_e = 2\operatorname{sgn}_+(w_e)\mathbf{v}_e$（其中 $\operatorname{sgn}_+(0) \triangleq +1$），或取与 `log_so3(R^T R_d)` 100% 恒等的精确轴角对数误差：
  $$
  e_{R,b} = 2\operatorname{atan2}\big(\|\mathbf{v}_e\|_2,\ |w_e|\big)\,\frac{\operatorname{sgn}_+(w_e)\mathbf{v}_e}{\|\mathbf{v}_e\|_2}
  $$

---

## 4. $SE(3)$ 刚体指数/对数映射与伴随表示 $\operatorname{Ad}_T$

### 4.1 `exp_se3` 与 `log_se3` 统一左雅可比写法

在 MR 旋量序下，6D 运动旋量（Twist）记为 $\mathcal{V} = (\omega, v)^T \in \mathbb{R}^6$，螺旋坐标记为 $\mathcal{S}\theta = (\xi, \eta)^T \in \mathbb{R}^6$（其中 $\xi = \omega\theta,\ \eta = v\theta,\ \theta = \|\xi\|_2$）：

$$
\exp\begin{bmatrix} [\xi] & \eta \\ 0 & 0 \end{bmatrix}
= \begin{bmatrix} \exp([\xi]) & V(\xi)\eta \\ 0 & 1 \end{bmatrix}, \qquad
V(\xi) = I_3 + B(\theta)[\xi] + C(\theta)[\xi]^2
$$

其中 $B(\theta) = \frac{1-\cos\theta}{\theta^2} \approx \frac{1}{2} - \frac{\theta^2}{24}$，$C(\theta) = \frac{\theta - \sin\theta}{\theta^3} \approx \frac{1}{6} - \frac{\theta^2}{120}$。
*(与 MR 教材 $G(\theta)v$ 的对应：当 $\|\omega\|_2=1$ 时，$G(\theta) = I_3\theta + (1-\cos\theta)[\omega] + (\theta-\sin\theta)[\omega]^2 = \theta V(\omega\theta)$，故 $V(\xi)\eta \equiv G(\theta)v$；写成 $V(\xi)\eta$ 的最大好处是当纯移动关节 $\xi = 0$ 时自动给出 $V(0) = I_3 \implies p = \eta = v\theta$，无需拆分支！)*

反之，给定 $T = (R, p) \in SE(3)$，先由 `log_so3(R)` 解出 $\xi$（$\theta = \|\xi\|_2$），再用逆左雅可比 $V^{-1}(\xi)$ 解出 $\eta = V^{-1}(\xi)p$：

$$
V^{-1}(\xi) = I_3 - \frac{1}{2}[\xi] + D(\theta)[\xi]^2, \qquad
D(\theta) = \begin{cases}
\dfrac{1}{12} + \dfrac{\theta^2}{720} + \dfrac{\theta^4}{30240} & (\theta < 10^{-6}) \\[10pt]
\dfrac{1 - \dfrac{\theta\cos(\theta/2)}{2\sin(\theta/2)}}{\theta^2} & (\theta \ge 10^{-6})
\end{cases}
$$

> **$\theta = \pi$ 防除零细节**：切忌把 $\frac{1}{2}\cot\frac{\theta}{2}$ 写成 $\frac{1+\cos\theta}{2\sin\theta}$！在 $\theta = \pi$ 处后者为 `0/0 = NaN`，而前者 $\frac{\cos(\pi/2)}{2\sin(\pi/2)} = \frac{0}{2} = 0$ 光滑无奇异，直接给出精确值 $D(\pi) = \frac{1}{\pi^2}$！

### 4.2 伴随矩阵 $\operatorname{Ad}_T \in \mathbb{R}^{6\times 6}$：运动旋量与力旋量的功率对偶

对 $T_{sb} = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix} \in SE(3)$，伴随表示矩阵及其逆为：

$$
\operatorname{Ad}_{T_{sb}} = \begin{bmatrix} R & 0_{3\times 3} \\ [p]R & R \end{bmatrix}, \qquad
\operatorname{Ad}_{T_{sb}}^{-1} = \operatorname{Ad}_{T_{bs}} = \begin{bmatrix} R^T & 0_{3\times 3} \\ -R^T[p] & R^T \end{bmatrix}
$$

- **运动旋量（Twist）换系**：$\mathcal{V}_s = \operatorname{Ad}_{T_{sb}}\mathcal{V}_b \iff \begin{bmatrix} \omega_s \\ v_s \end{bmatrix} = \begin{bmatrix} R\omega_b \\ p \times (R\omega_b) + Rv_b \end{bmatrix}$。注意 $Rv_b = \dot p$ 是末端原点真实线速度，故 **$v_s = \dot p + p \times \omega_s = \dot p - \omega_s \times p$**！
- **力旋量（Wrench）换系**：记 $\mathcal{F} = (m, f)^T \in \mathbb{R}^6$（力矩在前、纯力在后）。由瞬时机械功率与参考系无关 $\mathcal{F}_s^T \mathcal{V}_s = \mathcal{F}_b^T \mathcal{V}_b$ 代入 $\mathcal{V}_s = \operatorname{Ad}_{T_{sb}}\mathcal{V}_b$ 对任意 $\mathcal{V}_b$ 成立，立得伴随转置律：

$$
\mathcal{F}_b = \operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s, \qquad
\mathcal{F}_s = \operatorname{Ad}_{T_{bs}}^T \mathcal{F}_b = \begin{bmatrix} R & [p]R \\ 0_{3\times 3} & R \end{bmatrix}\begin{bmatrix} m_b \\ f_b \end{bmatrix} = \begin{bmatrix} Rm_b + p \times (Rf_b) \\ Rf_b \end{bmatrix}
$$

---

## 5. POE 正运动学与 Space / Body 雅可比

设 $n$ 自由度串联臂（如 $n=7$ 的 `OpenArm`）在零位 $q = 0$ 时末端位姿为 $M \in SE(3)$，第 $i$ 个旋转关节在 $q=0$ 时转轴单位方向为 $\omega_i$（世界系表达）、轴上任取一点为 $p_i$，则空间螺旋轴为 $\mathcal{S}_i = (\omega_i,\ -\omega_i \times p_i)^T$，物体螺旋轴为 $\mathcal{B}_i = \operatorname{Ad}_{M^{-1}}\mathcal{S}_i$。

1. **双形式 POE 正运动学**：
   $$
   T_{sb}(q) = e^{[\mathcal{S}_1]q_1} e^{[\mathcal{S}_2]q_2}\cdots e^{[\mathcal{S}_n]q_n} M = M e^{[\mathcal{B}_1]q_1} e^{[\mathcal{B}_2]q_2}\cdots e^{[\mathcal{B}_n]q_n}
   $$
2. **Space Jacobian $J_s(q) \in \mathbb{R}^{6\times n}$**（满足 $\mathcal{V}_s = J_s(q)\dot q$）：第 $j$ 列为前缀变换伴随作用后的第 $j$ 轴：
   $$
   J_{s,1} = \mathcal{S}_1, \qquad J_{s,j}(q) = \operatorname{Ad}_{e^{[\mathcal{S}_1]q_1}\cdots e^{[\mathcal{S}_{j-1}]q_{j-1}}}\,\mathcal{S}_j \quad (j = 2, \dots, n)
   $$
3. **Body Jacobian $J_b(q) \in \mathbb{R}^{6\times n}$**（满足 $\mathcal{V}_b = J_b(q)\dot q$）：第 $j$ 列为后缀逆变换伴随作用后的第 $j$ 轴：
   $$
   J_{b,n} = \mathcal{B}_n, \qquad J_{b,j}(q) = \operatorname{Ad}_{e^{-[\mathcal{B}_n]q_n}\cdots e^{-[\mathcal{B}_{j+1}]q_{j+1}}}\,\mathcal{B}_j \quad (j = 1, \dots, n-1)
   $$
4. **雅可比换系与静力矩绝对不变量**：
   $$
   J_s(q) = \operatorname{Ad}_{T_{sb}(q)} J_b(q), \qquad
   \tau = J_b(q)^T \mathcal{F}_b = J_b(q)^T \operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s = \big(\operatorname{Ad}_{T_{sb}} J_b(q)\big)^T \mathcal{F}_s = J_s(q)^T \mathcal{F}_s
   $$

---

## 6. 工业界罗塞塔石碑：MR `[\omega; v]` vs `Pinocchio` / `MuJoCo` `[v; \omega]` 三坐标系全解

定义 $6\times 6$ 旋量上下块翻转置换阵（满足对称正交自逆 $\Pi = \Pi^T = \Pi^{-1}$）：

$$
\Pi \triangleq \begin{bmatrix} 0_{3\times 3} & I_3 \\ I_3 & 0_{3\times 3} \end{bmatrix}, \qquad
\Pi \begin{bmatrix} \omega \\ v \end{bmatrix} = \begin{bmatrix} v \\ \omega \end{bmatrix}
$$

设当前末端位姿为 $T_{sb}(q) = (R, p)$。下表给出 MR、`Pinocchio`（`pin.computeFrameJacobian(model, data, q, frame_id, ref_frame)`）与 `MuJoCo`（`mj_jacSite`）的一一精确代数映射：

| 框架与模式枚举 | 输出的 `6×1` 速度物理意义 | 与手写 MR 雅可比 $J_b^{\text{MR}}, J_s^{\text{MR}}$ 的精确恒等转换 | 适用控制场景与防坑警告 |
| :--- | :--- | :--- | :--- |
| **MR $J_b^{\text{MR}}(q)$** | $\begin{bmatrix} \omega_b \\ v_b \end{bmatrix} = \begin{bmatrix} R^T\omega_s \\ R^T\dot p \end{bmatrix}$ | 基准定义 | 夹爪局部视觉伺服、物体坐标系 6D 阻抗 |
| **MR $J_s^{\text{MR}}(q)$** | $\begin{bmatrix} \omega_s \\ v_s \end{bmatrix} = \begin{bmatrix} \omega_s \\ \dot p + p\times\omega_s \end{bmatrix}$ | $J_s^{\text{MR}} = \operatorname{Ad}_{T_{sb}} J_b^{\text{MR}}$ | POE 递推中间量；**切勿把 $\dot p_{\text{des}}$ 直接喂给 $v_s$！** |
| **Pinocchio `LOCAL`** | $\begin{bmatrix} v_b \\ \omega_b \end{bmatrix}$ | $J_{\text{pin}}^{\text{LOCAL}} = \Pi\,J_b^{\text{MR}}$ | 与 `log_se3(T^{-1} T_d)` 局部旋量控制天然绝配 |
| **Pinocchio `WORLD`** | $\begin{bmatrix} v_s \\ \omega_s \end{bmatrix} = \begin{bmatrix} \dot p + p\times\omega_s \\ \omega_s \end{bmatrix}$ | $J_{\text{pin}}^{\text{WORLD}} = \Pi\,J_s^{\text{MR}}$ | 空间动量计算；**若误喂 `[0; ω_s]`，夹爪会以 $\dot p = -p\times\omega_s = \omega_s\times p$ 绕基座大甩圈！** |
| **Pinocchio `LOCAL_WORLD_ALIGNED`**<br/>*(同 `MuJoCo` `[jacp; jacr]`)* | $\begin{bmatrix} \dot p \\ \omega_s \end{bmatrix}$ | $J_{\text{pin}}^{\text{LWA}} = \begin{bmatrix} R & 0 \\ 0 & R \end{bmatrix}\Pi J_b^{\text{MR}} = \begin{bmatrix} -[p] & I_3 \\ I_3 & 0 \end{bmatrix} J_s^{\text{MR}}$ | **三维笛卡尔解耦 OSC 首选**（直接乘世界系位置误差 $p_d - p$ 与姿态误差 $e_{R,s}$！） |

> **一行速记口诀**：从 `pin.WORLD` 变到 `pin.LOCAL_WORLD_ALIGNED`，只需左乘消杠杆阵 $\begin{bmatrix} I_3 & -[p] \\ 0 & I_3 \end{bmatrix}$，因为 $v_s - [p]\omega_s = (\dot p + p \times \omega_s) - p \times \omega_s = \dot p$！
