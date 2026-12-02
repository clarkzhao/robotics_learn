# Milestone 8 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md)（题目与出题意图）。**请先限时 90 分钟独立闭卷完成试卷，再对照本文件逐项批改。**文末附达标线解读与回炉指南。

---

## Q1. 欧拉角万向节锁推导与奇异性本质辨析（10 分，O1）

**参考答案**

1. 对 $R(\psi, \theta, \phi) = R_z(\psi) R_y(\theta) R_x(\phi)$，按相对转轴在世界系下的方向叠加角速度：
   - $\dot\psi$ 绕世界系 $e_z = (0, 0, 1)^T$ 旋转；
   - $\dot\theta$ 绕一次旋转后的 $y'$ 轴 $R_z(\psi)e_y = (-\sin\psi,\ \cos\psi,\ 0)^T$ 旋转；
   - $\dot\phi$ 绕二次旋转后的 $x''$ 轴 $R_z(\psi)R_y(\theta)e_x = (\cos\psi\cos\theta,\ \sin\psi\cos\theta,\ -\sin\theta)^T$ 旋转。

拼成矩阵即得：

$$
\omega_s = \underbrace{\begin{bmatrix}
0 & -\sin\psi & \cos\psi\cos\theta \\
0 & \cos\psi & \sin\psi\cos\theta \\
1 & 0 & -\sin\theta
\end{bmatrix}}_{E(\psi,\theta,\phi)}
\begin{bmatrix} \dot\psi \\ \dot\theta \\ \dot\phi \end{bmatrix}
$$

按第 1 列展开求行列式：

$$
\det E = 1 \cdot \det\begin{bmatrix} -\sin\psi & \cos\psi\cos\theta \\ \cos\psi & \sin\psi\cos\theta \end{bmatrix}
= (-\sin^2\psi - \cos^2\psi)\cos\theta = -\cos\theta
$$

2. 当 $\theta = +\frac{\pi}{2}$ 时，$\cos\theta = 0, \sin\theta = 1$：

$$
E\left(\psi, \frac{\pi}{2}, \phi\right) = \begin{bmatrix}
0 & -\sin\psi & 0 \\
0 & \cos\psi & 0 \\
1 & 0 & -1
\end{bmatrix}
$$

- 令 $E\dot\Phi = 0$，得 $\dot\theta = 0$ 且 $\dot\psi - \dot\phi = 0 \implies \dot\psi = \dot\phi$。故一维核空间基向量为 $n = \frac{1}{\sqrt{2}}(1,\ 0,\ 1)^T$：即偏航角速率 $\dot\psi$ 与滚转角速率 $\dot\phi$ 绕同一条竖直轴反向抵消，发生完全共线退化；
- $E$ 的列空间为 $\operatorname{span}\{(0,0,1)^T,\ (-\sin\psi, \cos\psi, 0)^T\}$，因此与之正交的世界水平方向 $(\cos\psi,\ \sin\psi,\ 0)^T$ 的瞬时角速度**无法生成**！

3. **本质区别与拓扑定论**：
   - 欧拉角奇异性是**坐标卡表示奇异性（Chart Singularity）**：机械臂本身的 6/7 个物理关节完全健康，末端在三维物理空间照样可以朝任意方向顺畅旋转，仅仅是你选用的 $(\psi,\theta,\phi)$ 局部坐标系在该姿态处斜率爆炸；而 `MS02` 的 $\det J(q) = 0$ 是**物理机构奇异性（Kinematic Singularity）**，不论换什么数学表示，机械臂末端物理上真的无法沿该方向运动。
   - **绝无可能**用另一套三参数欧拉角全局消奇异（如 ZYZ 只是把奇异点搬到了 $\beta = 0, \pi$）：由微分拓扑定理（Hopf-Rinow / 紧致流形嵌入阻碍），紧致非单连通三维流形 $SO(3) \cong \mathbb{R}P^3$ 与欧氏空间 $\mathbb{R}^3$ 不同胚，**任何三参数全局光滑逆映射在 $SO(3)$ 上必然至少存在一处奇异退化集**（至少需 4 参数单位四元数或 9 参数旋转矩阵才能全局无奇异）。

**评分要点**：$E$ 矩阵与 $\det E = -\cos\theta$ 4 分；核空间 $(1,0,1)^T$ 与不可达方向 $(\cos\psi, \sin\psi, 0)^T$ 3 分；表示奇异性 vs 机构奇异性 + 三参数不可能全局消奇异 3 分。

---

## Q2. Rodrigues 公式证明与 `log_so3` 在 $\theta = \pi$ 处的选主元精确提取（14 分，O1）

**参考答案**

1. 对任意 $p \in \mathbb{R}^3$，因 $\|\hat\omega\|_2 = 1$：
   - $[\hat\omega]^2 p = \hat\omega \times (\hat\omega \times p) = (\hat\omega^T p)\hat\omega - (\hat\omega^T\hat\omega)p = (\hat\omega\hat\omega^T - I_3)p \implies [\hat\omega]^2 = \hat\omega\hat\omega^T - I_3$；
   - $[\hat\omega]^3 = [\hat\omega] (\hat\omega\hat\omega^T - I_3) = (\hat\omega \times \hat\omega)\hat\omega^T - [\hat\omega] = -[\hat\omega]$。
   由此递推得奇次幂 $[\hat\omega]^{2m+1} = (-1)^m [\hat\omega]$（$m \ge 0$），偶次幂 $[\hat\omega]^{2m} = (-1)^{m-1}[\hat\omega]^2$（$m \ge 1$）。代入指数级数：

$$
\exp([\hat\omega]\theta) = I_3 + \left(\theta - \frac{\theta^3}{3!} + \frac{\theta^5}{5!} - \cdots\right)[\hat\omega] + \left(\frac{\theta^2}{2!} - \frac{\theta^4}{4!} + \frac{\theta^6}{6!} - \cdots\right)[\hat\omega]^2
= I_3 + \sin\theta\,[\hat\omega] + (1 - \cos\theta)\,[\hat\omega]^2 \quad \blacksquare
$$

2. 检验与计算：
   - **合法性检验**：$R$ 对称，$R^T R = R^2 = \frac{1}{625}\operatorname{diag}(625,\ 49+576,\ 576+49) = I_3$；$\det R = (-1) \cdot \frac{-49 - 576}{625} = (-1)(-1) = +1$，故严格属于 $SO(3)$！
   - **转角**：$\operatorname{tr}(R) = -1 - \frac{7}{25} + \frac{7}{25} = -1 \implies \cos\theta = \frac{-1 - 1}{2} = -1 \implies \mathbf{\theta = \pi}$。
   - **两次失效机理**：
     ① 因 $R = R^T$，反对称部 $R - R^T = 0_{3\times 3}$ 且 $\sin\pi = 0$，常规公式 $\frac{\theta}{2\sin\theta}(R - R^T)$ 落入 `0 / 0 = NaN`；
     ② 构造 $R + I_3 = 2\hat\omega\hat\omega^T$：
     $$
     R + I_3 = \frac{1}{25}\begin{bmatrix} 0 & 0 & 0 \\ 0 & 18 & 24 \\ 0 & 24 & 32 \end{bmatrix}
     $$
     注意到第 1 对角元 $1 + R_{11} = 0$（因为真实转轴 $\omega_x = 0$）！若偷懒写死取第 1 列除以 $\sqrt{2(1+R_{11})}$，分母 $\sqrt{0} = 0$ **再次触发除零 `NaN`**！
   - **选主元精确提取**：比较对角元 $R_{11} = -1,\ R_{22} = -0.28,\ R_{33} = +0.28$，最大对角元下标为 $k = 3$（$1 + R_{33} = \frac{32}{25}$）。取 $R + I_3$ 第 3 列归一化：
     $$
     \sqrt{2(1 + R_{33})} = \sqrt{\frac{64}{25}} = \frac{8}{5}, \qquad
     \hat\omega = \frac{5}{8}\begin{bmatrix} 0 \\ 24/25 \\ 32/25 \end{bmatrix} = \begin{bmatrix} 0 \\ 3/5 \\ 4/5 \end{bmatrix} = \begin{bmatrix} 0 \\ 0.6 \\ 0.8 \end{bmatrix}
     $$
     故对数坐标为 $\xi = \pi\hat\omega = \mathbf{(0,\ 0.6\pi,\ 0.8\pi)^T \approx (0,\ 1.8850,\ 2.5133)^T}$。由于绕同一条轴顺转 $180^\circ$ 与逆转 $180^\circ$ 重合，对径解 $-\xi = (0,\ -0.6\pi,\ -0.8\pi)^T$ 完全等价。
   - **Rodrigues 反代验证**：在 $\theta = \pi$ 时，$\exp([\hat\omega]\pi) = I_3 + 0 + 2(\hat\omega\hat\omega^T - I_3) = 2\hat\omega\hat\omega^T - I_3 = 2\begin{bmatrix} 0 & 0 & 0 \\ 0 & 0.36 & 0.48 \\ 0 & 0.48 & 0.64 \end{bmatrix} - I_3 = \frac{1}{25}\begin{bmatrix} -25 & 0 & 0 \\ 0 & -7 & 24 \\ 0 & 24 & 7 \end{bmatrix} = R$ ✓。

**评分要点**：恒等式与级数证明 4 分；$SO(3)$ 验证与 $\theta = \pi$ 2 分；讲清两层 `0/0` 失效原因（$R-R^T=0$ 与 $1+R_{11}=0$）3 分；选 $k=3$ 算出 $\pm(0, 0.6\pi, 0.8\pi)^T$ 及反代验证 5 分。

---

## Q3. 四元数双覆盖拓扑证明与符号翻转手腕狂甩力矩定量计算（14 分，O2）

**参考答案**

1. **双视角严格证明**：
   - **代数视角**：映射 $R(w, \mathbf{v}) = (w^2 - \mathbf{v}^T\mathbf{v})I_3 + 2\mathbf{v}\mathbf{v}^T + 2w[\mathbf{v}]$ 中每一项关于四元数分量 $(w, x, y, z)$ 都是**二次齐次多项式**。令 $q \mapsto -q = (-w, -\mathbf{v})$，则 $(-w)^2 = w^2$，$(-\mathbf{v})^T(-\mathbf{v}) = \mathbf{v}^T\mathbf{v}$，$(-\mathbf{v})(-\mathbf{v})^T = \mathbf{v}\mathbf{v}^T$，$(-w)[-\mathbf{v}] = +w[\mathbf{v}]$，故逐元素恒有 $R(-q) \equiv R(q)$。
   - **半角几何视角**：轴角 $(\hat\omega, \theta)$ 对应 $q(\theta) = \big(\cos\frac{\theta}{2},\ \hat\omega\sin\frac{\theta}{2}\big)$。在三维物理空间中，绕 $\hat\omega$ 旋转 $\theta + 2\pi$ 与旋转 $\theta$ 到达完全相同的刚体姿态；但代入半角映射得 $\cos\frac{\theta + 2\pi}{2} = \cos(\frac{\theta}{2} + \pi) = -\cos\frac{\theta}{2}$，$\sin\frac{\theta + 2\pi}{2} = -\sin\frac{\theta}{2}$，即 $q(\theta + 2\pi) = -q(\theta)$（需要转满 $4\pi = 720^\circ$ 四元数才回到 $+q$！）。

2. **初始时刻力矩与狂甩峰值定量计算**：
   因当前 $q = (1, 0, 0, 0)$，有 $q_e = q^{-1} \otimes q_d^- = q_d^- = (-\cos 3^\circ,\ 0,\ 0,\ -\sin 3^\circ)$，即 $w_e = -\cos 3^\circ \approx -0.998630 < 0$，$\mathbf{v}_e = (0,\ 0,\ -\sin 3^\circ)^T \approx (0,\ 0,\ -0.052336)^T$。
   - ① **朴素无保护律**：
     $$
     \tau_{\text{naive}} = 2 \times 25 \times \begin{bmatrix} 0 \\ 0 \\ -\sin 3^\circ \end{bmatrix}
     = \begin{bmatrix} 0 \\ 0 \\ -50\sin 3^\circ \end{bmatrix} \approx \mathbf{\begin{bmatrix} 0 \\ 0 \\ -2.6168 \end{bmatrix}\text{ N·m}}
     $$
   - ② **最短测地线四元数律**（因 $w_e < 0 \implies \operatorname{sgn}_+(w_e) = -1$）：
     $$
     \tau_{\text{fix}} = 2 \times 25 \times (-1) \begin{bmatrix} 0 \\ 0 \\ -\sin 3^\circ \end{bmatrix}
     = \begin{bmatrix} 0 \\ 0 \\ +50\sin 3^\circ \end{bmatrix} \approx \mathbf{\begin{bmatrix} 0 \\ 0 \\ +2.6168 \end{bmatrix}\text{ N·m}}
     $$
   - ③ **精确对数映射律**（$R(q)^T R(q_d^-) = R_z(+6^\circ) = R_z(\frac{\pi}{30})$，对数映射天然不受 $-q_d$ 污染）：
     $$
     \tau_{\text{log}} = 25 \times \begin{bmatrix} 0 \\ 0 \\ \pi/30 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \\ 5\pi/6 \end{bmatrix} \approx \mathbf{\begin{bmatrix} 0 \\ 0 \\ +2.6180 \end{bmatrix}\text{ N·m}}
     $$
     *(注：在 $6^\circ$ 小角下，$\tau_{\text{fix}}$ 与 $\tau_{\text{log}}$ 仅差 `0.0012 N·m` 且方向完全一致；而 $\tau_{\text{naive}}$ **正负号完全颠倒**！)*
   - **反向疯甩与峰值过载后果**：朴素律给出 $-2.6168\text{ N·m}$，驱动手腕背离 $+6^\circ$ 目标、朝 **$-z$ 负方向**加速逃逸！当手腕被反向推到与目标相差 $\theta_{\text{err}} = 180^\circ$ 时，半角为 $90^\circ$，$\|\mathbf{v}_e\|_2 = \sin 90^\circ = 1.0$，此时理论比例力矩模长暴涨至：
     $$
     \|\tau_{\text{naive}}\|_{\max} = 2 K_R \times 1.0 = 2 \times 25 = \mathbf{50.0\text{ N·m}}
     $$
     该数值高达手腕达妙 `DM-J4310` 峰值力矩上限（`12.5 N·m`）的 **4 倍**！电机将全程顶死在 `12.5 N·m` 最大电流限幅上全速狂甩一整圈，极易扯断腕部相机线束或打碎夹爪！

**评分要点**：双视角证明 4 分；三个初始力矩向量（`-2.6168`、`+2.6168`、`+2.6180`）各 2 分（共 6 分）；反向逃逸方向 + `50.0 N·m` 峰值计算及 `12.5 N·m` 饱和砸机分析 4 分。

---

## Q4. $SE(3)$ 螺旋运动 `exp_se3` 与 `log_se3` 闭式计算（12 分，O3）

**参考答案**

1. 对 $\omega = (0, 0, 1)^T$，有 $[\omega] = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}$，$[\omega]^2 = \begin{bmatrix} -1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & 0 \end{bmatrix}$。
   当 $\theta = \frac{\pi}{2}$ 时，$\cos\frac{\pi}{2} = 0,\ \sin\frac{\pi}{2} = 1$：
   - 旋转部分：$R = R_z(\frac{\pi}{2}) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$；
   - 耦合矩阵 $G(\frac{\pi}{2})$（注意左上 $2\times 2$ 对角元中 $\frac{\pi}{2} - (\frac{\pi}{2} - 1) = 1$ 完美消去 $\pi$！）：
     $$
     G\left(\frac{\pi}{2}\right) = \frac{\pi}{2}I_3 + 1\cdot[\omega] + \left(\frac{\pi}{2} - 1\right)[\omega]^2
     = \begin{bmatrix} 1 & -1 & 0 \\ 1 & 1 & 0 \\ 0 & 0 & \pi/2 \end{bmatrix}
     $$
   - 平移向量 $p = G(\frac{\pi}{2})v$：代入 $v = \big(0,\ -0.2,\ \frac{0.1}{\pi}\big)^T$：
     $$
     p = \begin{bmatrix} 1 & -1 & 0 \\ 1 & 1 & 0 \\ 0 & 0 & \pi/2 \end{bmatrix}\begin{bmatrix} 0 \\ -0.2 \\ 0.1/\pi \end{bmatrix} = \mathbf{\begin{bmatrix} 0.20 \\ -0.20 \\ 0.05 \end{bmatrix}\text{ m}}
     $$
   - **几何核对**：原坐标系原点 $(0,0,0)$ 相对旋转中心 $(0.2, 0, 0)$ 的矢径为 $(-0.2, 0, 0)$；绕 $+z$ 逆时针转 $90^\circ$ 后矢径变为 $(0, -0.2, 0)$，加回旋转中心 $(0.2, 0, 0)$ 正好落在 $(0.20, -0.20, 0)$，再叠加螺旋上升量 $h\theta = \frac{0.1}{\pi}\cdot\frac{\pi}{2} = 0.05\text{ m}$ 得 $(0.20, -0.20, 0.05)^T$，分毫不差！

2. **逆向 `log_se3(T)` 还原**：
   - 由 $R = R_z(\frac{\pi}{2})$ 解得 $\theta = \frac{\pi}{2}$，$\hat\omega = (0, 0, 1)^T$，$\xi = (0, 0, \frac{\pi}{2})^T$；
   - 计算 $G^{-1}(\theta) = \frac{1}{\theta}I_3 - \frac{1}{2}[\hat\omega] + \big(\frac{1}{\theta} - \frac{1}{2}\cot\frac{\theta}{2}\big)[\hat\omega]^2$。在 $\theta = \frac{\pi}{2}$ 处，$\cot\frac{\pi}{4} = 1$：
     $$
     G^{-1}\left(\frac{\pi}{2}\right) = \begin{bmatrix} 2/\pi - (2/\pi - 1/2) & 1/2 & 0 \\ -1/2 & 2/\pi - (2/\pi - 1/2) & 0 \\ 0 & 0 & 2/\pi \end{bmatrix}
     = \begin{bmatrix} 0.5 & 0.5 & 0 \\ -0.5 & 0.5 & 0 \\ 0 & 0 & 2/\pi \end{bmatrix}
     $$
   - 故 $v = G^{-1}(\frac{\pi}{2})p = \big(0.5(0.2 - 0.2),\ -0.5(0.2) + 0.5(-0.2),\ \frac{2}{\pi}\cdot 0.05\big)^T = \big(0,\ -0.2,\ \frac{0.1}{\pi}\big)^T$，乘以 $\theta = \frac{\pi}{2}$ 得 $\eta = (0,\ -0.1\pi,\ 0.05)^T$，与原输入 100% 吻合。

3. **$\theta = \pi$ 编码防除零原因**：恒等式 $\frac{1}{2}\cot\frac{\theta}{2} = \frac{\cos(\theta/2)}{2\sin(\theta/2)} = \frac{1 + \cos\theta}{2\sin\theta}$ 在开区间 $(0, \pi)$ 虽相等，但在边界 $\theta = \pi$ 处，$\frac{1 + \cos\pi}{2\sin\pi} = \frac{0}{0}$ 触发浮点 `NaN`；而半角形式 $\frac{\cos(\pi/2)}{2\sin(\pi/2)} = \frac{0}{2\times 1} = 0$ 分母为 $2$ 绝不为零，直接平滑给出精确值：
   $$
   D(\pi) = \frac{1 - 0}{\pi^2} = \mathbf{\frac{1}{\pi^2} \approx 0.101321}
   $$

**评分要点**：$G(\frac{\pi}{2})$、$T$ 与几何核对 5 分；$G^{-1}(\frac{\pi}{2})$ 与逆向还原 4 分；半角防 `0/0` 解释与 $D(\pi) = 1/\pi^2$ 3 分。

---

## Q5. 伴随映射 $\operatorname{Ad}_T$、力旋量功率对偶证明与静力换系手算（12 分，O3+O4）

**参考答案**

1. **功率对偶与静力矩参考系无关性证明**：
   - 将 $\mathcal{V}_s = \operatorname{Ad}_{T_{sb}}\mathcal{V}_b$ 代入功率守恒等式 $\mathcal{F}_s^T \mathcal{V}_s = \mathcal{F}_b^T \mathcal{V}_b$：
     $$
     \mathcal{F}_s^T \big(\operatorname{Ad}_{T_{sb}}\mathcal{V}_b\big) = \big(\operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s\big)^T \mathcal{V}_b = \mathcal{F}_b^T \mathcal{V}_b, \qquad \forall\,\mathcal{V}_b \in \mathbb{R}^6
     $$
     由内积非退化性，对一切 $\mathcal{V}_b$ 成立必有 $\mathcal{F}_b = \operatorname{Ad}_{T_{sb}}^T \mathcal{F}_s$。
   - 代入物体雅可比静力映射 $\tau = J_b(q)^T \mathcal{F}_b$：
     $$
     \tau = J_b(q)^T \big(\operatorname{Ad}_{T_{sb}(q)}^T \mathcal{F}_s\big) = \big(\operatorname{Ad}_{T_{sb}(q)} J_b(q)\big)^T \mathcal{F}_s = J_s(q)^T \mathcal{F}_s \quad \blacksquare
     $$

2. **空间系 6D 力旋量手算**：
   由 $\mathcal{F}_s = \operatorname{Ad}_{T_{sb}}^{-T} \mathcal{F}_b = \operatorname{Ad}_{T_{bs}}^T \mathcal{F}_b = \begin{bmatrix} R_{sb} & [p_{sb}]R_{sb} \\ 0 & R_{sb} \end{bmatrix}\begin{bmatrix} m_b \\ f_b \end{bmatrix}$：
   - 空间纯力分量：$f_s = R_{sb} f_b = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}\begin{bmatrix} 10 \\ 0 \\ 0 \end{bmatrix} = \mathbf{\begin{bmatrix} 0 \\ 10 \\ 0 \end{bmatrix}\text{ N}}$（因 $\{b\}$ 转了 $+90^\circ$，$+x_b$ 正好指向世界 $+y_s$ 方向）；
   - 空间力矩分量：$m_s = R_{sb} m_b + p_{sb} \times f_s = 0 + \begin{bmatrix} 0.4 \\ 0.2 \\ 0.5 \end{bmatrix} \times \begin{bmatrix} 0 \\ 10 \\ 0 \end{bmatrix} = \begin{bmatrix} 0 - 5.0 \\ 0 - 0 \\ 4.0 - 0 \end{bmatrix} = \mathbf{\begin{bmatrix} -5.0 \\ 0.0 \\ +4.0 \end{bmatrix}\text{ N·m}}$；
   - 拼合得 $\mathcal{F}_s = \mathbf{(-5.0,\ 0.0,\ 4.0,\ \ 0.0,\ 10.0,\ 0.0)^T}$。
   - **物理解释**：6D 力旋量中的力矩部分是**关于该参考系原点的合力矩**。作用线过夹爪中心 $p_{sb} = (0.4, 0.2, 0.5)$ 的 $+10\text{ N}$ 沿 $+y_s$ 推力，虽然对夹爪自身原点力臂为零（$m_b = 0$），但相对远在基座原点的 $\{s\}$ 具有 `0.4 m` 水平力臂（产生绕 $+z_s$ 的 `+4.0 N·m` 扭转力矩）和 `0.5 m` 高度力臂（产生绕 $-x_s$ 的 `-5.0 N·m` 倾覆力矩）！

**评分要点**：两步证明 4 分；$f_s = (0, 10, 0)^T$ 与 $m_s = (-5, 0, 4)^T$ 计算 5 分（叉乘次序反号扣 2 分）；关于基座原点力臂产生倾覆/扭转力矩的物理解释 3 分。

---

## Q6. 三维 3-DoF 肩肘空间机构 POE 正运动学与 $J_s(q)$ vs $J_b(q)$ 完整手推（14 分，O3+O4）

**参考答案**

1. **零位矩阵 $M$ 与空间螺旋轴**（$d_1 = 0.30,\ d_1 - l_1 = 0.05,\ d_1 - l_1 - l_2 = -0.20$）：

$$
M = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & -0.20 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

- 关节 1：$\omega_1 = (0, 0, 1)^T,\ p_1 = (0, 0, 0)^T \implies v_1 = (0, 0, 0)^T \implies \mathcal{S}_1 = (0, 0, 1,\ 0, 0, 0)^T$；
- 关节 2：$\omega_2 = (0, 1, 0)^T,\ p_2 = (0, 0, 0.30)^T \implies v_2 = -(0,1,0)^T \times (0,0,0.30)^T = (-0.30, 0, 0)^T \implies \mathcal{S}_2 = (0, 1, 0,\ -0.30, 0, 0)^T$；
- 关节 3：$\omega_3 = (0, 1, 0)^T,\ p_3 = (0, 0, 0.05)^T \implies v_3 = -(0,1,0)^T \times (0,0,0.05)^T = (-0.05, 0, 0)^T \implies \mathcal{S}_3 = (0, 1, 0,\ -0.05, 0, 0)^T$。

2. **位形 $q = (0, \pi/2, 0)^T$ 下的 $T_{sb}(q)$ 与 $J_s(q)$**：
   - 因 $q_1 = 0, q_3 = 0$，$T_{sb}(q) = e^{[\mathcal{S}_2]\frac{\pi}{2}} M$。绕肩点 $(0, 0, 0.30)$ 的 $+y_s$ 轴右手旋转 $+90^\circ$ 时，$R_{sb} = R_y(\frac{\pi}{2}) = \begin{bmatrix} 0 & 0 & 1 \\ 0 & 1 & 0 \\ -1 & 0 & 0 \end{bmatrix}$；原本从肩点竖直向下指向 $-z_s$、长 $0.50\text{ m}$ 的整条手臂，按右手螺旋（四指从 $+z$ 弯向 $+x$，故从 $-z$ 弯向 **$-x$**！）水平抬向 **$-x_s$ 半轴**，末端位置为 $p_{sb} = (0, 0, 0.30)^T + (-0.50, 0, 0)^T = \mathbf{(-0.50,\ 0,\ 0.30)^T\text{ m}}$：
     $$
     T_{sb}(q) = \begin{bmatrix}
     0 & 0 & 1 & -0.50 \\
     0 & 1 & 0 & 0 \\
     -1 & 0 & 0 & 0.30 \\
     0 & 0 & 0 & 1
     \end{bmatrix}
     $$
   - **空间雅可比 $J_s(q)$ 各列**：
     - 第 1 列：$J_{s,1} = \mathcal{S}_1 = (0, 0, 1,\ 0, 0, 0)^T$；
     - 第 2 列：因 $q_1 = 0 \implies e^{[\mathcal{S}_1]q_1} = I_4$，故 $J_{s,2} = \mathcal{S}_2 = (0, 1, 0,\ -0.30, 0, 0)^T$；
     - 第 3 列：当前肘关节 3 已被关节 2 带到了空间点 $p_3' = (-0.25, 0, 0.30)^T$，转轴仍为 $\omega_3' = (0, 1, 0)^T$，故 $v_3' = -\omega_3' \times p_3' = -(0,1,0)^T \times (-0.25, 0, 0.30)^T = (-0.30, 0, -0.25)^T$（与直接算 $\operatorname{Ad}_{e^{[\mathcal{S}_2]\pi/2}}\mathcal{S}_3$ 完全一致！）。
     汇总得：
     $$
     J_s(q) = \begin{bmatrix}
     0 & 0 & 0 \\
     0 & 1 & 1 \\
     1 & 0 & 0 \\[3pt]
     0 & -0.30 & -0.30 \\
     0 & 0 & 0 \\
     0 & 0 & -0.25
     \end{bmatrix}
     $$

3. **物体雅可比 $J_b(q) = \operatorname{Ad}_{T_{sb}}^{-1} J_s(q)$**：
   此时 $R_{sb}^T = \begin{bmatrix} 0 & 0 & -1 \\ 0 & 1 & 0 \\ 1 & 0 & 0 \end{bmatrix}$。逐列计算 $\omega_{b,j} = R_{sb}^T \omega_{s,j}$ 与 $v_{b,j} = R_{sb}^T(v_{s,j} - p_{sb} \times \omega_{s,j})$（其中 $\dot p_j = v_{s,j} - p_{sb}\times\omega_{s,j}$ 即关节 $j$ 单位转动引起的末端真实世界线速度！）：
   - $j=1$：$\omega_{b,1} = R_{sb}^T(0,0,1)^T = (-1, 0, 0)^T$；末端在 $(-0.5, 0, 0.3)$ 绕 $+z_s$ 转时世界线速度为 $(0,0,1)\times(-0.5,0,0.3) = (0, -0.5, 0)^T$，左乘 $R_{sb}^T$ 得 $v_{b,1} = (0, -0.50, 0)^T$；
   - $j=2$：$\omega_{b,2} = (0, 1, 0)^T$；肩在 $(0,0,0.3)$、末端在 $(-0.5,0,0.3)$，绕 $+y_s$ 转时世界线速度为 $(0,1,0)\times(-0.5,0,0) = (0, 0, +0.50)^T$（向上抬！），而此刻 $\{b\}$ 系的 $+x_b$ 轴指向世界 $-z_s$（见 $R_{sb}$ 第 1 列 $(0,0,-1)^T$），故左乘 $R_{sb}^T$ 得 $v_{b,2} = (-0.50, 0, 0)^T$；
   - $j=3$：同理肘距末端 $0.25\text{ m}$，世界线速度 $(0, 0, +0.25)^T$，左乘 $R_{sb}^T$ 得 $v_{b,3} = (-0.25, 0, 0)^T$。

$$
J_b(q) = \begin{bmatrix}
-1 & 0 & 0 \\
0 & 1 & 1 \\
0 & 0 & 0 \\[3pt]
0 & -0.50 & -0.25 \\
-0.50 & 0 & 0 \\
0 & 0 & 0
\end{bmatrix}
$$

**物理含义**：$J_b$ 第 2 列线速度 $v_{b,2} = (-0.50, 0, 0)^T\text{ m/rad}$ 直观反映“肩关节以 $1\text{ rad/s}$ 转动时，距离肩轴 $0.50\text{ m}$ 的末端执行器正以 $0.50\text{ m/s}$ 沿物体局部 $-x_b$ 方向（即世界竖直向上 $+z_s$ 方向）切向摆动”。

**评分要点**：$M$ 与 $\mathcal{S}_{1,2,3}$ 4 分（$v_2, v_3$ 叉乘符号错扣 2 分）；$T_{sb}$（特别是 $p_x = -0.50$ 右手螺旋方向正确）与 $J_s$ 5 分；$J_b$ 矩阵与局部切向线速度物理解释 5 分。

---

## Q7. MR `[\omega; v]` vs `Pinocchio` `[v; \omega]` 三种坐标系转换与转腕甩圈事故计算（14 分，O5）

**参考答案**

1. 块交换置换矩阵为 $\Pi = \begin{bmatrix} 0_{3\times 3} & I_3 \\ I_3 & 0_{3\times 3} \end{bmatrix}$。已知 $\omega_{b,k} = (0, 1, 0)^T$，$v_{b,k} = (0.2, 0, -0.1)^T$，$R = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$，$p = (0.3, 0.4, 0.2)^T$：
   - ① **`pin.ReferenceFrame.LOCAL`**（直接上下半区互换 $\Pi J_{b,k}^{\text{MR}} = [v_{b,k};\ \omega_{b,k}]$）：
     $$
     J_{\text{pin}, k}^{\text{LOCAL}} = \mathbf{\begin{bmatrix} 0.2 \\ 0.0 \\ -0.1 \\[3pt] 0.0 \\ 1.0 \\ 0.0 \end{bmatrix}}
     $$
   - ② **`pin.ReferenceFrame.LOCAL_WORLD_ALIGNED`**（上下两块分别左乘 $R$，即 $[\dot p_k;\ \omega_{s,k}] = [R v_{b,k};\ R\omega_{b,k}]$）：
     - $\dot p_k = R v_{b,k} = (0,\ 0.2,\ -0.1)^T$；
     - $\omega_{s,k} = R \omega_{b,k} = (-1.0,\ 0,\ 0)^T$；
     $$
     J_{\text{pin}, k}^{\text{LWA}} = \mathbf{\begin{bmatrix} 0.0 \\ 0.2 \\ -0.1 \\[3pt] -1.0 \\ 0.0 \\ 0.0 \end{bmatrix}}
     $$
   - ③ **`pin.ReferenceFrame.WORLD`**（即 $\Pi J_{s,k}^{\text{MR}} = [v_{s,k};\ \omega_{s,k}]$，其中 $v_{s,k} = \dot p_k + p \times \omega_{s,k}$）：
     - 计算杠杆叉乘：$p \times \omega_{s,k} = (0.3, 0.4, 0.2)^T \times (-1.0, 0, 0)^T = (0,\ -0.2,\ +0.4)^T$；
     - 相加得 $v_{s,k} = (0, 0.2, -0.1)^T + (0, -0.2, 0.4)^T = (0.0,\ 0.0,\ +0.3)^T$；
     $$
     J_{\text{pin}, k}^{\text{WORLD}} = \mathbf{\begin{bmatrix} 0.0 \\ 0.0 \\ 0.3 \\[3pt] -1.0 \\ 0.0 \\ 0.0 \end{bmatrix}}
     $$

2. **错传 `pin.WORLD` 的运动事故定量解算**：
   当控制器强行令 `pin.WORLD` 输出旋量等于 $u_{\text{cmd}} = [v_{s,\text{cmd}};\ \omega_{s,\text{cmd}}] = (0,0,0,\ 0,0,2.0)^T$ 时，意味着它锁定了**基座原点处假想刚体延伸点的线速度 $v_s = 0$**，而非夹爪尖端的线速度！由运动学恒等式 $v_s = \dot p_{\text{actual}} + p_{sb} \times \omega_s$ 反解夹爪真实线速度：

$$
\dot p_{\text{actual}} = v_{s,\text{cmd}} - p_{sb} \times \omega_{s,\text{cmd}} = \omega_{s,\text{cmd}} \times p_{sb}
= \begin{bmatrix} 0 \\ 0 \\ 2.0 \end{bmatrix} \times \begin{bmatrix} 0.3 \\ 0.4 \\ 0.2 \end{bmatrix}
= \mathbf{\begin{bmatrix} -0.80 \\ +0.60 \\ 0.00 \end{bmatrix}\text{ m/s}}
$$

其平移速率高达：

$$
\|\dot p_{\text{actual}}\|_2 = \sqrt{(-0.80)^2 + 0.60^2} = \mathbf{1.00\text{ m/s}}
$$

**屏幕惊悚画面**：本想让夹爪钉在空中安静拧瓶盖，结果整条 7 轴机械臂像发疯的圆规一样，拎着夹爪以 **`1 m/s` 的高速、绕机器人基座竖直轴沿半径 `0.5 m` 的水平大圆公转横扫桌面**！（正确做法只需把枚举改成 `pin.ReferenceFrame.LOCAL_WORLD_ALIGNED` 即可一键治愈。）

**评分要点**：置换阵 $\Pi$ 1 分；三种模式列向量各 2.5 分（共 7.5 分）；$\dot p_{\text{actual}} = (-0.80, +0.60, 0)^T\text{ m/s}$ 与速率 `1.00 m/s` 计算 4 分；绕基座公转横扫画面描述 1.5 分。

---

## Q8. `OpenArm` 7 轴 URDF 自动提取 POE 参数与千组黄金对账测试矩阵设计（10 分，O5）

**参考答案**

1. **零手工测量的 URDF → POE 自动提取算法**：
   调用 `pin.forwardKinematics(model, data, np.zeros(model.nq))` 与 `pin.updateFramePlacements(model, data)` 后：
   - **零位矩阵 $M$**：直接读取末端执行器 Frame 在 $q = \mathbf{0}$ 时的世界位姿 `oMf = data.oMf[ee_frame_id]`，即 $M = \begin{bmatrix} R_{\text{ee}}(0) & p_{\text{ee}}(0) \\ 0 & 1 \end{bmatrix}$；
   - **第 $i$ 旋转关节空间螺旋轴 $\mathcal{S}_i$**（$i = 1, \dots, 7$）：读取关节 $i$ 在 $q = \mathbf{0}$ 时的世界位姿 `oMi = data.oMi[joint_id]` $= (R_{s,i}, p_{s,i})$ 及 URDF 关节局部单位转轴 $a_i^{\text{local}}$（如 `(0,0,1)`），转换到世界系得：
     $$
     \omega_i = R_{s,i}\,a_i^{\text{local}}, \qquad v_i = -\omega_i \times p_{s,i}, \qquad \mathcal{S}_i = \begin{bmatrix} \omega_i \\ v_i \end{bmatrix}
     $$
     （物体螺旋轴同步由 $\mathcal{B}_i = \operatorname{Ad}_{M^{-1}}\mathcal{S}_i$ 一次算出。）

2. **为什么必须用李群相对对数误差而非欧拉角差**：
   欧拉角存在 ① **万向节锁病态放大**（当随机采样落在俯仰角 $\pm 90^\circ$ 附近时，$10^{-15}$ 的浮点舍入误差会导致偏航/滚转欧拉角跳变数弧度！）与 ② **$2\pi$ 周期回绕及多解等价性**（如 $(\pi, \theta, \phi)$ 与 $(-\pi, \theta, \phi)$ 或 $(\psi+\pi, \pi-\theta, \phi+\pi)$ 对应完全相同的旋转矩阵，直接相减误报测试失败）。而相对位姿 $T_{\text{err}} = T_{\text{pin}}^{-1} T_{\text{ours}}$ 在单位元 $I_4$ 附近的对数映射 $\|\log_{SE(3)}(T_{\text{err}})\|_2$ 是左不变黎曼度量，无任何坐标卡奇异性且当且仅当 $T_{\text{ours}} = T_{\text{pin}}$ 时严格为零。

3. **8 项必测黄金单测矩阵（示例）**：

| # | 用例名称 | 测试输入 | 断言判据 | 覆盖边界 / 防坑点 |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `test_so3_near_zero` | $\|\xi\|_2 \in \{0, 10^{-12}, 10^{-8}\}$ | $\|\log(\exp([\xi])) - \xi\|_2 < 10^{-15}$ | 泰勒小角分支防 `0/0` |
| 2 | `test_so3_pi_all_axes` | $\theta = \pi$，$\hat\omega \in \{e_x, e_y, e_z, (0, 0.6, 0.8)^T\}$ | $\|\exp([\log(R)]) - R\|_F < 10^{-14}$ | $\theta=\pi$ 对角零元与主元选取 |
| 3 | `test_se3_pi_roundtrip` | 随机螺旋轴 $\mathcal{S}$ 在 $\theta = \pi$ 处 | $\|\exp(\log(T)) - T\|_F < 10^{-13}$ | `log_se3` 半角余切防除零 |
| 4 | `test_quat_double_cover` | 100 组随机 $q, q_d$，对比 $+q_d$ 与 $-q_d$ | $\|\tau_{\text{fix}}(+q_d) - \tau_{\text{fix}}(-q_d)\|_2 < 10^{-15}$ | 四元数双覆盖防 $360^\circ$ 疯甩 |
| 5 | `test_poe_space_vs_body` | 1,000 组 7 维随机 $q \in [-\pi,\pi]^7$ | $\|\log(T_s(q)^{-1} T_b(q))\|_2 < 10^{-13}$ | Space / Body POE 等价性 |
| 6 | `test_jac_fd_consistency` | 100 组随机 $q$，中心步长 $\epsilon = 10^{-7}$ | $\|J_b(q) - J_{b,\text{FD}}(q)\|_\infty < 10^{-7}$ | 独立于外部库的微积分自证 |
| 7 | `test_openarm_fk_pinocchio` | 7 轴 `OpenArm` URDF 1,000 组随机 $q$ | $\|\log(T_{\text{pin}}^{-1} T_{\text{ours}})\|_2 < 10^{-7}$ | 7 轴真实 URDF 位姿黄金对账 |
| 8 | `test_openarm_jac_all_frames` | 1,000 组随机 $q$，三种 `ReferenceFrame` | 与 `LOCAL / WORLD / LWA` 转换式最大差 `< 1e-7` | `[\omega; v]` vs `[v; \omega]` 与杠杆项排雷 |

**评分要点**：URDF 零位提取公式 3 分；欧拉角两大缺陷（万向节锁放大 + 多解/回绕）与李群左不变度量解释 3 分；8 条覆盖完备且判据精确的单测表 4 分。

---

## 附：达标线解读与回炉指南

| 分数段 | 评估结论与下一步行动 |
| :--- | :--- |
| **≥ 85 分** | 恭喜你彻底跨过了从二维玩具臂迈向现代通用三维人形臂最陡峭的一道数学天堑！可直接进入 `MS09` 在 `MuJoCo` 中驱动 7 轴 `OpenArm` 跑通完整 6D 柔顺阻抗与零空间避障。 |
| **75 – 84 分** | 达标通过；请重点复盘失分环节（最常见漏点：Q2 忘记检查 $1+R_{11}=0$、Q6 绕 $+y$ 轴旋转 $-z$ 的右手定则符号、Q7 `WORLD` 与 `LWA` 的 $p\times\omega_s$ 加减号）。 |
| **< 75 分** | **切勿仓促进入 `MS09`！** 6D 阻抗控制若混进了旋量上下块颠倒或 `WORLD/LWA` 错位，机械臂会在仿真里莫名其妙狂扭自爆且极难靠肉眼排查。请回到 [notes.md](notes.md) §2、§3、§6 逐项手推并在 `Python` REPL 里单步打印核对后再重测。 |
