# MS04 考题参考答案与评分要点

> 配套试卷见 [exam.md](exam.md)，硬件讲义与协议速查见 [notes.md](notes.md)。**请务必先独立闭卷限时 90 分钟完成手算，再对照本文件逐题核验。**达标线与真机上电放行准则见文末。

---

## Q1. 最优减速比 $N^* = \sqrt{A/B}$ 推导与反射惯量比定量核算（14 分，M4.1）

**参考答案**

1. **电机转子侧力矩函数与 $N^*$ 极值推导**：
   由运动学硬约束 $\theta_m = N q \implies \ddot\theta_m = N \ddot q$。在最坏正向同向加速瞬间，电机电磁力矩 $\tau_m$ 扣除加速自身转子的惯性力矩 $I_m \ddot\theta_m = I_m N |\ddot q_{\max}|$ 后，经减速比 $N$ 与正向效率 $\eta$ 传递至输出轴平衡外部惯性力矩与峰值重力矩：
   $$
   \eta N \big(\tau_m - I_m N |\ddot q_{\max}|\big) = I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|
   $$
   移项解出 $\tau_m(N)$：
   $$
   \tau_m(N) = \frac{I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|}{\eta N} + I_m |\ddot q_{\max}| N = \frac{A}{N} + B N
   $$
   其中常数 $A = \dfrac{I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|}{\eta} > 0$，$B = I_m |\ddot q_{\max}| > 0$。
   对 $N > 0$ 求导：$\tau_m'(N) = -\frac{A}{N^2} + B = 0$，且 $\tau_m''(N) = \frac{2A}{N^3} > 0$（严格凸），故全局唯一极小点与最小电机力矩为：
   $$
   N^* = \sqrt{\frac{A}{B}} = \sqrt{\frac{I_{\text{load}} |\ddot q_{\max}| + |\tau_{g,\max}|}{\eta I_m |\ddot q_{\max}|}}, \qquad
   \tau_{m,\min} = \tau_m(N^*) = 2\sqrt{A B}
   $$
   当 $\tau_{g,\max} = 0,\ \eta = 1$ 时，$N^* = \sqrt{I_{\text{load}} / I_m} \iff (N^*)^2 I_m = I_{\text{load}}$，退化为经典伺服 **1:1 反射惯量匹配准则**。

2. **桌面测试台数值代入核算**：
   - 外部负载总转动惯量：
     $$
     I_{\text{load}} = \frac{1}{3} m_l L^2 + m_p L^2 = \frac{1}{3}(0.15)(0.20)^2 + (0.20)(0.20)^2 = 0.0020 + 0.0080 = \mathbf{0.0100\text{ kg}\cdot\text{m}^2}
     $$
   - 水平位最大静态重力矩：
     $$
     \tau_{g,\max} = \left(m_l \frac{L}{2} + m_p L\right) g = \big(0.15 \times 0.10 + 0.20 \times 0.20\big) \times 9.81 = 0.055 \times 9.81 = \mathbf{0.5396\text{ N}\cdot\text{m}} \quad (\text{精确值 } 0.53955)
     $$
   - 计算 $A, B$ 与理论最优减速比 $N^*$：
     $$
     A = \frac{0.0100 \times 50 + 0.53955}{0.90} = \frac{1.03955}{0.90} \approx 1.1551\text{ N}\cdot\text{m}, \qquad
     B = 6.0 \times 10^{-5} \times 50 = 0.0030\text{ N}\cdot\text{m}
     $$
     $$
     N^* = \sqrt{\frac{1.155056}{0.0030}} = \sqrt{385.0185} \approx \mathbf{19.62} \quad \big(\text{对应 }\tau_m(N^*) = 2\sqrt{AB} \approx 0.1177\text{ N}\cdot\text{m}\big)
     $$

3. **QDD（$N=10$）vs 谐波（$N=100$）反射惯量占比对比**：
   - **达妙 QDD（$N = 10$）**：
     $$
     I_{\text{ref},10} = 10^2 \times 6.0 \times 10^{-5} = \mathbf{0.0060\text{ kg}\cdot\text{m}^2}, \qquad
     \frac{I_{\text{ref},10}}{I_{\text{load}} + I_{\text{ref},10}} = \frac{0.0060}{0.0100 + 0.0060} = \mathbf{37.50\%}
     $$
     （反射惯量仅为外部负载的 $60\%$，真实连杆动力学占据主导，极易背驱！）
   - **传统谐波（$N = 100$）**：
     $$
     I_{\text{ref},100} = 100^2 \times 6.0 \times 10^{-5} = \mathbf{0.6000\text{ kg}\cdot\text{m}^2}, \qquad
     \frac{I_{\text{ref},100}}{I_{\text{load}} + I_{\text{ref},100}} = \frac{0.6000}{0.0100 + 0.6000} \approx \mathbf{98.36\%}
     $$
     （反射惯量高达真实连杆负载的 **$60$ 倍**！输出端 $98.36\%$ 的有效惯量全是转子幻影，对外撞击坚硬如铁砧。）

**评分要点**：第 1 问推导 $A, B, N^*, \tau_{m,\min}$ 及惯量匹配物理意义 5 分；第 2 问 $I_{\text{load}} = 0.0100$（1.5 分）、$\tau_{g,\max} \approx 0.5396$（1.5 分）、$N^* \approx 19.62$（2 分）；第 3 问两组 $I_{\text{ref}}$ 与百分比 `37.50%` vs `98.36%` 各 2 分（共 4 分）。

---

## Q2. 反电动势转矩—转速截断包络与刚性碰撞冲量对比（12 分，M4.1 + M4.2）

**参考答案**

1. **高速反电动势出力截断计算**：
   - 空载极限（$i_q = 0 \implies V_{\lim} = K_e \omega_{m,\text{no-load}} = K_e N \dot q_{\text{no-load}}$）：
     $$
     \dot q_{\text{no-load}} = \frac{V_{\lim}}{N K_e} = \frac{20.0}{10 \times 0.08} = \mathbf{25.0\text{ rad/s}} \quad (\text{转子侧 } 250\text{ rad/s})
     $$
   - 当 $\dot q = 20.0\text{ rad/s}$ 时，转子角速度 $\omega_m = 10 \times 20.0 = 200.0\text{ rad/s}$，反电动势电压为：
     $$
     e_{\text{emf}} = K_e \omega_m = 0.08 \times 200.0 = \mathbf{16.0\text{ V}}
     $$
     剩余可用于推动电流克服绕组电阻的压差仅剩 $V_{\lim} - e_{\text{emf}} = 20.0 - 16.0 = 4.0\text{ V}$，故最大交轴电流与最大关节输出转矩为：
     $$
     i_{q,\max} = \frac{20.0 - 16.0}{0.40} = 10.0\text{ A} \quad \Longrightarrow \quad
     \tau_{\text{out,max}}(20\text{ rad/s}) = \eta N K_t i_{q,\max} = 0.90 \times 10 \times 0.08 \times 10.0 = \mathbf{7.20\text{ N}\cdot\text{m}}
     $$
     **结论**：由于 $7.20\text{ N}\cdot\text{m} < 12.5\text{ N}\cdot\text{m}$，此时受母线电压与反电动势封顶，**绝对无法输出手册标称的 $12.5\text{ N}\cdot\text{m}$ 峰值力矩**（实际出力已被削掉 $42.4\%$！）。

2. **5 ms 刚性碰撞平均冲击力矩对比**：
   由角动量定理 $\bar\tau_{\text{impact}} \Delta t = (I_{\text{load}} + N^2 I_m)\dot q_0$，代入 $\dot q_0 = 3.0\text{ rad/s},\ \Delta t = 0.005\text{ s}$：
   - **QDD 方案（$N = 10$，$I_{\text{tot}} = 0.010 + 0.006 = 0.016\text{ kg}\cdot\text{m}^2$）**：
     $$
     \bar\tau_{\text{impact,QDD}} = \frac{0.016 \times 3.0}{0.005} = \mathbf{9.60\text{ N}\cdot\text{m}} \quad (\text{甚至低于电机峰值额定扭矩 } 12.5\text{ N}\cdot\text{m},\ \text{毫发无伤！})
     $$
   - **谐波方案（$N = 100$，$I_{\text{tot}} = 0.010 + 0.600 = 0.610\text{ kg}\cdot\text{m}^2$）**：
     $$
     \bar\tau_{\text{impact,Harmonic}} = \frac{0.610 \times 3.0}{0.005} = \mathbf{366.0\text{ N}\cdot\text{m}}
     $$
   - **倍数与具身接触意义**：谐波关节碰撞冲击力矩是 QDD 的 $366.0 / 9.60 = \mathbf{38.125\text{ 倍}}$！在毫秒级盲探接触（如强化学习试错、插拔、贴底铲猫砂或掀热床钢板）中，软件电流环根本来不及介入，唯有低减速比 QDD 能从物理本征层面保住环境物体与减速器齿轮不碎。

**评分要点**：第 1 问 $\dot q_{\text{no-load}} = 25.0\text{ rad/s}$（2 分）、$e_{\text{emf}} = 16.0\text{ V}$ 与 $\tau_{\text{out,max}} = 7.20\text{ N}\cdot\text{m}$ 及不可达峰值判断（4 分）；第 2 问两个冲击力矩 `9.60 N·m` vs `366.0 N·m`（4 分）、倍数 `38.1x` 与软件带宽不及高频机械冲击的物理解释（2 分）。

---

## Q3. 梯形周期铜损 $I^2R$ 热校核、RMS 转矩与铜温漂正反馈（12 分，M4.2）

**参考答案**

1. **平均绝对力矩 $\bar\tau$ 与均方根力矩 $\tau_{\text{rms}}$ 计算**（$T_{\text{cyc}} = 0.2 + 0.6 + 0.2 + 1.0 = 2.0\text{ s}$）：
   - 绝对值力矩积分：
     $$
     \int_0^{2.0} |\tau(t)|\,dt = 0.2\times 9.0 + 0.6\times 2.0 + 0.2\times |-7.0| + 1.0\times 1.5 = 1.80 + 1.20 + 1.40 + 1.50 = 5.90\text{ N}\cdot\text{m}\cdot\text{s}
     $$
     $$
     \bar\tau = \frac{5.90}{2.0} = \mathbf{2.9500\text{ N}\cdot\text{m}}
     $$
   - 平方力矩积分：
     $$
     \int_0^{2.0} \tau(t)^2\,dt = 0.2\times 9.0^2 + 0.6\times 2.0^2 + 0.2\times (-7.0)^2 + 1.0\times 1.5^2 = 16.20 + 2.40 + 9.80 + 2.25 = 30.65\text{ N}^2\cdot\text{m}^2\cdot\text{s}
     $$
     $$
     \tau_{\text{rms}} = \sqrt{\frac{30.65}{2.0}} = \sqrt{15.325} \approx \mathbf{3.9147\text{ N}\cdot\text{m}}
     $$

2. **热安全性判定与物理机理**：
   - **判定**：**会严重过热直至烧毁（或触发过温保护停机）**！因为 $\tau_{\text{rms}} \approx 3.915\text{ N}\cdot\text{m} > \tau_{\text{rated}} = 3.5\text{ N}\cdot\text{m}$（等效发热功率超标 $(3.9147/3.5)^2 - 1 \approx \mathbf{25.1\%}$）。
   - **机理解析**：定子绕组焦耳发热瞬时功率正比于电流平方 $P_{\text{Cu}}(t) = I(t)^2 R \propto \tau(t)^2$，而非 $|\tau(t)|$！短时 $9.0\text{ N}\cdot\text{m}$ 与 $-7.0\text{ N}\cdot\text{m}$ 大电流脉冲对平方积分贡献极大（仅 $0.4\text{ s}$ 加减速就贡献了 $26.0 / 30.65 = 84.8\%$ 的热量），使 $\tau_{\text{rms}}$ 远高于具有欺骗性的平均值 $\bar\tau = 2.95\text{ N}\cdot\text{m}$。同时在定子电阻上，负向制动电流 $-i_q$ 的焦耳热 $(-i_q)^2 R = +i_q^2 R > 0$ **同样百分之百转化为线圈发热**（绝不会给线圈制冷！）。

3. **最小冷却停歇时间 $T_{\text{rest,min}}$ 与铜温漂额外增损**：
   - 前三段动作平方积分为 $S_{\text{act}} = 16.20 + 2.40 + 9.80 = 28.40\text{ N}^2\cdot\text{m}^2\cdot\text{s}$（历时 $1.0\text{ s}$）。设第 4 段时长为 $T_{\text{rest}}$，要求：
     $$
     \frac{28.40 + 1.5^2 T_{\text{rest}}}{1.0 + T_{\text{rest}}} \le 3.5^2 = 12.25
     \iff 28.40 + 2.25 T_{\text{rest}} \le 12.25 + 12.25 T_{\text{rest}}
     \iff 10.0 T_{\text{rest}} \ge 16.15
     \implies T_{\text{rest,min}} = \mathbf{1.615\text{ s}}
     $$
     （即单周期总时长至少拉长到 $2.615\text{ s}$。）
   - 绕组温升 $\Delta T = 85^\circ\text{C} - 25^\circ\text{C} = 60\,\text{K}$ 时，相同力矩即相同交轴电流 $i_q$，由于 $R(85^\circ\text{C}) = R(25^\circ\text{C})(1 + 0.00393 \times 60)$，铜损功率额外增加：
     $$
     \frac{\Delta P_{\text{Cu}}}{P_{\text{Cu}}(25^\circ\text{C})} = \alpha_{\text{Cu}} \Delta T = 0.00393 \times 60 = 0.2358 = \mathbf{+23.58\%}
     $$

**评分要点**：第 1 问 $\bar\tau = 2.9500$（2 分）、$\tau_{\text{rms}} \approx 3.9147$（2 分）；第 2 问判定过热（1 分）、指出 $I^2R \propto \tau^2$ 及负力矩同样发热（3 分）；第 3 问 $T_{\text{rest,min}} = 1.615\text{ s}$（2.5 分）、铜损增加 `23.58%`（1.5 分）。

---

## Q4. 达妙 MIT 协议 `16/12-bit` 精确 Hex 编码与零偏力矩死区分析（14 分，M4.3）

**参考答案**

1. **最小量化步长计算**：
   - 位置步长（`16-bit`，$65535$ 阶）：
     $$
     \Delta q = \frac{12.5 - (-12.5)}{65535} = \frac{25}{65535} \approx \mathbf{3.8148 \times 10^{-4}\text{ rad}} \approx \mathbf{78.68''\ (\text{arcsec})}
     $$
   - 前馈力矩步长（`12-bit`，$4095$ 阶）：
     $$
     \Delta \tau_{\text{ff}} = \frac{18.0 - (-18.0)}{4095} = \frac{36}{4095} \approx 0.0087912\text{ N}\cdot\text{m} = \mathbf{8.791\text{ mN}\cdot\text{m}}
     $$

2. **5 个无符号整数编码与 8 字节 Hex 报文拼装**：
   按四舍五入公式 $u = \operatorname{round}\!\left(\frac{x - x_{\min}}{x_{\max} - x_{\min}}(2^b - 1)\right)$ 逐项计算：
   - `p_int`（$q_d = 0.0$）：$\operatorname{round}\!\left(\frac{12.5}{25.0}\times 65535\right) = \operatorname{round}(32767.5) = \mathbf{32768} = \text{0x8000}$；
   - `v_int`（$\dot q_d = 0.0$）：$\operatorname{round}\!\left(\frac{30.0}{60.0}\times 4095\right) = \operatorname{round}(2047.5) = \mathbf{2048} = \text{0x800}$；
   - `kp_int`（$k_p = 25.0$）：$\operatorname{round}\!\left(\frac{25.0}{500.0}\times 4095\right) = \operatorname{round}(204.75) = \mathbf{205} = \text{0x0CD}$；
   - `kd_int`（$k_d = 1.0$）：$\operatorname{round}\!\left(\frac{1.0}{5.0}\times 4095\right) = \operatorname{round}(819.0) = \mathbf{819} = \text{0x333}$；
   - `t_int`（$\tau_{\text{ff}} = -1.80$）：$\operatorname{round}\!\left(\frac{-1.80 - (-18.0)}{36.0}\times 4095\right) = \operatorname{round}(0.45 \times 4095) = \operatorname{round}(1842.75) = \mathbf{1843} = \text{0x733}$。

   按 `16 + 12 + 12 + 12 + 12 = 64 bits` 逐字节移位拼接：
   - `DATA[0] = p_int >> 8 = 0x80`
   - `DATA[1] = p_int & 0xFF = 0x00`
   - `DATA[2] = v_int >> 4 = 0x800 >> 4 = 0x80`
   - `DATA[3] = ((v_int & 0xF) << 4) | (kp_int >> 8) = (0x0 << 4) | 0x0 = 0x00`
   - `DATA[4] = kp_int & 0xFF = 0xCD`
   - `DATA[5] = kd_int >> 4 = 0x333 >> 4 = 0x33`
   - `DATA[6] = ((kd_int & 0xF) << 4) | (t_int >> 8) = (0x3 << 4) | 0x7 = 0x37`
   - `DATA[7] = t_int & 0xFF = 0x33`
   最终 8 字节十六进制 CAN 数据帧为：**`80 00 80 00 CD 33 37 33`**。
   *(注：若在作答中显式声明采用向零截断 `int` 算出 `(32767, 2047, 204, 819, 1842)` 并正确拼出 `7F FF 7F F0 CC 33 37 32`，扣 0.5 分审题分，位拼装过程给满分。)*

3. **奇数分母零点非对称证明与轻指针重力死区角**：
   - 令 $\hat\tau(u) = -18 + \frac{36}{4095}u = 0 \implies u = \frac{4095}{2} = 2047.5 \notin \mathbb{Z}$！因 $4095$ 为奇数，不存在任何整数 $u$ 能精确解码出 $0.0\text{ N}\cdot\text{m}$：
     - 向零截断取 $u = 2047$：$\hat\tau(2047) = -\frac{18}{4095}\text{ N}\cdot\text{m} \approx \mathbf{-4.3956\text{ mN}\cdot\text{m}}$；
     - 四舍五入取 $u = 2048$：$\hat\tau(2048) = +\frac{18}{4095}\text{ N}\cdot\text{m} \approx \mathbf{+4.3956\text{ mN}\cdot\text{m}}$（恰为 $\pm \frac{1}{2}\Delta\tau_{\text{ff}}$）。
   - 轻质指针峰值重力矩 $m g r = 0.05 \times 9.81 \times 0.08 = 0.03924\text{ N}\cdot\text{m} = 39.24\text{ mN}\cdot\text{m}$。
     令 $q = 90^\circ + \delta\theta$，则 $|m g r \cos q| = m g r |\sin\delta\theta| < \Delta\tau_{\text{ff}}$：
     $$
     |\sin\delta\theta| < \frac{8.7912}{39.24} \approx 0.22404 \quad \Longrightarrow \quad |\delta\theta| < \arcsin(0.22404) \approx \mathbf{12.95^\circ}
     $$
     即在竖直顶点两侧 **$[77.05^\circ,\ 102.95^\circ]$、总宽度达 $25.89^\circ$** 的宽广扇区内，重力矩不足 1 个量化步长！（即使按半 LSB 跳变阈值 $\frac{1}{2}\Delta\tau_{\text{ff}}$ 计，也有 $\pm 6.43^\circ$、总宽 $12.86^\circ$ 的完全无梯度平台区。）

**评分要点**：第 1 问 $\Delta q$（弧度+角秒 2 分）、$\Delta\tau_{\text{ff}}$（1 分）；第 2 问 5 个十进制整数（3 分）、8 字节 Hex `80 00 80 00 CD 33 37 33`（3 分，`DATA[3]` 或 `DATA[6]` 跨字节半位拼错各扣 1 分）；第 3 问证出 $2047.5$ 非整数及 $\pm 4.3956\text{ mN}\cdot\text{m}$（2.5 分）、算出 $\pm 12.95^\circ$（总宽 $25.89^\circ$）重力死区（2.5 分）。

---

## Q5. 再生制动反电动势飙压核算：为什么不加 Brake Chopper 必炸驱动板？（14 分，M4.2）

**参考答案**

1. **旋转机械动能与净回灌电能**：
   $$
   E_{\text{kin}} = \frac{1}{2} J_{\text{tot}} \dot q_0^2 = \frac{1}{2} \times 0.015 \times 12.0^2 = \mathbf{1.08\text{ J}}, \qquad
   E_{\text{regen}} = \eta_{\text{regen}} E_{\text{kin}} = 0.75 \times 1.08 = \mathbf{0.81\text{ J}}
   $$

2. **无泄放模块时母线电容峰值电压与硬件击穿后果**：
   因稳压电源防反灌，全部 $E_{\text{regen}}$ 注入 $C_{\text{bus}} = 470 \times 10^{-6}\text{ F}$：
   $$
   \frac{1}{2} C_{\text{bus}} \left(V_{\max}^2 - V_0^2\right) = E_{\text{regen}}
   \quad \Longrightarrow \quad
   V_{\max} = \sqrt{24.0^2 + \frac{2 \times 0.81}{470 \times 10^{-6}}} = \sqrt{576 + 3446.8085} = \sqrt{4022.8085} \approx \mathbf{63.43\text{ V}}
   $$
   *（若按无损最坏上界 $\eta_{\text{regen}} = 1.0$ 计，$V_{\max} = \sqrt{576 + 2.16 / (470\times 10^{-6})} \approx \mathbf{71.91\text{ V}}$！）*
   **物理后果**：母线电压瞬间突破 `63 V`，远超 `40 V` MOSFET 漏源击穿电压 $V_{\text{DS,max}}$ 及 `45 V` 栅极供电芯片耐压，引发 **MOSFET 雪崩击穿上下桥臂直通短路（Shoot-Through）炸管冒烟**，甚至令耐压 `35 V` 的贴片电解电容鼓包爆裂！（注意：稳压电源的 `OCP` 只限制正向吐出电流，对电机端内部电容升压毫无保护能力！）

3. **制动初瞬间峰值回灌电功率与泄放电阻阻值上限**：
   在 $t_{\text{stop}} = 0.050\text{ s}$ 匀减速下，角减速度 $|\ddot q| = \frac{12.0}{0.050} = 240\text{ rad/s}^2$，恒定制动力矩 $|\tau_{\text{brake}}| = J_{\text{tot}}|\ddot q| = 0.015 \times 240 = 3.60\text{ N}\cdot\text{m}$。
   $t = 0^+$ 初瞬间机械制动峰值功率为 $P_{\text{mech,peak}} = |\tau_{\text{brake}}|\dot q_0 = 3.60 \times 12.0 = 43.20\text{ W}$（等价于 $\frac{2 E_{\text{kin}}}{t_{\text{stop}}}$），故净回灌峰值电功率为：
   $$
   P_{\text{regen,peak}} = \eta_{\text{regen}} P_{\text{mech,peak}} = 0.75 \times 43.20 = \mathbf{32.40\text{ W}}
   $$
   为确保在 $V_{\text{clamp}} = 27.0\text{ V}$ 时泄放电阻消耗功率不小于峰值回灌功率：
   $$
   \frac{V_{\text{clamp}}^2}{R_{\text{dump}}} \ge P_{\text{regen,peak}} \quad \Longrightarrow \quad
   R_{\text{dump}} \le R_{\text{dump,max}} = \frac{27.0^2}{32.40} = \frac{729}{32.40} = \mathbf{22.50\,\Omega}
   $$
   （工程实选如 $10\,\Omega$ 或 $15\,\Omega$ 水泥电阻，留足裕量且导通峰值电流仅 $1.8\text{–}2.7\text{ A}$。）

**评分要点**：第 1 问 $E_{\text{kin}} = 1.08\text{ J}$、$E_{\text{regen}} = 0.81\text{ J}$（3 分）；第 2 问 $V_{\max} \approx 63.43\text{ V}$（4 分，顺带算出无损 $71.91\text{ V}$ 更好）及雪崩击穿/电源 OCP 管不到倒灌的物理说明（2 分）；第 3 问 $P_{\text{regen,peak}} = 32.40\text{ W}$（2.5 分）、$R_{\text{dump,max}} = 22.50\,\Omega$（2.5 分）。

---

## Q6. 编码器极性反接的正反馈飞车（Runaway）动力学与时间尺度剖析（10 分，M4.4）

**参考答案**

1. **全极性反接特征方程与正实根**：
   代入 $q_{\text{meas}} = -q,\ \dot q_{\text{meas}} = -\dot q$，实际施力 $\tau = +k_p q + k_d \dot q$，动力学方程变为：
   $$
   J\ddot q - k_d \dot q - k_p q = 0 \quad \Longleftrightarrow \quad 0.01\ddot q - 0.40\dot q - 10.0 q = 0 \quad \Longleftrightarrow \quad s^2 - 40 s - 1000 = 0
   $$
   解得两个实特征根：
   $$
   s_{1,2} = \frac{40 \pm \sqrt{40^2 - 4(1)(-1000)}}{2} = 20 \pm \sqrt{1400} \approx 20 \pm 37.4166
   \implies s_1 \approx \mathbf{+57.42\text{ s}^{-1}},\quad s_2 \approx \mathbf{-17.42\text{ s}^{-1}}
   $$
   右半平面强不稳定实极点 $s_1 = +57.42\text{ s}^{-1}$ 对应指数发散时间常数仅 $\tau_{\text{runaway}} = 1/57.42 \approx \mathbf{17.4\text{ ms}}$！

2. **顶爆峰值力矩 $12.5\text{ N}\cdot\text{m}$ 的时间估算与硬件 OCP 救命作用**：
   由初值 $q(0) = q_0 = 0.01\text{ rad},\ \dot q(0) = 0$，精确模态解为 $q(t) = \frac{q_0}{s_1 - s_2}\big(-s_2 e^{s_1 t} + s_1 e^{s_2 t}\big)$。因 $\tau(t) = J\ddot q(t)$ 且 $-s_1 s_2 = k_p / J = 1000$，得：
   $$
   \tau(t) = \frac{k_p q_0}{s_1 - s_2}\big(s_1 e^{s_1 t} - s_2 e^{s_2 t}\big) \approx \frac{10.0 \times 0.01 \times 57.4166}{74.8332} e^{57.4166 t} = 0.07673\,e^{57.4166 t}\text{ N}\cdot\text{m}
   $$
   令 $\tau(t^*) = 12.5\text{ N}\cdot\text{m}$：
   $$
   t^* \approx \frac{1}{57.4166} \ln\!\left(\frac{12.5}{0.07673}\right) = \frac{5.0932}{57.4166}\text{ s} \approx \mathbf{88.7\text{ ms}} \quad (\text{计入衰减模的精确解同样为 } 88.70\text{ ms})
   $$
   **安规结论**：不到 **$89\text{ ms}$** 电机就已轰出满额 `12.5 N·m` 暴力甩杆，比人类视觉反应（`~250 ms`）快近 3 倍，人手根本来不及拍急停！此时唯有第 1 步预设在稳压电源上的 **`OCP = 0.50 A` 硬件过流切断**能在母线电流刚越过 `0.5 A` 的几个毫秒内瞬时跳闸断电，将飞车扼杀在萌芽中。

3. **半极性反接（$q_{\text{meas}} = +q,\ \dot q_{\text{meas}} = -\dot q$）极点与物理现象**：
   此时 $\tau = -k_p q + k_d \dot q$，闭环方程为负阻尼弹簧系统 $0.01\ddot q - 0.40\dot q + 10.0 q = 0 \iff s^2 - 40 s + 1000 = 0$：
   $$
   s_{1,2} = \frac{40 \pm \sqrt{1600 - 4000}}{2} = 20 \pm j\sqrt{600} \approx \mathbf{+20.00 \pm j\,24.49\text{ rad/s}}
   $$
   共轭复根位于右半平面（振荡频率 $f = \frac{24.49}{2\pi} \approx 3.90\text{ Hz}$，包络按 $e^{+20 t}$ 急剧膨胀）：上电瞬间光轴不会单向转走，而是围绕零点发生**振幅在百毫秒内指数放大的剧烈高频往复抽搐与刺耳打齿啸叫**。

**评分要点**：第 1 问特征方程与两根 `+57.42, -17.42`（3.5 分）；第 2 问算出 $t^* \approx 88.7\text{ ms}$（用粗略单模态近似 $k_p q_0 e^{s_1 t} = 12.5$ 算得 `~84 ms` 同等给分，2.5 分）及对比人类反应论证硬件 OCP 必要性（1.5 分）；第 3 问复根 `+20.00 ± j24.49` 及增幅抽搐现象（2.5 分）。

---

## Q7. 隔离 CAN-FD 总线 `120 Ω` 终端匹配四态诊断与共地烧口机理（12 分，M4.3）

**参考答案**

1. **高频阻抗匹配原理与万用表四态读数**：
   - **物理原因**：CAN 双绞线分布电感与分布电容决定的特征阻抗约为 $Z_0 = 120\,\Omega$。在 `1 Mbps / 5 Mbps`（CAN-FD 数据段边沿仅数纳秒）下，末端开路阻抗突变会产生全反射（$\Gamma = +1$）叠加在差分信号边沿形成剧烈过冲振铃，引发位采样错误与 CRC 校验丢包；此外隐性态需要终端电阻提供快速放电通路将差分电压拉回 `0 V`。
   - **断电万用表 `CAN_H`–`CAN_L` 读数与通信影响**：
     - **状态 A（首末双端 ON）**：$R_{\text{HL}} = 120\,\Omega \parallel 120\,\Omega = \mathbf{60\,\Omega}$ —— **唯一正常状态**，阻抗完美匹配。
     - **状态 B（仅单端 ON）**：$R_{\text{HL}} = \mathbf{120\,\Omega}$ —— **异常**，远端开路反射严重，`1 Mbps / 5 Mbps` 下长线或双电机节点出现间歇性 CRC 错帧。
     - **状态 C（三节点全 ON）**：$R_{\text{HL}} = 120\,\Omega \parallel 120\,\Omega \parallel 120\,\Omega = \mathbf{40\,\Omega}$ —— **异常**，等效负载过重（低于 ISO 11898 规定的最小负载阻值 `45 Ω`），导致 CAN 收发器显性差分电压幅值跌落、芯片发热限流，高速通信大面积丢帧。
     - **状态 D（全部 OFF）**：$R_{\text{HL}} > \mathbf{20\text{ k}\Omega\ (\text{或显示 OL 开路})}$ —— **完全瘫痪**，显性位结束后差分电容电荷无法泄放，总线卡死无法通信。

2. **非隔离共地环路烧毁机理与隔离阻断**：
   - **故障电流路径**：当主电源大电流粗负极线（`PGND`）虚接断开时，电机驱动板处于 $+24\text{ V}$ 高电位而无回流地。此时 $8\text{ A}$ 功率电流会强行灌入驱动板信号地 `CAN_GND` $\longrightarrow$ 顺着细弱的 CAN 伴随地线进入非隔离 USB-CAN 模块 $\longrightarrow$ 直穿铺铜短接的 `USB_GND` 与 Type-C 线缆屏蔽层 $\longrightarrow$ **灌入 `clarkmac-mini` 主板并通过电源 PE/耦合电容回流**！
   - **损毁器件**：细信号线冒烟融化，非隔离 CAN 收发器芯片炸裂，最严重的是直接烧穿 **Mac mini 主板 Type-C 接口保护管与 USB 控制芯片**。
   - **隔离模块阻断原理**：`ISO1042` 内部采用二氧化硅电容隔离栅（耐压 `2500–5000 Vrms`）仅耦合高频差分数字信号，配合隔离型微功率 DC-DC 给总线侧收发器独立供电，使电脑侧 `USB_GND` 与电机侧 `CAN_GND / PGND` 之间直流电阻趋于无穷大（完全浮地），功率侧再怎么掉线或地弹也无法形成跨界直流大电流回路。

**评分要点**：第 1 问传输线消反射与放电说明 2 分，四个状态阻值（`60 Ω`、`120 Ω`、`40 Ω`、`>20 kΩ/OL`）及异常判断共 5 分；第 2 问完整写出负极断线借道 `CAN_GND -> USB_GND -> 主板` 路径与烧毁后果 3 分，`ISO1042` + 隔离 DC-DC 浮地斩断回路说明 2 分。

---

## Q8. `IEC 60204-1` 急停等级（Cat 0 vs Cat 1 vs Cat 2）与垂直臂防砸权衡（12 分，M4.4）

**参考答案**

1. **三类停机等级严格区分与两个基础安规问题**：
   - **Stop Category 0**：通过机电硬触点**立即切断机器执行器的动力供电**，机械运动处于无电磁控制的自由滑行/重力下落停机状态；
   - **Stop Category 1**：触发受控停机，**暂时保留动力供电以使电机执行最大电制动减速**，待运动完全停止（并锁死机械抱闸）后再物理切断动力供电；
   - **Stop Category 2**：受控减速至静止后，**不断开执行器动力供电**（依靠伺服闭环持续通电悬停）。
   - **(a) 为何软件发 `0xFD` 不算急停**：软件进程死锁、USB 串口挂死、CAN 总线受干扰堵塞或 MCU 跑飞时，`0xFD` 帧根本发不出去或不被响应；安全急停必须独立于可编程软件栈。
   - **(b) 为何 Cat 2 不能单独做紧急停止**：Cat 2 停机后动力母线依然带满高压大电流，若编码器漂移或功率管击穿随时会二次暴起伤人，违反急停必须最终建立物理能量隔离态的核心原则。

2. **重载垂直臂自由坠落核算与架构抉择**：
   - 若对无抱闸垂直大臂执行 **Category 0** 硬断电，电磁托举力矩归零，末端 $m_{\text{eff}} = 1.5\text{ kg}$ 从 $h = 0.15\text{ m}$ 自由落体：
     - 下落时间：$t_{\text{drop}} = \sqrt{\dfrac{2 h}{g}} = \sqrt{\dfrac{2 \times 0.15}{9.81}} \approx 0.1749\text{ s} = \mathbf{174.9\text{ ms}}$；
     - 撞击速度：$v_{\text{impact}} = \sqrt{2 g h} = \sqrt{2 \times 9.81 \times 0.15} \approx \mathbf{1.72\text{ m/s}}$（精确值 $1.7155\text{ m/s}$）；
     - 砸台冲击动能：$E_{\text{drop}} = m_{\text{eff}} g h = 1.5 \times 9.81 \times 0.15 \approx \mathbf{2.21\text{ J}}$（精确值 $2.207\text{ J}$，若计入连杆自身重力势能则更大，集中砸在金属夹爪尖端足以敲碎光学玻璃或压伤人手！）。
   - **系统架构总结**：
     - `MS04` 桌面单摆杆极轻（`150 g`）、力臂短且下方配有高弹性橡胶机械限位柱，最大势能不到 `0.3 J`，采用 **Cat 0 硬切正极** 电路最简单、零延迟、100% 免疫任何固件飞车；
     - 重载多自由度垂直臂势能巨大且下方常有精密工装/人机协作区，必须采用 **Stop Category 1（电制动减速耗能至 Brake Chopper + 零速咬合失电常闭摩擦抱闸后再切母线）**；若轻量化 QDD 关节无空间装机械抱闸，则至少必须在急停切断母线的同时用硬件继电器常闭触点将电机三相线通过小阻值功率电阻短接，利用永磁体切割磁感线产生**被动电涡流阻尼（Dynamic Braking）**，使大臂像液压缓降器一样缓慢落底而非自由落体砸落！

**评分要点**：第 1 问 Cat 0/1/2 区分 3 分，(a)(b) 两问各 1.5 分（共 6 分）；第 2 问算出 $t_{\text{drop}} \approx 174.9\text{ ms}$、$v_{\text{impact}} \approx 1.72\text{ m/s}$、$E_{\text{drop}} \approx 2.21\text{ J}$（3 分），总结桌面轻摆 Cat 0 vs 重载垂直臂 Cat 1 + 失电抱闸/三相短接被动阻尼（3 分）。

---

## 附：达标线解读（真机上电放行门槛）

| 分数段 | 诊断结论与真机操作授权 |
| :---: | :--- |
| **≥ 85 分** | **机电与电力电子安全关优秀通过**！你已完全吃透减速比平方惯量律、RMS 热约束、母线防倒灌斩波与 MIT 字节拼装，可立即按 [README.md](README.md) 10 步铁律连接 `24V` 稳压电源开启真机首电。 |
| **75 – 84 分** | **有条件放行**：若失分在 Q1/Q2 选型计算可边做边补；但**若失分在 Q4（MIT 位拼装）、Q5（泄放模块）、Q6（极性检查）或 Q7（CAN `60 Ω` 与隔离）中的任何一题，必须先订正重算并写进代码单元测试全绿后，才允许打开稳压电源输出开关**！ |
| **< 75 分** | **严禁通电连接真机**！请回到 [notes.md](notes.md) §4–§7 逐条重推功率回路与位编码细节，硬件排错成本远高于多花 45 分钟把物理边界彻底算透。 |
