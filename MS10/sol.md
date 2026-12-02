# Milestone 10 考题参考答案与评分要点

> 配套试卷：[exam.md](exam.md)（题目与出题意图）；核心讲义：[notes.md](notes.md)。
> **请先限时 90 分钟闭卷自测，再对照本文件逐项批改。**达标线解读在文末。

---

## Q1. 多模态示教下 MSE 行为克隆的「条件期望均值坍缩」证明与撞柱计算（12 分，O1）

**参考答案**

1. **条件期望唯一全局最优性证明**：
   记 $\mu(o) \triangleq \mathbb{E}[a \mid o]$，利用加减 $\mu(o)$ 作正交分解（亦可直接对 $\hat a$ 求梯度 $\nabla_{\hat a} J = -2\mathbb{E}[a - \hat a \mid o] = 0 \implies \hat a^* = \mathbb{E}[a \mid o]$，且海森矩阵 $\nabla^2_{\hat a} J = 2 I_{d_a} \succ 0$ 严格正定）：
   $$
   \begin{aligned}
   J(\hat a) &= \mathbb{E}_{a \sim p(\cdot \mid o)}\Big[\|(a - \mu(o)) + (\mu(o) - \hat a)\|_2^2\Big] \\
   &= \mathbb{E}\big[\|a - \mu(o)\|_2^2 \;\big|\; o\big] + 2\underbrace{\mathbb{E}\big[a - \mu(o) \;\big|\; o\big]^T}_{=\,0}\big(\mu(o) - \hat a\big) + \|\mu(o) - \hat a\|_2^2 \\
   &= \operatorname{Tr}\!\big(\operatorname{Cov}(a \mid o)\big) + \|\mathbb{E}[a \mid o] - \hat a\|_2^2
   \end{aligned}
   $$
   由于第一项与 $\hat a$ 无关，第二项非负且当且仅当 **$\hat a^*(o) = \mathbb{E}[a \mid o]$** 时取零，故 $\hat a^*(o) = \mathbb{E}[a \mid o]$ 是唯一全局最优解。此时的最小残差损失为：
   $$
   J(\hat a^*) = \mathbb{E}\big[\|a - \mathbb{E}[a \mid o]\|_2^2 \;\big|\; o\big] = \operatorname{Tr}\!\big(\operatorname{Cov}(a \mid o)\big)
   $$

2. **绕障撞柱定量计算与现代生成式破局机制**：
   - **真实示教速率**：
     $$
     \|v_L\|_2 = \|v_R\|_2 = \sqrt{0.20^2 + 0.15^2} = \sqrt{0.04 + 0.0225} = \sqrt{0.0625} = 0.25\text{ m/s}
     $$
   - **MSE 预测速度、速率与最小损失**：
     经验条件分布为 $p(v \mid o) = 0.5\,\delta(v - v_L) + 0.5\,\delta(v - v_R)$，故：
     $$
     \hat v^* = 0.5\,v_L + 0.5\,v_R = \begin{bmatrix} 0.20 \\ 0.00 \end{bmatrix}\text{ m/s}, \qquad \|\hat v^*\|_2 = 0.20\text{ m/s} < 0.25\text{ m/s}
     $$
     最小 MSE 损失值为 $J(\hat v^*) = 0.5 \times (0.15)^2 + 0.5 \times (-0.15)^2 = 0.0225\ (\text{m/s})^2$。
     **均值减速效应**：由于正交横向分量 $+0.15$ 与 $-0.15$ 相互抵消（Jensen 不等式 $\|\mathbb{E}[v]\|_2 < \mathbb{E}[\|v\|_2]$），单步 MSE 策略不仅方向笔直指向正前方的障碍物中心，连前进速率也比人类示教缩水了 $20\%$（若左右绕行夹角接近 $180^\circ$，甚至会直接卡死在 $\|\hat v^*\| \approx 0$）。
   - **碰撞时间 $t_{\text{hit}}$**：
     圆柱中心在 $(0.15,\ 0)\text{ m}$、半径 $r_{\text{obs}} = 0.04\text{ m}$，沿 $+X$ 轴距起点的最近外表面坐标为 $x_{\text{edge}} = 0.15 - 0.04 = 0.11\text{ m}$。按 $\hat v^* = (0.20,\ 0)^T\text{ m/s}$ 匀速前进，碰撞时刻为：
     $$
     t_{\text{hit}} = \frac{0.11\text{ m}}{0.20\text{ m/s}} = 0.55\text{ s}
     $$
   - **ACT 与 Diffusion Policy 的破局机制**：
     - **ACT（CVAE）**：训练时通过后验编码器 $q_\phi(z \mid A_t, o_t)$ 将左绕轨迹块映射向隐空间一侧区域、右绕轨迹块映射向另一侧区域，使解码器 $\pi_\theta(o_t, z)$ 在给定 $z$ 下只需拟合单峰确定性映射；测试推理时固定令 $z = 0$（先验主峰），解码器输出单一连贯绕行分支而非左右算术平均。
     - **Diffusion Policy**：学习加噪动作空间的对数概率梯度（Score Field）$\nabla_a \log p_s(a \mid o)$。在双峰中点 $(0.20,\ 0)^T$ 处概率密度为局部极小/鞍点，两侧梯度指向 $v_L$ 或 $v_R$ 吸引盆；从随机高斯噪声迭代去噪会以各 $50\%$ 概率收敛至纯净的 $v_L$ **或** $v_R$。

**评分要点**：第 1 问严格变分/梯度+海森证明 4 分，写出 $\operatorname{Tr}(\operatorname{Cov}(a \mid o))$ 1 分；第 2 问算出 $\|v_L\|=0.25$、$\hat v^*=(0.20, 0)^T$、$J^*=0.0225$ 及均值减速解释 3 分，算出 $t_{\text{hit}} = 0.55\text{ s}$（注意扣除半径 $0.04\text{ m}$，未扣半径得 $0.75\text{ s}$ 扣 1 分）2 分，ACT 与 Diffusion 机理解释 2 分。

---

## Q2. Action Chunking 指数时序集成手算与随机扩散跨拍平均禁忌（14 分，O1+O5）

**参考答案**

1. **指数权重与归一化手算（$k = 4,\ m = 0.5$）**：
   - 未归一化权重 $w_i = e^{-0.5 i}$：
     $$
     w_0 = e^0 = 1.000000, \quad w_1 = e^{-0.5} \approx 0.606531, \quad w_2 = e^{-1.0} \approx 0.367879, \quad w_3 = e^{-1.5} \approx 0.223130
     $$
   - 权重总和：
     $$
     S = \sum_{i=0}^3 w_i = 1.000000 + 0.606531 + 0.367879 + 0.223130 = 2.197540 \approx 2.1975
     $$
   - 归一化权重 $\tilde w_i = w_i / S$：
     $$
     \begin{aligned}
     \tilde w_0 &= \frac{1.000000}{2.197540} \approx 0.4551, \qquad
     \tilde w_1 = \frac{0.606531}{2.197540} \approx 0.2760, \\
     \tilde w_2 &= \frac{0.367879}{2.197540} \approx 0.1674, \qquad
     \tilde w_3 = \frac{0.223130}{2.197540} \approx 0.1015
     \end{aligned}
     $$
     （校验：$0.4551 + 0.2760 + 0.1674 + 0.1015 = 1.0000$。）

2. **指数集成输出 $q_3^{\text{ens}}$ vs 等权滑动平均 $q_3^{\text{unif}}$**：
   注意下标配对：年龄 $i=0$ 对应最新预测 $\hat q_3^{(3)} = 0.500\text{ rad}$，年龄 $i=3$ 对应最老预测 $\hat q_3^{(0)} = 0.320\text{ rad}$：
   $$
   \begin{aligned}
   q_3^{\text{ens}} &= \tilde w_0 \hat q_3^{(3)} + \tilde w_1 \hat q_3^{(2)} + \tilde w_2 \hat q_3^{(1)} + \tilde w_3 \hat q_3^{(0)} \\
   &= 0.455054 \times 0.500 + 0.276004 \times 0.440 + 0.167405 \times 0.400 + 0.101536 \times 0.320 \\
   &= 0.227527 + 0.121442 + 0.066962 + 0.032492 = 0.448423 \approx 0.4484\text{ rad}
   \end{aligned}
   $$
   而等权滑动平均（$m = 0,\ \tilde w_i = 0.25$）输出为：
   $$
   q_3^{\text{unif}} = \frac{0.500 + 0.440 + 0.400 + 0.320}{4} = \frac{1.660}{4} = 0.4150\text{ rad}
   $$
   **控制物理对比**：由于机械臂正在正向加速/推进（新预测随最新视觉反馈上调至 $0.500\text{ rad}$），等权平均给 `60 ms` 前的老旧预测赋予同等 $25\%$ 权重，导致输出落后最新决策达 $0.085\text{ rad}$（严重相位滞后）；而 $m=0.5$ 的指数集成赋予近两拍（$i=0, 1$）合计 **$73.1\%$** 的主导权重，在滤除单帧高频抖动的同时比等权平均超前 $+0.0334\text{ rad}$，显著提升动态追击响应。

3. **Diffusion Policy 盲开跨拍 Temporal Ensembling 撞柱根因与标准解法**：
   - **灾难根因**：跨拍线性加权平均隐含假设相邻控制拍输出的动作块位于**同一个凸模态分支内**。ACT 在推理时锁死 $z=0$ 是确定性单支映射，满足该假设；但随机采样的 Diffusion Policy 在分叉口每拍重抽独立高斯噪声 $A^{(K)} \sim \mathcal{N}(0, I)$，极易在第 $t-1$ 拍采样出“左绕轨迹块 $A_L$”、第 $t$ 拍采样出“右绕轨迹块 $A_R$”。此时 `TemporalEnsembler` 对两者求加权凸组合 $\sum \tilde w_i \hat A^{(t-i)}$，人为在推理端复现了 **多模态均值坍缩**，把动作重新拉回左右正中间撞上销钉！
   - **标准滚动时域方案（Receding-Horizon Control）**：预测步长 $T_p$（如 $T_p = 16$ 步），不跨次采样做加权平均，而是直接**连续闭环执行同一条采样块中的前 $T_a$ 步**（如 $T_a = 8$ 步，期间不重采样从而保持单一模态承诺，同时每隔 $T_a \Delta t$ 重新观测纠偏）。

**评分要点**：第 1 问 $w_i, S, \tilde w_i$ 计算正确 4 分；第 2 问年龄索引配对无颠倒、算出 $q_3^{\text{ens}} \approx 0.4484\text{ rad}$ 与 $q_3^{\text{unif}} = 0.4150\text{ rad}$ 4 分（若把 $w_0$ 乘在最老的 $0.320$ 上扣 2.5 分），相位与响应分析 2 分；第 3 问准确指出跨拍独立采样左/右模态再求凸组合导致重新坍缩 2 分，给出 $(T_p, T_a)$ 滚动时域执行方案 2 分。

---

## Q3. 富力接触任务的「虚拟目标穿透」编码与零刚度示教标签重构（14 分，O2）

**参考答案**

1. **高刚度方案 A vs 柔顺方案 B 穿透深度与力波动计算**：
   由标称接触平衡 $F_{\text{des}} = k_n (z_{\text{surf}} - z_d) = -k_n \Delta z_d$：
   - **方案 A（$k_{n,A} = 12,000\text{ N/m}$）**：
     $$
     \Delta z_{d,A} = -\frac{6.0}{12000} = -0.0005\text{ m} = -0.5\text{ mm}, \qquad z_{d,A} = 0.050 - 0.0005 = 0.0495\text{ m}
     $$
     当真实台面存在 $\pm 2.0\text{ mm}$ 波动（$z_{\text{surf,actual}} \in [0.0480,\ 0.0520]\text{ m}$）时：
     - 在低洼处 $z_{\text{surf,min}} = 0.0480\text{ m} < z_{d,A} = 0.0495\text{ m}$：末端悬空在表面上方 $1.5\text{ mm}$，**完全脱离接触**，$F_{n,A,\min} = 0.0\text{ N}$（漏铲/漏刮）！
     - 在凸起处 $z_{\text{surf,max}} = 0.0520\text{ m}$：实际穿透深度暴增至 $2.5\text{ mm}$，接触力飙升为：
       $$
       F_{n,A,\max} = 12000 \times (0.0520 - 0.0495) = 30.0\text{ N}
       $$
       达到期望力的 **$5$ 倍**，直接引发电机过流堵转、3D 打印铲头折断或掀翻猫砂盆！
     故方案 A 波动区间为 **$[0.0\text{ N},\ 30.0\text{ N}]$**。
   - **方案 B（$k_{n,B} = 300\text{ N/m}$）**：
     $$
     \Delta z_{d,B} = -\frac{6.0}{300} = -0.020\text{ m} = -20.0\text{ mm}, \qquad z_{d,B} = 0.050 - 0.020 = 0.0300\text{ m}
     $$
     当台面在 $[0.0480,\ 0.0520]\text{ m}$ 波动时：
     $$
     F_{n,B,\min} = 300 \times (0.0480 - 0.0300) = 5.4\text{ N}, \qquad
     F_{n,B,\max} = 300 \times (0.0520 - 0.0300) = 6.6\text{ N}
     $$
     波动区间仅为 **$[5.4\text{ N},\ 6.6\text{ N}]$（即 $6.0 \pm 0.6\text{ N}$，误差仅 $\pm 10\%$）**，全程紧密贴合台面且柔顺安全！

2. **零刚度拖动示教的标签失效与虚拟目标重构**：
   - **直接用 $z_{\text{meas}}$ 当标签的后果**：因示教时 $z_{\text{meas}}(t) \equiv 0.050\text{ m}$，网络学到的输出恒为 $z_d = 0.050\text{ m} = z_{\text{surf}}$，虚拟穿透量 $\Delta z_d = 0$，回放时理论下压力为 **$F_n = 300 \times (0.050 - 0.050) = 0.0\text{ N}$**（稍有毫米级视觉误差便彻底浮空滑过，完全铲不起粘底猫砂）。
   - **虚拟穿透目标重构公式与数值**：
     示教中环境对末端的向上支持力为 $\hat F_{\text{env},z}(t) = +6.0\text{ N}$，意味着机械臂对环境需要施加的期望力为 $\hat F_{\text{apply},z}(t) = -\hat F_{\text{env},z}(t) = -6.0\text{ N}$。为使部署时的阻抗弹簧 $F_{\text{cmd},z} = k_{n,B}(z_d^* - z_{\text{meas}})$ 复现该施力，必须令：
     $$
     z_d^*(t) = z_{\text{meas}}(t) + \frac{\hat F_{\text{apply},z}(t)}{k_{n,B}} = z_{\text{meas}}(t) - \frac{\hat F_{\text{env},z}(t)}{k_{n,B}}
     $$
     代入数值：
     $$
     z_d^*(t) = 0.050 - \frac{6.0}{300} = 0.050 - 0.020 = 0.0300\text{ m}
     $$

**评分要点**：第 1 问算出 $\Delta z_{d,A} = -0.5\text{ mm}, z_{d,A} = 0.0495\text{ m}$ 与 $[0.0, 30.0]\text{ N}$（必须处理单边接触截断 $\max(0, \cdot)$，写成 $-18\text{ N}$ 拉力扣 1.5 分）4 分，算出 $\Delta z_{d,B} = -20.0\text{ mm}, z_{d,B} = 0.0300\text{ m}$ 与 $[5.4, 6.6]\text{ N}$ 及物理事故分析 4 分；第 2 问指出直接回放 $F_n = 0\text{ N}$ 2 分，正确注意作用力与支持反力正负号推导出 $z_d^* = z_{\text{meas}} - \hat F_{\text{env},z}/k_{n,B} = 0.0300\text{ m}$ 4 分。

---

## Q4. 多速率单调时钟因果对齐计算与「未来数据泄漏」诊断（14 分，O3）

**参考答案**

1. **严格因果同步与动作块标签精确计算**：
   - **真实光学曝光中点时间戳 $t_{\text{opt},k}$**：
     `cap.read()` 在 $t_{\text{recv},k} = 1050.0\text{ ms}$ 返回，扣除传输解码延迟 $\Delta t_{\text{xfer}} = 22.0\text{ ms}$ 得曝光结束时刻 $1028.0\text{ ms}$，再扣除半曝光积分时间 $\frac{1}{2}T_{\text{exp}} = 5.0\text{ ms}$，得：
     $$
     t_{\text{opt},k} = t_{\text{recv},k} - \Delta t_{\text{xfer}} - \frac{1}{2}T_{\text{exp}} = 1050.0 - 22.0 - 5.0 = 1023.0\text{ ms}
     $$
   - **因果最近过去 CAN 状态帧**：
     CAN 时间戳序列为 $1000.0 + j + 0.3\text{ ms}$，满足 $t_j \le 1023.0\text{ ms}$ 的最大时间戳为：
     $$
     t_{j^*} = 1022.3\text{ ms}
     $$
     由于 $1022.3\text{ ms} > 1020.0\text{ ms}$，已进入匀速运动段 $q(t) = 0.4000 + 2.50 \times \frac{t - 1020.0}{1000}$，故配对的观测关节角为：
     $$
     q_{\text{obs},k} = 0.4000 + 2.50 \times \frac{1022.3 - 1020.0}{1000} = 0.4000 + 2.50 \times 0.0023 = 0.40575\text{ rad}
     $$
   - **未来前两步专家动作标签（$\Delta t_{\text{policy}} = 20.0\text{ ms}$）**：
     - 第 1 步目标时刻 $t_{\text{opt},k} + 20.0\text{ ms} = 1043.0\text{ ms}$：
       $$
       a_{k,0} = q(1043.0\text{ ms}) = 0.4000 + 2.50 \times \frac{1043.0 - 1020.0}{1000} = 0.4000 + 2.50 \times 0.023 = 0.45750\text{ rad}
       $$
     - 第 2 步目标时刻 $t_{\text{opt},k} + 40.0\text{ ms} = 1063.0\text{ ms}$：
       $$
       a_{k,1} = q(1063.0\text{ ms}) = 0.4000 + 2.50 \times \frac{1063.0 - 1020.0}{1000} = 0.4000 + 2.50 \times 0.043 = 0.50750\text{ rad}
       $$

2. **未来状态泄漏计算与“真机植物人”机理解析**：
   - **错位读取的观测状态 $q_{\text{leak},k}$**：
     在 $t_{\text{recv},k} = 1050.0\text{ ms}$ 直接取最新 CAN 帧 $t_{\text{leak}} = 1049.3\text{ ms}$：
     $$
     q_{\text{leak},k} = q(1049.3\text{ ms}) = 0.4000 + 2.50 \times \frac{1049.3 - 1020.0}{1000} = 0.4000 + 2.50 \times 0.0293 = 0.47325\text{ rad}
     $$
   - **惊人对比**：
     错位状态的时间戳 $1049.3\text{ ms}$ 比画面真实曝光时刻 $1023.0\text{ ms}$ **超前泄露了 $+26.3\text{ ms}$**，甚至比该画面本来要预测的**未来第 1 步目标动作 $a_{k,0} = 0.45750\text{ rad}$（对应 $1043.0\text{ ms}$）还要超前 $6.3\text{ ms}$（多走了 $+0.01575\text{ rad}$）**！
   - **为什么离线 Loss 极低但真机瘫痪**：
     在训练集中，当视觉画面还显示机械臂刚开始动（$1023\text{ ms}$）时，输入给网络的本体状态 $q_{\text{leak}}$ 已经包含了人手在未来 $26.3\text{ ms}$ 内的剧烈位移。神经网络走捷径（Shortcut Learning），彻底忽略视觉图像特征，退化为简单利用本体状态的超前变化外推动作（如学成恒等/外推偷懒映射 $\hat a_0 \approx q_{\text{obs}}$），因此离线验证 MSE 极小；然而部署到静止真机上时，初始时刻无人拖动，$q_{\text{now}}$ 恒定不变，偷懒网络看到关节没动便永远输出当前静止角 $\hat a \approx q_{\text{now}}$，导致机械臂呆若木鸡（只有人手推它一把制造出 $\Delta q$，它才短暂顺着动一下）！

**评分要点**：第 1 问算出 $t_{\text{opt},k} = 1023.0\text{ ms}$（漏减半曝光得 $1028.0\text{ ms}$ 扣 1.5 分）2 分，找准 $t_{j^*} = 1022.3\text{ ms}$ 与 $q_{\text{obs},k} = 0.40575\text{ rad}$ 3 分，算出 $a_{k,0} = 0.45750\text{ rad}, a_{k,1} = 0.50750\text{ rad}$ 3 分；第 2 问算出 $q_{\text{leak},k} = 0.47325\text{ rad}$ 并指出 $q_{\text{leak},k} > a_{k,0}$（观测超前于预测目标！）3 分，清晰阐述 Shortcut Learning 忽略视觉导致静止自锁机理 3 分。

---

## Q5. `LeRobotDataset` 归一化契约错配与实时控制线程排错（10 分，O3+O5）

**参考答案**

1. **反归一化错配定量手算**：
   已知 `mean = [0.0, 0.8]`, `std = [0.5, 0.4]`, `min = [-1.0, -0.2]`, `max = [1.4, 1.8]`，模型输出 `act_norm = [0.5, -0.5]`：
   - **正确的 Z-score 反归一化**（`q_target_true = act_norm * std + mean`）：
     - 关节 1：$0.5 \times 0.5 + 0.0 = +0.25\text{ rad}$
     - 关节 2：$(-0.5) \times 0.4 + 0.8 = -0.20 + 0.80 = +0.60\text{ rad}$
     即 `q_target_true = [0.25, 0.60] rad`。
   - **代码误用的 Min-Max 反归一化**（`0.5 * (act_norm + 1) * (max - min) + min`）：
     - 关节 1 跨度 $1.4 - (-1.0) = 2.4$：$0.5 \times (0.5 + 1.0) \times 2.4 + (-1.0) = 1.80 - 1.00 = +0.80\text{ rad}$
     - 关节 2 跨度 $1.8 - (-0.2) = 2.0$：$0.5 \times (-0.5 + 1.0) \times 2.0 + (-0.2) = 0.50 - 0.20 = +0.30\text{ rad}$
     即 `q_target_bug = [0.80, 0.30] rad`。
   - **绝对指令偏差**：
     $$
     \Delta q_{\text{err}} = q_{\text{target,bug}} - q_{\text{target,true}} = \begin{bmatrix} +0.55 \\ -0.30 \end{bmatrix}\text{ rad} \approx \begin{bmatrix} +31.5^\circ \\ -17.2^\circ \end{bmatrix}
     $$
     在 `kp = 40.0 N·m/rad` 下，第一拍瞬间就会凭空砸出 $40 \times 0.55 = 22.0\text{ N}\cdot\text{m}$ 的饱和阶跃冲击力矩（远超 `DM-J4310` 额定力矩）！

2. **另外 3 处致命实时与安全工程缺陷及修复**：
   1. **阻塞相机读取与 GPU 前向耦合进 `1 kHz` 控制环**：`cap.read()` 受限于 `30 Hz`（阻塞约 `33 ms`）且 `infer_mps` 耗时 `8–15 ms`，导致整个循环真实频率从 `1000 Hz` 暴跌至 `20–30 Hz`，电机接收阶梯波产生剧烈机械共振。**修复**：拆分为独立的 `30/50 Hz` 视觉策略推理线程（结合 `TemporalEnsembler` 更新共享目标）与独立的 `1 kHz` 高优 CAN-FD 实时插值控制线程。
   2. **误用非单调系统时钟 `time.time()`**：NTP 时间同步可能导致时钟回跳或突跃。**修复**：统一改用单调硬件计数器 `time.perf_counter_ns()`。
   3. **缺失重力前馈、`1 kHz` 步进角速度限幅与策略超时看门狗（Watchdog）**：`tau_ff=0.0` 未加重力补偿；直接透传未经斜坡限幅的 `q_target` 无防飞车保护；一旦视觉线程卡死或崩溃无自动泄力保护。**修复**：`1 kHz` 环加上单步最大增量钳位 `clip(q_cmd - q_prev, -dq_max*dt, +dq_max*dt)`、叠加 $\hat g(q)$ 前馈，并设置 `> 100 ms` 未收到新策略时间戳自动切回 `kp=0, kd=2.0` 纯阻尼安全抱死模式。

**评分要点**：第 1 问算出 `q_target_true = [0.25, 0.60]`、`q_target_bug = [0.80, 0.30]` 及偏差 `[+0.55, -0.30] rad` 4 分；第 2 问准确指出线程阻塞降频、非单调时钟 `time.time()`、缺少单步限幅/超时看门狗/前馈并给出双线程解耦修复方案，每点 2 分共 6 分。

---

## Q6. 双机协同 `LeRobotDataset` 存储体量与内网同步带宽核算（12 分，O3+O4）

**参考答案**

1. **总帧数与状态-动作 Parquet 表格原始体积**：
   - 单条 Episode 帧数：$30\text{ Hz} \times 6.0\text{ s} = 180\text{ frames}$；
   - 40 条总帧数：$N_{\text{frames}} = 40 \times 180 = 7,200\text{ frames}$（总时长 $T_{\text{total}} = 240.0\text{ s}$）；
   - 单帧表格原始字节数：
     $$
     8 + 8 + 8 + (6 \times 4) + (2 \times 4) + 1 = 24 + 24 + 8 + 1 = 57\text{ Bytes/frame}
     $$
   - 40 条表格原始总体积：
     $$
     7,200 \times 57\text{ Bytes} = 410,400\text{ Bytes} \approx 0.410\text{ MB}
     $$
     （经 Parquet Snappy/Zstd 压缩后仅约 `0.2–0.3 MB`，几乎不占空间。）

2. **双摄视觉体积对比（Raw RGB vs H.264 MP4）**：
   - **方案 I（未压缩 Raw RGB `uint8`）**：
     单路单帧字节数 $= 640 \times 480 \times 3 = 921,600\text{ Bytes}$；2 路单帧 $= 1,843,200\text{ Bytes}$。
     7,200 帧总体积为：
     $$
     7,200 \times 1,843,200 = 13,271,040,000\text{ Bytes} \approx 13.271\text{ GB}
     $$
   - **方案 II（H.264 MP4，`2.5 Mbps`/路）**：
     单路每秒字节数 $= \frac{2.5 \times 10^6\text{ bits/s}}{8} = 312,500\text{ Bytes/s}$；2 路合计 $625,000\text{ Bytes/s} = 0.625\text{ MB/s}$。
     总录制时长 $240.0\text{ s}$ 的双路 MP4 总体积为：
     $$
     240.0\text{ s} \times 0.625\text{ MB/s} = 150.0\text{ MB}
     $$
   - **压缩倍数**：
     $$
     \frac{13,271.04\text{ MB}}{150.0\text{ MB}} \approx 88.47\text{ 倍}
     $$

3. **`100 MB/s` 千兆内网 `rsync` 耗时与短 GOP（`g = 2`）训练解码原理**：
   - **传输耗时对比**：
     - 方案 I：$\frac{13,271.45\text{ MB}}{100\text{ MB/s}} \approx 132.7\text{ s}$（超过 2 分钟，且极易撑爆 `clarkmac-mini` 16GB 内存与磁盘写入带宽）；
     - 方案 II：$\frac{150.0 + 0.41\text{ MB}}{100\text{ MB/s}} \approx 1.50\text{ s}$（一眨眼即同步完毕！）。
   - **为什么必须设短 GOP（如 `g = 2`）**：
     神经网络训练时 `DataLoader` 会在全部 7,200 个样本索引中**完全随机打乱采样（Random Shuffle Seeking）**。视频解码器要还原任意非关键帧（P/B 帧），必须先回退定位到它前面的最近一个独立关键帧（I 帧）并逐帧顺序前向解码。若使用默认长 GOP `g = 250`，随机抽一帧平均需要连解 **125 帧**，CPU/媒体引擎解码吞吐瞬间崩溃，导致 `clarkmac-studio` GPU 利用率跌至个位数；设为 `g = 2` 时最多只需解码 1–2 帧，兼顾数十倍压缩比与微秒级随机读取！

**评分要点**：第 1 问算出 $N_{\text{frames}}=7200$、单行 `57 Bytes` 与总计 `0.410 MB` 3 分；第 2 问算出 Raw RGB `13.271 GB`、MP4 `150.0 MB` 及压缩比 `88.5x` 5 分（若把 `Mbps` 误当 `MB/s` 未除以 8 扣 2 分）；第 3 问算出传输时间 `132.7 s` vs `1.50 s` 2 分，准确解释 Random Shuffle 下 I 帧回溯解码开销 2 分。

---

## Q7. 开源 Final Project 机构学拍板：4-DoF 圆柱臂 vs 球腕解耦真 6-DoF（12 分，O6）

**参考答案**

1. **$SO(3)$ 合法性验证与 6-DoF 球腕腕心坐标解算**：
   - **正交性与行列式检验**：
     三列向量分别为 $c_1 = (0.8, 0, 0.6)^T,\ c_2 = (0, -1, 0)^T,\ c_3 = (0.6, 0, -0.8)^T$。
     模长平方：$\|c_1\|^2 = 0.64 + 0.36 = 1$，$\|c_2\|^2 = 1$，$\|c_3\|^2 = 0.36 + 0.64 = 1$；
     两两内积：$c_1^T c_2 = 0,\ c_2^T c_3 = 0,\ c_1^T c_3 = 0.48 + 0 - 0.48 = 0$，故 $R_{\text{ee}}^T R_{\text{ee}} = I_3$。
     行列式（按第 2 行展开）：
     $$
     \det(R_{\text{ee}}) = (-1) \times (-1)^{2+2} \det\begin{bmatrix} 0.8 & 0.6 \\ 0.6 & -0.8 \end{bmatrix} = (-1)\big(-0.64 - 0.36\big) = +1
     $$
     确认 $R_{\text{ee}} \in SO(3)$。
   - **腕心坐标 $p_w$ 精确计算**：
     因后三轴交于腕心 $p_w$，工具尖端沿 $\hat z_b = R_{\text{ee}} e_3 = (0.6,\ 0,\ -0.8)^T$ 延伸 $d_6 = 0.120\text{ m}$，故：
     $$
     p_w = p_{\text{ee}} - d_6 \hat z_b
     = \begin{bmatrix} 0.350 \\ 0.200 \\ 0.100 \end{bmatrix} - 0.120 \begin{bmatrix} 0.6 \\ 0.0 \\ -0.8 \end{bmatrix}
     = \begin{bmatrix} 0.350 - 0.072 \\ 0.200 - 0.000 \\ 0.100 + 0.096 \end{bmatrix}
     = \begin{bmatrix} 0.278 \\ 0.200 \\ 0.196 \end{bmatrix}\text{ m}
     $$
   - **Pieper 运动学解耦意义**：由于 $p_w$ **完全不依赖后三轴关节角 $(q_4, q_5, q_6)$**，可以先用前三轴 `3R` 位置逆运动学直接解出 $(q_1, q_2, q_3)$ 算出 $R_{03}(q_1, q_2, q_3)$，再由球腕纯姿态方程 $R_{36}(q_4, q_5, q_6) = R_{03}^T R_{\text{ee}}$ 闭式求出后三轴角度，彻底避免 6 维耦合数值迭代发散。

2. **极简 4-DoF 圆柱臂不可达性严格证明**：
   - **底座回转角 $q_1$ 被目标位置唯一锁死**：
     4-DoF 圆柱臂的所有连杆与末端均位于过基座 $Z_s$ 轴、方位角为 $q_1$ 的竖直径向平面 $\Pi(q_1) = \{(x, y, z) \mid x\sin q_1 - y\cos q_1 = 0\}$ 内。由于 $p_{\text{ee}} = (0.350,\ 0.200,\ 0.100)^T\text{ m}$ 距 $Z_s$ 轴水平距离 $r = \sqrt{0.35^2 + 0.20^2} \approx 0.403\text{ m} > 0$，底座回转角必须满足：
     $$
     q_1 = \operatorname{atan2}(0.200,\ 0.350) \approx 29.74^\circ \quad (\text{或反身解 } 29.74^\circ - 180^\circ = -150.26^\circ)
     $$
   - **进给轴方位角几何矛盾证明**：
     在 4-DoF 圆柱构型中，工具进给轴 $\hat z_b^{\text{4dof}}$ 严格受限于同一个径向平面 $\Pi(q_1)$ 内，故其水平分量必满足 $(\hat z_{b,x}, \hat z_{b,y}) = \sin\phi\,(\cos q_1, \sin q_1)$，一旦有非零水平进给分量，其水平投影方位角只能是 **$29.74^\circ$（或 $-150.26^\circ$）**（正对基座圆心连线方向）！
     然而目标姿态 $R_{\text{ee}}$ 要求的工具轴为 $\hat z_b = (0.6,\ 0.0,\ -0.8)^T$，其水平投影沿纯 $+X_s$ 方向，方位角为 **$0.00^\circ \neq 29.74^\circ$**（即要求在偏离中线 $y=0.20\text{ m}$ 的猫砂盆角落**平行于盆壁正向直铲**而非斜刺盆壁）！两者相差 $29.74^\circ$，4-DoF 臂在几何流形上绝对不可达。
   - **缺失的另一个关键自由度**：绕工具自身轴向或径向的**独立腕部横滚角（Wrist Roll）**——在 `OpenScoop` 中无法水平左右摆腕抖落干净猫砂颗粒，在 `PrintPal` 中无法贴合非水平倾角表面。

**评分要点**：第 1 问验证正交与 $\det=+1$ 2 分，精确算出 $p_w = (0.278, 0.200, 0.196)^T\text{ m}$（注意 $-0.12 \times (-0.8) = +0.096$ 符号）3 分，说明位置-姿态解耦原理 1 分；第 2 问算出 $q_1 \approx 29.74^\circ$ 2 分，严格证明径向平面约束方位角 $29.74^\circ$ 与期望方位角 $0^\circ$ 矛盾 3 分，指出缺失独立 Roll/抖砂自由度 1 分。

---

## Q8. `OpenScoop` 无力传感器 QDD 电流残差称重分辨率工程核算（12 分，O6）

**参考答案**

1. **12-bit 量化步长与静态库仑死区瓶颈核算**：
   - **扭矩与质量最小量化步长（LSB）**：
     $$
     \Delta\tau_{\text{LSB}} = \frac{18.0 - (-18.0)}{4095} = \frac{36.0}{4095}\text{ N}\cdot\text{m} \approx 0.008791\text{ N}\cdot\text{m}
     $$
     由力矩平衡 $\Delta\tau = \Delta m \cdot g \cdot l_{\text{eff}}$（其中 $g \cdot l_{\text{eff}} = 9.8 \times 0.35 = 3.43\text{ N}\cdot\text{m/kg}$），单 LSB 对应的铲斗质量步长为：
     $$
     \Delta m_{\text{LSB}} = \frac{\Delta\tau_{\text{LSB}}}{l_{\text{eff}} g} = \frac{0.0087912}{3.43}\text{ kg} \approx 0.002563\text{ kg} = 2.56\text{ g}
     $$
   - **静止悬停库仑摩擦死区误差 $\Delta m_{\text{fric}}$**：
     静止时摩擦扭矩可在 $[-0.060,\ +0.060]\text{ N}\cdot\text{m}$ 死区内任意取值而不触发运动，导致静态称重最大偏差高达：
     $$
     \Delta m_{\text{fric}} = \frac{0.060}{0.35 \times 9.8}\text{ kg} = \frac{0.060}{3.43}\text{ kg} \approx 0.01749\text{ kg} = 17.49\text{ g}
     $$
     **结论**：$17.49\text{ g} \gg 5.0\text{ g}$，静态悬停单次读数完全被库仑静摩擦迟滞淹没，**无法达标**。

2. **同窗口匀速微抬差分协议的共模抑制原理与 `3σ` 误差界**：
   - **系统偏置共模抵消证明**：
     在恒定正角速度 $\dot q(t) \equiv +\dot q_0 > 0$（$\ddot q = 0$，科氏/惯性项恒定或为零，且 $\operatorname{sgn}(\dot q) \equiv +1$ 绝不跨零跳变）扫过同一角度区间 $[q_a, q_b]$ 时，空铲与满铲的关节力矩方程分别为：
     $$
     \begin{aligned}
     \tau_{\text{empty}}(q) &= g_{\text{arm}}(q) + f_c\cdot(+1) + b\dot q_0 + \eta_1(q) \\
     \tau_{\text{full}}(q)  &= g_{\text{arm}}(q) + \Delta m\, g\, l_{\text{eff}}(q) + f_c\cdot(+1) + b\dot q_0 + \eta_2(q)
     \end{aligned}
     $$
     在完全相同的角度轨迹 $[q_a, q_b]$ 上求积分均值后相减：未知的机械臂本体重力建模残差 $g_{\text{arm}}(q)$、单向动库仑摩擦 $+f_c$ 以及粘滞阻尼 $b\dot q_0$ 作为**共模项被精确对消**，净差分均值直接锁定被铲物体的净重力矩 $\Delta\bar\tau = \Delta m\, g\,\bar l_{\text{eff}} + (\bar\eta_2 - \bar\eta_1)$！
   - **随机白噪声抑制与 `3σ` 质量误差上界计算**：
     单次 $N = 200$ 帧独立采样均值的方差为 $\sigma_\tau^2 / N$；两次独立测量（满铲减空铲）均值之差的标准差为：
     $$
     \sigma_{\Delta\bar\tau} = \sqrt{\frac{\sigma_\tau^2}{N} + \frac{\sigma_\tau^2}{N}} = \sqrt{\frac{2}{N}}\,\sigma_\tau = \sqrt{\frac{2}{200}} \times 0.035 = 0.10 \times 0.035 = 0.00350\text{ N}\cdot\text{m}
     $$
     折算为净重估计标准差 $\sigma_{\hat m}$ 与 `3σ`（99.7% 置信区间）误差上界：
     $$
     \sigma_{\hat m} = \frac{0.00350}{3.43}\text{ kg} \approx 1.020\text{ g} \implies 3\sigma_{\hat m} = 3 \times 1.0204\text{ g} \approx 3.06\text{ g} < 5.0\text{ g}
     $$
     **结论**：仅需 `0.20 s` 的匀速微抬差分采样，即可将 `3σ` 称重误差压低至 **`3.06 g`**，零传感器硬件成本完美突破 `< 5.0 g` 兽医临床预警线！

**评分要点**：第 1 问算出 $\Delta\tau_{\text{LSB}} \approx 0.00879\text{ N·m}$、$\Delta m_{\text{LSB}} \approx 2.56\text{ g}$ 3 分，算出 $\Delta m_{\text{fric}} \approx 17.49\text{ g}$ 并判定静态不达标 3 分；第 2 问写出力矩方程说明 $\operatorname{sgn}(\dot q)=+1$ 与同窗口对消 $g_{\text{arm}}(q)+f_c+b\dot q_0$ 3 分，正确乘上差分因子 $\sqrt{2/N}$（漏掉 $\sqrt{2}$ 得 $2.16\text{ g}$ 扣 1 分）算出 $\sigma_{\Delta\bar\tau} = 0.0035\text{ N·m}$ 与 $3\sigma_{\hat m} \approx 3.06\text{ g} < 5.0\text{ g}$ 3 分。

---

## 附：达标线解读

- **≥ 85 分（毕业级贯通）**：你已经把刚体旋量运动学、接触阻抗动力学、多速率实时系统与现代生成式模仿学习彻底融为一炉。不要犹豫，立刻把桌面这两颗 `DM-J4310` 电机装进你的开源 Final Project（`PrintPal` 或 `OpenScoop`），去拍出那期真正能打动全网硬核开发者的开源机器人视频！
- **75 – 84 分（扎实达标）**：核心理论与计算框架均已过关。重点复盘扣分点是否出现在 **Q3 作用力与反作用力穿透符号**、**Q4 相机半曝光延迟回溯** 或 **Q5 反归一化统计量配对**——在真机上电前把这三项写成自动化单元测试，可免除 95% 的现场调试折磨。
- **< 75 分（建议回炉加固）**：若在 Q1/Q2 失分较多，请重读 [notes.md](notes.md) §1–§2 并用 30 行 PyTorch 在二维玩具双峰点云上亲手对比一次 MSE MLP 与 CVAE/Flow-Matching；若在 Q3/Q7/Q8 失分较多，请回看 `MS01/MS07/MS09` 的坐标变换与虚功静力学章节，补齐后再进军 6 轴整机组装。
