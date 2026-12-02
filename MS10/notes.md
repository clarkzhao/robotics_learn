# Milestone 10 核心讲义与公式速查：具身模仿学习、Action Chunking 时序集成、多速率因果同步与 Final Project 构型桥梁

> 配套导读见 [README.md](README.md)；闭卷自测题见 [exam.md](exam.md)，手算解答见 [sol.md](sol.md)。

---

## 1. 为什么朴素单步行为克隆（Naive Single-Step BC）在真机上必败？

设机器人在离散步 $t$ 接收多模态观测 $o_t = (I_t, q_t)$（视觉图像 $I_t$ 与本体关节状态 $q_t$），朴素单步行为克隆直接训练确定性映射 $\hat a = \pi_\theta(o_t)$ 最小化均方误差（MSE）：

$$
\mathcal{L}_{\text{MSE}}(\theta) = \mathbb{E}_{(o, a) \sim \mathcal{D}_{\text{demo}}} \Big[\|\pi_\theta(o) - a\|_2^2\Big]
$$

即便网络容量无限大、样本充足，该范式在真实物理操作中仍面临三大结构性死穴：

### 1.1 复合误差与协变量偏移（Compounding Error / Covariate Shift）

单步监督学习假设测试状态分布等于专家轨迹边际分布 $d_{\pi_\theta} = d_{\pi^*}$。然而闭环机器人是状态受自身历史动作驱动的动力系统：若单步策略在专家分布上的平均有界误差为 $\epsilon$，在步长 $T$ 的轨迹上误差沿动力学雅可比不断累积放大，次优界从监督学习的 $O(\epsilon T)$ 恶化为 **$O(\epsilon T^2)$**（在局部不稳定接触边界甚至呈指数发散 $O(e^{LT}\epsilon)$）。机械臂一旦偏离人类示教窄管流形几毫米，输入图像与本体状态进入训练分布外（OOD），策略输出失去物理恢复方向。

### 1.2 多模态人类示教的「条件期望均值坍缩」定理

人类操作天然是多模态（Multimodal）的：面对桌面同一块积木或障碍物，人在不同次示教中可能等概率选择从左侧绕行（模式 $a_L$）或从右侧绕行（模式 $a_R$），即真实条件分布 $p(a \mid o)$ 是非凸双峰分布。

**严格变分证明（MSE 最优解必为条件期望）**：
对任意给定观测 $o$，利用条件期望正交分解（加减 $\mathbb{E}[a \mid o]$）：

$$
\begin{aligned}
\mathbb{E}_{a \sim p(\cdot \mid o)}\big[\|a - \hat a(o)\|_2^2\big]
&= \mathbb{E}\big[\|(a - \mathbb{E}[a \mid o]) + (\mathbb{E}[a \mid o] - \hat a(o))\|_2^2\big] \\
&= \underbrace{\mathbb{E}\big[\|a - \mathbb{E}[a \mid o]\|_2^2\big]}_{\operatorname{Tr}(\operatorname{Cov}(a \mid o))\text{，与 }\hat a\text{ 无关}}
+ 2\underbrace{\mathbb{E}\big[a - \mathbb{E}[a \mid o] \mid o\big]^T}_{=\,0} \big(\mathbb{E}[a \mid o] - \hat a(o)\big)
+ \big\|\mathbb{E}[a \mid o] - \hat a(o)\big\|_2^2
\end{aligned}
$$

因此，当且仅当 **$\hat a^*(o) = \mathbb{E}[a \mid o] = \int a\, p(a \mid o)\, da$** 时目标函数取得全局最小值！
- **物理灾难**：若 $p(a \mid o) = 0.5\,\delta(a - a_L) + 0.5\,\delta(a - a_R)$，安全动作集 $\mathcal{A}_{\text{safe}} = \{a_L, a_R\}$ 非凸，其凸组合中点 $\hat a^*(o) = \frac{1}{2}(a_L + a_R)$ 恰恰落在两支正中间的禁区（直接撞上障碍物，或夹爪停在两个待抓目标半空中挥空）！
- **三大现代生成式策略如何破局**：
  1. **ACT（CVAE 条件变分自编码器）**：训练时引入编码器 $q_\phi(z \mid a_{t:t+k}, o_t)$ 将整段动作所属的模态分支编码进低维高斯隐变量 $z$，解码器 $\pi_\theta(o_t, z)$ 只需针对固定的 $z$ 拟合单峰映射；推理测试时将 $z \equiv 0$（先验最高密度点）锁死，从而一致地挑出主模态分支而绝不对左右分支做盲目算术平均。
  2. **Diffusion Policy（去噪扩散概率模型）**：不直接回归动作值，而是学习加噪动作序列的对数密度梯度（Score Function）$\epsilon_\theta(A^{(s)}, o_t, s) \approx -\sigma_s \nabla_A \log p_s(A^{(s)} \mid o_t)$。在双峰分布正中间对数密度为鞍点/极小值，两侧梯度场把随机初值推向左侧峰值**或**右侧峰值，天然保持任意多峰拓扑。
  3. **$\pi_0$ / Flow-Matching（条件流匹配）**：学习从标准正态噪声 $A^0 \sim \mathcal{N}(0, I)$ 到真实动作块 $A^1 \sim p(A \mid o_t)$ 的条件传输速度场 $v_\theta(A^\tau, o_t, \tau)$，通过常微分方程 $\frac{dA^\tau}{d\tau} = v_\theta(A^\tau, o_t, \tau)$（$\tau \in [0, 1]$）积分采样单个纯净模态，推理步数比传统 DDPM 少一个数量级。

### 1.3 非马尔可夫停顿与空闲死锁（Non-Markovian Pauses）

人类拖动机械臂时经常在瞄准瞬间出现 `0.2–0.5 s` 的静止微停顿。在停顿期间，图像 $I_t$ 与关节角 $q_t$ 几乎完全不变，但前 15 帧标签为 $\Delta q = 0$，第 16 帧标签突然变为 $\Delta q \neq 0$。单步无记忆策略无法知道“已经停了多久”，极易收敛到不动点 $\pi(o_t) \approx q_t$ 导致真机原地卡死。

---

## 2. Action Chunking 与指数时序集成（Temporal Ensembling，Zhao et al. 2023）

### 2.1 动作块（Action Chunking）的有效视界压缩

不再预测单步动作 $a_t \in \mathbb{R}^{d_a}$，而是让策略在时刻 $t$ 一次性输出未来 $k$ 步的完整动作序列（Chunk）：

$$
\hat A_t = \Big[\hat a_t^{(t)},\ \hat a_{t+1}^{(t)},\ \dots,\ \hat a_{t+k-1}^{(t)}\Big] \in \mathbb{R}^{k \times d_a}
$$

其中上标 $(t)$ 表示**该预测是在观测时刻 $t$ 做出的**，下标 $t+j$ 表示**该动作计划在未来时刻 $t+j$ 执行**。
- **双重收益**：① 将长程任务的有效序列决策次数从 $T$ 压缩为 **$T/k$**（例如 `50 Hz` 下 $T=300$ 步即 `6 s` 的任务，取 $k=50$ 时只需串行衔接 6 个动作块，大幅抑制复合误差）；② 只要块长 $k \Delta t$（如 `1.0 s`）大于人类示教停顿时长（`0.3 s`），同一个动作块直接横跨停顿期与发力期，一举根治非马尔可夫死锁！

### 2.2 指数加权时序集成（Exponential Temporal Ensembling）

若每隔 $k$ 步才查询一次网络（纯开环执行整块），在 $t = k, 2k, \dots$ 新旧动作块切换瞬间会出现明显的位置跳变与电机力矩冲击，且在 $k\Delta t$ 窗口内对外部扰动（如积木滑动）完全失明。

**ACT 的闭环平滑方案**：在**每一个控制拍 $t$** 都运行一次策略推理生成长度为 $k$ 的新动作块 $\hat A_t$。此时，针对**当前时刻 $t$** 应该执行的动作，环形历史缓冲中恰好攒有最多 $k$ 个不同时刻做出的候选预测（在起始阶段 $t < k-1$ 时共有 $M_t = \min(t+1, k)$ 个候选）：

- 最新预测（$i = 0$，刚在时刻 $t$ 看到最新图像算出）：$\hat a_t^{(t)}$
- 1 拍前预测（$i = 1$，在时刻 $t-1$ 算出块的第 2 元）：$\hat a_t^{(t-1)}$
- $\dots$
- $i$ 拍前预测（在时刻 $t-i$ 算出块的第 $i+1$ 元）：$\hat a_t^{(t-i)}$（$0 \le i \le M_t - 1$）

对这 $M_t$ 个指向同一物理时刻 $t$ 的预测按年龄 $i$ 施加指数衰减权重融合：

$$
a_t = \frac{\sum_{i=0}^{M_t - 1} w_i \, \hat a_t^{(t-i)}}{\sum_{i=0}^{M_t - 1} w_i}, \qquad w_i = \exp(-m \cdot i)\quad (m \ge 0)
$$

- **温度/衰减率 $m$ 的物理调参直觉**：
  - $m = 0 \implies w_i \equiv 1$：退化为等权滑动平均，输出轨迹极度光滑，但引入约 $\frac{k-1}{2}\Delta t$ 的相位滞后，目标快速移动时响应偏肉；
  - $m \to +\infty \implies w_0 = 1, w_{i\ge 1} \to 0$：退化为每步只取最新预测第 1 元，反应最快但丧失跨帧平滑性；
  - 工程甜点通常取 $m \in [0.01, 0.5]$（随块长 $k$ 缩放，使得最老一帧权重约为最新帧的 $5\%\text{–}20\%$，兼顾丝滑无顿挫与毫秒级视觉闭环纠偏）。

> [!CAUTION]
> **生成式随机采样策略严禁无条件盲开跨步 Temporal Ensembling！**
> ACT 在测试时固定隐变量 $z = 0$，相邻两帧面对同一分叉点做出的预测属于**同一模态分支**，加权平均完全合法；但对于 **Diffusion Policy / Flow-Matching**，若每拍从全新独立高斯噪声随机去噪，在障碍物分叉口第 $t-1$ 拍可能采样出“左绕块”、第 $t$ 拍可能采样出“右绕块”——此时对两者做跨拍加权平均会**重新把机器人拉回正中间撞上障碍物**！因此随机扩散策略标准做法是**滚动时域截断执行（Receding-Horizon Execution：预测 $T_p=16$ 步，连续闭环执行前 $T_a=8$ 步后再重采样）**，或采用固定暖启动噪声潜码。

---

## 3. 动作空间选择与力接触任务的「虚拟目标穿透」编码

### 3.1 关节目标空间 vs 操作空间位姿目标对比

| 动作空间定义 | 底层 `1 kHz` 控制器 | 核心优势 | 局限与适用场景 |
| :--- | :--- | :--- | :--- |
| **绝对关节角目标 $q_d \in \mathbb{R}^n$** | 关节阻抗 `kp(qd - q) - kd·dq + tau_g(q)`（直接利用达妙 MIT 硬件环！） | 零奇异点、零 IK 失败风险、实现最简、与同构双臂/单臂拖动示教 1:1 对应 | 跨构型不可迁移；无法直接在世界笛卡尔方向指定各向异性刚度（如法向软、切向硬） |
| **末端位姿目标 $x_d$ / 增量 $\Delta x_d$** | `MS07/MS09` 的 `1 kHz` 2D/6D `SE(3)` OSC | 视觉像素空间与笛卡尔位移具有强几何等变性（样本效率高，Chi et al. 2023）；支持精确法向接触顺应 | 需处理三维旋转连续表示（如 6D 旋转矩阵前两列 Zhou et al. 2019）与工作空间奇异边界阻尼 |

*(在 `MS10` 桌面 `2R` 推积木实验中，两种动作空间均极易跑通；推荐先用 `Joint Position Target` 10 分钟跑通首版闭环，再切换 `2D OSC Target` 体验笛卡尔空间样本效率与柔顺性优势！)*

### 3.2 富力接触任务（擦拭 / 掀盘 / 铲砂）的「虚拟目标穿透」物理定律

为什么纯位置回放在接触任务（如擦白板、`PrintPal` 贴热床刮件、`OpenScoop` 贴盆底铲团）中必死无疑？
设接触面真实高度为 $z_{\text{surf}}$，底层法向阻抗刚度为 $k_n\ (\text{N/m})$，稳态静平衡时机械臂施加在接触面上的法向正压力 $F_n \ge 0$ 由胡克定律唯一决定：

$$
F_n = \max\!\big(0,\ -k_n (z_d - z_{\text{surf}})\big)
\quad\Longleftrightarrow\quad
\text{要产生期望下压力 } F_{\text{des}} > 0\text{，虚拟目标必须穿透表面：}
\Delta z_d \triangleq z_d - z_{\text{surf}} = -\frac{F_{\text{des}}}{k_n} < 0
$$

- **高刚度灾难**：若设传统刚性位置伺服 $k_n = 25,000\text{ N/m}$，桌面高度仅偏差 $\pm 2\text{ mm}$ 就会导致 $+50\text{ N}$ 过载堵转或悬空擦不到；而设柔顺刚度 $k_n = 250\text{ N/m}$、令策略输出穿透目标 $\Delta z_d = -20\text{ mm}$（对应 $F_{\text{des}} = 5\text{ N}$），即使视觉或台面存在 $\pm 4\text{ mm}$ 高度误差，实际接触力也仅在 $5 \pm 1\text{ N}$ 之间温和浮动！
- **单臂零刚度拖动示教的动作标签重构悖论（极其关键！）**：
  当你在单臂纯重力补偿（零刚度）模式下手握末端用力往下按着擦桌面时，物理桌面挡住了机械臂，编码器读到的真实末端高度始终停在表面 $z_{\text{meas}}(t) \equiv z_{\text{surf}}$！若天真地令训练标签 `action[t] = z_meas[t + Δt] = z_surf`，训练出的策略回放时虚拟目标刚好贴在表面 $\Delta z_d = 0 \implies F_n = 0\text{ N}$，完全使不上劲！
  **两种工业标准解法**：
  1. **主从同构遥操作（ALOHA Master-Puppet）**：人手把主动臂（Master）往下压过对应角度，从动臂（Puppet）被桌面挡住，直接拿主动臂角度 $q_{\text{master}}(t)$ 当动作标签，天然编码了虚拟穿透量；
  2. **单臂拖动 + QDD 电流残差虚拟目标重构（零额外硬件！）**：利用达妙电机实时相电流力矩反馈 $\tau_{\text{meas}}$ 估计人手与环境合力（或贴面滑擦时的接触反力）$\hat F_{\text{ext}}$，直接反算出等效虚拟穿透目标作为训练标签：
     $$
     x_d^*(t) = x_{\text{meas}}(t) + K_x^{-1} \hat F_{\text{contact}}(t)
     $$

---

## 4. 多速率异步时钟因果同步（`30 Hz` UVC 相机 vs `1 kHz` CAN 环缓冲）

在 `clarkmac-mini` 上同时跑 USB 摄像头线程与 `/dev/cu.usbmodem*` `1 kHz` CAN-FD 线程时，必须遵守以下三条时间同步铁律：

1. **单一单调时钟源（Monotonic Clock Only）**：
   全进程统一调用 Python `time.perf_counter_ns()`（底层映射 macOS `mach_absolute_time` 单调硬件计数器），严禁使用可能被系统 NTP 校时回拨或跳变的 `time.time()`。
2. **扣除相机曝光与传输延迟计算真实光学时间戳 $t_{\text{opt}}$**：
   设 `cap.read()` 在用户态收到第 $k$ 帧图像完结的时刻为 $t_{\text{recv},k}$，已知固定手动曝光时间为 $T_{\text{exp}}$，USB 传输与解码延迟为 $\Delta t_{\text{xfer}}$（可用摄像头拍屏幕上高速滚动的 `perf_counter_ns` 数字秒表一次性标定总延迟 $\Delta t_{\text{cam}} = \Delta t_{\text{xfer}} + \frac{1}{2}T_{\text{exp}}$，典型值 `20–35 ms`），则该帧光子成像的有效物理时刻为：
   $$
   t_{\text{opt},k} = t_{\text{recv},k} - \Delta t_{\text{xfer}} - \frac{1}{2}T_{\text{exp}} = t_{\text{recv},k} - \Delta t_{\text{cam}}
   $$
3. **严格因果最近过去状态对齐（Causal Nearest-Past Lookup）**：
   维护一个保存最近 `500 ms`（500 条记录）的 `1 kHz` CAN 状态环形缓冲区 $\{(t_j, q_j, \dot q_j, \tau_j)\}$。为图像帧 $I_k$ 配对本体状态观测 $q_{\text{obs},k}$ 时，必须检索**不晚于 $t_{\text{opt},k}$ 的最近一帧**：
   $$
   j^*(k) = \arg\max_{j} \big\{\, t_j \;\big|\; t_j \le t_{\text{opt},k} \,\big\}
   $$
   而该步对应的未来专家动作块标签 $A_k = [a_{k,0},\ \dots,\ a_{k,H-1}]$ 则在完整录制完该条 Episode 后，按精确等间距未来时间网格 $t_{\text{opt},k} + (m+1)\Delta t_{\text{policy}}$（$m=0,\dots,H-1$）在整条 CAN 轨迹上插值提取。
   - **反面教材（Future Data Leakage）**：若直接拿 $t_{\text{recv},k}$ 时刻的最新 CAN 角度当作 $q_{\text{obs},k}$，相当于把图像曝光后未来 `28 ms` 内人手已经发生的运动提前告诉了网络，导致离线验证 Loss 虚低、真机静止启动时彻底瘫痪！

---

## 5. `LeRobotDataset` 目录契约与双机流转架构

对齐 [`LeRobotDataset`](https://github.com/huggingface/lerobot) 标准格式后，你的数据集目录结构极度清爽且自描述：

```text
push_block_2r/
├── meta/
│   ├── info.json            # fps (如 30 或 50), robot_type ("planar_2r_dm4310"), features 维度与 dtype 契约
│   ├── stats.json           # 全局 observation.state 与 action 的 mean, std, min, max（推理反归一化生命线！）
│   └── episodes.jsonl       # 每条 episode_index 的帧数 length 与自然语言任务描述 task
├── data/
│   └── chunk-000/
│       ├── episode_000000.parquet   # 列：timestamp, frame_index, episode_index, observation.state, action, next.done
│       └── ...
└── videos/
    └── chunk-000/
        └── observation.images.top/
            ├── episode_000000.mp4   # H.264 / AV1 帧精确对齐编码（建议关键帧间隔 g=2 防随机读取卡顿）
            └── ...
```

### `50 Hz` 策略线程 ↔ `1 kHz` 达妙力控线程无锁解耦架构

Python 视觉推理（含图像预处理 + MPS GPU 前向）偶发存在 `5–15 ms` 抖动，**绝不允许把模型前向写在 `1 kHz` CAN 收发循环内部**！标准实时架构采用双线程共享最新目标缓冲（带时间戳线性斜坡插值）：
- **线程 A（`50 Hz` 视觉与策略环）**：取最新帧 $\to$ 按 `stats.json` 标准化输入 $\to$ 模型前向得归一化动作块 $\to$ **严格反归一化** $\to$ 更新 `TemporalEnsembler` 输出当前平滑目标 $q_{\text{target}}$，原子写入共享变量 `(t_cmd, q_prev, q_target)`。
- **线程 B（`1 kHz` 高优 CAN-FD 阻抗守护环，独立 `threading` / C++ 扩展或独立进程）**：每 `1.0 ms` 在 `20 ms` 窗口内对 $q_{\text{cmd}}(\tau)$ 做一阶斜坡插值（并限幅最大步进角速度 $|\Delta q_{\text{step}}| \le \dot q_{\max}\Delta t$ + 超时 `100 ms` 未收到新策略包自动切回纯阻尼安全停机看门狗！），向达妙电机发送 MIT 帧。

---

## 6. 从桌面 `2R` 迈向开源 Final Project 的机构学与传感器桥梁

走完 `MS10`，你手头已经拥有全套可复用的软硬件基建（`dm_can.py`、`spatial.py`、`impedance.py`、`episode.py`、`policy_runner.py`）和 2 颗验证完毕的 `DM-J4310-2EC`。迈向开源收官项目（`PrintPal` 或 `OpenScoop`）只需回答最后一个机械构型选择题：

### 6.1 极简 4-DoF 圆柱臂 vs 球腕解耦真 6-DoF 力控臂

1. **极简 4-DoF 圆柱构型（`J1` 底座水平回转 + `J2` 肩俯仰 + `J3` 肘俯仰 + `J4` 腕俯仰）**：
   - 在任意非中心目标点 $(x, y, z)$，底座回转角被水平方位角唯一锁死为 $q_1 = \operatorname{atan2}(y, x)$（或 $\operatorname{atan2}(y, x) + \pi$），剩余 `J2-J3-J4` 构成竖直径向平面内的 `3R` 臂（控制径向距离 $r = \sqrt{x^2+y^2}$、高度 $z$ 与平面内工具俯仰角 $\phi = q_2 + q_3 + q_4$）。
   - **丢失的 2 个姿态自由度**：① 工具无法绕径向平面做独立横滚（`Roll` 被几何锁死）；② 工具水平偏航指向（`Yaw`）永远只能直指基座中心轴，**无法侧向斜插或左右摆腕抖筛猫砂**！
2. **球腕解耦真 6-DoF 构型（前 3 轴腰肩肘定位 + 后 3 轴 `J4-J5-J6` 正交相交于腕心 $p_w$）**：
   - 设工具末端参考点 $p_{\text{ee}}$ 沿工具自身 $Z_b$ 轴距球腕三轴交点（腕心 $p_w$）距离为 $d_6$，给定任意期望三维位姿 $(p_{\text{ee}}, R_{\text{ee}}) \in SE(3)$，腕心空间坐标直接由纯向量减法精确解耦：
     $$
     p_w = p_{\text{ee}} - d_6 \, R_{\text{ee}} \hat z_b \quad (\text{其中 } R_{\text{ee}}\hat z_b \text{ 即 } R_{\text{ee}}\text{ 的第 3 列})
     $$
     前 3 颗大扭矩 QDD 仅负责将腕心送到 $p_w$ 并通过 $\tau_{1:3} = J_{v,w}^T F$ 承担 90% 重力与三维柔顺接触力；后 3 轴短力臂球腕负责凑齐任意相对姿态 $R_{36} = R_{03}(q_1,q_2,q_3)^T R_{\text{ee}}$（支持 `OpenScoop` 横向 `6 Hz` 高频抖腕筛砂与 `PrintPal` 任意斜角掀起打印钢板！）。

### 6.2 无传感器外力与高精度称重（复用 QDD 相电流残差）

无需购买千元级六维力传感器，直接复用你在 `MS05/MS06` 辨识出的动力学参数，在准静态或匀速抬升段由关节电流力矩残差解算末端外力：

$$
\hat F_{\text{ext}} = \big(J_v(q)^T\big)^\dagger \Big(\tau_{\text{meas}} - \hat g(q) - \hat\tau_{\text{fric}}(\dot q)\Big)
$$

在 `OpenScoop` 猫砂团称重任务中，采用**同位形空铲/满铲匀速正向微抬差分协议**（保证 $\operatorname{sgn}(\dot q) = +1$ 恒定以消去库仑静摩擦正负迟滞死区，并在相同角度区间积分平均消除 $\hat g(q)$ 系统偏差与 `12-bit` 量化白噪声），即可用零额外传感器成本实现 **`< 5 g` 医疗级公猫尿闭早期预警分辨率**！
