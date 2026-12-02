# Milestone 10：打通具身闭环：LeRobot Episode 数据管线、2R 真机拖动示教、Action Chunking 时序集成与开源 Final Project 启动

> 本文件对应主计划 [`../milestones_plan.md`](../milestones_plan.md) 第三幕收官里程碑 `MS10`（约 6h）及第 5 节开源 Final Project 启动指南。
> 核心公式速查与深度讲义见 [notes.md](notes.md)；配套考题见 [exam.md](exam.md)（100 分制，不含答案），手算验算答案与评分要点见 [sol.md](sol.md)。
> 本地教材：`../books/Modern Robotics.pdf`（Lynch & Park，下称 MR）、`../books/Introduction to Robotics Mechanics and Control.pdf`（Craig）。

---

## 0. 最终达成的效果（Completion Outcome）

这是整套十级小 Milestone（`MS01–MS10`）从**古典刚体力学/力控**跨越到**现代具身智能（Embodied AI）**的毕业交汇点。完成这 6 小时后，你的双机苹果原生工作台将完整跑通真机视觉-动作闭环：

1. **原生 `LeRobotDataset` 多速率因果采集管线**：在 `clarkmac-mini`（Apple M4 · 16GB）上实现对齐 Hugging Face [`LeRobot`](https://github.com/huggingface/lerobot) 规范的 `episode.py`（Apache Parquet 扁平状态动作表 + MP4 视觉视频流 + `meta/stats.json`），通过 `time.perf_counter_ns()` 单调时钟将 `30 Hz` USB 摄像头有效曝光时刻与 `1 kHz` 达妙 CAN-FD 关节环形缓冲区做**严格因果最近过去对齐（零未来数据泄漏）**。
2. **15 分钟极速采集 40 条真机拖动示教（Kinesthetic Teaching）**：将桌面 `24V` 达妙 `DM-J4310-2EC × 2` 真机臂切入 `MS06` 调准的**纯重力+库仑摩擦前馈零刚度模式**，用手指轻捏末端在桌面随机摆放的彩色积木旁自然引导，将积木推进靶心圆环——全程如握羽毛般丝滑，不到 **15 分钟录完 40 条高质量真机 Episode**。
3. **双机协同训练与 `50 Hz → 1 kHz` 具身回灌**：一行 `rsync` 把几十 MB 的 Parquet+MP4 数据集同步至内网算力主机 **`clarkmac-studio`（Apple M5 Ultra · 256GB）**，在 `mps` 后端上用 20–30 分钟收敛一个轻量 **ACT（Action Chunking with Transformers）或 Diffusion Policy**；把权重拉回 `clarkmac-mini`，上层策略以 `50 Hz` 吐出动作块并经指数时序集成（Temporal Ensembling）平滑后喂给底层 `1 kHz` 柔顺阻抗环——**松开双手，亲眼看着你的 `2R` 真机自己看摄像头、顺滑绕开干扰、自主把积木推进靶心（10 次随机摆位成功率 `≥ 80%`）**！
4. **零沉没成本升舱开源 Final Project**：冻结整机运动学构型与 BOM 清单，准备将桌面这两颗已经跑通全链路闭环的 `DM-J4310` 电机无损拆入你的开源低成本零 CNC 真力控臂（`PrintPal` 3D 打印机无人换盘手 或 `OpenScoop` 敞口猫砂盆恒力铲屎称重官）。

---

## 1. 知识依赖图

```mermaid
flowchart LR
    A["MS05-MS06: 真机摩擦与重力辨识 · 1kHz 零刚度拖动底座"] --> D["多速率硬件时钟因果同步 · 30Hz UVC vs 1kHz CAN"]
    B["MS07 & MS09: 1kHz 柔顺阻抗环 · OSC 虚拟弹簧与接触顺应"] --> E["动作空间契约设计 · 关节目标 qd vs 末端位姿 xd 穿透"]
    D --> F["LeRobotDataset 规范落地 · Parquet + MP4 + stats.json"]
    E --> F
    F --> G["clarkmac-studio 策略训练 · ACT / Diffusion / Flow-Matching"]
    G --> H["Action Chunking + 指数时序集成 · wi = exp(-m·i)"]
    H --> I["clarkmac-mini 真机闭环回灌 · 50Hz 策略驱动 1kHz 推块入靶"]
    I --> J["开源 Final Project 启动 · 4-DoF 圆柱臂 vs 球腕真 6-DoF"]
```

核心工程铁律：**离线验证集 Loss 低绝不代表真机能动；时间戳因果对齐正确性、动作归一化/反归一化对称性、以及 `50 Hz` 策略与 `1 kHz` CAN 线程间的无锁平滑插值，这三件事决定了真机部署 90% 的成败**。

---

## 2. 教学大纲与子目标总览（合计 6.0h）

| # | 子目标 | 学时 | 核心产出 | 验收标准 |
| :--- | :--- | --: | :--- | :--- |
| `O1` | 单步 BC 三大死穴与生成式动作块理论 | `1.0h` | [notes.md](notes.md) §1–§2 复核 | 能严格证明 MSE 多模态均值坍缩定理，分清 ACT（CVAE）、Diffusion 与 $\pi_0$ Flow-Matching 破局机制 |
| `O2` | 动作空间契约与力接触「虚拟目标穿透」编码 | `1.0h` | 动作标签转换模块 | 定量掌握 $\Delta z_d = -F_{\text{des}}/k_n$ 接触力学编码，解决零刚度拖动示教无接触力标签问题 |
| `O3` | 多速率单调时钟因果对齐与 `LeRobotDataset` 采集器 | `1.25h` | `dataset/episode.py` | 统一 `perf_counter_ns()` 最近过去查找，`lerobot` 官方加载器可直接读取 Parquet+MP4 无报错 |
| `O4` | 桌面 `2R` 真机 40 条拖动示教与 `Mac Studio` 训练 | `1.25h` | `data/push_block_40ep/` + 策略权重 | `< 15 min` 完成 40 条示教录制，`Rerun` 回放视觉与关节轨迹严丝合缝，训练曲线平稳收敛 |
| `O5` | `Temporal Ensembling` 推理引擎与真机闭环推块 | `1.0h` | `control/policy_runner.py` | `50 Hz` 指数加权集成无分块切换顿挫，`1 kHz` CAN 帧零超时，真机推块入靶成功率 `≥ 80%` |
| `O6` | 开源 Final Project 构型冻结（4-DoF vs 球腕 6-DoF） | `0.5h` | `final_project_spec.md` | 完成球腕腕心解耦验算、QDD 电流残差称重精度核算与零 CNC 3D 打印件/碳管 BOM 定型 |

---

## 3. 各理论模块学习目标与必读材料详解

### `O1`. 从单步 BC 失效到 Action Chunking / Diffusion / Flow-Matching（1.0h）

**学习目标**：你有接近 PhD 水准的 RL 与凸优化背景，阅读具身模仿学习文献时会极其痛快——本质上全部围绕**序列协变量偏移（Covariate Shift）**与**条件概率分布 $p(A_t \mid o_t)$ 的多峰建模**展开：

1. **单步 MSE 行为克隆为什么在真机上寸步难行？**
   - **复合误差爆炸**：单步策略误差 $\epsilon$ 经环境动力学积分产生 $O(\epsilon T^2)$ 轨迹发散（Ross et al. DAgger 经典界），一旦偏离示教流形半厘米便进入未见状态胡乱抽搐；
   - **多模态均值坍缩（Mode Averaging）**：人类 40 条示教中，20 条从障碍物左侧绕过、20 条从右侧绕过，最小化 $\mathbb{E}[\|a - \hat a(o)\|_2^2]$ 的解析最优解是条件期望 $\mathbb{E}[a \mid o]$——恰好不偏不倚撞上正中间的障碍物！
   - **非马尔可夫停顿死锁**：人类拖动机械臂对准积木前常有 `0.3–0.5 s` 微停顿，单步观测 $o_t$ 无法区分“正在准备发力”与“永远停在原地”。
2. **现代具身三大主流策略架构的一脉相承**：
   - **ACT（Zhao et al., 2023）**：一次预测未来 $k$ 步动作块 $a_{t:t+k}$（如 `50 Hz` 下 $k=50 \Rightarrow 1.0\text{ s}$），训练时用条件变分自编码器（CVAE）将人类当前轨迹的“风格/左右分支”压缩进隐变量 $z \sim q_\phi(z \mid a_{t:t+k}, o_t)$，推理时令 $z = 0$（先验均值）实现确定性单支平滑输出，并配以指数 **Temporal Ensembling** 消除分块边界跳变；
   - **Diffusion Policy（Chi et al., 2023）**：放弃显式隐变量，直接在 $k$ 步动作序列空间 $\mathbb{R}^{k \times d_a}$ 上学习条件得分函数 $\nabla_A \log p(A \mid o_t)$，通过 $10\text{–}16$ 步 DDIM 反向去噪迭代采样任意复杂多峰分布，采用滚动时域（Receding Horizon：预测 $T_p=16$ 步、执行 $T_a=8$ 步）闭环重规划——**对拥有深厚 MPC 功底的你而言，Diffusion Policy 就是“由多模态数据隐式定义代价与约束的非线性随机 MPC”！**
   - **VLA Flow-Matching（Physical Intelligence $\pi_0$, Black et al., 2024）**：将预训练视觉语言大模型（VLM）特征作为条件，用条件流匹配（Conditional Flow Matching）学习从高斯噪声 $A^0 \sim \mathcal{N}(0, I)$ 到真实动作块 $A^1$ 的直线常微分方程速度场 $v_\theta(A^\tau, o_t)$，仅需 $5\text{–}10$ 步欧拉积分即可输出 `50 Hz` 高频灵巧动作块。

**必读材料（无虚假链接，按完整标题检索或访问已验证开源仓）**：
- **主读 1**：Tony Z. Zhao, Vikash Kumar, Sergey Levine, Chelsea Finn (2023), *"Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware"*, Robotics: Science and Systems (RSS 2023)。重点精读 Section III-B（Action Chunking 与 Temporal Ensembling 权重设计）及消融实验表（为什么去掉 Action Chunking 成功率从 `80%+` 暴跌至 `< 10%`）。
- **主读 2**：Cheng Chi, Zhenjia Xu, Siyuan Feng, Eric Cousineau, Yilun Du, Benjamin Burchfiel, Russ Tedrake, Shuran Song (2023), *"Diffusion Policy: Visuomotor Policy Learning via Action Diffusion"*, Robotics: Science and Systems (RSS 2023) / IJRR。重点看 Figure 2（多模态推 T 形块决策边界）与 Section 4（Position Control vs Velocity Control 动作空间对比——为什么位置目标动作空间显著优于纯速度指令！）。
- **延伸阅读与源码**：Kevin Black et al. (2024), *"$\pi_0$: A Vision-Language-Action Flow Model for General Robot Control"*，配套官方开源代码仓 [`Physical-Intelligence/openpi`](https://github.com/Physical-Intelligence/openpi)。

---

### `O2`. 动作空间契约与力接触「虚拟目标穿透」编码（1.0h）

**学习目标**：搞懂具身策略输出向量 $a_t$ 与底层 `1 kHz` 阻抗控制器之间的物理语义契约：

- 在自由空间抓取与桌面推块任务中，为什么现代策略（ACT / Diffusion Policy / $\pi_0$）普遍输出**目标位置/位姿（`Joint Position Target` $q_d$ 或 `EE Pose Target` $x_d$）**，而极少直接输出关节速度 $\dot q_d$ 或原始电机力矩 $\tau$？（位置目标下底层 `1 kHz` 弹簧自动修正稳态漂移，而纯速度指令积分漂移不可控）。
- **接触富力任务的灵魂洞见（Virtual Target Penetration）**：当机械臂执行擦桌子、掀磁吸热床钢板（`PrintPal`）或贴猫砂盆底恒力滑铲（`OpenScoop`）时，法向刚度为 $k_n$ 的阻抗控制器若要维持恒定下压力 $F_{\text{des}}$，其虚拟目标高度 $z_d$ 必须位于真实接触表面**下方** $\Delta z_d = -F_{\text{des}} / k_n$！学会在单臂零刚度拖动示教中利用电机电流外力估计 $\hat F_{\text{ext}}$ 反算虚拟穿透目标 $x_d^* = x_{\text{meas}} + K_x^{-1}\hat F_{\text{ext}}$（详见 [notes.md](notes.md) §3）。

---

### `O3`. 多速率硬件时钟因果同步与 `LeRobotDataset` 数据契约（1.25h）

**学习目标**：亲手写出工业级干净的数据采集器 `episode.py`，避开把无数具身实验室坑哭的时间戳错位陷阱：

- **硬件延迟真相**：普通 USB UVC 摄像头标称 `30 Hz`，但从光子打在 CMOS 上积分曝光，到 MJPEG 编码、USB 批量传输、内核缓冲再到 Python `cap.read()` 返回，存在 **`20–35 ms` 固有滞后**；而你的达妙 `/dev/cu.usbmodem*` CAN-FD 电机反馈滞后仅 `< 1 ms`。
- **因果对齐铁律**：所有线程统一调用 `time.perf_counter_ns()`；每帧图像扣除实测相机延迟得到真实光学曝光中点 $t_{\text{opt}}$，在 `1 kHz` 关节状态环形缓冲中检索 **$\max\{t_j \le t_{\text{opt}}\}$** 作为当前观测状态 $q_{\text{obs}}$，绝不允许拿 `cap.read()` 返回那一刻的最新关节角当当前状态（否则未来动作信息提前泄露进状态，训练出离线神准、上机装死的“作弊模型”！）。
- **`LeRobotDataset` 存储结构**：熟稔 [`huggingface/lerobot`](https://github.com/huggingface/lerobot) 的 `Parquet + MP4 + meta/` 布局，做到本机采集的数据集零转换即可直接喂进 `LeRobot` 与 `openpi` 训练脚本。

---

### `O4` & `O5`. `2R` 真机示教、`Mac Studio` 训练与 `Temporal Ensembling` 真机回灌（2.25h）

**学习目标**：
1. 在桌面固定摄像头视角与照明（避免自动曝光剧烈跳变：手动锁死 UVC 曝光时间与白平衡！），开纯重力+摩擦前馈拖动 `2R` 末端录制 40 条推积木轨迹（覆盖靶心周围不同初始位置与角度），先在 [`Rerun`](https://github.com/rerun-io/rerun) 中逐帧同屏回放图像、关节角与未来动作块箭头校验无误。
2. 同步至 `clarkmac-studio` 训练策略，拉回 `clarkmac-mini` 后通过双线程无锁共享缓冲（`50 Hz` 推理线程写经 `Temporal Ensembling` 滤波的目标序列，`1 kHz` 实时力控线程做一阶线性插值发送 MIT 指令帧），完成真机闭环验收。

---

### `O6`. 从桌面 `2R` 迈向开源 Final Project：构型与硬件冻结（0.5h）

**学习目标**：回看主计划 [`../milestones_plan.md`](../milestones_plan.md) §5，用这十个 Milestone 练就的硬核动力学与机电功底，对开源收官项目做最终工程拍板：
- 定量对比 **极简 4-DoF 圆柱臂**（锁死 `Roll=0` 且偏航绑定径向）与 **球腕解耦真 6-DoF 力控臂**（前 3 轴 QDD 承力 + 后 3 轴交于腕心控制任意三维姿态）在 `PrintPal` 与 `OpenScoop` 场景下的运动学可达性；
- 复核零 CNC（全 3D 打印结构件 + 标准 Ø20mm 碳纤维管）与无六维力传感器（靠达妙 QDD 相电流残差实现三维接触力感知与 `< 5 g` 尿团称重）的完整方案。

---

## 4. Predict-Then-Poke 费曼实验与通关 Checklist

### 物理预测—破坏实验（Predict-Then-Poke）

1. **实验一：多模态「绕障分叉」MSE 撞柱实验**
   - **Predict**：在积木与靶心正中间立一根圆柱销钉。录制 20 条从左边绕过推入靶心、20 条从右边绕过推入靶心的示教。用纯单步 MLP + MSE Loss 训练一个对照组策略，定量预测机械臂走到分叉点前的速度方向。
   - **Poke**：上机（或先在 `2R MuJoCo` 场景中）运行单步 MSE MLP 与 ACT / Diffusion Policy 对比——亲眼目睹 MSE 策略笔直撞向正中间销钉卡死，而生成式动作块策略果断选左或选右一把推入靶心！
2. **实验二：关掉 `Temporal Ensembling` 听电机“咔哒”顿挫声 + 动态抢积木扰动**
   - **Predict**：设策略动作块长度 $k = 20$（`0.4 s`）。对比“每 `0.4 s` 开环执行完整一块再突跳到下一块”与“每 `20 ms` 滚动推理并用 $w_i = e^{-0.2 i}$ 指数集成”两种模式下，分块交界处电机力矩波形的高频跳变；并在机械臂推向积木途中，用手指突然把积木拨偏 `5 cm`！
   - **Poke**：用 `PlotJuggler` 观察开环分块每隔 `0.4 s` 出现的周期性电流尖峰（以及拨偏积木后 `0.4 s` 内的盲推迟钝），再打开 `Temporal Ensembling` 体验丝滑无接缝的实时视觉追击！
3. **实验三：人为注入 `+80 ms` 未来状态泄漏（复现最隐蔽的“离线满分、真机植物人”Bug）**
   - **Predict**：在离线加载器里故意把当前观测关节角 `q_obs[t]` 错配为未来时刻 `q_can[t + 80ms]`，训练出的模型验证集 Loss 会变大还是变小？部署到静止真机上会发生什么？
   - **Poke**：跑一次对照训练——你会震惊地看到验证集 Loss 暴降一个数量级，但挂上真机后机械臂一动不动（只有当你伸手推它一下给它制造初速度时它才跟着动半秒）！从此彻底免疫异步传感器时间泄漏陷阱。

### 通关验收 Checklist

- [ ] 相机锁参校验：UVC 自动曝光与自动白平衡已手动锁定，实测帧间隔抖动 `< 3 ms`
- [ ] 时钟因果单测：`episode.py` 全链路仅用 `time.perf_counter_ns()`，单测断言对每一帧均有 $t_{\text{can\_obs}} \le t_{\text{opt}} < t_{\text{action},0}$
- [ ] 归一化对称单测：`normalize -> denormalize` 对全部示教动作往返误差 `< 1e-6`，推理端绑定训练同版 `meta/stats.json`
- [ ] 示教质量目检：40 条真机 Episode 在 `Rerun` 中回放无丢帧、无奇异卡死、无急停触发
- [ ] 实时解耦监控：`50 Hz` 策略推理偶发耗时波动时，底层 `1 kHz` 达妙 CAN-FD 环周期抖动 `< 0.2 ms`，电机温升 `≤ 50°C`
- [ ] 真机闭环验收：桌面随机摆放积木 10 次，自主推入靶心圆环成功 **≥ 8 次（≥ 80%）**，中途手拨积木可实时重追
- [ ] 闭卷完成 [exam.md](exam.md)（建议限时 **90 分钟**），对照 [sol.md](sol.md) 批改达到 **≥ 75 分**——恭喜完成 `MS01–MS10` 全通关，正式启动开源 Final Project！
