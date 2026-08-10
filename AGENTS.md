# AGENTS.md — robotics_learn

个人机器人学习项目，**不是生产代码库**。第一语言：中文；公式符号、代码标识符、工具名保留英文。

## 学习者画像

- 背景：University of Edinburgh AI 方向 master、EE 本科、8 年行业经验
- 强项：MPC/RL 接近 PhD 水平、PID 专家级、凸优化、本科控制理论——**不要给他讲入门控制和数学**
- 短板：硬件/机电——EE 本科毕业后约十年没碰，**执行器、安全、测试相关内容要讲细**
- 长期目标：具身智能机器人研发（VLA / robot agent 方向）
- 主力机：macOS（ROS 2 需独立 Linux 机器或 Ubuntu 24.04 ARM64 VM）

## 学习目标与路线图

本月定位：**带具身智能接口的机器人系统校准月**——补本体（几何、执行器、安全），同时每个 artifact 对准 learning pipeline（日志是 episode、仿真是 MuJoCo、控制器是 OSC/impedance）。

- Month 1（当前，100h）：M1 几何建模(15h) → M2 静力学(15h) → M3 执行器 sizing(20h) → M4 轨迹/控制仿真(20h) → M5 ROS2/URDF+评审(18h) → M6 MuJoCo+episode 数据管线(12h)
- Month 2：真实单关节测试台 → 2R 实体臂 → 相机标定
- Month 3：teleop 采集 → BC/Diffusion Policy（LeRobot）
- Month 4+：VLA，底层复用 M4 的 OSC/impedance

## 文件索引

```text
robotics_learn/
├── AGENTS.md            本文件
├── month1_plan.md       主计划（单一事实来源）：100h 分配、模块详述、rubric、硬门槛、
│                        周里程碑、降级方案、参考资料 [1]-[19]
├── books/               本地教材 PDF（引用时走相对路径）
│   ├── Modern Robotics.pdf                                主教材（Lynch & Park）
│   └── Introduction to Robotics Mechanics and Control.pdf 辅助（Craig）
└── module1/             Module 1 子目录（后续 module 按此模板复制）
    ├── README.md        学习目标详解 O1-O8：知识依赖图(Mermaid)、材料与理由、验收 checklist
    ├── exam.md          考题 12 题/100 分：题目 + 出题意图（不含答案）
    ├── sol.md           参考答案 + 评分要点 + 达标线解读（自测后才看）
    └── faq.md           概念答疑/深挖（当前：MR Ch.2 自由度与独立约束）
```

## 关键约定（改动时必须保持）

1. **数字一致性**：模块工时合计 = 100；rubric 配分 A/B/C/D = 45/35/15/5；执行时间线 0-15-30-50-70-82-94-100 连续；采购冻结在 45-50h（M3 内）。改任何一个数字，全文（含周里程碑、0.5 节、rubric）同步改。
2. **module 子目录模板**：`README.md`（目标 + 推荐材料 + 推荐理由）、`exam.md`（题目 + 出题意图，**不放答案**）、`sol.md`（答案 + 评分要点）、`faq.md`（可选，概念答疑）。
3. **引用纪律**：外链必须真实可访问，新链接先验证再写入；找不到稳定链接的文献给完整标题让人检索，**不编造 DOI/URL**。已验证链接见 month1_plan.md 尾部 [1]-[19]。
4. **数学约定**：平面臂默认竖直平面工作（重力沿 −y）；已验证的结果（det J = l₁l₂sin q₂、DLS 解、N* = √(A/B)、梯形/三角剖面判据、重力矩推导）如要改动，必须重新验算并同步 exam/sol。
5. **已锁定决策**（不要在文档里重新打开，除非用户明确要求）：ROS 2 Jazzy + Ubuntu 24.04；仿真用 MuJoCo（不用 Isaac/Gazebo）；本月不用 MoveIt；mock 硬件用 `mock_components/GenericSystem`；执行器 sizing 与安全内容不砍。
6. **考题质量**：每题必须有出题意图和评分要点；数值题出题前必须手工验算（现有 Q4/Q8/Q10 均已验算，可作样例）。

## 给 agent 的协作提示

- 回答风格：直接、专业、中文；跳过入门铺垫，硬件部分给细节。
- 改 `month1_plan.md` 后自查：工时合计、rubric 分值、引用编号、周里程碑与累计工时是否对齐。
- 新增 module 目录时复制 module1 模板；推荐材料优先用 `books/` 本地书（MR、Craig），缺口再补公开课链接（Siciliano 非本地，只作选读）。
- 学习环境决策已记录在 `month1_plan.md` §0.5（Linux 方案、采购节点），不要重复提问。
