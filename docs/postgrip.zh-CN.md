# 掌心到位后仍失败的 8 项技能

[English](postgrip.md) · [技能指南](skills.zh-CN.md#arrival)

在 `f23ccdc` 上，剩余 8 项技能的 **24** 次运行通过了所有实际触发的掌心检查（**35/35**），完整通过 **0/24** 次。提水壶盖成功 3 次，未计入本报告。到位检查只在闭手前比较参与抓取的手与调整后的目标。

[实验结果](#trials) · [运动规划](#planning) · [接触分析](#contact) · [手指动力学](#dynamics) · [解读范围](#scope)

<a id="trials"></a>
## 实验结果与失败位置

每行按执行顺序列出 3 次默认配置的 TRON2 实验。帧数包含等待和插值。点击任务名可查看上游判据。另用原版 RevoBench 机器人各运行 1 次，8 项均通过。

| 任务 | 帧数 | 原版停止原因 | 三轮回放证据 |
| --- | --- | --- | --- |
| [`cup_hang`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/cup.py#L81-L93) | 1527 / 1527 / 1527 | `Unreachable cup pose` | 杯心最终距工作点 28.50–28.87 mm。 |
| [`lift_pot_lid`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/appliances.py#L88-L94) | 367 / 366 / 370 | `Arm limit` | 锅盖分别升至 51.75 / 51.21 / 52.12 mm，均超过 45 mm 开盖要求。 |
| [`insert_pipette`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/insertion.py#L47-L58) | 322 / 322 / 322 | `Incomplete grasp` | 工具无可测平移。 |
| [`swap_dslr_lens`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/lens_swap.py#L74-L81) | 417 / 417 / 417 | `Lost grip` | 机身水平偏移 1.39–1.84 mm，在 10 mm 限值内。 |
| [`hammer`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/hammer.py#L62-L73) | 851 / 851 / 851 | `Hammer slipped` | 最大抬升 0.91–1.14 mm，要求抬升 45 mm、净空 15 mm。 |
| [`kitchen`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/kitchen.py#L126-L145) | 506 / 506 / 506 | `Ingredient slipped` | 土豆最多升高 0.13 mm，要求超过 100 mm。 |
| [`real2sim_desk_tidy`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/desk_tidy.py#L74-L97) | 903 / 603 / 903 | `Paper slipped` / `Missed bin` / `Paper slipped` | 第 1 / 3 轮第二团纸最高为 863 / 865 mm，低于 963 mm。第 2 轮第一团纸落点距篓心 141 mm，超过 60 mm。 |
| [`solve_burr_puzzle`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/burr.py#L88-L109) | 656 / 656 / 656 | `Frame shifted` / `Lost grip on bar` / `Key still in frame` | 抽条前框架已偏移 11.08 / 11.57 / 10.53 mm，终检限值为 12 mm。 |

克隆仓库后可在浏览器中打开[交互曲线](postgrip.html)。选择任务即可对比附加仿真中的同一动作阶段。横轴为阶段进度，各曲线覆盖各自记录的采样区间。

<a id="planning"></a>
## 两类运动规划失败

### 挂杯翻转

一次诊断中，官方右臂关节目标在第 1324 帧达到 J6 +45°，第 1394 帧达到 J5 +100°。翻转结束时关节目标正解偏离掌心请求 30.00 mm、29.24°，实测掌心与关节目标正解仅差 1.48 mm、0.32°。此时手指仍握着杯子。

下一段对齐轨迹尚未发给 ServoP，原版虚拟臂要求的单步关节变化就达到 0.402 rad，超过 0.25 rad 限值。离线回放仅消除姿态差时最大跳变降至 0.109 rad，仅消除位置差仍有 0.359 rad。应检查整个翻转阶段的腕部行程，包括绕杯轴的滚转分配。

### 锅盖回落

当前配置追加 4 次运行，2 次回落规划失败，1 次提起时滑脱，1 次完整通过。原版[位移规划](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/physics.py#L144-L162)在[求解器](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/motion.py#L29-L46)耗尽 16 次迭代时报告 `Arm limit`。离线重放失败的 51.54 和 51.80 mm 回落请求，仅增加迭代预算就分别在第 20 和 22 次收敛，最近关节仍有 1.31° 和 1.28° 余量。这两例可定位到收敛问题。修改求解器后的完整任务尚未验证。

<a id="contact"></a>
## 失败时的接触状态

以下数据来自额外采集传感器信号的仿真。[避障模块](../revobench_tron2/control/clearance.py)和[抓取修正](../revobench_tron2/control/approach.py)都可能使掌心偏离原策略请求。

| 任务 | 实测证据 | 下一步检查 |
| --- | --- | --- |
| 移液器 | 保持结束时支架避障抬高目标 20.07 mm，左掌实际高出 21.22 mm。拇、食、中指支撑均为 0 N，每指最低要求 0.5 N，原版为 2.66 / 1.05 / 1.04 N。 | 按实际碰撞凸包核对各指通过支架开口的路径。 |
| 换镜头 | 右手对镜头为 43.94 N，超过 0.06 N。左手对机身为 0 N，要求 1 N。左掌偏移约 (−34, −19, +66) mm。仅移除左手抓取修正后又在 `Clamp` 前超时，误差为 35.60 mm、10.89°。 | 解锁前同时检查机身固定和拇指桌面净距。 |
| 锤子 | 闭手末拇指接触力达到 20.36 N。提起时锤柄两侧同时满足 0.15 N 要求的帧数为 98/300，原版为 300/300。 | 检查负载下的接触法向与抓取深度。 |
| 厨房 | 提起时双指同时超过 0.08 N 的帧数为 10/94，原版为 94/94。 | 连续测量提起与搬运时的支撑，包括提起后的 30 次检查。 |
| 整理桌面 | 闭手时第二团纸水平移动约 175 mm。闭手从 34 帧延长到 68 帧，横移降至约 17 mm，但闭手末仍为 0 N。未投中那一轮，第一团纸在释放前仅偏离篓心 4 mm。 | 分开排查闭手挤出与释放后的落点漂移。 |
| 鲁班锁 | 右手闭合时框架漂移从 2.75 增至 11.10 mm，原版从 0.97 增至 1.18 mm。第三轮正式实验抽出 99.71 mm，要求 101 mm。 | 同时检查左手固定和侧向挤压。原版依次检查夹持、抽出量与漂移，遇首个失败即停止。 |

<a id="dynamics"></a>
## 手指驱动与指垫对照

[适配器](../revobench_tron2/assembly.py)使用逐关节 PACE 参数和统一手部材质。例如右手食指 MCP 刚度为 5.444 N·m/rad，阻尼为 0.117 N·m·s/rad，力矩上限为 0.364 N·m。原版全部 42 个手指关节在相同单位下分别为 80、8、5。指垫实验只给 10 个指端橡胶碰撞体增加原版柔性接触刚度 280 和阻尼 20。

下表最大抬升量以提起前一帧为基准，单位为 mm。上方回放表以整轮首帧为基准。厨房列跟踪第一个土豆块。

| 仿真条件 | 锤子 | 厨房 |
| --- | ---: | ---: |
| TRON2 默认配置 | 1.03 | 0.04 |
| 锤子提起时保留抓取修正，或将土豆抓取路径下移 3 mm | 2.87 | 0.18 |
| 仅恢复原版指垫柔性接触 | 0.51 | 110.47 / 130.25 / 152.19 |
| 仅恢复原版刚度和阻尼 | 1.06 | 0.17 |
| 仅恢复原版力矩上限 | 0.82 | 0.09 |
| 同时恢复原版三项驱动参数 | 205.74 | 151.57 |
| 原版机器人 | 245.49 | 152.70 |

柔性指垫实验中土豆两次在提起时滑落，一次在移向碗时滑落。同时替换三项驱动参数后，厨房任务用 3114 帧完整通过一次。锤子到瞄准阶段才报 `Arm limit`。整理桌面清理完两团纸后在手机阶段超时。鲁班锁抽出量降至 37.52 mm。这组驱动参数超出 PACE 配置，仅作实验对照。

<a id="scope"></a>
## 解读范围与验证

1. 使用[固定依赖版本](../README.zh-CN.md)和[实时运行步骤](skills.zh-CN.md#run)，在 Isaac Sim 5.1 中使用官方 ServoP V2.8.7、60 Hz 指令，每次实验使用新的虚拟机。选取首表的任务标识，每次使用不同的输出路径。
2. 在 `SCENE_RESULT` 中对比 `arrivals`、`skill_passed` 与 `reason`。回放可查看物体运动，详细接触力和求解器测量需要额外采集。标准命令行只复现默认配置。

TRON2 实验保留 Revo3 质量和惯量、物理基座高于桌面 0.45 m 的约束、碰撞与原版验收判据。指令采样点的接触力模长不能证明持续的法向夹持力。帧号从 1 开始，框架漂移以回放首帧近似初始位姿。仿真样本量小且受时序影响。本轮未更新全部 32 项的结果，也未验证真机表现。
