# revobench-tron2

[English](README.md) · 这是配备双 Revo3 灵巧手的 TRON2 独立适配器。可在原生 RevoBench GUI 中切换全部 32 个场景、操作双手、查看触觉与三路相机，并通过 TRON2-Mani-Sim V2.8.7 控制器在 Isaac Sim 中执行默认的 `lift_carton` 搬运任务。下文介绍其余 31 项任务的实验性适配。

[环境准备](#setup) · [交互界面](#gui) · [自动操作技能](#skills) · [场景预览](#preview) · [运行仿真](#simulation) · [控制方式](#control) · [验证结果](#validation) · [适用范围](#limits)

<a id="setup"></a>
## 环境准备

预览使用 Ubuntu、Git 和 Python 3.12。动力学仿真使用独立的 Isaac Sim 5.1 Python 3.11 环境。请保留外部仓库原有路径。

| 来源 | 锁定版本 | 输入 |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | 工作台、场景、技能、策略和物理模型 |
| [TRON2-Revo3](https://github.com/ENDLESS0321/tron2_revo3_description/tree/e3b5d03b5b255f5f1011df10fee51afa5fd876d1) | `e3b5d03` | `assets/assembly.urdf`、网格与 PACE 增益 |
| [TRON2-Mani-Sim](https://github.com/zengxiong111/tron2-mani-sim/tree/7edcbe672e906a745eb73eeb1236f63a3d7a579a) | `7edcbe6` | `tron2_sim` 0.2.0、电机模型与虚拟机启动器 |

1. 将仓库克隆到新工作目录。后续命令沿用这个终端。

   ```bash
   mkdir revobench-work && cd revobench-work
   git clone https://github.com/zengxiong111/revobench-tron2.git
   export BENCH="$PWD/RevoBench" TRON="$PWD/tron2_revo3_description" MANI="$PWD/tron2-mani-sim"
   git clone https://github.com/BrainCoTech/RevoBench.git "$BENCH"
   git -C "$BENCH" checkout --detach 2866d9fb8623d44173f120ffb1a9c603d9dd8da5
   git clone https://github.com/ENDLESS0321/tron2_revo3_description.git "$TRON"
   git -C "$TRON" checkout --detach e3b5d03b5b255f5f1011df10fee51afa5fd876d1
   git clone https://github.com/zengxiong111/tron2-mani-sim.git "$MANI"
   git -C "$MANI" checkout --detach 7edcbe672e906a745eb73eeb1236f63a3d7a579a
   cd revobench-tron2
   ```

2. 可选安装独立预览命令并运行离线测试。安装命令需同时指定本地控制器包。

   ```bash
   python3.12 -m venv ../preview
   ../preview/bin/python -m pip install "$MANI" '.[preview]'
   ../preview/bin/python -B -m unittest -v
   ```

<a id="gui"></a>
## 交互界面

1. 在 Ubuntu 桌面使用 NVIDIA RTX 显卡。按[原版环境说明](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/README.zh-CN.md) 准备 Python 3.11、Isaac Sim 5.1、Isaac Lab 2.3.2 和 PyTorch 2.7.0 CUDA 12.8。请勿将独立预览的 `usd-core` 装入此环境。回到适配器目录，将解释器路径替换为实际路径。安装过程会获取锁定的 RevoSim `c862db2`。浏览和手动操作无需控制器固件。

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   "$ISAAC_PYTHON" -m pip install "$MANI" "$BENCH" '.[gui]'
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task lift_carton
   ```

2. 在右侧选择任务。切换任务会复位双手、取消当前动作并重建触觉目标。按下方按键的左半或右半可减小或增大数值，也可以左右拖动。首次打开触觉或执行自碰撞检查时需等待初始化。

| 面板 | 用法 |
| --- | --- |
| Scene / Reset | 切换 32 个场景或恢复初始姿态。复位时同时恢复手动控制的底座位置。 |
| Direct Control | 用 L/R 选择手，默认右手。XYZ 每次 2 mm，Rx/Ry/Rz 每次 1°，五指分别联动 MCP、PIP、DIP，每次 2°。关节限位、不可达目标或新增非相邻连杆自碰撞会限制动作。 |
| Cameras | 头部 640×480，左右腕各 320×320。相机随 URDF 彩色光学坐标系运动。空闲时暂停渲染，移动或切换场景后刷新。 |
| Tactile | 用 Tactile Target 选择物体或配对部件。点击十指标记或深度图查看峰值，点击压阻点或拖动 Sample 查看通道。 |
| Touch carton | 在 `lift_carton` 中直接切换到接触预览姿态，双掌各向内 4 mm。切至 Tactile 观察，按 Reset 比较张手读数。 |
| Auto skill / Run VM | 在其余 31 个场景中生成运动学预览，或独立运行控制器实验。详见[自动操作技能](#skills)。 |

3. 需要实测回放或控制器搬运时，先完成[运行仿真](#simulation)中的对应准备。以下两条命令分别用于打开已有回放和启动带控制器入口的 GUI。选一条执行，也可合用 `--replay` 和 `--xml`。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --replay ../lift_carton.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --xml "$XML"
   ```

   - 点击 Replay 播放或暂停。手动控制可接管当前姿态，Reset 可停止。纸箱回放的基座必须匹配当前安装位置，其他技能回放会恢复其平面安装位姿。
   - 每次点击 Run & play 前均需启动新的控制器虚拟机并等待就绪。后台 PhysX 进程从默认预抓取位执行搬运，完成后自动回放实测结果。运行时 Reset 可取消。临时回放随窗口关闭而清理，持久导出请用 `--mode run`。

### 界面验证

在桌面运行以下命令，程序完成相机取帧、双手 22 项操作、触觉接触与复位、32 个场景的默认目标切换、双骰子自动操作回放与复位后打印 `GUI_CHECK passed` 并退出。可附加 `--replay ../lift_carton.usdc` 检查默认搬运的播放和暂停。

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --check-gui
```

<a id="skills"></a>
## 自动操作技能

**实验功能。** 适配器可运行新增 31 个场景的原版动作序列。使用锁定的资产时，27 项通过手臂轨迹检查，7 项通过 TRON2 控制器检查。这 7 项在新虚拟机中复测也通过了。另有 20 项控制器实验失败，4 项在执行前被轨迹检查拦截。原有的 `lift_carton` 单独运行。

### 运行单个任务

1. 完成[交互界面环境准备](#gui)。在适配器目录启动界面，选择场景后点击 Auto skill。子进程在 PhysX 中运行原版参考流程，再把实测掌位姿和手指角度映射到 TRON2。物体动画来自原版参考流程。轨迹检查失败时停止播放。下面的命令可保存对应的 GUI 片段，或在没有虚拟机时检查全部 31 项轨迹。输出文件请使用新路径。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task double_dice_reorient --faces 2 5 --output ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task double_dice_reorient --replay ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task all
   ```

2. 测试实时动力学时，先完成[运行仿真](#simulation)中的准备，每次实验都启动一台新虚拟机。可在带 `--xml` 的界面中点击 Run VM，也可运行以下命令。命令行运行原版技能同样需要 GUI 依赖。回放时选择匹配的场景。失败的实验也可能输出部分回放。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only --task double_dice_reorient --xml "$XML" --output ../dice-live.usdc
   ```

3. 查看 `SCENE_RESULT`。只有 `skill_passed=true` 表示实时动作序列完成了原版任务检查。`reference_passed` 表示原版机器人结果，`ik_passed` 检查 TRON2 掌位姿误差和手臂速度。批量模式逐项打印 `SKILL_RESULT`，任一轨迹失败时返回非零退出码。控制器实验失败也返回非零退出码。

### 映射与检查

- [参考流程](tron2_skills.py)依次运行全部动作。测试使用 `--text Revo`、`--faces 2 5`、第一个魔方打乱示例，转笔 ONNX 策略使用 240 帧正转与 36 帧制动。更换输入需要重新验证。
- [轨迹逆解](tron2_motion.py)按任务固定底座的 XY 和偏航角，物理基座始终比桌面高 0.45 m。31 个技能的安装参数会替代手动模式的 `--base-y`。双骰子的两组手和骰子分别绕竖直轴反向旋转 30°，避免腕关节跳变。转笔只用右手。60 Hz 规划要求最大掌位姿误差不超过 0.5 mm 和 0.2°，且 14 个手臂关节均满足 URDF 速度上限。手指角度按整机限位裁剪。URDF 中手指速度字段为零，无法据此验证指速。
- [控制器](tron2_live.py)在独立的 TRON2 刚体、物体和接触状态上重新执行任务。手臂通过 ServoJ 接收叠加受限笛卡尔修正的标称指令，42 个 PACE 驱动接收实时指令。仿真以 1 ms 步长测量接触冲量与机器人状态。指令频率为 60 Hz，打字使用 30 Hz 并提前三帧发送手臂指令。仿真直接初始化起始抓握或姿态，转笔观测跟随实测右掌。实时序列超过规划长度时停止。动作长度变化、接触柔顺性和跟踪滞后均可能影响结果。

### 逐项验证

使用独立的 URDF 正向运动学实现复核了 27 条合格轨迹的 35,502 帧，最大规划掌位姿误差向上取整为 0.0915 mm 和 0.0214°。实际动力学跟踪偏差可能更大。转笔检查覆盖 276 帧，判断是否脱手或停转，没有规定最低转数。

表中依次列出参考帧数、规划的最大掌位姿误差、手臂峰值速度与限值之比、预览时手指角度的最大裁剪量、控制器已执行帧数和实测结果。每项列出一次实验。拧螺丝两次分别在 1,639 和 1,632 帧完成。数值保留三位小数。短横线表示已拦截控制器执行。结果来自本地实验，未估计成功率，未验证硬件。

| 任务 | 参考帧 | mm | ° | 速度比 | 裁剪量 (rad) | 虚拟机帧 | 控制器结果 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `carry_dutch_oven` | 1060 | 0.000 | 0.000 | 0.053 | 0.231 | 626 | 抬升失败 |
| `coffee_handle_turn` | 986 | 0.000 | 0.000 | 0.164 | 0.000 | 605 | 手柄滑脱 |
| `cube_reorient` | 768 | 0.000 | 0.000 | 0.143 | 0.583 | 303 | 魔方滑脱 |
| `cup_hang` | 3014 | 275.831 | 68.846 | 10.738 | 0.000 | - | 逆解未通过，未运行 |
| `dj_turntable` | 724 | 0.024 | 0.014 | 0.161 | 0.000 | 724 | 通过 |
| `double_dice_reorient` | 195 | 0.000 | 0.000 | 0.165 | 0.000 | 195 | 通过 |
| `fasten_screw` | 1662 | 0.000 | 0.000 | 0.035 | 0.016 | 1639 | 通过 |
| `fold_glasses` | 1321 | 0.000 | 0.000 | 0.063 | 0.000 | 869 | 抓取未成立 |
| `folder_store_pen` | 2491 | 0.000 | 0.000 | 0.053 | 0.013 | 2491 | 通过 |
| `hammer` | 1406 | 12.759 | 6.742 | 0.314 | 0.065 | - | 逆解未通过，未运行 |
| `insert_peg` | 1105 | 0.001 | 0.000 | 0.118 | 0.000 | 169 | 插入路径受阻 |
| `insert_pen` | 1319 | 0.000 | 0.000 | 0.060 | 0.006 | 488 | 笔滑脱 |
| `insert_pipette` | 1007 | 0.001 | 0.000 | 0.091 | 0.000 | 202 | 插入路径受阻 |
| `install_dimm_power_on` | 1210 | 0.000 | 0.000 | 0.046 | 0.012 | 282 | 抓取未成立 |
| `kitchen` | 2820 | 0.000 | 0.000 | 0.080 | 0.000 | 429 | 食材滑脱 |
| `lift_bucket` | 1374 | 0.000 | 0.000 | 0.060 | 0.007 | 803 | 接触力超限 |
| `lift_kettle_lid` | 697 | 0.001 | 0.000 | 0.053 | 0.000 | 267 | 抓取未成立 |
| `lift_pot_lid` | 708 | 0.000 | 0.000 | 0.054 | 0.000 | 267 | 抓取未成立 |
| `open_stapler` | 713 | 0.001 | 0.000 | 0.132 | 0.000 | 267 | 抓取未成立 |
| `pen_spin` | 276 | 0.000 | 0.000 | 0.000 | 0.004 | 276 | 通过 |
| `plug_charger` | 1358 | 0.000 | 0.000 | 0.077 | 0.015 | 348 | 抓取未成立 |
| `power_drill` | 2607 | 0.001 | 0.001 | 0.035 | 0.012 | 2607 | 通过 |
| `pull_jenga_block` | 1670 | 0.000 | 0.000 | 0.086 | 0.000 | 500 | 原版手臂规划超限 |
| `real2sim_desk_tidy` | 3083 | 21.030 | 1.388 | 1.420 | 1.716 | - | 逆解未通过，未运行 |
| `rotate_knob` | 765 | 0.000 | 0.000 | 0.040 | 0.000 | 465 | 抓取未成立 |
| `solve_burr_puzzle` | 2945 | 0.022 | 0.010 | 0.093 | 0.000 | 323 | 木条滑脱 |
| `sop_lab_pipetting` | 1087 | 0.000 | 0.000 | 0.034 | 0.008 | 459 | 工具未离架 |
| `stack_blocks` | 1712 | 0.000 | 0.000 | 0.050 | 0.011 | 1712 | 通过 |
| `swap_dslr_lens` | 2241 | 124.123 | 27.761 | 1.515 | 0.004 | - | 逆解未通过，未运行 |
| `type_text` | 522 | 0.091 | 0.021 | 0.169 | 0.000 | 205 | 首字符错误 |
| `wooden_labyrinth` | 2400 | 0.002 | 0.001 | 0.099 | 0.006 | 620 | 迷宫板滑脱 |

<a id="preview"></a>
## 场景预览

1. 在适配器目录中运行。任务名取自 `$BENCH/src/revobench/scenes` 下的文件名，省略扩展名。预览无需固件或 Isaac Sim。

   ```bash
   ../preview/bin/revobench-tron2 "$BENCH" "$TRON" --task insert_pen --output ../preview.usdc
   ```

2. 用查看器打开 USD。覆盖层停用 `/World/Robot`，添加 `/TRON2`，并以绝对路径引用原始场景。每次使用新的输出文件名。移动场景仓库后需重新生成。

<a id="simulation"></a>
## 运行仿真

1. 在锁定版本的控制器仓库中，按 [Ubuntu 快速开始](https://github.com/zengxiong111/tron2-mani-sim/tree/7edcbe672e906a745eb73eeb1236f63a3d7a579a#ubuntu-quick-start) 完成至 `runtime/prepare.py` 的步骤。需要 QEMU 和经授权的 V2.8.7 固件归档。将 `ISAAC_PYTHON` 设为 Isaac Sim 解释器的绝对路径。Isaac Sim 自带 USD，安装时请省略预览扩展。冒烟测试无需启动虚拟机，检查十个 1 ms 物理步。

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   export XML="$MANI/runtime/build/model/xml/robot.xml"
   "$ISAAC_PYTHON" -m pip install "$MANI" . scipy==1.15.3 trimesh==4.5.1
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode smoke --xml "$XML"
   ```

2. 在第二个终端进入适配器目录，每次运行都启动新的隔离虚拟机。等待 `Ready. Start the simulation client` 提示。每台虚拟机只能连接一个客户端。默认本机回环端口为 28477 和 28479。

   ```bash
   bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

3. 回到第一个终端执行默认搬运。查看 `SCENE_RESULT`，打开导出的 USD 并播放时间轴。省略 `--output` 可跳过回放生成。若自定义端口，请分别将 `--state-port` 和 `--control-port` 与虚拟机的 `HIL_STATE_PORT` 和 `HIL_CONTROL_PORT` 对齐。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --xml "$XML" --output ../lift_carton.usdc
   ```

<a id="control"></a>
## 控制方式

| 模块 | 行为 |
| --- | --- |
| [逆运动学](check_carton_ik.py) | 读取原始手掌目标，重新求解 TRON2 双臂。物理基座 `base_Link` 固定高于桌面 0.45 m。依据 `world_to_base`，默认桌面、基座与 URDF 根节点的 Z 分别为 0.8225、1.2725 和 0.07215 m。X 为 0 m，`--base-y` 默认为 −0.08 m，偏航角为 +90°。 |
| [整机装配](tron2_usd.py) | 合并固定连杆后得到 59 个刚体。使用凸包碰撞体、RevoBench 桌面和自由运动的纸箱。42 个手指驱动保持任务的 TOUCH 角度，左手沿用右手对应关节的 PACE 增益。 |
| [电机闭环](tron2_controller.py) | [CPU PhysX](revobench_plant.py) 按关节名发送 14 个手臂和 2 个头部关节状态。ServoJ 以 60 Hz 控制双臂。桥接目标通信频率为 300 Hz，每 1 ms 仿真时间更新一次电机力矩。 |
| [搬运流程](tron2_task.py) | 从预抓取位开始，90 个采样点合拢，沿 301 个采样点的弧线向 X 正方向移动 0.12 m，用 91 个采样点松开，双手保持张开再观察 120 个采样点。执行前检查双臂关节限位和速度。回放保存实测刚体位姿。 |

<a id="validation"></a>
## 验证结果

设置两个资产路径后，14 项离线测试通过，覆盖全部 32 个场景的组合加载。三次独立的默认运行均在 Isaac Sim 5.1 通过了适配后的[纸箱任务检查](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py)。时序与接触力会随主机环境变化。

| 检查项 | 要求 | 实测 |
| --- | --- | --- |
| 双手承重 | 纸箱 Z >0.9025 m 且每手各指尖力的模长之和 >0.3 N 的采样点至少 30 个 | 依次为 96、96、95 个 |
| 放置 | XY 误差 <25 mm，纸箱投影完全在垫内，旋转误差 <0.05 rad，高度误差 ≤10 mm | 10.97、11.32 和 11.80 mm，均在垫内，旋转误差 <0.009 rad |
| 松手 | 120 个采样点内漂移 <3 mm，四元数点积绝对值 ≥cos(0.02)，每手 <0.05 N | 均通过，实测漂移 0 mm |
| 双臂跟踪 | 保持 1 s 的最后 0.2 s 内峰值误差 <0.03 rad | <0.0083 rad，轨迹 RMSE 约 0.0104 rad |

`transfer_passed` 综合前三项检查。搬运或跟踪检查失败时程序以错误状态退出。要单独诊断 16 个电机通道，请启动新的虚拟机，执行以下不含灵巧手和物体的 MoveJ 与 ServoJ 测试。

```bash
"$ISAAC_PYTHON" -B run_carton_controller.py "$BENCH" "$TRON" "$XML"
```

<a id="limits"></a>
## 适用范围

- 默认纸箱搬运任务使用独立启动器、固定目标和松手后保持张开的姿态，省略上游从初始位接近、回到初始位、纸箱在线纠偏及随机目标。结果仅用于本地检查，不代表官方基准分数。
- GUI 使用锁定版本的 RevoSim MT 布局，每手 519 个表面采样点、451 个通道。整机描述中的每手 534 个标记点属于另一套布局。GUI 深度和压阻由几何接触计算，搬运检查另用 10 个 PhysX 指尖力传感器。
- 手动控制使用运动学，物体保持固定。相机内参采用查看器默认值。尚未验证整条轨迹的安全间隙、物理相机标定和硬件执行。仅限仿真使用。
- 适配器代码采用 [Apache-2.0](LICENSE)，详见 [NOTICE](NOTICE)。外部资产、固件和仿真器沿用各自条款，本仓库不包含这些内容。
