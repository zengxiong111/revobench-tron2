# revobench-tron2

[English](README.md) · 在 TRON2 和双 Revo3 灵巧手上运行 RevoBench。本独立适配器支持全部 32 个场景、双手控制、触觉和三路相机。

[环境准备](#setup) · [交互界面](#gui) · [自动操作技能](#skills) · [场景预览](#preview) · [运行仿真](#simulation) · [控制方式](#control) · [验证结果](#validation) · [适用范围](#limits) · [仓库结构](#layout)

<a id="setup"></a>
## 环境准备

预览使用 Ubuntu、Git 和 Python 3.12。动力学仿真使用独立的 Isaac Sim 5.1 Python 3.11 环境。请保留外部仓库原有路径。

| 来源 | 锁定版本 | 输入 |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | 工作台、场景、技能、策略和物理模型 |
| [TRON2-Revo3](https://github.com/ENDLESS0321/tron2_revo3_description/tree/e3b5d03b5b255f5f1011df10fee51afa5fd876d1) | `e3b5d03` | `assets/assembly.urdf`、网格与 PACE 增益 |
| [TRON2-Mani-Sim](https://github.com/zengxiong111/tron2-mani-sim/tree/26ad9991ed3a054e03369f7619204be5ba1f187a) | `26ad999` | `tron2_sim` 0.2.0、电机模型与虚拟机启动器 |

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
   git -C "$MANI" checkout --detach 26ad9991ed3a054e03369f7619204be5ba1f187a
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
   - 点击 Run & play 前请等待新虚拟机就绪，或通过 `--pool-guest` 复用虚拟机。后台 PhysX 进程从默认预抓取位执行搬运，完成后自动回放实测结果。运行时 Reset 可取消。临时回放随窗口关闭而清理，持久导出请用 `--mode run`。

### 界面验证

在桌面运行以下命令，程序完成相机取帧、双手 22 项操作、触觉接触与复位、32 个场景的默认目标切换、双骰子自动操作回放与复位后打印 `GUI_CHECK passed` 并退出。可附加 `--replay ../lift_carton.usdc` 检查默认搬运的播放和暂停。准备好空闲的可复用虚拟机后，可附加 `--xml "$XML" --pool-guest` 检查双骰子任务的实时反馈和回放。

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --check-gui
```

<a id="skills"></a>
## 自动操作技能

全部 32 个场景的虚拟机实时运行默认使用 TRON2-Mani-Sim V2.8.7 的官方 **ServoP**。建议从双骰子开始。技能指南分别列出了 ServoP、ServoJ 和预览结果。

[32 项 ServoP 配对复测](docs/runtime.zh-CN.md)对比了 `0.7.1` 与 `0.8.0`。通过数为 **21/32 → 22/32**，各任务掌心位置 RMSE 均值为 **9.12 → 8.34 mm**。每项每版测一次，提前停止会改变实际统计的帧区间。`0.6.2` 的结果见[上次会话对比](docs/servo-comparison.zh-CN.md)。

`0.6.2` 的 [8 项抓取复测](docs/grasps.zh-CN.md)使用官方 ServoP，保持 Revo3 质量、惯量和 PACE 驱动参数。完整通过 12/24 → 14/24，其中调整的 3 项为 0/9 → 3/9。指令位置 RMSE 均值 9.07 → 8.85 mm，策略位置 RMSE 均值 14.69 → 13.92 mm。

`0.5.1` 的 [9 项 ServoP 复测](docs/skills.zh-CN.md#arrival)覆盖此前抓取到位超时的任务。9/9 项通过首次到位检查，1/9 项通过原版完整验收。判定时有 3 项同时满足原策略的位置和角度容差。相对下发掌心目标的平均位置 RMSE 从 14.19 mm 变为 9.59 mm。各追加两次后合计 3/27 次完整通过，均为提水壶盖。下方整轮数据沿用原测试。

[8 项失败诊断](docs/postgrip.zh-CN.md)对比了原版机器人和 TRON2 在掌心到位后的表现，涵盖抓取接触、腕关节限位和原版规划失败。其中的手指驱动对照参数仅用于诊断。

[早期 32 项对比](docs/skills.zh-CN.md#results)记录了 `793f09a` 的重力补偿、抓取前到位检查与固定障碍避让后的结果。该轮与基线 `970cf28` 均通过 14/32 项，各任务掌心位置 RMSE 的平均值从 15.50 mm 变为 10.58 mm。每项各取一次实验，含提前停止的运行。后续插销减速复测通过，未替换该轮结果。

| 操作 | 预期结果 |
| --- | --- |
| Auto skill | 根据原版物理仿真生成 TRON2 运动预览，无需虚拟机。 |
| Run VM | 使用单次或可复用的虚拟机，通过 TRON2 实时反馈运行技能，检查 `skill_passed`。 |

[运行与回放技能](docs/skills.zh-CN.md#run) · [早期 ServoP 基线](docs/skills.zh-CN.md#results)

<a id="preview"></a>
## 场景预览

1. 在适配器目录中运行。任务名取自 `$BENCH/src/revobench/scenes` 下的文件名，省略扩展名。预览无需固件或 Isaac Sim。

   ```bash
   ../preview/bin/revobench-tron2 "$BENCH" "$TRON" --task insert_pen --output ../preview.usdc
   ```

2. 用查看器打开 USD。覆盖层停用 `/World/Robot`，添加 `/TRON2`，并以绝对路径引用原始场景。每次使用新的输出文件名。移动场景仓库后需重新生成。

<a id="simulation"></a>
## 运行仿真

### 准备固定基座 DACH 模型

请使用锁定提交的控制器仓库。新旧版本均标为 `0.2.0`。升级时按下方命令强制重装 Python 客户端并重建 Arm 镜像。如果已存在 `runtime/build/guest`，请先移到仓库外。在 `$MANI` 下执行 `python runtime/prepare.py --part arm --firmware <archive>`，用授权固件归档路径替换占位符。全新安装需按第 1 步完成完整准备。适配器检查全部 16 个电机名称与力矩范围。移动式 DAM 模型需要不同的基座，本项目暂不支持。

1. 在锁定版本的控制器仓库中，按 [Ubuntu 快速开始](https://github.com/zengxiong111/tron2-mani-sim/tree/26ad9991ed3a054e03369f7619204be5ba1f187a#ubuntu-quick-start) 完成至 `runtime/prepare.py` 的步骤。需要 QEMU 和经授权的 V2.8.7 固件归档。将 `ISAAC_PYTHON` 设为 Isaac Sim 解释器的绝对路径。Isaac Sim 自带 USD，安装时请省略预览扩展。冒烟测试无需启动虚拟机，检查十个 1 ms 物理步。

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   export XML="$MANI/runtime/build/model/xml/robot.xml"
   "$ISAAC_PYTHON" -m pip install --force-reinstall --no-deps "$MANI"
   "$ISAAC_PYTHON" -m pip install . scipy==1.15.3 trimesh==4.5.1
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode smoke --xml "$XML"
   ```

### 命令行自动复用虚拟机

准备完成后任选一种启动方式。批量实测请安装 GUI 依赖，在适配器目录运行以下命令。`--vm-runtime` 自动分配端口，默认读取已准备好的 DACH XML，退出时关闭虚拟机。

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only \
  --vm-runtime "$MANI/runtime" --task lift_carton --task lift_pot_lid --output-dir ../paired-run
```

- 按执行顺序多次传入 `--task`。`--repeat 2` 将列表运行两遍。`--task all` 按名称顺序选择全部 32 个场景。省略 `--output-dir` 可跳过录制，也可指定新目录保存编号回放。
- 每项使用全新场景。`ResetSpec` 在首个电机步前校验双臂与头部的静止初始位姿。默认 `VMPool.acquire` 每次交换最多推进 12 个物理步。上述命令追加 `--embedded` 即可使用 `EmbeddedSession`，由 RevoBench 在前后回调间推进恰好一个 1 ms 物理步，Arm 模拟环境下可能更慢。
- 托管模式下，ServoP 输出 `runtime_health`、`fk_samples`、`command_fk_rmse_mm` 和 `fk_physx_rmse_mm`。FK 异步采样。外部虚拟机仅保留原有掌心跟踪指标。详见[测量方法](docs/runtime.zh-CN.md#feedback)。
- 每条 `SCENE_RESULT` 包含 `status` 与 `controller_attempts`。托管通信故障可在新场景重试一次。任务失败与明确拒绝均不重试。`BATCH_RESULT` 提供 `vm_boots`、`controller_faults` 和 `incomplete`。失败或未完成的任务会返回非零退出码。初始化异常可能中断批次。
- `HIL_VM_TIMEOUT` 限制整台虚拟机的存活时间，默认 1800 秒。长批次请提前调大。

### GUI 或命令行复用手动启动的虚拟机

1. 在第二个终端进入适配器目录，启动一次虚拟机并等待就绪提示。

   ```bash
   HIL_POOL=1 bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

2. 在第一个终端按下方命令启动 GUI。每次点击 Run VM 或 Run & play 都会建立独立会话。命令行也可将 `--pool-guest` 与 `--mode run` 和 `--xml` 配合使用。每次仅连接一个客户端，用完后在虚拟机空闲时按 Ctrl+C 停止启动器。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --xml "$XML" --pool-guest
   ```

### 单次启动虚拟机

1. 在第二个终端进入适配器目录，每次运行都启动新的隔离虚拟机。等待 `Ready. Start the simulation client` 提示。每台虚拟机只能连接一个客户端。默认本机回环端口为 28477 和 28479。

   ```bash
   bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

2. 回到第一个终端执行默认搬运。查看 `SCENE_RESULT`，打开导出的 USD 并播放时间轴。省略 `--output` 可跳过回放生成。若自定义端口，请分别将 `--state-port` 和 `--control-port` 与虚拟机的 `HIL_STATE_PORT` 和 `HIL_CONTROL_PORT` 对齐。

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --arm-mode servop --xml "$XML" --output ../lift_carton.usdc
   ```

<a id="control"></a>
## 控制方式

| 模块 | 行为 |
| --- | --- |
| [逆运动学](revobench_tron2/kinematics.py) | ServoP 仅以本地逆解初始化仿真双臂。预览与 ServoJ 还会求解完整轨迹。物理基座 `base_Link` 固定高于桌面 0.45 m。依据 `world_to_base`，默认桌面、基座与 URDF 根节点的 Z 分别为 0.8225、1.2725 和 0.07215 m。X 为 0 m，`--base-y` 默认为 −0.08 m，偏航角为 +90°。 |
| [整机装配](revobench_tron2/assembly.py) | 合并固定连杆后得到 59 个刚体。使用凸包碰撞体、RevoBench 桌面和自由运动的纸箱。42 个手指驱动保持任务的 TOUCH 角度，左手沿用右手对应关节的 PACE 增益。 |
| [电机闭环](revobench_tron2/control/controller.py) | [CPU PhysX](revobench_tron2/control/plant.py) 按关节名发送 14 个手臂和 2 个头部关节状态。[ServoP 适配器](revobench_tron2/control/cartesian.py)在纸箱任务中以 60 Hz 控制双臂。桥接目标通信频率为 300 Hz，每 1 ms 仿真时间更新一次电机力矩。 |
| [搬运流程](revobench_tron2/skills/carton.py) | 从预抓取位开始，90 个采样点合拢，沿 301 个采样点的弧线向 X 正方向移动 0.12 m，用 91 个采样点松开，双手保持张开再观察 120 个采样点。ServoP 使用笛卡尔路径。ServoJ 在执行前检查双臂关节限位和速度。回放保存实测刚体位姿。 |

在 `--mode run` 或 `--mode gui` 下可使用 `--arm-mode servop`（默认）或 `--arm-mode servoj`。GUI 将所选模式传给 Run VM 和 Run & play，不会自动回退。Auto skill 和 `--mode skill` 仍为离线预览。

适配器在 `base_Link` 坐标系中按先左后右的顺序发送 DACH 控制器默认末端位姿，格式为 `x y z qw qx qy qz`，使用米和单位四元数。先消除 URDF 中腕到掌的安装变换，再应用固件中腕到法兰、法兰到工具的变换。请使用 V2.8.7 未修改的默认工具。[官方控制器](https://www.limxdynamics.com/zh/documents/847884267345285120)负责在线逆解和腕部干涉处理，仍需检查场景碰撞与目标跟踪。

<a id="validation"></a>
## 验证结果

`0.7.1` 在重置后的首个 1 ms 物理步完成后才读取接触反馈，避免把场景挂载时的冲量当成本轮碰撞。原有接触力阈值保持不变。[运控复测](docs/servo-comparison.zh-CN.md#startup)列出了 `0.7.0` 启动时的异常读数和修复验证。下方纸箱明细来自此前的专项实验。

设置两个资产路径后，69 项离线测试通过，覆盖全部 32 个场景的组合加载。一次默认 ServoP 运行和三次独立的 ServoJ 运行均在 Isaac Sim 5.1 通过了适配后的[纸箱任务检查](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py)。时序与接触力会随主机环境变化。

| 检查项 | 要求 | ServoP | ServoJ |
| --- | --- | --- | --- |
| 双手承重 | 纸箱 Z >0.9025 m 且每手各指尖力的模长之和 >0.3 N 的采样点至少 30 个 | 101 | 依次为 96、96、95 个 |
| 放置 | XY 误差 <25 mm，纸箱投影完全在垫内，旋转误差 <0.05 rad，高度误差 ≤10 mm | 3.15 mm / 0.00287 rad | 10.97、11.32 和 11.80 mm，均在垫内，旋转误差 <0.009 rad |
| 松手 | 120 个采样点内漂移 <3 mm，四元数点积绝对值 ≥cos(0.02)，每手 <0.05 N | 通过，0 mm | 均通过，实测漂移 0 mm |
| 双臂跟踪 | ServoP 报告掌位姿误差。ServoJ 要求保持 1 s 的最后 0.2 s 内关节峰值误差 <0.03 rad。 | 掌心位置 RMSE 9.12 mm，末帧最大值 2.38 mm | <0.0083 rad，轨迹 RMSE 约 0.0104 rad |

`transfer_passed` 综合前三项检查。搬运或跟踪检查失败时程序以错误状态退出。要单独诊断 16 个电机通道，请启动新的虚拟机，执行以下不含灵巧手和物体的 MoveJ 与 ServoJ 测试。

```bash
"$ISAAC_PYTHON" -B run_carton_controller.py "$BENCH" "$TRON" "$XML"
```

独立诊断可追加 `--vm-runtime "$MANI/runtime" --servo-start`，自动启动虚拟机并用上游 `run_servo` 的仿真时钟定位。ServoJ 插值 5 秒后保持 1 秒，最后 0.4 秒实测和参考关节误差须分别持续低于 0.03 和 0.002 rad。该选项不改变场景默认的 ServoP 流程。

<a id="limits"></a>
## 适用范围

- 默认纸箱搬运任务使用独立启动器、固定目标和松手后保持张开的姿态，省略上游从初始位接近、回到初始位、纸箱在线纠偏及随机目标。结果仅用于本地检查，不代表官方基准分数。
- GUI 使用锁定版本的 RevoSim MT 布局，每手 519 个表面采样点、451 个通道。整机描述中的每手 534 个标记点属于另一套布局。GUI 深度和压阻由几何接触计算，搬运检查另用 10 个 PhysX 指尖力传感器。
- 手动控制使用运动学，物体保持固定。相机内参采用查看器默认值。尚未验证整条轨迹的安全间隙、物理相机标定和硬件执行。仅限仿真使用。
- 适配器代码采用 [Apache-2.0](LICENSE)，详见 [NOTICE](NOTICE)。外部资产、固件和仿真器沿用各自条款，本仓库不包含这些内容。

<a id="layout"></a>
## 仓库结构

| 路径 | 用途 |
| --- | --- |
| [revobench_tron2/](revobench_tron2/) | 命令行入口、整机装配、坐标变换与逆运动学 |
| [control/](revobench_tron2/control/) | 电机桥接、PhysX 场景连接与独立控制器诊断 |
| [gui/](revobench_tron2/gui/) | Kit 界面、手动控制、传感器、回放与界面自检 |
| [skills/](revobench_tron2/skills/) | 纸箱搬运、参考动作生成、轨迹规划与实时执行 |
| [tests/](tests/) | 离线测试，包含对锁定资产的检查 |
| [docs/](docs/) | 技能运行命令与逐项结果 |

安装后的 `revobench-tron2` 命令、`python -m revobench_tron2` 和 [tron2_scene.py](tron2_scene.py) 共用同一命令行入口。[check_carton_ik.py](check_carton_ik.py) 和 [run_carton_controller.py](run_carton_controller.py) 仍可直接运行。自定义脚本请改用新的包路径导入，例如 `from revobench_tron2.assembly import Assembly`。生成的 USD 文件和仿真日志请放在仓库外。
