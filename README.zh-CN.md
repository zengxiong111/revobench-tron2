# revobench-tron2

[English](README.md) · 这是配备双 Revo3 灵巧手的 TRON2 独立适配器。可预览锁定版本的全部 32 个 RevoBench 场景，并通过 TRON2-Mani-Sim V2.8.7 控制器在 Isaac Sim 中执行默认的 `lift_carton` 搬运任务。

[环境准备](#setup) · [场景预览](#preview) · [运行仿真](#simulation) · [控制方式](#control) · [验证结果](#validation) · [适用范围](#limits)

<a id="setup"></a>
## 环境准备

预览使用 Ubuntu、Git 和 Python 3.12。动力学仿真使用独立的 Isaac Sim 5.1 Python 3.11 环境。请保留外部仓库原有路径。

| 来源 | 锁定版本 | 输入 |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | 工作台、场景、纸箱任务和物理模型 |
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

2. 安装预览命令并运行离线测试。安装命令需同时指定本地控制器包。

   ```bash
   python3.12 -m venv ../preview
   ../preview/bin/python -m pip install "$MANI" '.[preview]'
   ../preview/bin/python -B -m unittest -v
   ```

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

设置两个资产路径后，8 项离线测试通过，覆盖全部 32 个场景的组合加载。三次独立的默认运行均在 Isaac Sim 5.1 通过了适配后的[纸箱任务检查](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py)。时序与接触力会随主机环境变化。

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

- 仅默认纸箱搬运任务接入动力学。适配器使用独立启动器、固定目标和松手后保持张开的姿态，省略上游从初始位接近、回到初始位、纸箱在线纠偏及随机目标。结果仅用于本地检查，不代表官方基准分数。
- 10 个指尖力传感器测量接触。尚未验证密集 MT 触觉采样、相机流、自碰撞间隙和硬件执行。仅限仿真使用。
- 适配器代码采用 [Apache-2.0](LICENSE)，详见 [NOTICE](NOTICE)。外部资产、固件和仿真器沿用各自条款，本仓库不包含这些内容。
