# TRON2-Revo3 的 32 项 ServoP 跟踪复测

[English](runtime.md) · [环境准备](../README.zh-CN.md#simulation) · [基线](servo-comparison.zh-CN.md)

两个版本各完成 32 项实时仿真验证。完整通过数从 **21/32 (65.63%)** 变为 **22/32 (68.75%)**。下表将保留的 0.7.1 实测基线与本次 0.8.0 复测按任务配对。

[结果概览](#summary) · [逐项对比](#tasks) · [运控 FK 与 PhysX](#feedback) · [复测条件与局限](#method)

<a id="summary"></a>
## 结果概览

| 指标 | 0.7.1 | 0.8.0 | 变化 |
| --- | ---: | ---: | ---: |
| 通过率 | 65.63% | 68.75% | +3.125 个百分点 |
| 平均掌心 RMSE，mm | 9.115 | 8.337 | -0.778 |
| 两版均通过的平均掌心 RMSE (21), mm | 8.922 | 8.438 | -0.484 |
| 帧数相同的平均掌心 RMSE (20), mm | 9.508 | 9.075 | -0.433 |
| 平均策略目标 RMSE，mm | 11.073 | 10.380 | -0.693 |
| 位置峰值均值，mm | 30.660 | 26.677 | -3.983 |
| 姿态峰值均值，° | 11.530 | 9.392 | -2.138 |
| 末帧位置误差均值，mm | 7.187 | 7.423 | +0.237 |

- 新增通过任务为 `folder_store_pen`。
- 上次通过的任务本次全部通过。
- 28 项掌心 RMSE 下降。`cube_reorient` 的 RMSE 从 16.68 降至 1.69 mm，两次都因方块滑脱而失败，实测区间从 194 帧变成 501 帧。该项误差下降需要结合滑脱和执行长度变化解读。
- `real2sim_desk_tidy` 提前停止。基线在第 3233 帧未能将耳机放上支架。0.8.0 在第 1610 帧结束，右手等待 24 帧后仍偏离避障后的抓取目标 59.28 mm 和 8.82°。`pull_jenga_block` 也提前触发手臂限位，未到达原先的夹取到位检查。
- 末帧误差均值上升主要受桌面整理影响。该任务末帧偏差从 0.03 增至 59.28 mm。剔除这一项后，其余 31 项的末帧均值从 7.42 降至 5.75 mm。
- 仅剔除 `cube_reorient` 后，同一组其余 31 项的平均掌心 RMSE 为 8.871 → 8.551 mm。该项分析用于衡量单个异常值对均值的影响。
- 每项等权。每版每项仅运行一次，结果反映本轮目录通过比例，无法推断重复成功概率，也无法把差异归因于固件逆解。

<a id="tasks"></a>
## 逐项对比

各列均按 0.7.1 → 0.8.0 排列。P 表示通过，F 表示失败。峰值取双手最大值。末列对照两版停止原因，横线表示通过。

| 任务 | 结果 | 帧数 | RMSE (mm) | 峰值 (mm) | 峰值 (°) | 停止原因 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `carry_dutch_oven` | P → P | 1138 → 1138 | 14.49 → 13.74 | 29.70 → 28.84 | 11.90 → 11.87 | — |
| `coffee_handle_turn` | P → P | 1114 → 1114 | 7.57 → 6.79 | 24.80 → 22.21 | 7.83 → 7.24 | — |
| `cube_reorient` | F → F | 194 → 501 | 16.68 → 1.69 | 96.48 → 4.82 | 57.06 → 1.39 | `Cube slipped` → `Cube slipped` |
| `cup_hang` | P → P | 2970 → 2972 | 4.73 → 4.53 | 18.28 → 14.95 | 6.83 → 7.12 | — |
| `dj_turntable` | P → P | 764 → 764 | 16.59 → 15.91 | 50.32 → 46.99 | 10.74 → 10.75 | — |
| `double_dice_reorient` | P → P | 196 → 196 | 23.29 → 22.27 | 41.04 → 40.73 | 32.00 → 30.39 | — |
| `fasten_screw` | P → P | 1677 → 1676 | 4.98 → 4.56 | 22.39 → 20.95 | 4.01 → 3.93 | — |
| `fold_glasses` | P → P | 1440 → 1440 | 8.68 → 8.26 | 20.58 → 19.33 | 6.95 → 6.31 | — |
| `folder_store_pen` | F → P | 507 → 2492 | 4.32 → 6.34 | 11.97 → 19.26 | 8.33 → 9.23 | `Pen slipped` → — |
| `hammer` | F → F | 1034 → 872 | 13.35 → 13.23 | 27.21 → 23.58 | 10.65 → 9.57 | `Hammer slipped` → `Hammer slipped` |
| `insert_peg` | P → P | 1233 → 1233 | 11.52 → 11.97 | 43.81 → 46.17 | 20.73 → 21.75 | — |
| `insert_pen` | P → P | 1320 → 1320 | 13.88 → 12.98 | 47.98 → 43.75 | 22.18 → 20.28 | — |
| `insert_pipette` | P → P | 1049 → 1049 | 4.50 → 4.13 | 13.15 → 12.87 | 9.71 → 8.48 | — |
| `install_dimm_power_on` | F → F | 291 → 291 | 8.99 → 8.50 | 23.33 → 24.57 | 6.11 → 6.25 | `Grip missed` → `Grip missed` |
| `kitchen` | P → P | 3073 → 3073 | 6.59 → 6.37 | 32.21 → 32.35 | 9.25 → 8.99 | — |
| `lift_bucket` | F → F | 1422 → 1422 | 6.10 → 5.95 | 20.46 → 24.67 | 7.55 → 7.05 | `Lost handle` → `Lost handle` |
| `lift_carton` | P → P | 603 → 603 | 8.91 → 8.86 | 19.19 → 19.46 | 1.94 → 1.96 | — |
| `lift_kettle_lid` | P → P | 857 → 856 | 7.19 → 6.64 | 21.96 → 22.46 | 8.41 → 8.48 | — |
| `lift_pot_lid` | P → P | 786 → 778 | 6.07 → 5.51 | 21.01 → 25.86 | 6.12 → 7.01 | — |
| `open_stapler` | F → F | 313 → 313 | 6.86 → 6.74 | 22.40 → 19.11 | 4.90 → 4.50 | `Grip missed` → `Grip missed` |
| `pen_spin` | P → P | 276 → 276 | 0.42 → 0.37 | 1.66 → 1.35 | 0.24 → 0.23 | — |
| `plug_charger` | P → P | 1403 → 1403 | 7.27 → 6.28 | 27.97 → 23.22 | 13.96 → 11.14 | — |
| `power_drill` | P → P | 2609 → 2609 | 8.42 → 8.07 | 34.56 → 31.50 | 10.72 → 10.28 | — |
| `pull_jenga_block` | F → F | 996 → 543 | 10.30 → 10.49 | 32.55 → 28.01 | 11.68 → 10.25 | `Palm arrival timeout before Pinching` → `Arm limit` |
| `real2sim_desk_tidy` | F → F | 3233 → 1610 | 9.20 → 10.81 | 60.80 → 59.49 | 8.52 → 8.82 | `Headphones missed stand` → `Palm arrival timeout before Grip` |
| `rotate_knob` | F → F | 466 → 466 | 6.05 → 5.25 | 28.62 → 18.86 | 7.61 → 5.66 | `Grip missed` → `Grip missed` |
| `solve_burr_puzzle` | F → F | 1935 → 1949 | 8.99 → 7.58 | 48.27 → 46.84 | 11.35 → 10.30 | `Post still in frame` → `Post still in frame` |
| `sop_lab_pipetting` | P → P | 1083 → 1084 | 4.39 → 4.17 | 18.78 → 17.07 | 3.28 → 2.99 | — |
| `stack_blocks` | P → P | 1840 → 1840 | 6.92 → 6.89 | 21.26 → 23.91 | 7.73 → 6.74 | — |
| `swap_dslr_lens` | F → F | 1003 → 1003 | 13.50 → 13.02 | 47.03 → 46.66 | 21.59 → 21.23 | `50mm missed dock` → `50mm missed dock` |
| `type_text` | P → P | 522 → 522 | 9.62 → 9.15 | 22.49 → 23.50 | 5.20 → 5.03 | — |
| `wooden_labyrinth` | P → P | 2364 → 2391 | 11.33 → 9.74 | 28.86 → 20.28 | 13.88 → 15.31 | — |

<a id="feedback"></a>
## 运控 FK 与 PhysX

0.8.0 的[反馈代码](../revobench_tron2/control/cartesian.py)把世界系实测掌心转换为 `base_Link` 下的默认 TCP。每次配对包含双手，与官方 ServoP 指令使用同一 TCP 定义。

1. 读取 `FeedbackSnapshot`，每个新 `fk_seq` 仅计一次。排除启动前、重复及观测时接收已超过 50 ms 的样本。
2. 通过 `host_rx_ns` 和 `fk_age_ms` 估算主机收到 FK 的时间，在上帧与当前帧中选时间更近的一帧，将该帧指令和实测 TCP 分别与官方 FK 比较。
3. 对配对样本计算位置 RMSE。结果包含通信和运控延迟。两段距离不能相加得到全帧掌心误差。基线未记录同口径的 FK 样本。

共配对 8570 个双手观测，指令到 FK 的各任务 RMSE 均值为 **8.358 mm**，FK 到 PhysX 的均值为 **1.707 mm**。末列为每项最大的主机配对时间差绝对值。

| 任务 | 配对数 | 指令 ↔ FK (mm) | FK ↔ PhysX (mm) | 最大时间差 (ms) |
| --- | ---: | ---: | ---: | ---: |
| `carry_dutch_oven` | 241 | 12.08 | 1.92 | 35.88 |
| `coffee_handle_turn` | 207 | 9.98 | 2.19 | 37.60 |
| `cube_reorient` | 136 | 2.54 | 0.63 | 36.67 |
| `cup_hang` | 671 | 3.64 | 0.67 | 36.95 |
| `dj_turntable` | 142 | 17.27 | 3.90 | 25.11 |
| `double_dice_reorient` | 60 | 11.80 | 1.81 | 38.82 |
| `fasten_screw` | 397 | 5.59 | 1.42 | 34.75 |
| `fold_glasses` | 314 | 11.00 | 2.42 | 31.14 |
| `folder_store_pen` | 586 | 5.49 | 1.20 | 38.61 |
| `hammer` | 196 | 8.10 | 1.19 | 30.49 |
| `insert_peg` | 275 | 9.25 | 1.15 | 34.71 |
| `insert_pen` | 283 | 6.73 | 1.35 | 40.90 |
| `insert_pipette` | 247 | 5.54 | 1.24 | 33.45 |
| `install_dimm_power_on` | 59 | 11.79 | 2.58 | 45.46 |
| `kitchen` | 648 | 7.36 | 1.94 | 30.76 |
| `lift_bucket` | 311 | 6.04 | 1.49 | 32.49 |
| `lift_carton` | 130 | 10.27 | 1.28 | 27.42 |
| `lift_kettle_lid` | 155 | 10.05 | 2.54 | 37.56 |
| `lift_pot_lid` | 137 | 7.85 | 1.80 | 25.29 |
| `open_stapler` | 57 | 8.89 | 2.23 | 29.52 |
| `pen_spin` | 48 | 0.48 | 0.19 | 25.00 |
| `plug_charger` | 297 | 7.89 | 1.80 | 30.61 |
| `power_drill` | 556 | 8.51 | 1.46 | 31.43 |
| `pull_jenga_block` | 112 | 9.35 | 1.84 | 32.41 |
| `real2sim_desk_tidy` | 332 | 12.94 | 2.25 | 36.69 |
| `rotate_knob` | 79 | 6.72 | 1.48 | 23.33 |
| `solve_burr_puzzle` | 432 | 8.46 | 1.61 | 31.41 |
| `sop_lab_pipetting` | 230 | 4.68 | 1.18 | 40.95 |
| `stack_blocks` | 321 | 7.99 | 1.70 | 32.48 |
| `swap_dslr_lens` | 228 | 8.31 | 1.83 | 33.07 |
| `type_text` | 138 | 10.42 | 2.78 | 42.10 |
| `wooden_labyrinth` | 545 | 10.46 | 1.56 | 35.79 |

<a id="method"></a>
## 复测条件与局限

| 版本 | revobench-tron2 | tron2-mani-sim |
| --- | --- | --- |
| 0.7.1 | [`79a4e56`](https://github.com/zengxiong111/revobench-tron2/commit/79a4e56ba397a512ed65f593d4c6f16c3a48e5d5) | [`dfb6622`](https://github.com/zengxiong111/tron2-mani-sim/commit/dfb6622ce93b32cfc57df6b2e4e453a6e42a556b) |
| 0.8.0 | [`d826b63`](https://github.com/zengxiong111/revobench-tron2/commit/d826b63ebb330fc3b3350e80bbb854654efb7d52) | [`26ad999`](https://github.com/zengxiong111/tron2-mani-sim/commit/26ad9991ed3a054e03369f7619204be5ba1f187a) |

- 两版使用同一主机、Isaac Sim 5.1 CPU PhysX、1 ms 物理步、RevoBench `2866d9f`、TRON2-Revo3 `e3b5d03` 和官方 V2.8.7 ServoP。默认输入为 `Revo` 和 `2 5`。仅 `double_dice_reorient` 与 `type_text` 使用 30 Hz，其他任务均为 60 Hz。
- 两个镜像的 33 个控制器文件均与同一清单匹配。DACH `robot.xml` 的 SHA-256 为 `78470cdaa9de98099c71692cd5e2595412a318d203df92fbb81eb15068573681`。两版生成的 59 个刚体的质量、质心和惯量字段相同。42 个手指关节均保留 PACE 刚度、阻尼、力矩上限与 armature。各任务安装位姿保持不变，`base_Link` 高于桌面 0.45 m。
- `lift_carton` 使用 `transfer_passed`，其余任务使用 `skill_passed`。掌心位置 RMSE 对两手所有已执行帧的实测掌心与避障后目标之间的距离取均方根。策略 RMSE 使用避障前的目标。姿态误差取最短转角，末帧位置误差取双手较大值。失败只统计终止前实际执行的帧。帧数相同也可能经历不同接触。
- 两版均使用两个错峰运行的进程，每进程串行执行 16 项。0.8.0 共启动 2 次虚拟机，控制器故障 0 次，重试 0 次，未完成 0 项。在每次最多追赶 12 步的限制下，`discarded_wall_steps` 共记录 758078 个过期的 1 ms 墙钟时间槽。PhysX 时间仅随实际仿真步推进。

### 复现方法

1. 完成[仿真环境准备](../README.zh-CN.md#simulation)。在适配器根目录用 Bash 设置 `BENCH`、`TRON`、`MANI`、`ISAAC_PYTHON`。在两个终端分别设置 `lane=0` 与 `lane=1`。待首个进程初始化 PhysX 后启动第二个。
2. 在两个终端中分别执行以下命令。检查每个进程的 16 条 `SCENE_RESULT` 和一条 `BATCH_RESULT`。即使批次已全部完成，只要有任务失败仍返回非零退出码。

```bash
export HIL_VM_TIMEOUT=3000 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LC_ALL=C
scenes=("$BENCH"/src/revobench/scenes/*.usda)
args=()
for ((i=lane; i<${#scenes[@]}; i+=2)); do
  name=${scenes[i]##*/}
  args+=(--task "${name%.usda}")
done
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only \
  --arm-mode servop --vm-runtime "$MANI/runtime" "${args[@]}"
```

本对比使用默认托管循环。单独使用 `--embedded` 运行 `double_dice_reorient`，196 帧通过，掌心 RMSE 为 15.76 mm，有 67 组 FK 配对。该冒烟测试的运行时序不同，不计入任何表格。
