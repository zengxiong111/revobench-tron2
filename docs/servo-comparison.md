# ServoP tracking and completion across 32 RevoBench tasks

[简体中文](servo-comparison.zh-CN.md) · [Skill guide](skills.md#run)

On 2026-12-22, the full-task pass rate was **18/32 (56.25%) → 21/32 (65.63%)**. Mean position RMSE across tasks was **8.70 → 9.12 mm**. The main comparison uses one run per task and version. These rates describe this paired test.

[Results](#summary) · [Tracking by task](#tasks) · [Failure signals](#outcomes) · [Contact readings at reset](#startup) · [Test design and metrics](#method) · [Reproduction](#repeat)

<a id="summary"></a>
## Results

Arrows point from `0.6.2` to `0.7.1`. The difference is the new value minus the old one. A negative error change indicates closer tracking.

| Metric | 0.6.2 | 0.7.1 | Change |
| --- | ---: | ---: | ---: |
| Full completion | 18/32 (56.25%) | 21/32 (65.63%) | +9.38 pp |
| Mean position RMSE (mm) | 8.70 | 9.12 | +0.41 |
| Median position RMSE (mm) | 8.00 | 8.55 | +0.55 |
| Mean peak position error (mm) | 27.12 | 30.66 | +3.54 |
| Mean peak orientation error (°) | 9.49 | 11.53 | +2.04 |
| Mean position RMSE vs. policy (mm) | 10.68 | 11.07 | +0.39 |
| Mean final position error (mm) | 5.86 | 7.19 | +1.33 |
| Mean final orientation error (°) | 2.21 | 3.64 | +1.43 |
| Both passed (n=18) RMSE (mm) | 9.03 | 9.05 | +0.02 |
| Equal frame count (n=19) RMSE (mm) | 9.68 | 9.65 | -0.02 |

Both passed 18 tasks and both failed 11. 3 switched to a pass and 0 to a failure. Position RMSE fell on 20 tasks and rose on 12.

New passes included `fold_glasses`, `insert_pipette`, `wooden_labyrinth`.

**Sensitivity to the cube trial.** RMSE on `cube_reorient` was 1.82 → 16.68 mm. Its contribution to the 32-task mean difference was +0.46 mm. Excluding this task only as a sensitivity check, the other 31 tasks averaged **8.92 → 8.87 mm**. The main table retains the original results.

One separate repeat per version in fresh processes and guests measured 1.74 → 1.80 mm over 247 → 122 frames. The cube slipped in both versions in the main runs and the repeats. The large error did not recur, but the trajectories differed in length. These trials cannot separate scheduling, contact and trajectory effects. Repeats do not count toward the pass rate.

<a id="tasks"></a>
## Tracking by task

Each row compares both hands over the executed frames. Position RMSE and the two peaks use the commands that reached the ServoP adapter. The last column uses the policy target before routing. Each peak is an independent maximum.

| Task | Outcome | Frames | RMSE mm | Δ mm | Peak mm | Peak ° | Policy RMSE mm |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `carry_dutch_oven` | Pass → Pass | 1138 → 1138 | 14.12 → 14.49 | +0.38 | 28.99 → 29.70 | 11.88 → 11.90 | 14.12 → 14.49 |
| `coffee_handle_turn` | Pass → Pass | 1114 → 1114 | 7.38 → 7.57 | +0.20 | 24.46 → 24.80 | 7.92 → 7.83 | 23.91 → 23.93 |
| `cube_reorient` | Fail → Fail | 195 → 194 | 1.82 → 16.68 | +14.86 | 4.20 → 96.48 | 1.24 → 57.06 | 1.82 → 16.68 |
| `cup_hang` | Pass → Pass | 2974 → 2970 | 4.76 → 4.73 | -0.03 | 18.09 → 18.28 | 7.15 → 6.83 | 4.76 → 4.73 |
| `dj_turntable` | Pass → Pass | 764 → 764 | 16.10 → 16.59 | +0.49 | 46.12 → 50.32 | 10.51 → 10.74 | 15.37 → 15.85 |
| `double_dice_reorient` | Pass → Pass | 196 → 196 | 23.32 → 23.29 | -0.03 | 44.01 → 41.04 | 29.43 → 32.00 | 23.32 → 23.29 |
| `fasten_screw` | Pass → Pass | 1673 → 1677 | 4.94 → 4.98 | +0.04 | 23.09 → 22.39 | 4.26 → 4.01 | 4.94 → 4.98 |
| `fold_glasses` | Fail → Pass | 1033 → 1440 | 9.06 → 8.68 | -0.38 | 21.20 → 20.58 | 6.98 → 6.95 | 9.37 → 9.12 |
| `folder_store_pen` | Fail → Fail | 507 → 507 | 4.47 → 4.32 | -0.15 | 12.60 → 11.97 | 9.28 → 8.33 | 4.56 → 4.41 |
| `hammer` | Fail → Fail | 752 → 1034 | 14.71 → 13.35 | -1.36 | 25.60 → 27.21 | 10.83 → 10.65 | 21.87 → 19.23 |
| `insert_peg` | Pass → Pass | 1233 → 1233 | 11.94 → 11.52 | -0.41 | 47.97 → 43.81 | 21.88 → 20.73 | 11.94 → 11.52 |
| `insert_pen` | Pass → Pass | 1320 → 1320 | 13.76 → 13.88 | +0.12 | 47.19 → 47.98 | 21.87 → 22.18 | 13.77 → 13.89 |
| `insert_pipette` | Fail → Pass | 318 → 1049 | 3.75 → 4.50 | +0.75 | 13.68 → 13.15 | 7.85 → 9.71 | 3.67 → 4.48 |
| `install_dimm_power_on` | Fail → Fail | 291 → 291 | 9.41 → 8.99 | -0.43 | 25.30 → 23.33 | 6.32 → 6.11 | 9.41 → 8.99 |
| `kitchen` | Pass → Pass | 3073 → 3073 | 6.76 → 6.59 | -0.17 | 30.66 → 32.21 | 9.10 → 9.25 | 6.76 → 6.59 |
| `lift_bucket` | Fail → Fail | 1422 → 1422 | 6.49 → 6.10 | -0.39 | 22.51 → 20.46 | 7.59 → 7.55 | 6.49 → 6.10 |
| `lift_carton` | Pass → Pass | 603 → 603 | 8.95 → 8.91 | -0.04 | 19.21 → 19.19 | 1.93 → 1.94 | 8.95 → 8.91 |
| `lift_kettle_lid` | Pass → Pass | 856 → 857 | 7.42 → 7.19 | -0.23 | 26.87 → 21.96 | 9.02 → 8.41 | 8.20 → 8.00 |
| `lift_pot_lid` | Pass → Pass | 776 → 786 | 6.14 → 6.07 | -0.07 | 20.30 → 21.01 | 6.00 → 6.12 | 6.22 → 6.18 |
| `open_stapler` | Fail → Fail | 313 → 313 | 7.22 → 6.86 | -0.36 | 26.45 → 22.40 | 4.76 → 4.90 | 7.22 → 6.86 |
| `pen_spin` | Pass → Pass | 276 → 276 | 0.40 → 0.42 | +0.02 | 1.34 → 1.66 | 0.23 → 0.24 | 0.40 → 0.42 |
| `plug_charger` | Pass → Pass | 1403 → 1403 | 7.04 → 7.27 | +0.23 | 23.34 → 27.97 | 12.48 → 13.96 | 8.28 → 8.48 |
| `power_drill` | Pass → Pass | 2609 → 2609 | 8.58 → 8.42 | -0.16 | 33.61 → 34.56 | 11.63 → 10.72 | 8.58 → 8.42 |
| `pull_jenga_block` | Fail → Fail | 544 → 996 | 11.17 → 10.30 | -0.86 | 30.36 → 32.55 | 10.94 → 11.68 | 11.17 → 10.30 |
| `real2sim_desk_tidy` | Fail → Fail | 3222 → 3233 | 9.27 → 9.20 | -0.07 | 53.11 → 60.80 | 9.09 → 8.52 | 17.71 → 17.71 |
| `rotate_knob` | Fail → Fail | 466 → 466 | 5.65 → 6.05 | +0.40 | 20.24 → 28.62 | 5.86 → 7.61 | 5.65 → 6.05 |
| `solve_burr_puzzle` | Fail → Fail | 1935 → 1935 | 9.04 → 8.99 | -0.05 | 48.10 → 48.27 | 10.16 → 11.35 | 14.41 → 14.40 |
| `sop_lab_pipetting` | Pass → Pass | 1084 → 1083 | 4.41 → 4.39 | -0.02 | 17.55 → 18.78 | 3.07 → 3.28 | 4.41 → 4.39 |
| `stack_blocks` | Pass → Pass | 1841 → 1840 | 7.20 → 6.92 | -0.28 | 22.56 → 21.26 | 7.78 → 7.73 | 7.20 → 6.92 |
| `swap_dslr_lens` | Fail → Fail | 1003 → 1003 | 13.92 → 13.50 | -0.43 | 47.77 → 47.03 | 21.80 → 21.59 | 38.05 → 38.08 |
| `type_text` | Pass → Pass | 522 → 522 | 9.29 → 9.62 | +0.32 | 22.09 → 22.49 | 5.04 → 5.20 | 9.29 → 9.62 |
| `wooden_labyrinth` | Fail → Pass | 1674 → 2364 | 9.96 → 11.33 | +1.37 | 19.22 → 28.86 | 9.83 → 13.88 | 9.95 → 11.33 |

<a id="outcomes"></a>
## Failure signals

All tasks with a failure in either run are listed below. Each entry records the condition that ended the trial. It does not establish the underlying cause.

| Task | 0.6.2 | 0.7.1 |
| --- | ---: | ---: |
| `cube_reorient` | Cube slipped | Cube slipped |
| `fold_glasses` | Frame slipped | Pass |
| `folder_store_pen` | Pen slipped | Pen slipped |
| `hammer` | Hammer slipped | Hammer slipped |
| `insert_pipette` | Incomplete grasp | Pass |
| `install_dimm_power_on` | Grip missed | Grip missed |
| `lift_bucket` | Lost handle | Lost handle |
| `open_stapler` | Grip missed | Grip missed |
| `pull_jenga_block` | Arm limit | Palm arrival timeout before Pinching |
| `real2sim_desk_tidy` | Headphones missed stand | Headphones missed stand |
| `rotate_knob` | Grip missed | Grip missed |
| `solve_burr_puzzle` | Post still in frame | Post still in frame |
| `swap_dslr_lens` | 50mm missed dock | 50mm missed dock |
| `wooden_labyrinth` | Insufficient finger support | Pass |

<a id="startup"></a>
## Contact readings at reset

The separate `0.7.0` ([`422d4e2`](https://github.com/zengxiong111/revobench-tron2/commit/422d4e2b936c1392297f8bb1cf22870585fe6c54)) run with the same new `dfb6622` bridge passed **20/32**. The 31 tasks with tracking samples averaged 8.71 mm position RMSE. `folder_store_pen` stopped before the first frame and counted as a failure with missing tracking data. This mean has a different denominator from the main comparison.

1. `folder_store_pen` hit the contact limit at frame zero in the original integration run and an isolated repeat. An independent probe measured 2,998,129.75 N at simulation time zero and 0 N after the first 1 ms step from the reset pose. `carry_dutch_oven` and `cup_hang` also reproduced anomalous initial readings.
2. PhysX steps once on stage attachment before the task sets its initial pose. Pooled activation holds physics at time zero. The first contact read therefore sampled attachment impulses. The `0.7.1` [physics loop](../revobench_tron2/control/plant.py) reads the first completed reset-pose step before advancing again. All contact thresholds are unchanged.
3. After the fix, `folder_store_pen` ran for 507 frames and the pen slipped, as in the baseline. The corrected run covered all 32 tasks from scratch with no selection of the better outcome.

From `0.7.0` to `0.7.1`, `fasten_screw` and `wooden_labyrinth` switched to passing, while `swap_dslr_lens` switched to failing. The folder task failed in both runs. The difference in total passes cannot be attributed solely to the first-step correction.

During the tenth handshake of one initial integration pool, the bridge reported `stale controller stream` before task motion began. The first nine results were retained and a fresh pool resumed at the interrupted task. This connection error is recorded separately from executed trials.

<a id="method"></a>
## Test design and metrics

| Version | revobench-tron2 | tron2-mani-sim | VM sessions |
| --- | --- | --- | --- |
| 0.6.2 | [`ccf8269`](https://github.com/zengxiong111/revobench-tron2/commit/ccf8269248600c4234edf041d8868914beda1539) | [`7edcbe6`](https://github.com/zengxiong111/tron2-mani-sim/commit/7edcbe672e906a745eb73eeb1236f63a3d7a579a) | Cold boot for each task |
| 0.7.1 | [`79a4e56`](https://github.com/zengxiong111/revobench-tron2/commit/79a4e56ba397a512ed65f593d4c6f16c3a48e5d5) | [`dfb6622`](https://github.com/zengxiong111/tron2-mani-sim/commit/dfb6622ce93b32cfc57df6b2e4e453a6e42a556b) | Two single-VM pools, each with 16 sequential independent sessions |

- Both sets used the same host, Isaac Sim 5.1, CPU PhysX (1 ms steps), official dual-arm ServoP, RevoBench `2866d9f` and TRON2-Revo3 `e3b5d03`. The default text was `Revo` and the dice targets were `2 5`. `double_dice_reorient` and `type_text` ran at 30 Hz. The other tasks ran at 60 Hz.
- Both versions include the previous eight-task grasp changes. Each task kept its planar mount and yaw across versions. The physical `base_Link` origin stayed 0.45 m above the table. Revo3 mass, inertia and PACE settings stayed fixed.
- All 33 V2.8.7 controller files in each guest matched the same SHA-256 manifest. The DACH `robot.xml` SHA-256 was `78470cdaa9de98099c71692cd5e2595412a318d203df92fbb81eb15068573681` in both. The pooled version freezes simulation until the controller is ready and holds the initial reference. Both runs sent ServoP frame by frame. Neither used the standalone diagnostic’s ServoJ interpolation.
- The host ran up to three old simulations and two for each newer version concurrently with fresh scenes. Scheduling and contact timing can affect outcomes. The bridge and session management changed together, so this test cannot isolate their individual contributions or establish a change in firmware IK accuracy.

### Calculation

1. Pair `SCENE_RESULT` records by task name. The carton uses `transfer_passed` and requires bilateral support, correct placement and stable release. The remaining tasks use `skill_passed` and must complete their native checks. Each version has a fixed denominator of 32.
2. The [palm feedback code](../revobench_tron2/control/cartesian.py) transforms measured wrists to palms. For `palm_rmse_mm`, compute Euclidean position error per hand and frame, then take the root mean square across both hands and all executed frames. Orientation error is the shortest angle between target and measured rotations. Final errors use the worse hand in the last frame. `policy_rmse_mm` compares against the target before routing, so clearance adjustments also contribute.
3. Each task has equal weight. Round to two decimals only after calculating the statistics. Failures include only frames executed before stopping. Equal frame counts can still include different contacts. The both-passed subset excludes all tasks that changed outcome.

<a id="repeat"></a>
## Reproduction

1. Follow [setup](../README.md#setup) and [simulation](../README.md#simulation) with separate clients, authorized images and dependencies for each pair of commits. Keep the Python builds separate despite their identical version labels. Run each example in Bash in its matching adapter directory. The examples run serially for convenience.
2. In the old environment, run the commands below. Wait for a fresh guest per task and collect the `SCENE_RESULT` lines from the terminal.

```bash
export LC_ALL=C
for scene in "$BENCH"/src/revobench/scenes/*.usda; do
  task=$(basename "$scene" .usda)
  ready=$(mktemp)
  HIL_POOL=0 bash "$MANI/runtime/run_vm.sh" >"$ready" 2>&1 &
  guest=$!
  until grep -q 'Ready. Start' "$ready"; do
    kill -0 "$guest" || { cat "$ready"; exit 1; }
    sleep 0.3
  done
  "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only \
    --arm-mode servop --task "$task" --xml "$MANI/runtime/build/model/xml/robot.xml" || echo "$task failed"
  wait "$guest" || { cat "$ready"; exit 1; }
  rm "$ready"
done
```

3. In the new environment split sorted task names into odd and even rows, one pool per set. Check both `BATCH_RESULT` lines for 16 tasks and `vm_boots` of 1. Failures produce a nonzero exit code. Expect 32 unique task results per version and investigate any missing record.

```bash
export LC_ALL=C HIL_VM_TIMEOUT=2400
scenes=("$BENCH"/src/revobench/scenes/*.usda)
for lane in 0 1; do
  args=()
  for ((i=lane; i<${#scenes[@]}; i+=2)); do
    args+=(--task "$(basename "${scenes[i]}" .usda)")
  done
  "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only \
    --arm-mode servop --vm-runtime "$MANI/runtime" "${args[@]}" || echo "Check lane $lane"
done
```
