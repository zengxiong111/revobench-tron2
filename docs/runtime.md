# ServoP tracking on 32 TRON2-Revo3 tasks

[简体中文](runtime.zh-CN.md) · [Setup](../README.md#simulation) · [Baseline](servo-comparison.md)

The adapter completed 32 live tasks on each version. Full passes changed from **21/32 (65.63%)** to **22/32 (68.75%)**. The table pairs the saved 0.7.1 results with a fresh 0.8.0 run.

[Results](#summary) · [Paired task results](#tasks) · [Controller FK and PhysX](#feedback) · [Test setup and limitations](#method)

<a id="summary"></a>
## Results

| Metric | 0.7.1 | 0.8.0 | Change |
| --- | ---: | ---: | ---: |
| Pass rate | 65.63% | 68.75% | +3.125 pp |
| Mean palm RMSE, mm | 9.115 | 8.337 | -0.778 |
| Mean palm RMSE on passes in both runs (21), mm | 8.922 | 8.438 | -0.484 |
| Mean palm RMSE with equal frame counts (20), mm | 9.508 | 9.075 | -0.433 |
| Mean policy RMSE, mm | 11.073 | 10.380 | -0.693 |
| Mean peak position error, mm | 30.660 | 26.677 | -3.983 |
| Mean peak rotation error, ° | 11.530 | 9.392 | -2.138 |
| Mean final position error, mm | 7.187 | 7.423 | +0.237 |

- Newly passed tasks were `folder_store_pen`.
- Every previous pass held.
- Palm RMSE fell in 28 tasks. For `cube_reorient` RMSE fell from 16.68 to 1.69 mm and the cube slipped in both runs. The measurement window changed from 194 to 501 frames. Read its lower RMSE alongside the failure and the longer trajectory.
- `real2sim_desk_tidy` stopped earlier. The baseline missed the headphone stand at frame 3233. At frame 1610 in 0.8.0, the right palm still missed the routed grip target by 59.28 mm and 8.82° after 24 hold frames. `pull_jenga_block` also ended earlier, at the arm limit instead of the pinch arrival check.
- The higher mean final error is driven by desk tidying. Its last frame changed from 0.03 to 59.28 mm. Without that task the mean final error across the other 31 fell from 7.42 to 5.75 mm.
- Excluding only `cube_reorient`, the other 31 tasks averaged 8.871 → 8.551 mm. This sensitivity check uses the same 31 names in both runs.
- Each task has equal weight. A single run per version measures catalog coverage. It cannot establish repeatability or attribute a difference to firmware IK.

<a id="tasks"></a>
## Paired task results

Columns run from 0.7.1 to 0.8.0. P means passed, F means failed. Peaks cover both hands. The last column gives both stop reasons. A dash means the task passed.

| Task | Result | Frames | RMSE (mm) | Peak (mm) | Peak (°) | Stop reason |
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
## Controller FK and PhysX

In 0.8.0 the [feedback code](../revobench_tron2/control/cartesian.py) converts the measured world palms to default TCPs in `base_Link`. Each pair uses both hands and the same TCP convention as the official ServoP command.

1. Read `FeedbackSnapshot` and keep each new `fk_seq` once. Ignore startup samples, repeats and samples received more than 50 ms before observation.
2. Estimate host FK receipt time using `host_rx_ns` and `fk_age_ms`. Pick the closer of the previous and current observation. Compare its command and measured TCP with the official FK.
3. Compute position RMSE on those pairs. Timing includes transport and controller lag. These two distances do not add up to the all-frame palm error. The baseline has no paired FK measurements.

Across 8570 paired observations the task means were **8.358 mm** for command to FK and **1.707 mm** for FK to PhysX. The last column is the largest absolute host time difference per task.

| Task | Pairs | Command ↔ FK (mm) | FK ↔ PhysX (mm) | Max gap (ms) |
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
## Test setup and limitations

| Version | revobench-tron2 | tron2-mani-sim |
| --- | --- | --- |
| 0.7.1 | [`79a4e56`](https://github.com/zengxiong111/revobench-tron2/commit/79a4e56ba397a512ed65f593d4c6f16c3a48e5d5) | [`dfb6622`](https://github.com/zengxiong111/tron2-mani-sim/commit/dfb6622ce93b32cfc57df6b2e4e453a6e42a556b) |
| 0.8.0 | [`d826b63`](https://github.com/zengxiong111/revobench-tron2/commit/d826b63ebb330fc3b3350e80bbb854654efb7d52) | [`26ad999`](https://github.com/zengxiong111/tron2-mani-sim/commit/26ad9991ed3a054e03369f7619204be5ba1f187a) |

- Both runs used Isaac Sim 5.1 CPU PhysX with 1 ms steps on the same host, RevoBench `2866d9f`, TRON2-Revo3 `e3b5d03` and official V2.8.7 ServoP. Defaults were `Revo` and `2 5`. Only `double_dice_reorient` and `type_text` used 30 Hz. All others used 60 Hz.
- The same 33 controller files matched the manifest in both images. The DACH `robot.xml` SHA-256 was `78470cdaa9de98099c71692cd5e2595412a318d203df92fbb81eb15068573681`. The authored mass, center of mass and inertia fields matched across all 59 rigid bodies. All 42 finger drives retained PACE stiffness, damping, torque limits and armature. Mounts stayed fixed per task with `base_Link` 0.45 m above the tabletop.
- For `lift_carton` use `transfer_passed`. For other tasks use `skill_passed`. Position RMSE is the root mean square of the routed palm target distance over both hands and all executed frames. Policy RMSE uses the request before routing. Rotation error is the shortest angle. The final position error uses the worse hand. Failures stop contributing at termination. Even equal frame counts may cover different contacts.
- Each run used two staggered processes with 16 sequential tasks per process. In 0.8.0 there were 2 VM boots, 0 controller faults, 0 retries and 0 incomplete tasks. `discarded_wall_steps` totaled 758078 expired 1 ms wall-clock slots under the 12-step catch-up cap. PhysX time advanced only on simulated steps.

### Reproduction

1. Complete [simulation setup](../README.md#simulation). In the adapter root use Bash with `BENCH`, `TRON`, `MANI` and `ISAAC_PYTHON` set. In two terminals set `lane=0` and `lane=1` respectively. Start the second after the first has initialized PhysX.
2. Run the block in each terminal. Check 16 `SCENE_RESULT` records and one `BATCH_RESULT` per process. A task failure gives a nonzero exit even after the whole batch finishes.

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

The comparison uses the default managed loop. A separate `--embedded` run of `double_dice_reorient` passed in 196 frames with 15.76 mm palm RMSE and 67 FK pairs. This smoke test uses different timing and is excluded from all tables.
