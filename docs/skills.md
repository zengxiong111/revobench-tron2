# Automatic skills on TRON2-Revo3

[简体中文](skills.zh-CN.md) · [Back to README](../README.md#skills)

**Experimental.** ServoP is the default for live trials. Of the 31 additional tasks, 13 passed a local ServoP trial. The offline planner accepted 27 trajectories and 7 tasks passed repeated ServoJ trials. The separate `lift_carton` check is documented in the README.

[Run and replay a task](#run) · [Mapping and checks](#mapping) · [Per-task validation](#results)

<a id="run"></a>
## Run and replay a task

Run the commands from the repository root after completing setup in the README. Each clip belongs to one scene.

1. Complete [GUI setup](../README.md#gui). From the adapter directory, select a scene and click Auto skill. The child process runs the native reference in PhysX, then maps measured palm poses and finger angles to TRON2. Object animation comes from that reference. A blocked plan stops before playback. To save a matching GUI clip or check all 31 plans without a VM, use these commands. Choose new output paths.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task double_dice_reorient --faces 2 5 --output ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task double_dice_reorient --replay ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task all
   ```

2. For live dynamics, follow [simulation setup](../README.md#simulation) and start a fresh guest per attempt. With `--xml` in the GUI click Run VM, or run the command below. The CLI also requires the GUI dependencies for the native skills. Replay a clip in its matching scene. A failed trial can produce a partial clip.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --arm-mode servop --physics-only --task double_dice_reorient --xml "$XML" --output ../dice-live.usdc
   ```

3. Check `SCENE_RESULT`. A live pass requires `skill_passed=true`. Use `--arm-mode servoj` to compare joint control. Only preview and ServoJ use `reference_passed` for the full reference run and `ik_passed` for the offline arm plan. Batch preview prints a `SKILL_RESULT` per task. Any failed plan in that batch or a failed controller trial returns a nonzero exit code.

<a id="mapping"></a>
## Mapping and checks

- [Reference](../revobench_tron2/skills/reference.py) provides the starting state. Trials use `--text Revo`, `--faces 2 5`, the first example scramble and 240 forward plus 36 brake frames for the ONNX pen policy. Other inputs require a new check.
- [Trajectory IK](../revobench_tron2/skills/motion.py) uses per-task fixed XY and yaw profiles. Each physical base stays 0.45 m above the table. These profiles replace the manual `--base-y` setting for the 31 skills. The dice grasps and dice rotate together by opposite 30° yaw offsets to avoid wrist discontinuities. Pen spinning uses the right hand only. A 60 Hz plan must meet 0.5 mm and 0.2° maximum palm errors and all 14 URDF arm speed limits. Finger angles are clipped to the assembly bounds. Zero URDF finger velocity fields do not provide usable speed limits.
- [Live execution](../revobench_tron2/skills/live.py) uses the original policy and task checks on independent TRON2 objects, sensors and 42 finger drives. The plant steps at 1 ms. The pen policy uses measured right palm feedback while both arms hold their starting poses.
- [ServoP](../revobench_tron2/control/cartesian.py) reads only the initial reference sample and seeds the simulated joints locally. Each live action supplies world palm poses. The adapter removes the hand mounts and converts both controller tools into `base_Link`. Official V2.8.7 handles online IK and wrist interference. Control runs at 60 Hz except for typing and dice at 30 Hz. An action can outlast the offline reference. Publication confirms delivery to the gateway only. There is no automatic fallback.
- ServoJ uses the full nominal plan and bounded Cartesian corrections at 60 Hz. Typing uses 30 Hz and three frames of arm lookahead. A sequence longer than the plan stops.

<a id="results"></a>
## Per-task validation

### ServoP dynamics

One completed local trial per task, using a fresh VM and default inputs. Some simulations ran concurrently. Results depend on timing and contacts. Failed trials cover only the frames executed. No hardware testing or success-rate estimate.

The initial position error (`initial_palm_mm`) is the worst local seed residual. Position RMSE (`palm_rmse_mm`) covers both hands over sampled frames. Peak position and orientation errors (`palm_peak_mm`, `palm_peak_deg`) compare measured palms with current targets, including tracking lag. The peak columns can refer to different frames. Passing the task does not guarantee precise tracking. The coffee handle trial passed its object checks despite a 72.05° peak palm orientation error.

| Task | Frames | Initial mm | RMSE mm | Peak mm | Peak ° | ServoP outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `carry_dutch_oven` | 1060 | 0.00 | 18.34 | 43.17 | 13.18 | Passed |
| `coffee_handle_turn` | 986 | 0.00 | 35.43 | 176.30 | 72.05 | Passed |
| `cube_reorient` | 183 | 0.00 | 8.90 | 13.22 | 2.54 | Cube slipped |
| `cup_hang` | 1839 | 4.05 | 10.48 | 30.68 | 23.12 | Rack displaced |
| `dj_turntable` | 724 | 0.00 | 15.44 | 47.19 | 10.02 | Passed |
| `double_dice_reorient` | 195 | 0.00 | 19.57 | 33.01 | 34.00 | Passed |
| `fasten_screw` | 1633 | 0.00 | 10.31 | 34.02 | 4.68 | Passed |
| `fold_glasses` | 869 | 0.00 | 15.00 | 38.81 | 6.69 | Grip missed |
| `folder_store_pen` | 2491 | 0.00 | 10.61 | 20.95 | 9.85 | Passed |
| `hammer` | 930 | 0.00 | 22.32 | 54.18 | 23.84 | Hammer slipped |
| `insert_peg` | 165 | 0.00 | 28.20 | 66.83 | 29.06 | Insertion path obstructed |
| `insert_pen` | 1319 | 0.00 | 15.67 | 50.66 | 24.99 | Passed |
| `insert_pipette` | 168 | 0.00 | 14.59 | 30.87 | 24.56 | Insertion path obstructed |
| `install_dimm_power_on` | 282 | 0.00 | 12.40 | 27.60 | 6.32 | Grip missed |
| `kitchen` | 429 | 0.00 | 14.82 | 57.07 | 12.15 | Ingredient slipped |
| `lift_bucket` | 1374 | 0.00 | 11.18 | 39.87 | 8.23 | Lost handle |
| `lift_kettle_lid` | 267 | 0.00 | 18.49 | 59.17 | 17.90 | Grip missed |
| `lift_pot_lid` | 267 | 0.00 | 13.34 | 38.83 | 10.58 | Grip missed |
| `open_stapler` | 267 | 0.00 | 11.35 | 32.33 | 5.96 | Grip missed |
| `pen_spin` | 276 | 0.00 | 8.57 | 13.44 | 2.02 | Passed |
| `plug_charger` | 1358 | 0.00 | 12.87 | 38.79 | 18.42 | Passed |
| `power_drill` | 2607 | 0.00 | 13.56 | 40.47 | 11.22 | Passed |
| `pull_jenga_block` | 500 | 0.00 | 14.69 | 36.81 | 12.60 | Arm limit |
| `real2sim_desk_tidy` | 259 | 0.00 | 16.92 | 41.19 | 9.38 | Paper slipped |
| `rotate_knob` | 465 | 0.00 | 7.96 | 20.90 | 6.78 | Grip missed |
| `solve_burr_puzzle` | 323 | 0.00 | 25.03 | 51.07 | 31.99 | Lost grip on bar |
| `sop_lab_pipetting` | 1075 | 0.00 | 9.55 | 26.53 | 3.64 | Passed |
| `stack_blocks` | 1712 | 0.00 | 12.41 | 34.18 | 8.25 | Passed |
| `swap_dslr_lens` | 672 | 50.69 | 26.89 | 66.21 | 25.61 | 50mm still locked |
| `type_text` | 522 | 0.00 | 11.18 | 26.05 | 5.47 | Passed |
| `wooden_labyrinth` | 1659 | 0.00 | 17.83 | 33.80 | 10.21 | Insufficient finger support |

### Offline preview and ServoJ

An independent URDF forward-kinematics check covered 35,502 frames across the 27 accepted plans. The largest planned palm errors were 0.0915 mm and 0.0214° rounded up. Physical tracking can deviate more. The pen trial checks retention and stall over 276 frames. It has no minimum revolution count.

Each row shows reference frames, peak planned palm errors, peak arm speed divided by its limit, largest finger angle clipped in the preview, completed controller frames and the observed controller outcome. The table gives one trial per task. The screw sequence completed in 1,639 and 1,632 frames across two trials. Values are rounded to three decimals. A dash means the controller was blocked. Results are local observations, with no success-rate estimate or hardware validation.

| Task | Ref. frames | mm | ° | Speed ratio | Clip (rad) | VM frames | VM outcome |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `carry_dutch_oven` | 1060 | 0.000 | 0.000 | 0.053 | 0.231 | 626 | Lift failed |
| `coffee_handle_turn` | 986 | 0.000 | 0.000 | 0.164 | 0.000 | 605 | Handle slipped |
| `cube_reorient` | 768 | 0.000 | 0.000 | 0.143 | 0.583 | 303 | Cube slipped |
| `cup_hang` | 3014 | 275.831 | 68.846 | 10.738 | 0.000 | - | IK blocked, skipped |
| `dj_turntable` | 724 | 0.024 | 0.014 | 0.161 | 0.000 | 724 | Passed |
| `double_dice_reorient` | 195 | 0.000 | 0.000 | 0.165 | 0.000 | 195 | Passed |
| `fasten_screw` | 1662 | 0.000 | 0.000 | 0.035 | 0.016 | 1639 | Passed |
| `fold_glasses` | 1321 | 0.000 | 0.000 | 0.063 | 0.000 | 869 | Grip missed |
| `folder_store_pen` | 2491 | 0.000 | 0.000 | 0.053 | 0.013 | 2491 | Passed |
| `hammer` | 1406 | 12.759 | 6.742 | 0.314 | 0.065 | - | IK blocked, skipped |
| `insert_peg` | 1105 | 0.001 | 0.000 | 0.118 | 0.000 | 169 | Insertion path obstructed |
| `insert_pen` | 1319 | 0.000 | 0.000 | 0.060 | 0.006 | 488 | Pen slipped |
| `insert_pipette` | 1007 | 0.001 | 0.000 | 0.091 | 0.000 | 202 | Insertion path obstructed |
| `install_dimm_power_on` | 1210 | 0.000 | 0.000 | 0.046 | 0.012 | 282 | Grip missed |
| `kitchen` | 2820 | 0.000 | 0.000 | 0.080 | 0.000 | 429 | Ingredient slipped |
| `lift_bucket` | 1374 | 0.000 | 0.000 | 0.060 | 0.007 | 803 | Contact limit exceeded |
| `lift_kettle_lid` | 697 | 0.001 | 0.000 | 0.053 | 0.000 | 267 | Grip missed |
| `lift_pot_lid` | 708 | 0.000 | 0.000 | 0.054 | 0.000 | 267 | Grip missed |
| `open_stapler` | 713 | 0.001 | 0.000 | 0.132 | 0.000 | 267 | Grip missed |
| `pen_spin` | 276 | 0.000 | 0.000 | 0.000 | 0.004 | 276 | Passed |
| `plug_charger` | 1358 | 0.000 | 0.000 | 0.077 | 0.015 | 348 | Grip missed |
| `power_drill` | 2607 | 0.001 | 0.001 | 0.035 | 0.012 | 2607 | Passed |
| `pull_jenga_block` | 1670 | 0.000 | 0.000 | 0.086 | 0.000 | 500 | Arm limit |
| `real2sim_desk_tidy` | 3083 | 21.030 | 1.388 | 1.420 | 1.716 | - | IK blocked, skipped |
| `rotate_knob` | 765 | 0.000 | 0.000 | 0.040 | 0.000 | 465 | Grip missed |
| `solve_burr_puzzle` | 2945 | 0.022 | 0.010 | 0.093 | 0.000 | 323 | Lost grip on bar |
| `sop_lab_pipetting` | 1087 | 0.000 | 0.000 | 0.034 | 0.008 | 459 | Tool not held clear of stand |
| `stack_blocks` | 1712 | 0.000 | 0.000 | 0.050 | 0.011 | 1712 | Passed |
| `swap_dslr_lens` | 2241 | 124.123 | 27.761 | 1.515 | 0.004 | - | IK blocked, skipped |
| `type_text` | 522 | 0.091 | 0.021 | 0.169 | 0.000 | 205 | Key mismatch at character 1 |
| `wooden_labyrinth` | 2400 | 0.002 | 0.001 | 0.099 | 0.006 | 620 | Board slipped |
