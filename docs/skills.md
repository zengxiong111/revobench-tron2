# Automatic skills on TRON2-Revo3

[简体中文](skills.zh-CN.md) · [Back to README](../README.md#skills)

**Experimental.** The adapter runs the original action sequences for all 31 additional scenes. With the pinned assets, 27 passed arm trajectory checks and 7 passed the TRON2 controller checks. All 7 passed a second trial with a fresh VM. The remaining 20 controller trials failed and 4 plans were blocked before execution. The existing `lift_carton` path is separate.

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
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only --task double_dice_reorient --xml "$XML" --output ../dice-live.usdc
   ```

3. Inspect `SCENE_RESULT`. Only `skill_passed=true` indicates that the live sequence finished its native checks. `reference_passed` describes the original robot and `ik_passed` covers TRON2 palm errors and arm velocity. Batch mode prints `SKILL_RESULT` per task and exits nonzero if any plan fails. A controller failure also exits nonzero.

<a id="mapping"></a>
## Mapping and checks

- [Reference](../revobench_tron2/skills/reference.py) runs all actions in order, with `--text Revo`, `--faces 2 5`, the first example scramble and 240 forward plus 36 brake frames for the ONNX pen policy. Other inputs require a new check.
- [Trajectory IK](../revobench_tron2/skills/motion.py) uses per-task fixed XY and yaw profiles. Each physical base stays 0.45 m above the table. These profiles replace the manual `--base-y` setting for the 31 skills. The dice grasps and dice rotate together by opposite 30° yaw offsets to avoid wrist discontinuities. Pen spinning uses the right hand only. A 60 Hz plan must meet 0.5 mm and 0.2° maximum palm errors and all 14 URDF arm speed limits. Finger angles are clipped to the assembly bounds. Zero URDF finger velocity fields do not provide usable speed limits.
- [Controller](../revobench_tron2/skills/live.py) reruns the task against independent TRON2 bodies, objects and contacts. It sends nominal arm commands with bounded Cartesian corrections through ServoJ and sends live finger targets to 42 PACE drives. The 1 ms plant measures contact impulses and robot state. Commands run at 60 Hz except typing at 30 Hz with three frames of arm lookahead. Trials start at the planned pose or grasp. Pen observations follow the measured right palm. The live sequence stops if it outlasts the plan. Variable action lengths, softened contacts and tracking lag can change the outcome.

<a id="results"></a>
## Per-task validation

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
