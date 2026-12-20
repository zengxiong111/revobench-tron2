# revobench-tron2

[简体中文](README.zh-CN.md) · An independent adapter for TRON2 with two Revo3 hands. Use the native RevoBench GUI to switch between 32 scenes, move either hand, view tactile data and three cameras, and run the default `lift_carton` transfer in Isaac Sim with the TRON2-Mani-Sim V2.8.7 controller. The experimental adapter for 31 additional tasks is described below.

[Setup](#setup) · [Interactive GUI](#gui) · [Automatic skills](#skills) · [Preview](#preview) · [Simulation](#simulation) · [Control](#control) · [Validation](#validation) · [Limits](#limits)

<a id="setup"></a>
## Setup

Use Ubuntu with Git and Python 3.12 for preview. For dynamics, use a separate Isaac Sim 5.1 Python 3.11 environment. Keep the external repositories available at the same paths.

| Source | Pinned revision | Input |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | Studio, scenes, skills, policies and physics |
| [TRON2-Revo3](https://github.com/ENDLESS0321/tron2_revo3_description/tree/e3b5d03b5b255f5f1011df10fee51afa5fd876d1) | `e3b5d03` | `assets/assembly.urdf`, meshes and PACE gains |
| [TRON2-Mani-Sim](https://github.com/zengxiong111/tron2-mani-sim/tree/7edcbe672e906a745eb73eeb1236f63a3d7a579a) | `7edcbe6` | `tron2_sim` 0.2.0, motor model and VM launcher |

1. Clone into a new working directory. Keep this shell open for the following commands.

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

2. Optionally install the standalone preview CLI and run the offline tests. The local controller package must be included in the install command.

   ```bash
   python3.12 -m venv ../preview
   ../preview/bin/python -m pip install "$MANI" '.[preview]'
   ../preview/bin/python -B -m unittest -v
   ```

<a id="gui"></a>
## Interactive GUI

1. Use an Ubuntu desktop with an NVIDIA RTX GPU. Follow the [upstream environment setup](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/README.md) for Python 3.11, Isaac Sim 5.1, Isaac Lab 2.3.2 and PyTorch 2.7.0 CUDA 12.8. Keep the standalone preview's `usd-core` out of this environment. Return to the adapter directory and substitute your interpreter path. Installation fetches the pinned RevoSim `c862db2`. Browsing and manual control need no controller firmware.

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   "$ISAAC_PYTHON" -m pip install "$MANI" "$BENCH" '.[gui]'
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task lift_carton
   ```

2. Choose a scene on the right. Changing scenes resets both hands, cancels the active action and rebuilds the tactile targets. Click the left or right half of a control to decrease or increase its value, or drag horizontally. Allow time for first-use tactile and self-collision initialization.

| Panel | Operation |
| --- | --- |
| Scene / Reset | Switch among 32 scenes or restore the initial pose. Reset also restores the manual base pose. |
| Direct Control | Select L/R, default right. XYZ steps by 2 mm, Rx/Ry/Rz by 1°, and each finger flexes MCP, PIP and DIP together by 2°. Joint limits, unreachable targets and new self-collisions between nonadjacent links restrict motion. |
| Cameras | Head 640×480 and two wrists 320×320 each. Cameras follow the URDF color optical frames. Rendering pauses at idle and refreshes on motion or scene changes. |
| Tactile | Pick an object or paired parts under Tactile Target. Click any of ten marker or depth views for peak depth. Click a pressure sample or drag Sample for channel details. |
| Touch carton | In `lift_carton`, switch directly to the contact preview with 4 mm inward motion per palm. Watch Tactile and press Reset to compare open-hand readings. |
| Auto skill / Run VM | In the other 31 scenes, generate a kinematic preview or run a separate controller trial. See [automatic skills](#skills). |

3. For measured playback or controlled transfer, complete the relevant [simulation](#simulation) prerequisites. The first command opens a recording and the second enables the controller action. Choose one or combine `--replay` and `--xml`.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --replay ../lift_carton.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --xml "$XML"
   ```

   - Click Replay to play or pause. Take over the current pose with manual controls or press Reset to stop. Carton recordings must match the viewer base. Other skill clips restore their own planar mount.
   - Start a fresh guest and wait for readiness before every Run & play. A background PhysX process executes the transfer from the default pre-grasp and automatically plays the measured result. Reset cancels the run. The temporary replay is removed on close. Use `--mode run` for a persistent export.

### GUI validation

Run this command on the desktop. It checks rendered camera frames, 22 hand controls, tactile contact and reset, default target switching across all 32 scenes, and automatic dice playback and reset. It prints `GUI_CHECK passed` and exits. Add `--replay ../lift_carton.usdc` to check playback and pause on the default transfer.

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --check-gui
```

<a id="skills"></a>
## Automatic skills

**Experimental.** The adapter runs the original action sequences for all 31 additional scenes. With the pinned assets, 27 passed arm trajectory checks and 7 passed the TRON2 controller checks. All 7 passed a second trial with a fresh VM. The remaining 20 controller trials failed and 4 plans were blocked before execution. The existing `lift_carton` path is separate.

### Run a task

1. Complete [GUI setup](#gui). From the adapter directory, select a scene and click Auto skill. The child process runs the native reference in PhysX, then maps measured palm poses and finger angles to TRON2. Object animation comes from that reference. A blocked plan stops before playback. To save a matching GUI clip or check all 31 plans without a VM, use these commands. Choose new output paths.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task double_dice_reorient --faces 2 5 --output ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task double_dice_reorient --replay ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task all
   ```

2. For live dynamics, follow [simulation setup](#simulation) and start a fresh guest per attempt. With `--xml` in the GUI click Run VM, or run the command below. The CLI also requires the GUI dependencies for the native skills. Replay a clip in its matching scene. A failed trial can produce a partial clip.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only --task double_dice_reorient --xml "$XML" --output ../dice-live.usdc
   ```

3. Inspect `SCENE_RESULT`. Only `skill_passed=true` indicates that the live sequence finished its native checks. `reference_passed` describes the original robot and `ik_passed` covers TRON2 palm errors and arm velocity. Batch mode prints `SKILL_RESULT` per task and exits nonzero if any plan fails. A controller failure also exits nonzero.

### Mapping and checks

- [Reference](tron2_skills.py) runs all actions in order, with `--text Revo`, `--faces 2 5`, the first example scramble and 240 forward plus 36 brake frames for the ONNX pen policy. Other inputs require a new check.
- [Trajectory IK](tron2_motion.py) uses per-task fixed XY and yaw profiles. Each physical base stays 0.45 m above the table. These profiles replace the manual `--base-y` setting for the 31 skills. The dice grasps and dice rotate together by opposite 30° yaw offsets to avoid wrist discontinuities. Pen spinning uses the right hand only. A 60 Hz plan must meet 0.5 mm and 0.2° maximum palm errors and all 14 URDF arm speed limits. Finger angles are clipped to the assembly bounds. Zero URDF finger velocity fields do not provide usable speed limits.
- [Controller](tron2_live.py) reruns the task against independent TRON2 bodies, objects and contacts. It sends nominal arm commands with bounded Cartesian corrections through ServoJ and sends live finger targets to 42 PACE drives. The 1 ms plant measures contact impulses and robot state. Commands run at 60 Hz except typing at 30 Hz with three frames of arm lookahead. Trials start at the planned pose or grasp. Pen observations follow the measured right palm. The live sequence stops if it outlasts the plan. Variable action lengths, softened contacts and tracking lag can change the outcome.

### Per-task validation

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

<a id="preview"></a>
## Preview

1. From the adapter directory, choose a filename stem under `$BENCH/src/revobench/scenes`. Preview needs no firmware or Isaac Sim.

   ```bash
   ../preview/bin/revobench-tron2 "$BENCH" "$TRON" --task insert_pen --output ../preview.usdc
   ```

2. Open the USD in a viewer. The overlay disables `/World/Robot`, adds `/TRON2` and references the original scene by absolute path. Choose a new output filename for each run. Rebuild after moving the scene checkout.

<a id="simulation"></a>
## Simulation

1. Follow [Ubuntu quick start](https://github.com/zengxiong111/tron2-mani-sim/tree/7edcbe672e906a745eb73eeb1236f63a3d7a579a#ubuntu-quick-start) in the pinned controller checkout through `runtime/prepare.py`. This requires QEMU and an authorized V2.8.7 firmware archive. Set `ISAAC_PYTHON` to the absolute path of the Isaac Sim interpreter. Install without the preview extra because Isaac Sim supplies USD. The smoke test checks ten 1 ms steps without a VM.

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   export XML="$MANI/runtime/build/model/xml/robot.xml"
   "$ISAAC_PYTHON" -m pip install "$MANI" . scipy==1.15.3 trimesh==4.5.1
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode smoke --xml "$XML"
   ```

2. In a second terminal in the adapter directory, start a fresh isolated guest for each run. Wait for `Ready. Start the simulation client`. Only one client can use the guest. The loopback ports default to 28477 and 28479.

   ```bash
   bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

3. In the first terminal, run the default transfer. Inspect `SCENE_RESULT` and play the timeline in the exported USD. Omit `--output` to skip replay generation. For alternative ports, match `--state-port` and `--control-port` to the guest's `HIL_STATE_PORT` and `HIL_CONTROL_PORT`.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --xml "$XML" --output ../lift_carton.usdc
   ```

<a id="control"></a>
## Control

| Component | Behavior |
| --- | --- |
| [IK](check_carton_ik.py) | Reads the original palm targets and solves both TRON2 arms. The physical `base_Link` is exactly 0.45 m above the table. Default table, base and URDF root Z are 0.8225, 1.2725 and 0.07215 m using `world_to_base`. X is 0 m, `--base-y` defaults to −0.08 m and yaw is +90°. |
| [Assembly](tron2_usd.py) | Collapses fixed links into 59 rigid bodies. Uses convex hulls, the RevoBench table and a free carton. The 42 finger drives hold the task's TOUCH angles with right-hand PACE gains mirrored to the left. |
| [Motor loop](tron2_controller.py) | [CPU PhysX](revobench_plant.py) sends 14 arm and 2 head states by name. ServoJ commands both arms at 60 Hz. The bridge targets 300 Hz exchanges and updates motor effort every 1 ms of simulation. |
| [Transfer](tron2_task.py) | Starts at pre-grasp, closes for 90 samples, follows a 301-sample arc of +0.12 m in X, releases over 91 samples and observes 120 more samples with hands open. Checks arm limits and speed before execution. Replay stores measured body poses. |

<a id="validation"></a>
## Validation

Fourteen offline tests passed with both asset paths set, including composition of all 32 scenes. Three separate default runs passed the adapted [carton checks](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py) on Isaac Sim 5.1. Timing and contact forces vary by host.

| Check | Requirement | Observed |
| --- | --- | --- |
| Bilateral support | ≥30 samples with carton Z >0.9025 m and summed fingertip force >0.3 N on each hand | 96, 96 and 95 |
| Placement | XY error <25 mm, footprint inside mat, rotation <0.05 rad, height error ≤10 mm | 10.97, 11.32 and 11.80 mm, all inside, rotation <0.009 rad |
| Release | 120 samples with drift <3 mm, absolute quaternion dot ≥cos(0.02), each hand <0.05 N | All passed, measured drift 0 mm |
| Arm tracking | Peak error <0.03 rad in the last 0.2 s of a 1 s hold | <0.0083 rad, trajectory RMSE ≈0.0104 rad |

`transfer_passed` combines the first three checks. A failed transfer or tracking check exits with an error. For an isolated 16-channel diagnostic, launch a fresh guest and run the following MoveJ and ServoJ test without hands or objects.

```bash
"$ISAAC_PYTHON" -B run_carton_controller.py "$BENCH" "$TRON" "$XML"
```

<a id="limits"></a>
## Limits

- The default carton transfer uses an independent launcher, fixed target and open-arm hold. It omits the upstream home approach, return, online carton correction and randomized goals. The results reflect local validation only. They carry no official benchmark score.
- The GUI uses the pinned RevoSim MT layout of 519 surface samples and 451 channels per hand. The assembly's 534 marker positions per hand are a different layout. GUI depth and pressure come from geometric contact. The transfer check uses ten separate PhysX fingertip force sensors.
- Manual control is kinematic and objects stay fixed. Camera intrinsics are viewer defaults. Full trajectory clearance, physical camera calibration and hardware execution remain unverified. Use only in simulation.
- Adapter code is under [Apache-2.0](LICENSE). See [NOTICE](NOTICE). External assets, firmware and simulators retain their own terms and are excluded from this repository.
