# revobench-tron2

[简体中文](README.zh-CN.md) · Run RevoBench with TRON2 and two Revo3 hands. This independent adapter supports all 32 scenes, manual control, tactile sensing and three camera views.

[Setup](#setup) · [Interactive GUI](#gui) · [Automatic skills](#skills) · [Preview](#preview) · [Simulation](#simulation) · [Control](#control) · [Validation](#validation) · [Limits](#limits) · [Repository layout](#layout)

<a id="setup"></a>
## Setup

Use Ubuntu with Git and Python 3.12 for preview. For dynamics, use a separate Isaac Sim 5.1 Python 3.11 environment. Keep the external repositories available at the same paths.

| Source | Pinned revision | Input |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | Studio, scenes, skills, policies and physics |
| [TRON2-Revo3](https://github.com/ENDLESS0321/tron2_revo3_description/tree/e3b5d03b5b255f5f1011df10fee51afa5fd876d1) | `e3b5d03` | `assets/assembly.urdf`, meshes and PACE gains |
| [TRON2-Mani-Sim](https://github.com/zengxiong111/tron2-mani-sim/tree/26ad9991ed3a054e03369f7619204be5ba1f187a) | `26ad999` | `tron2_sim` 0.2.0, motor model and VM launcher |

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
   git -C "$MANI" checkout --detach 26ad9991ed3a054e03369f7619204be5ba1f187a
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
   - Before Run & play, wait for a fresh guest or use a reusable guest with `--pool-guest`. A background PhysX process executes the transfer from the default pre-grasp and automatically plays the measured result. Reset cancels the run. The temporary replay is removed on close. Use `--mode run` for a persistent export.

### GUI validation

Run this command on the desktop. It checks rendered camera frames, 22 hand controls, tactile contact and reset, default target switching across all 32 scenes, and automatic dice playback and reset. It prints `GUI_CHECK passed` and exits. Add `--replay ../lift_carton.usdc` to check playback and pause on the default transfer. Add `--xml "$XML" --pool-guest` with an idle pool guest to check live dice feedback and playback.

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --check-gui
```

<a id="skills"></a>
## Automatic skills

Live VM runs default to official **ServoP** with TRON2-Mani-Sim V2.8.7 for all 32 scenes. Start with the dice task. See the skill guide for separate ServoP, ServoJ and preview results.

The [32-task ServoP comparison](docs/runtime.md) pairs `0.7.1` with `0.8.0`. Passes were **21/32 → 22/32** and mean palm position RMSE was **9.12 → 8.34 mm**. Each task ran once per version. Early stops change the measured frame window. See the [earlier session comparison](docs/servo-comparison.md) for `0.6.2`.

The [eight-task grasp retest](docs/grasps.md) in `0.6.2` used official ServoP with unchanged Revo3 mass, inertia and PACE drives. Full passes were 12/24 → 14/24, including 0/9 → 3/9 for the three revised tasks. Mean position RMSE was 9.07 → 8.85 mm against commands and 14.69 → 13.92 mm against policy requests.

The [nine ServoP retests](docs/skills.md#arrival) in `0.5.1` cover the previously timed-out grasps. First arrivals passed in 9/9 tasks and 1/9 passed the full native check. Three were within both tolerances of the original policy at that decision. Mean position RMSE against commanded palms changed from 14.19 to 9.59 mm. Including two additional trials per task, 3/27 runs completed, all kettle lid lifts. These results are separate from the full suite below.

The [eight-task failure analysis](docs/postgrip.md) compares the original robot and TRON2 after the palm checks passed. It covers grasp contact, wrist limits and native planning failures. The experimental finger drive settings were used only for diagnosis.

The earlier [32-task comparison](docs/skills.md#results) records 14/32 passes on `793f09a` with gravity compensation, pre-grasp checks and fixture avoidance, versus 14/32 on `970cf28`. Mean per-task palm position RMSE changed from 15.50 to 10.58 mm. Each figure covers one trial per task, including partial runs. A separate retest passed after slowing peg insertion. The comparison retains the original trial.

| Action | What to expect |
| --- | --- |
| Auto skill | Generate a TRON2 motion preview from the native physics reference. No VM is required. |
| Run VM | Use a fresh or pooled guest. Re-run the skill with live TRON2 feedback and check `skill_passed`. |

[Run and replay a skill](docs/skills.md#run) · [Earlier ServoP baseline](docs/skills.md#results)

<a id="preview"></a>
## Preview

1. From the adapter directory, choose a filename stem under `$BENCH/src/revobench/scenes`. Preview needs no firmware or Isaac Sim.

   ```bash
   ../preview/bin/revobench-tron2 "$BENCH" "$TRON" --task insert_pen --output ../preview.usdc
   ```

2. Open the USD in a viewer. The overlay disables `/World/Robot`, adds `/TRON2` and references the original scene by absolute path. Choose a new output filename for each run. Rebuild after moving the scene checkout.

<a id="simulation"></a>
## Simulation

### Prepare the fixed-base DACH model

Use the pinned controller checkout. Both versions identify as `0.2.0`. For an upgrade, force-reinstall the Python client as shown below and rebuild the Arm image. Move any existing `runtime/build/guest` outside the repositories first. From `$MANI` run `python runtime/prepare.py --part arm --firmware <archive>` with the authorized archive path. A fresh checkout needs the full preparation in step 1. The adapter checks all 16 motor names and torque limits. The mobile DAM model requires a different base and is unsupported here.

1. Follow [Ubuntu quick start](https://github.com/zengxiong111/tron2-mani-sim/tree/26ad9991ed3a054e03369f7619204be5ba1f187a#ubuntu-quick-start) in the pinned controller checkout through `runtime/prepare.py`. This requires QEMU and an authorized V2.8.7 firmware archive. Set `ISAAC_PYTHON` to the absolute path of the Isaac Sim interpreter. Install without the preview extra because Isaac Sim supplies USD. The smoke test checks ten 1 ms steps without a VM.

   ```bash
   export ISAAC_PYTHON=/path/to/isaac-environment/bin/python
   export XML="$MANI/runtime/build/model/xml/robot.xml"
   "$ISAAC_PYTHON" -m pip install --force-reinstall --no-deps "$MANI"
   "$ISAAC_PYTHON" -m pip install . scipy==1.15.3 trimesh==4.5.1
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode smoke --xml "$XML"
   ```

### Automatic VM reuse for CLI runs

After setup, choose one launch mode. For live batches, run the following command in the adapter directory with the GUI dependencies installed. `--vm-runtime` allocates its own ports, defaults to the prepared DACH XML and closes the VM on exit.

```bash
"$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --physics-only \
  --vm-runtime "$MANI/runtime" --task lift_carton --task lift_pot_lid --output-dir ../paired-run
```

- Supply `--task` in execution order. `--repeat 2` repeats the list twice. `--task all` selects all 32 scenes in name order. Omit `--output-dir` to skip recordings or provide a new directory for numbered clips.
- Each task starts on a fresh stage. `ResetSpec` validates the stationary arm and head pose before the first motor step. The default `VMPool.acquire` loop advances at most 12 physics steps per exchange. Add `--embedded` to the command above for `EmbeddedSession`. RevoBench then advances exactly one 1 ms step between callbacks, which can run more slowly on emulated Arm.
- Managed ServoP reports `runtime_health`, `fk_samples`, `command_fk_rmse_mm` and `fk_physx_rmse_mm`. FK samples are asynchronous. External guests retain palm tracking metrics only. See [measurement details](docs/runtime.md#feedback).
- Each `SCENE_RESULT` records `status` and `controller_attempts`. A managed communication fault permits one retry on a fresh stage. Task failures and explicit rejections stay final. `BATCH_RESULT` includes `vm_boots`, `controller_faults` and `incomplete`. Failed or incomplete tasks give a nonzero exit. Setup errors can interrupt the batch.
- `HIL_VM_TIMEOUT` limits the entire guest lifetime, default 1800 s. Set a longer timeout before long batches.

### Reusable guest for the GUI or CLI

1. Start a guest once in a second terminal from the adapter directory. Wait for the readiness message.

   ```bash
   HIL_POOL=1 bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

2. In the first terminal run the GUI below. Each Run VM or Run & play uses a separate session. The same `--pool-guest` option works with `--mode run` and `--xml`. Connect one client at a time. Stop the idle launcher with Ctrl+C when finished.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --xml "$XML" --pool-guest
   ```

### Single-use guest

1. In a second terminal in the adapter directory, start a fresh isolated guest for each run. Wait for `Ready. Start the simulation client`. Only one client can use the guest. The loopback ports default to 28477 and 28479.

   ```bash
   bash ../tron2-mani-sim/runtime/run_vm.sh
   ```

2. In the first terminal, run the default transfer. Inspect `SCENE_RESULT` and play the timeline in the exported USD. Omit `--output` to skip replay generation. For alternative ports, match `--state-port` and `--control-port` to the guest's `HIL_STATE_PORT` and `HIL_CONTROL_PORT`.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode run --arm-mode servop --xml "$XML" --output ../lift_carton.usdc
   ```

<a id="control"></a>
## Control

| Component | Behavior |
| --- | --- |
| [IK](revobench_tron2/kinematics.py) | Local IK initializes the simulated arms for ServoP. Preview and ServoJ also solve the full trajectory. The physical `base_Link` is exactly 0.45 m above the table. Default table, base and URDF root Z are 0.8225, 1.2725 and 0.07215 m using `world_to_base`. X is 0 m, `--base-y` defaults to −0.08 m and yaw is +90°. |
| [Assembly](revobench_tron2/assembly.py) | Collapses fixed links into 59 rigid bodies. Uses convex hulls, the RevoBench table and a free carton. The 42 finger drives hold the task's TOUCH angles with right-hand PACE gains mirrored to the left. |
| [Motor loop](revobench_tron2/control/controller.py) | [CPU PhysX](revobench_tron2/control/plant.py) sends 14 arm and 2 head states by name. The [ServoP adapter](revobench_tron2/control/cartesian.py) commands both arms at 60 Hz for the carton. The bridge targets 300 Hz exchanges and updates motor effort every 1 ms of simulation. |
| [Transfer](revobench_tron2/skills/carton.py) | Starts at pre-grasp, closes for 90 samples, follows a 301-sample arc of +0.12 m in X, releases over 91 samples and observes 120 more samples with hands open. ServoP uses a Cartesian path. ServoJ checks arm limits and speed before execution. Replay stores measured body poses. |

With `--mode run` or `--mode gui`, choose `--arm-mode servop` (default) or `--arm-mode servoj`. The GUI forwards the selection to Run VM and Run & play. There is no automatic fallback. Auto skill and `--mode skill` remain offline previews.

The adapter sends the default DACH controller end effector in `base_Link`, left then right, as `x y z qw qx qy qz` in metres and unit quaternions. It removes the URDF wrist-to-palm mount and applies the firmware wrist-to-flange and flange-to-tool transforms. Use the unmodified V2.8.7 default tool. The [official controller](https://www.limxdynamics.com/zh/documents/847884267345285120) handles online IK and wrist interference. This does not guarantee scene clearance or target tracking.

<a id="validation"></a>
## Validation

In `0.7.1`, contact checks start with the first completed 1 ms step after reset. This prevents stage attachment impulses from counting as task collisions. Contact limits are unchanged. The [controller retest](docs/servo-comparison.md#startup) covers the `0.7.0` startup readings and fix. The carton measurements below are from earlier dedicated trials.

69 offline tests passed with both asset paths set, including composition of all 32 scenes. A default ServoP run and three separate ServoJ runs passed the adapted [carton checks](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py) on Isaac Sim 5.1. Timing and contact forces vary by host.

| Check | Requirement | ServoP | ServoJ |
| --- | --- | --- | --- |
| Bilateral support | ≥30 samples with carton Z >0.9025 m and summed fingertip force >0.3 N on each hand | 101 | 96, 96 and 95 |
| Placement | XY error <25 mm, footprint inside mat, rotation <0.05 rad, height error ≤10 mm | 3.15 mm / 0.00287 rad | 10.97, 11.32 and 11.80 mm, all inside, rotation <0.009 rad |
| Release | 120 samples with drift <3 mm, absolute quaternion dot ≥cos(0.02), each hand <0.05 N | Passed, 0 mm | All passed, measured drift 0 mm |
| Arm tracking | ServoP reports palm errors. ServoJ requires peak joint error <0.03 rad over the last 0.2 s of a 1 s hold. | Palm RMSE 9.12 mm, final maximum 2.38 mm | <0.0083 rad, trajectory RMSE ≈0.0104 rad |

`transfer_passed` combines the first three checks. A failed transfer or tracking check exits with an error. For an isolated 16-channel diagnostic, launch a fresh guest and run the following MoveJ and ServoJ test without hands or objects.

```bash
"$ISAAC_PYTHON" -B run_carton_controller.py "$BENCH" "$TRON" "$XML"
```

For the standalone diagnostic, add `--vm-runtime "$MANI/runtime" --servo-start` to launch a managed guest and preposition with the upstream `run_servo` simulation clock. The 5 s ServoJ ramp has a 1 s hold. The measured and reference joint errors must stay below 0.03 and 0.002 rad respectively for the last 0.4 s. This does not change the default ServoP scene path.

<a id="limits"></a>
## Limits

- The default carton transfer uses an independent launcher, fixed target and open-arm hold. It omits the upstream home approach, return, online carton correction and randomized goals. The results reflect local validation only. They carry no official benchmark score.
- The GUI uses the pinned RevoSim MT layout of 519 surface samples and 451 channels per hand. The assembly's 534 marker positions per hand are a different layout. GUI depth and pressure come from geometric contact. The transfer check uses ten separate PhysX fingertip force sensors.
- Manual control is kinematic and objects stay fixed. Camera intrinsics are viewer defaults. Full trajectory clearance, physical camera calibration and hardware execution remain unverified. Use only in simulation.
- Adapter code is under [Apache-2.0](LICENSE). See [NOTICE](NOTICE). External assets, firmware and simulators retain their own terms and are excluded from this repository.

<a id="layout"></a>
## Repository layout

| Path | Purpose |
| --- | --- |
| [revobench_tron2/](revobench_tron2/) | CLI, assembly, transforms and inverse kinematics |
| [control/](revobench_tron2/control/) | Motor bridge, PhysX stage attachment and isolated controller diagnostic |
| [gui/](revobench_tron2/gui/) | Kit viewer, manual controls, sensing, playback and GUI self-check |
| [skills/](revobench_tron2/skills/) | Carton transfer, reference generation, motion planning and live execution |
| [tests/](tests/) | Offline tests, including checks against the pinned assets |
| [docs/](docs/) | Skill commands and per-task results |

The installed `revobench-tron2` command, `python -m revobench_tron2` and [tron2_scene.py](tron2_scene.py) use the same CLI. [check_carton_ik.py](check_carton_ik.py) and [run_carton_controller.py](run_carton_controller.py) remain available. Update custom imports to the new package paths, for example `from revobench_tron2.assembly import Assembly`. Keep generated USD files and simulator logs outside the checkout.
