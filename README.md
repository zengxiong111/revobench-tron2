# revobench-tron2

[简体中文](README.zh-CN.md) · An independent adapter for TRON2 with two Revo3 hands. Preview all 32 pinned RevoBench scenes and run the default `lift_carton` transfer in Isaac Sim with the TRON2-Mani-Sim V2.8.7 controller.

[Setup](#setup) · [Preview](#preview) · [Simulation](#simulation) · [Control](#control) · [Validation](#validation) · [Limits](#limits)

<a id="setup"></a>
## Setup

Use Ubuntu with Git and Python 3.12 for preview. For dynamics, use a separate Isaac Sim 5.1 Python 3.11 environment. Keep the external repositories available at the same paths.

| Source | Pinned revision | Input |
| --- | --- | --- |
| [RevoBench](https://github.com/BrainCoTech/RevoBench/tree/2866d9fb8623d44173f120ffb1a9c603d9dd8da5) | `2866d9f` | Studio, scenes, carton task and physics |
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

2. Install the preview CLI and run the offline tests. The local controller package must be included in the install command.

   ```bash
   python3.12 -m venv ../preview
   ../preview/bin/python -m pip install "$MANI" '.[preview]'
   ../preview/bin/python -B -m unittest -v
   ```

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

Eight offline tests passed with both asset paths set, including composition of all 32 scenes. Three separate default runs passed the adapted [carton checks](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/carton.py) on Isaac Sim 5.1. Timing and contact forces vary by host.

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

- Only the default carton transfer has dynamics. The adapter uses an independent launcher, fixed target and open-arm hold. It omits the upstream home approach, return, online carton correction and randomized goals. The results reflect local validation only. They carry no official benchmark score.
- Ten fingertip force sensors measure contact. Dense MT tactile samples, camera streams, self-collision clearance and hardware execution remain unverified. Use only in simulation.
- Adapter code is under [Apache-2.0](LICENSE). See [NOTICE](NOTICE). External assets, firmware and simulators retain their own terms and are excluded from this repository.
