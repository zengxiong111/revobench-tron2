# ServoP grasp retest for eight tasks

[简体中文](grasps.zh-CN.md) · [Skill guide](skills.md#run) · [Earlier diagnosis](postgrip.md)

Full passes across eight tasks were **8/24 → 12/24** (33.3% → 50.0%). The four revised tasks recorded **0/12 → 3/12** and the four unchanged tasks recorded **8/12 → 9/12**.

[Errors and passes](#metrics) · [Four revisions](#fixes) · [Trial outcomes](#trials) · [Palm and contact control](#control) · [Reproduction and limits](#repeat)

<a id="metrics"></a>
## Errors and passes

Arrows run from `f686753` to `0.6.1`. The baseline uses the 24 saved runs. The retest used the same default inputs and official controller for 24 new runs with a fresh VM per trial. Both sets exclude tuning runs. Positions are in mm and angles in degrees.

| Task | Full passes | Command RMSE | Policy RMSE | First position | First angle ° |
| --- | ---: | ---: | ---: | ---: | ---: |
| `cup_hang` | 1/3 → 0/3 | 5.05 → 4.99 | 5.05 → 4.99 | 3.28 → 3.25 | 1.00 → 1.00 |
| `hammer` | 0/3 → 0/3 | 13.95 → 13.52 | 20.76 → 19.61 | 2.39 → 2.28 | 1.63 → 1.65 |
| `insert_pipette` | 2/3 → 3/3 | 4.43 → 5.19 | 4.39 → 5.17 | 3.25 → 3.30 | 1.68 → 1.68 |
| `kitchen` | 2/3 → 3/3 | 7.14 → 7.13 | 7.14 → 7.13 | 0.95 → 1.19 | 1.45 → 1.40 |
| `lift_pot_lid` | 3/3 → 3/3 | 6.30 → 6.34 | 6.38 → 6.43 | 3.07 → 3.11 | 1.47 → 1.49 |
| `real2sim_desk_tidy` | 0/3 → 2/3 | 9.84 → 9.64 | 13.24 → 17.55 | 5.46 → 5.29 | 2.59 → 2.61 |
| `solve_burr_puzzle` | 0/3 → 0/3 | 11.20 → 11.25 | 16.85 → 17.87 | 5.49 → 5.22 | 1.64 → 1.68 |
| `swap_dslr_lens` | 0/3 → 1/3 | 24.90 → 14.55 | 39.17 → 38.80 | 5.59 → 4.05 | 2.54 → 1.63 |
| Revised four | 0/12 → 3/12 | 14.97 → 12.24 | 22.51 → 23.46 | 4.73 → 4.21 | 2.10 → 1.89 |
| Unchanged four | 8/12 → 9/12 | 5.73 → 5.91 | 5.74 → 5.93 | 2.64 → 2.71 | 1.40 → 1.39 |
| Overall | 8/24 → 12/24 | 10.35 → 9.07 | 14.12 → 14.69 | 3.68 → 3.46 | 1.75 → 1.64 |

- **Command RMSE** uses the 3D distance from each measured palm to its final target. Each trial takes the root mean square over frames and hands before averaging across trials.
- **Policy RMSE** uses each live policy request before grasp and collision adjustments. Routes and stopping phases can differ between versions.
- **First position and angle** compare the active hand at the first pre-grasp decision. Arrival requires two consecutive samples within 6 mm and 3°, with up to 24 hold frames.

Each trial has equal weight. Arrival checks passed were **42/45 → 47/47**. Mean per-run peaks were 36.50 → 36.28 mm and 11.04 → 10.70°. Different stopping phases change the sample window. With three repeats of each default scene, contact and timing variations may also change outcomes for unchanged tasks.

<a id="fixes"></a>
## Four revisions and measurements

Object replays and arrival records are in trial order. A dash means the phase was never reached.

| Task | Measurement | Before → after |
| --- | --- | --- |
| `hammer` | Peak lift, mm | 233.10 / 158.38 / 212.36 → 360.43 / 361.53 / 346.63 |
| `real2sim_desk_tidy` | Right palm before phone grip, mm | 15.21 / 15.63 / 15.46 → 5.51 / 5.43 / 5.44 |
| `real2sim_desk_tidy` | Orientation before phone grip, ° | 3.42 / 3.46 / 3.44 → 1.75 / 1.80 / 1.79 |
| `solve_burr_puzzle` | Key travel, mm | 103.04 / 104.88 / 101.80 → 97.92 / 97.75 / 101.60 |
| `solve_burr_puzzle` | Frame drift after extraction, mm | 11.35 / 12.73 / 11.65 → 12.12 / 12.14 / 11.93 |
| `swap_dslr_lens` | Body shift after unlock attempt, mm | 44.23 / 41.48 / 44.21 → 3.57 / 4.93 / 3.99 |
| `swap_dslr_lens` | Relative bayonet angle, ° | 12.56 / 11.43 / 10.60 → 50.51 / 52.38 / 51.72 |
| `swap_dslr_lens` | Lens tilt, ° | 1.60 / 1.43 / 1.58 → 1.58 / 1.25 / 1.71 |

1. **Hammer**. The middle finger can lose contact during the initial lift, allowing the handle to slip. The revised grasp shifts the palm and flattens the distal index and middle pads. The fingers tighten progressively at requested palm heights of 0.933–0.976 m. Native clearance, lift and opposing force checks still apply.
2. **Desk tidy**. The little finger contacted the phone on approach. The approach rises by up to 66 mm and blends out on descent. The hand opens sooner when docking the phone. To avoid dragging the headphones off the stand, the thumb releases before the palm pulls away and the fingers extend.
3. **Burr puzzle**. The horizontal key rolled towards positive Y on release. The right palm now compensates by up to 6 mm towards negative Y over the saddle. The vertical post has a separate descent to prevent an abrupt loss of the key rotation just before pinching. Extraction must still reach 101 mm with at most 12 mm frame drift.
4. **Lens swap**. A fixed world offset dragged the camera during wrist rotation. The wrist now carries a local grasp transform with revised finger coverage. A 58° unlock command replaces 85° to limit off-axis travel. The lens must still turn at least 40° relative to the camera with at most 6° tilt. Docking and installation of the 85 mm lens are still required.

Desk tidy passed trials 1 and 3. The headphone arch ended 10.74 and 13.33 mm from the stand target horizontally. Trial 2 passed the arrival check but the phone ended the lift at 834.27 mm, below the required 907.5 mm. Command error decreased slightly, while the detour and later placement phases increased policy error.

Burr trials 1 and 2 stopped during extraction. Trial 3 pulled the key 101.60 mm, then left it at 868.11 mm, 3.11 mm above the 865 mm target and outside the 3 mm tolerance. The absolute direction cosine between the long axis and the slot was 0.98585, below 0.99. No trial reached the post. Only offline tests covered the post transition.

The hammer passed the initial pickup check in every trial. Trials 1 and 2 ended the second raise 353.8 and 354.3 mm above the start and lost the handle during the turn. Trial 3 slipped on the second raise. No trial reached the nail strike. Greater lift does not establish a sustained grasp.

All three lens trials unlocked and lifted the 50 mm lens. In trial 1 the 85 mm lens reached an axial distance of 65.23 mm, outside the allowed 50.5–61.5 mm. The 2.31 mm radial offset and 2.13° tilt were within limits. In trial 2 the 50 mm lens tilted 19.39° after docking, above the 8° limit. Trial 3 completed the swap and lock.

Among the unchanged tasks, cup hanging went from 1/3 to 0/3. Pipette insertion and kitchen each went from 2/3 to 3/3. The pot lid stayed at 3/3. Three of the four additional passes came from revised tasks. Cup tracking error fell slightly, yet the grip or branch was missed. Palm error alone cannot establish success.

<a id="trials"></a>
## Trial outcomes

Each cell lists the retest frame count and native terminal status. Only `Pass` counts as full success.

| Task | Trial 1 | Trial 2 | Trial 3 |
| --- | --- | --- | --- |
| `cup_hang` | 767 · `Grip missed` | 2067 · `Missed branch` | 2067 · `Missed branch` |
| `hammer` | 1117 · `Hammer slipped` | 1117 · `Hammer slipped` | 937 · `Hammer slipped` |
| `insert_pipette` | 1049 · `Pass` | 1049 · `Pass` | 1049 · `Pass` |
| `kitchen` | 3073 · `Pass` | 3073 · `Pass` | 3073 · `Pass` |
| `lift_pot_lid` | 783 · `Pass` | 783 · `Pass` | 776 · `Pass` |
| `real2sim_desk_tidy` | 3221 · `Pass` | 1717 · `Phone slipped` | 3221 · `Pass` |
| `solve_burr_puzzle` | 606 · `Key still in frame` | 606 · `Key still in frame` | 1194 · `Key not seated in saddle` |
| `swap_dslr_lens` | 1681 · `Lens off axis` | 1003 · `50mm missed dock` | 2252 · `Pass` |

<a id="control"></a>
## Palm planning and compliant contact

1. [Initialization](../revobench_tron2/skills/reference.py) reads only the reset state. [Palm actions](../revobench_tron2/skills/palms.py) use native forward kinematics to read authored joint templates and compose translations and rotations in world space. Interpolation uses quintic timing and the shortest rotation arc. The cup skill retains its native spline. Official `ServoP` handles both arm inverses after initialization.
2. [Pad materials](../revobench_tron2/control/plant.py) apply compliant stiffness 280 and damping 20 only to the ten rubber tip colliders. Initial friction and task-specific friction control are preserved. In each scene the mass, centre of mass, principal inertia and axes of all 59 bodies matched before and after binding. All 42 finger drives matched PACE stiffness, damping, effort limit and `armature`.
3. [Grasp profiles](../revobench_tron2/control/approach.py) adjust palm pivots and finger targets. Cup roll changes by 2.02 rad with an extra 7 mm of seating descent. Pipette rotation changes by 0.55 rad about the vertical. Hull [planning margins](../revobench_tron2/control/clearance.py) change from 13 to 2 mm at the pipette stand and from 15 to 4 mm at the camera table. Collision sensing, task force checks and final object criteria remain active.

<a id="repeat"></a>
## Reproduction and limits

1. Follow [setup](../README.md#setup) and [simulation](../README.md#simulation) for Isaac Sim 5.1, the official V2.8.7 guest and environment variables. Use default scenes, a 1 ms physics step, 60 Hz commands and the physical base 0.45 m above the tabletop.
2. Run this example at the repository root. Replace `TASK` with a task from the table. Start a fresh guest and wait for readiness before every run.

   ```bash
   TASK=insert_pipette
   "$ISAAC_PYTHON" -B -m revobench_tron2 "$BENCH" "$TRON" --mode run --arm-mode servop --task "$TASK" --xml "$XML" --physics-only
   ```

3. In `SCENE_RESULT`, check `cartesian_waypoints`, `compliant_pads` and `skill_passed`. Run each task three times and keep early stops.

This retest covers only these eight default ServoP simulations. Preview, ServoJ and the remaining tasks retain their existing paths. The native cup joint-step check now compares encoded pose components and cannot establish physical joint margin. These trials do not establish results for the full 32 tasks, randomized scenes or hardware.
