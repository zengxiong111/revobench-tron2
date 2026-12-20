# ServoP grasp retest for eight tasks

[简体中文](grasps.zh-CN.md) · [Skill guide](skills.md#run) · [Baseline analysis](postgrip.md)

Full passes across eight previously failing tasks changed from **0/24** to **8/24** (33.3%). 4 tasks passed at least once and 1 passed all three trials.

[Errors and passes](#metrics) · [Trial outcomes](#trials) · [Palm and contact control](#control) · [Reproduction and limits](#repeat)

<a id="metrics"></a>
## Errors and passes

The baseline uses 24 saved runs. The retest ran 24 fresh trials with the same default inputs and controller. Tuning runs are excluded. Arrows run from `f23ccdc` to `0.6.0`. Each row averages three independent trials. The total weights all 24 trials equally. Distances are in mm and angles in degrees.

| Task | Full passes | Command RMSE | Policy RMSE | First position | First angle ° |
| --- | ---: | ---: | ---: | ---: | ---: |
| `cup_hang` | 0/3 → 1/3 | 6.99 → 5.05 | 6.99 → 5.05 | 3.24 → 3.28 | 1.00 → 1.00 |
| `hammer` | 0/3 → 0/3 | 14.65 → 13.95 | 24.01 → 20.76 | 1.95 → 2.39 | 1.79 → 1.63 |
| `insert_pipette` | 0/3 → 2/3 | 5.05 → 4.43 | 9.52 → 4.39 | 4.82 → 3.25 | 1.98 → 1.68 |
| `kitchen` | 0/3 → 2/3 | 6.51 → 7.14 | 6.51 → 7.14 | 1.01 → 0.95 | 1.44 → 1.45 |
| `lift_pot_lid` | 0/3 → 3/3 | 7.10 → 6.30 | 7.14 → 6.38 | 2.49 → 3.07 | 1.38 → 1.47 |
| `real2sim_desk_tidy` | 0/3 → 0/3 | 8.76 → 9.84 | 11.31 → 13.24 | 4.00 → 5.46 | 1.85 → 2.59 |
| `solve_burr_puzzle` | 0/3 → 0/3 | 12.63 → 11.20 | 19.19 → 16.85 | 5.48 → 5.49 | 1.62 → 1.64 |
| `swap_dslr_lens` | 0/3 → 0/3 | 14.65 → 24.90 | 33.46 → 39.17 | 5.39 → 5.59 | 1.83 → 2.54 |
| Overall | 0/24 → 8/24 | 9.54 → 10.35 | 14.77 → 14.12 | 3.55 → 3.68 | 1.61 → 1.75 |

- **Command RMSE** uses the 3D distance from each measured palm to its final target. Each trial takes the root mean square over frames and hands before averaging across trials.
- **Policy RMSE** uses each live policy request before grasp and collision adjustments. Routes and stopping phases can differ between versions.
- **First position and angle** compare the active hand at the first pre-grasp decision. Arrival requires two consecutive samples within 6 mm and 3°, with up to 24 hold frames.

Passes across all triggered arrival checks were **35/35 → 42/45**. Mean trial peaks were 30.52 → 36.50 mm for position and 12.65 → 11.04° for orientation. Later phases introduce more checks and change the span of the error measurements.

<a id="trials"></a>
## Trial outcomes

Cells give executed frames and terminal status. Only `Pass` indicates full task success.

| Task | Trial 1 | Trial 2 | Trial 3 |
| --- | --- | --- | --- |
| `cup_hang` | 3006 · `Pass` | 2050 · `Rack displaced` | 2067 · `Missed branch` |
| `hammer` | 937 · `Hammer slipped` | 817 · `Hammer slipped` | 817 · `Hammer slipped` |
| `insert_pipette` | 318 · `Incomplete grasp` | 1049 · `Pass` | 1049 · `Pass` |
| `kitchen` | 3073 · `Pass` | 3073 · `Pass` | 3014 · `Outside bowl` |
| `lift_pot_lid` | 778 · `Pass` | 778 · `Pass` | 781 · `Pass` |
| `real2sim_desk_tidy` | 1609 · `Palm arrival timeout before Grip` | 1609 · `Palm arrival timeout before Grip` | 1609 · `Palm arrival timeout before Grip` |
| `solve_burr_puzzle` | 1179 · `Key not seated in saddle` | 606 · `Frame shifted` | 1180 · `Key not seated in saddle` |
| `swap_dslr_lens` | 674 · `50mm still locked` | 674 · `50mm still locked` | 674 · `50mm still locked` |

Cup centre error after the turn fell from 28.50–28.87 mm to 1.48–2.93 mm. Only one trial passed the full support check. Maximum lift of the first potato increased from 0.13 mm to 152.57–152.80 mm. An ingredient landed outside the bowl in trial three.

Both paper balls reached the bin in all three desk trials. The right palm still missed the phone command by 15.21–15.63 mm and 3.42–3.46°. Burr key travel reached 103.04 / 104.88 / 101.80 mm against the 101 mm requirement. In trial two the frame shifted 12.73 mm, exceeding the 12 mm limit. In the other two the key did not settle in the saddle.

The first pipette trial failed the three-finger support check. The other two ended with tip offsets of 2.70 / 1.64 mm and depths of 50.19 / 50.22 mm below the rim. Peak hammer lift increased from 0.91–1.14 mm to 158.38–233.10 mm. All three grasps slipped, once on the subsequent raise and twice before the initial lift ended.

Lens swapping accounted for most of the increase in mean command error. Both hands passed the grip check in all three trials, but the 50 mm lens stayed locked. Horizontal body displacement increased from 1.15–1.40 mm at the end of the clamp to 41.48–44.23 mm after the unlock attempt. Command RMSE rose from 14.65 to 24.90 mm for this task. The other seven averaged 8.82 mm before and 8.27 mm after.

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
