# ServoP grasp retest for eight tasks

[简体中文](grasps.zh-CN.md) · [Skill guide](skills.md#run) · [Earlier diagnosis](postgrip.md)

Full passes across eight tasks were **12/24 → 14/24** (50.0% → 58.3%). The three revised tasks recorded **0/9 → 3/9** and the five unchanged tasks recorded **12/15 → 11/15**.

[Errors and passes](#metrics) · [Three revisions](#fixes) · [Trial outcomes](#trials) · [Palm and contact control](#control) · [Reproduction and limits](#repeat)

<a id="metrics"></a>
## Errors and passes

Arrows run from `f30c7de` to `0.6.2`. The baseline uses the 24 saved runs. The retest used the same default inputs and official controller for 24 new runs with a fresh VM per trial. Both sets exclude tuning runs. Positions are in mm and angles in degrees.

| Task | Full passes | Command RMSE | Policy RMSE | First position | First angle ° |
| --- | ---: | ---: | ---: | ---: | ---: |
| `cup_hang` | 0/3 → 2/3 | 4.99 → 4.91 | 4.99 → 4.91 | 3.25 → 3.27 | 1.00 → 1.00 |
| `hammer` | 0/3 → 1/3 | 13.52 → 14.96 | 19.61 → 19.91 | 2.28 → 2.27 | 1.65 → 1.65 |
| `insert_pipette` | 3/3 → 1/3 | 5.19 → 4.14 | 5.17 → 4.07 | 3.30 → 3.19 | 1.68 → 1.69 |
| `kitchen` | 3/3 → 3/3 | 7.13 → 7.39 | 7.13 → 7.39 | 1.19 → 0.96 | 1.40 → 1.45 |
| `lift_pot_lid` | 3/3 → 3/3 | 6.34 → 6.08 | 6.43 → 6.18 | 3.11 → 3.05 | 1.49 → 1.47 |
| `real2sim_desk_tidy` | 2/3 → 2/3 | 9.64 → 9.30 | 17.55 → 15.14 | 5.29 → 5.21 | 2.61 → 2.62 |
| `solve_burr_puzzle` | 0/3 → 0/3 | 11.25 → 9.03 | 17.87 → 15.10 | 5.22 → 5.39 | 1.68 → 1.65 |
| `swap_dslr_lens` | 1/3 → 2/3 | 14.55 → 15.03 | 38.80 → 38.67 | 4.05 → 3.97 | 1.63 → 1.58 |
| Revised three | 0/9 → 3/9 | 9.92 → 9.63 | 14.16 → 13.30 | 3.58 → 3.64 | 1.44 → 1.43 |
| Unchanged five | 12/15 → 11/15 | 8.57 → 8.39 | 15.01 → 14.29 | 3.38 → 3.28 | 1.76 → 1.76 |
| Overall | 12/24 → 14/24 | 9.07 → 8.85 | 14.69 → 13.92 | 3.46 → 3.41 | 1.64 → 1.64 |

- **Command RMSE** uses the 3D distance from each measured palm to its final target. Each trial takes the root mean square over frames and hands before averaging across trials.
- **Policy RMSE** uses each live policy request before grasp and collision adjustments. Routes and stopping phases can differ between versions.
- **First position and angle** compare the active hand at the first pre-grasp decision. Arrival requires two consecutive samples within 6 mm and 3°, with up to 24 hold frames.

Each trial has equal weight. Arrival checks passed were **47/47 → 48/48**. Mean per-run peaks were 36.28 → 35.80 mm and 10.70 → 11.67°. Different stopping phases change the sample window. With three repeats of each default scene, contact and timing variations may also change outcomes for unchanged tasks.

**Interpreting errors**. The first complete hammer success had a peak position error of 63.89 mm. Two pipette runs ended at frame 318 with incomplete grasps. Their lower full-run RMSE does not establish better insertion accuracy. Arrival checks cover only a short window before the hand closes.

<a id="fixes"></a>
## Three revisions and measurements

Object replays and arrival records are in trial order. A dash means the phase was never reached.

| Task | Measurement | Before → after |
| --- | --- | --- |
| `cup_hang` | Initial cup lift, mm | 174.79 / 176.48 / 175.58 → 175.60 / 176.02 / 175.43 |
| `cup_hang` | Rack displacement after insertion, mm | — / 12.92 / 14.12 → 0.04 / 0.06 / 0.04 |
| `cup_hang` | Radial tip offset after insertion, mm | — / 18.05 / 20.27 → 22.76 / 22.22 / 22.72 |
| `hammer` | Peak lift, mm | 360.43 / 361.53 / 346.63 → 378.04 / 379.97 / 312.63 |
| `hammer` | Height gained after first lift, mm | 208.03 / 209.29 / 203.03 → 239.54 / 239.57 / 237.39 |
| `hammer` | Height gained after second lift, mm | 353.80 / 354.27 / 68.18 → 358.20 / 358.10 / 0.00 |
| `hammer` | Height gained after turn, mm | 0.00 / 0.00 / — → 375.81 / 378.99 / — |
| `hammer` | Final nail depth, mm | 0.00 / 0.00 / 0.00 → 70.00 / 1.56 / 0.00 |
| `solve_burr_puzzle` | Key extraction, mm | 97.92 / 97.75 / 101.60 → 120.40 / 118.91 / 119.85 |
| `solve_burr_puzzle` | Max displacement of other pieces at extraction, mm | 12.12 / 12.14 / 11.93 → 8.63 / 9.74 / 8.66 |
| `solve_burr_puzzle` | Key height after settling, mm | — / — / 868.11 → 864.97 / 868.55 / 864.97 |
| `solve_burr_puzzle` | Absolute key axis cosine with X | — / — / 0.99 → 1.00 / 1.00 / 1.00 |
| `solve_burr_puzzle` | Peak post lift through extraction, mm | — / — / — → 35.53 / — / 35.98 |

1. **Cup hanging**. In two baseline trials the branch tip entered the geometric capture region while the rack moved about 13–14 mm. Capture also requires more than 0.4 N of support. A world-frame insertion offset of (+9, +4, −12) mm loads the cup wall against the branch earlier. The native skill still measures the tip, load and rack displacement, waits 3 seconds after release and checks support for 5 seconds.
2. **Hammering**. Diagnostic traces showed middle-finger contact disappearing during lift and the handle slipping during wrist rotation. The two lifts now share the rotation. The second moves 36 mm toward the nail and rises 70 mm. The turn uses the measured face and nail top, adds 0.40 rad of yaw and aims 150 mm above the nail. A grip recheck after each aim prevents tracking a dropped tool. Retraction keeps the grip closed and returns to the pre-strike palm target to avoid another rotation based on the post-impact face. The native skill still checks impact, nail depth and grip after retraction.
3. **Burr puzzle**. The first two baseline extractions fell short of 101 mm. The left hand now counters frame motion while the right pulls another 6 mm and lifts 2 mm. The key moves near the saddle centre and the fingers open through 40% of the remaining travel before completing release. The post pinch extends the native finger trajectory from 0.89 to 0.975. The first 13 mm of lift correct tilt around the measured post centre with a (−2, +2) mm world-frame lateral shift before extraction continues. The native skill still requires at least 108 mm of lift and at most 5 mm of socket error. Finger clearance and the 12 mm frame limit remain active.

**Tuning examples and scope**. In three separately selected successful examples, the cup completed 480 frames of support checks, one stroke drove the nail 70.00 mm and the released post finished 1.47 mm from its socket target. These paths were selected during tuning. The burr example uses an earlier lateral offset. All three are excluded from the formal retest. In another tuning trial, the post entered the socket but the frame collapsed as the left hand withdrew. The maximum displacement reached 78.96 mm and the native skill failed.

**Intermediate batch**. Before the retraction and seating changes, a separate 24 trials yielded 11/24 full passes and 9.25 mm command RMSE. The cup passed 2/3, the hammer and burr 0/3 each. One hammer trial drove the nail 70 mm but failed when the hammer slipped during retraction. In the first kitchen run the guest gateway exited with status 134 after the result and end of the control stream. The final build reran the entire batch with fresh VMs. Tables compare only baseline and final builds.

**Post obstruction**. In trials 1 and 3 the post reached 33.40 and 33.48 mm of lift at frames 1802 and 1800 respectively. Reconstructing the authored convex hulls at the replay poses gives separating-axis gaps of about −0.003 and −0.014 mm between `burr_z1/Colliders/col_1` and `burr_y1/Colliders/col_4`, with a near-vertical contact normal. The post’s Y offset in the beam frame was 3.45 and 4.04 mm, compared with 1.24 mm at a similar lift in the successful example. This matches the shoulder catching the slot edge and lifting the beam. These geometric estimates do not measure contact force.

**Hammer stopping phases**. In trial 1, nail depth increased from 58.52 mm on the last strike frame to 70.00 mm and the grip held through retraction. Trial 2 triggered the premature nail motion check during aiming. Trial 3 lost the grip on the second lift. The native check runs every physics step while the 60 Hz replay stores completed command frames. The last recorded depth of 1.56 mm in trial 2 excludes the triggering physics step.

**Cup support**. All three trials reached the post-release support check. The first stopped at frame 187 of that check and the other two passed all 480 frames. The largest rack displacement at the end of insertion was about 0.063 mm. The rack moved further after release. The replays do not store contact forces for every physics step, so rack position alone cannot distinguish all support checks.

<a id="trials"></a>
## Trial outcomes

Each cell lists the retest frame count and native terminal status. Only `Pass` counts as full success.

| Task | Trial 1 | Trial 2 | Trial 3 |
| --- | --- | --- | --- |
| `cup_hang` | 2683 · `Cup lost support` | 2988 · `Pass` | 2973 · `Pass` |
| `hammer` | 1330 · `Pass` | 1393 · `Nail moved before the stroke` | 872 · `Hammer slipped` |
| `insert_pipette` | 1049 · `Pass` | 318 · `Incomplete grasp` | 318 · `Incomplete grasp` |
| `kitchen` | 3073 · `Pass` | 3073 · `Pass` | 3075 · `Pass` |
| `lift_pot_lid` | 781 · `Pass` | 779 · `Pass` | 782 · `Pass` |
| `real2sim_desk_tidy` | 3221 · `Pass` | 3221 · `Pass` | 1246 · `Missed bin` |
| `solve_burr_puzzle` | 1935 · `Post still in frame` | 1222 · `Key not seated in saddle` | 1935 · `Post still in frame` |
| `swap_dslr_lens` | 1002 · `50mm missed dock` | 2254 · `Pass` | 2253 · `Pass` |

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
