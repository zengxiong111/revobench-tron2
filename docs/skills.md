# Automatic skills on TRON2-Revo3

[简体中文](skills.zh-CN.md) · [Back to README](../README.md#skills)

**Experimental.** Live trials default to ServoP. The 32-task comparison includes `lift_carton`. Offline planning and ServoJ cover the other 31 tasks, with 27 plans accepted and 7 tasks passing repeated ServoJ trials.

The [current ServoP report](runtime.md) compares `0.7.1` and `0.8.0` with per-task outcomes, frames and FK diagnostics. The [previous test](servo-comparison.md) compares `0.6.2` and `0.7.1`. Tables below cover earlier policy and clearance experiments.

[Run and replay a task](#run) · [Mapping and checks](#mapping) · [Arrival diagnostics](#arrival) · [Per-task validation](#results)

<a id="run"></a>
## Run and replay a task

Run the commands from the repository root after completing setup in the README. Each clip belongs to one scene.

1. Complete [GUI setup](../README.md#gui). From the adapter directory, select a scene and click Auto skill. The child process runs the native reference in PhysX, then maps measured palm poses and finger angles to TRON2. Object animation comes from that reference. A blocked plan stops before playback. To save a matching GUI clip or check all 31 plans without a VM, use these commands. Choose new output paths.

   ```bash
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task double_dice_reorient --faces 2 5 --output ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode gui --task double_dice_reorient --replay ../dice.usdc
   "$ISAAC_PYTHON" -B tron2_scene.py "$BENCH" "$TRON" --mode skill --task all
   ```

2. For live dynamics, follow [simulation setup](../README.md#simulation) and choose a fresh guest per attempt or `--pool-guest` with a running `HIL_POOL=1` guest. For automatic CLI batches replace `--xml "$XML"` with `--vm-runtime "$MANI/runtime"` and use `--output-dir` for multiple recordings. With `--xml` in the GUI click Run VM, or run the command below. The CLI also requires the GUI dependencies for the native skills. Replay a clip in its matching scene. A failed trial can produce a partial clip.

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
- The [eight-task grasp retest](grasps.md) describes the palm waypoints, compliant fingertips and grasp adjustments in `0.6.2`. Only live ServoP simulations for those eight tasks use this path.
- ServoJ uses the full nominal plan and bounded Cartesian corrections at 60 Hz. Typing uses 30 Hz and three frames of arm lookahead. A sequence longer than the plan stops.

<a id="arrival"></a>
## ServoP arrival diagnostics

Version `0.5.1` reran all nine previously timed-out tasks in fresh V2.8.7 VMs on Isaac Sim 5.1 at 60 Hz. The [pickup profiles](../revobench_tron2/control/approach.py) affect live ServoP only. Seven tasks change the planar mount, eight use new initial arm seeds. The physical base stays 0.45 m above the table. Revo3 mass, inertia, motor limits, native checks and the 0.4 s gate with two consecutive readings within 6 mm and 3° are unchanged. Online IK and interference handling stay in the official controller.

### Where the error appears

The original full-run baseline is `793f09a`. For the nine affected tasks `5b18b5b` has identical controls and reproduces all nine timeouts at the same frame counts. A diagnostic run continued holding each target to 2 s with the fingers still open. The nominal 0.4 s and 2 s marks correspond to 24 and 120 hold commands. The simulation advances in batches, giving 396–408 ms and 1992–2004 ms in these traces. At 0.4 s, compare the active palm goal with FK of the VM joint targets (command error), then that FK with the measured palm (tracking residual). These are distances, so their magnitudes need not add. Peak torque is the largest active-arm fraction of the XML motor limits during the first 0.4 s, checking both before and after payload correction at 1 ms. No motor saturated.

| Task | Hand | Peak torque | Command mm | Residual mm | At 2 s mm | Evidence |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `cup_hang` | right | 11.79% | 11.57 | 0.08 | 11.72 | No single joint at its stop. The ServoP joint targets missed the pose. |
| `hammer` | right | 10.19% | 28.07 | 0.03 | 27.17 | J5 and J6 at +100° and +45°. |
| `insert_pipette` | left | 13.72% | 6.34 | 0.05 | 6.36 | Left J5 at −100°. Clearance also raised the request. |
| `kitchen` | right | 13.70% | 18.71 | 1.05 | 18.49 | Right J5 at +100°. Minor contact with meat. |
| `lift_kettle_lid` | right | 15.19% | 13.88 | 0.10 | 12.05 | Right J5 at +100°. The remaining error decayed slowly. |
| `lift_pot_lid` | right | 11.83% | 16.15 | 0.09 | 14.45 | Right J5 at +100°. Slow decay similar to the kettle. |
| `real2sim_desk_tidy` | right | 56.12% | 6.76 | 26.21 | 31.65 | The middle finger pressed the neighbouring ball. J5 also reached +100°. |
| `solve_burr_puzzle` | left | 14.17% | 7.07 | 0.98 | 7.77 | Left J6 at +45° before clamping the frame. |
| `swap_dslr_lens` | right | 11.40% | 7.44 | 0.02 | 7.42 | Right J6 at +45°, J5 near +100°. |

Holding for 2 s left all nine outside tolerance. Across both arms the largest observed motor fraction was 56.12%. The VM's internal safety decisions are not observable here. In eight cases the palm followed the VM joint targets to within 1.05 mm. Desk tidying had 26.21 mm residual. A separate contact trace showed the right middle finger pressing `paper_ball_1` at about 9–11 N while approaching `paper_ball_2`.

An offline single-arm search with 320 initial guesses per goal and URDF joint bounds found a geometric fit for eight targets. The best lens pose found missed by 3.96 mm and 2.21°, inside tolerance. This does not establish exact reachability for the lens, or a continuous collision-free path for either arm. A joint at its stop on the selected branch does not prove a coupled wrist restriction.

### Nine retests

Compare the active hand at the first decision, at timeout before the fix and at the second consecutive passing reading afterwards. The first two columns measure error against the adjusted goal. The third shows the post-fix deviation from the unmodified policy at that same instant. The next two give the position RMSE of both palms over all executed samples against the adjusted goal and the original policy, respectively. Each pair reads before → after.

| Task | First mm | First ° | Policy at decision mm / ° | Command RMSE mm | Policy RMSE mm | Adaptation | Native result |
| --- | ---: | ---: | ---: | ---: | ---: | --- | --- |
| `cup_hang` | 11.61 → 3.24 | 4.80 → 1.00 | 3.24 / 1.00 | 14.96 → 7.05 | 14.96 → 7.05 | Move the mount and change both initial arm poses. | Unreachable cup pose |
| `hammer` | 28.05 → 1.90 | 12.71 → 1.79 | 38.86 / 16.93 | 22.13 → 14.73 | 23.74 → 24.00 | Rotate the grip around the handle and raise the approach. | Hammer slipped |
| `insert_pipette` | 6.37 → 4.87 | 2.45 → 1.98 | 18.36 / 1.98 | 7.00 → 5.08 | 8.36 → 9.53 | Start the left arm on a different branch while keeping the stand margin. | Incomplete grasp |
| `kitchen` | 18.49 → 0.95 | 5.58 → 1.45 | 0.95 / 1.45 | 8.84 → 6.69 | 8.84 → 6.69 | Change the mount and start with more wrist travel. | Ingredient slipped |
| `lift_kettle_lid` | 13.83 → 3.77 | 6.09 → 1.08 | 9.81 / 5.12 | 11.85 → 7.21 | 11.85 → 8.01 | Keep a fixed grip offset during lift and spread the spare fingers. | Pass |
| `lift_pot_lid` | 16.11 → 2.56 | 6.98 → 1.41 | 3.63 / 6.39 | 9.61 → 7.59 | 9.61 → 7.62 | Keep the grip offset and adjust thumb opposition. | Arm limit |
| `real2sim_desk_tidy` | 31.62 → 4.02 | 3.42 → 1.83 | 30.10 / 1.83 | 13.71 → 10.12 | 15.60 → 12.29 | Pre-curve the fingers and approach the near ball higher. | Paper slipped |
| `solve_burr_puzzle` | 7.74 → 5.19 | 3.61 → 1.64 | 5.19 / 1.64 | 11.38 → 13.08 | 11.38 → 19.46 | Change the initial elbow posture and rotate the right-hand key grip. | Frame shifted |
| `swap_dslr_lens` | 7.42 → 5.41 | 3.12 → 1.84 | 43.11 / 19.95 | 28.27 → 14.71 | 28.27 → 33.49 | Adjust both poses and allow 15 mm above the table for the thumb. | Lost grip |

First arrivals improved from 0/9 to 9/9. All 13/13 observed checks passed. Native completion went from 0/9 to 1/9 (11.11%). Averaging tasks equally, first errors were 15.69 → 3.55 mm and 5.42 → 1.56°. Command RMSE was 14.19 → 9.59 mm, with mean task peaks of 31.52 → 31.16 mm and 12.69 → 12.73°.

Relative to the unmodified policy, first errors were 19.57 → 17.03 mm and 5.42 → 6.25°. Policy RMSE was 14.73 → 14.24 mm. Only cup hanging, kitchen and the burr puzzle were within both tolerances of the original policy at that instant. Lens swap passed at 5.41 mm but differed from the policy by 43.11 mm. Grasp adjustments and different stopping points affect these comparisons. Inspect `SCENE_RESULT.arrivals` for each phase, wait count and active `hands`, including `policy_mm` and `policy_deg`.

The table uses the first simulation per task. Two more simulations per task brought the totals to 27/27 first arrivals, 38/38 observed checks and 3/27 completions (11.11%). Only the kettle passed all three times. Every other task went 0/3. Desk tidying lost the paper twice and missed the bin once. In the burr puzzle the frame shifted, the grip slipped or the key stayed in the frame. All other outcomes repeated. This small sample measures repeatability at the default inputs. The other 23 tasks and hardware were not retested.

See [failures after palm arrival](postgrip.md) for all eight remaining tasks, contact measurements and comparisons with the original robot.

<a id="results"></a>
## Per-task validation

### ServoP feedback and clearance

- [Gravity compensation](../revobench_tron2/control/payload.py) updates the differential gravity moment about each arm joint using measured link poses every 4 ms of simulation. The simulation bridge subtracts the nominal gripper from the hand, fingers, adapter and camera mount. It adds the correction to the guest effort and clips the result to the XML motor limits. Each mounted tool retains its URDF mass (about 1.233 kg) and inertia. This assumes the stock 0.530 kg gripper model. Avoid double compensation with a custom guest. This does not compensate payload acceleration or the mass of a grasped object.
- [Palm arrival](../revobench_tron2/control/cartesian.py) holds the previous finger targets at named grasp transitions. Active palms must meet the position and rotation limits for two consecutive readings within 0.4 s. Default limits are 6 mm and 3°. The oven, drill, stacking and labyrinth grips allow 10 mm and 4°. A timeout stops the trial. The carton checks the open side of first contact before the 14 mm inward preload. Its original 602 assessment samples exclude any additional waiting commands.
- [Scene clearance](../revobench_tron2/control/clearance.py) projects the current finger collision hulls to requested palm poses over the table and pipette stand. Default margins are 2 mm and 13 mm. Lens swap uses a 15 mm table margin. A required lift above 35 mm stops execution. Selected free movements are subdivided at 240 mm/s and 100°/s. The coffee hand arcs in front of the housing. Coffee and charger use calibrated grasp orientations, and the turntable restores 4 mm of pad preload. No collision pairs are disabled.
- Monitored fixtures are the table, stand and coffee housing where present, plus the peg socket and pipette fixtures in the insertion tasks. Contact over 8 N for 12 consecutive 1 ms steps stops the trial. Native checks can stop earlier. This local guard cannot guarantee clearance of all objects, self-collisions or motion between samples. An empty `scene_contact` is not a whole-scene collision certificate.

### ServoP comparison across 32 tasks

Each column uses one local run per task with default inputs in a fresh VM. The full runs compare `970cf28` with `793f09a`. Some guests ran concurrently. Timing and contact can change the outcome. This is simulation coverage across tasks, with no estimate of repeated success or hardware validation.

Passes changed from 14/32 (43.75%) to 14/32 (43.75%). Position RMSE decreased in 28 tasks. 9 trials stopped at the arrival gate. The unweighted mean of task RMSEs went from 15.50 to 10.58 mm, or 11.25 mm relative to the unmodified policy poses.

Pairs show baseline → full retest. `palm_rmse_mm` includes both palms and all issued samples. `palm_peak_mm` and `palm_peak_deg` are independent maxima against routed targets, including lag. `policy_rmse_mm` compares feedback against the original requested poses at the same sample times, including deliberate detours. Frames include holds and intermediate commands. Early stops shorten the measured path, so a lower error alone cannot demonstrate better completion.

Across the 13 tasks that passed both runs, mean position RMSE fell from 15.14 mm to 10.57 mm. Folding glasses went from failure to success. The pen slipped at frame 121. Two additional runs of the same version in fresh VMs both completed all 276 frames with RMSEs of 0.41 mm and 0.35 mm. The table excludes those repeats.

Only the wooden labyrinth recorded nonzero force on monitored fixtures. The right middle finger distal link reached 15.35 N against the table without triggering the sustained-contact stop. After the marble reached the target, the native check found insufficient finger support.

Separate labyrinth tests still measured a 10.79 N peak at 3 mm of table clearance. At 4, 6 and 10 mm the arrival gate timed out before grasping. Slowing the slide under the rim also left table contact at lift onset. The 2 mm setting and the original arrival and support criteria were retained.

| Task | Frames | RMSE mm | Peak mm | Peak ° | Policy RMSE mm | Outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `carry_dutch_oven` | 1060 → 1138 | 18.34 → 14.58 | 43.17 → 30.82 | 13.18 → 11.91 | 14.58 | Pass → Pass |
| `coffee_handle_turn` | 986 → 1114 | 35.43 → 8.17 | 176.30 → 32.27 | 72.05 → 8.78 | 24.06 | Pass → Pass |
| `cube_reorient` | 183 → 425 | 8.90 → 2.02 | 13.22 → 5.06 | 2.54 → 1.31 | 2.02 | Cube slipped → Cube slipped |
| `cup_hang` | 1839 → 309 | 10.48 → 14.96 | 30.68 → 32.45 | 23.12 → 12.72 | 14.96 | Rack displaced → Arrival timeout |
| `dj_turntable` | 724 → 764 | 15.44 → 16.83 | 47.19 → 49.46 | 10.02 → 11.02 | 16.10 | Pass → Pass |
| `double_dice_reorient` | 195 → 196 | 19.57 → 24.93 | 33.01 → 46.48 | 34.00 → 32.47 | 24.93 | Pass → Pass |
| `fasten_screw` | 1633 → 1669 | 10.31 → 5.27 | 34.02 → 23.88 | 4.68 → 4.15 | 5.27 | Pass → Pass |
| `fold_glasses` | 869 → 1440 | 15.00 → 9.36 | 38.81 → 25.03 | 6.69 → 7.44 | 9.77 | Grip missed → Pass |
| `folder_store_pen` | 2491 → 2492 | 10.61 → 6.28 | 20.95 → 17.48 | 9.85 → 10.29 | 6.29 | Pass → Pass |
| `hammer` | 930 → 425 | 22.32 → 22.13 | 54.18 → 45.59 | 23.84 → 16.99 | 23.74 | Hammer slipped → Arrival timeout |
| `insert_peg` | 165 → 755 | 28.20 → 10.92 | 66.83 → 52.16 | 29.06 → 23.97 | 10.92 | Insertion path obstructed → Insertion path obstructed |
| `insert_pen` | 1319 → 1320 | 15.67 → 14.41 | 50.66 → 50.86 | 24.99 → 23.50 | 14.43 | Pass → Pass |
| `insert_pipette` | 168 → 250 | 14.59 → 7.00 | 30.87 → 17.21 | 24.56 → 12.28 | 8.36 | Insertion path obstructed → Arrival timeout |
| `install_dimm_power_on` | 282 → 291 | 12.40 → 9.08 | 27.60 → 25.54 | 6.32 → 6.80 | 9.08 | Grip missed → Grip missed |
| `kitchen` | 429 → 374 | 14.82 → 8.84 | 57.07 → 23.31 | 12.15 → 6.89 | 8.84 | Ingredient slipped → Arrival timeout |
| `lift_bucket` | 1374 → 1422 | 11.18 → 6.49 | 39.87 → 21.47 | 8.23 → 7.31 | 6.49 | Lost handle → Lost handle |
| `lift_carton` | 602 → 603 | 11.95 → 9.12 | 23.22 → 19.67 | 2.33 → 1.94 | 9.12 | Pass → Pass |
| `lift_kettle_lid` | 267 → 313 | 18.49 → 11.85 | 59.17 → 29.84 | 17.90 → 14.30 | 11.85 | Grip missed → Arrival timeout |
| `lift_pot_lid` | 267 → 274 | 13.34 → 9.61 | 38.83 → 19.77 | 10.58 → 9.05 | 9.61 | Grip missed → Arrival timeout |
| `open_stapler` | 267 → 313 | 11.35 → 6.97 | 32.33 → 21.79 | 5.96 → 5.00 | 6.97 | Grip missed → Grip missed |
| `pen_spin` | 276 → 121 | 8.57 → 0.45 | 13.44 → 1.54 | 2.02 → 0.24 | 0.45 | Pass → Pen lost |
| `plug_charger` | 1358 → 1403 | 12.87 → 7.45 | 38.79 → 27.20 | 18.42 → 14.48 | 8.64 | Pass → Pass |
| `power_drill` | 2607 → 2609 | 13.56 → 8.70 | 40.47 → 33.26 | 11.22 → 12.30 | 8.70 | Pass → Pass |
| `pull_jenga_block` | 500 → 546 | 14.69 → 11.54 | 36.81 → 31.49 | 12.60 → 11.45 | 11.54 | Arm limit → Arm limit |
| `real2sim_desk_tidy` | 259 → 201 | 16.92 → 13.71 | 41.19 → 40.66 | 9.38 → 5.88 | 15.60 | Paper slipped → Arrival timeout |
| `rotate_knob` | 465 → 466 | 7.96 → 6.27 | 20.90 → 25.14 | 6.78 → 7.07 | 6.27 | Grip missed → Grip missed |
| `solve_burr_puzzle` | 323 → 371 | 25.03 → 11.38 | 51.07 → 21.07 | 31.99 → 13.13 | 11.38 | Lost grip on bar → Arrival timeout |
| `sop_lab_pipetting` | 1075 → 1084 | 9.55 → 4.48 | 26.53 → 19.87 | 3.64 → 3.23 | 4.48 | Pass → Pass |
| `stack_blocks` | 1712 → 1840 | 12.41 → 7.47 | 34.18 → 25.14 | 8.25 → 8.67 | 7.47 | Pass → Pass |
| `swap_dslr_lens` | 672 → 310 | 26.89 → 28.27 | 66.21 → 53.73 | 25.61 → 23.00 | 28.27 | 50mm still locked → Arrival timeout |
| `type_text` | 522 → 522 | 11.18 → 9.70 | 26.05 → 23.58 | 5.47 → 5.55 | 9.70 | Pass → Pass |
| `wooden_labyrinth` | 1659 → 1595 | 17.83 → 10.29 | 33.80 → 18.78 | 10.21 → 9.01 | 10.28 | Insufficient finger support → Insufficient finger support |

### Slower peg insertion retest

After the full run, only `insert_peg` changed, during its `Inserting` phase. Each increment takes at least two ServoP cycles. The grip stays fixed and native contact and force checks still run every millisecond. Slower insertion passed in three separate test VMs. A fresh VM run after integration also passed in 1,233 frames with position RMSE of 10.89 mm and position and rotation peaks of 30.90 mm and 15.33°. Final position error was still 26.76 mm.

Combining the other 31 full-run results with this one integrated retest gives 15/32 passes (46.88%) across batches. The table retains the original full-run results, including failures.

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
