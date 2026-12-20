# Why eight skills failed after palm arrival

[简体中文](postgrip.zh-CN.md) · [Skill guide](skills.md#arrival)

At `f23ccdc` the eight remaining skills passed all **35/35** palm checks they reached in **24** runs, yet **0/24** runs passed the native task checks. The kettle lid passed three times and is excluded here. Palm arrival checks only the active hand against the adjusted target before closing.

[Trials](#trials) · [Planning](#planning) · [Contact](#contact) · [Finger dynamics](#dynamics) · [Interpretation](#scope)

<a id="trials"></a>
## Trials and failure points

Each row shows three default TRON2 trials in execution order. The frame counts include holds and interpolation. Each linked task opens its upstream check. The original RevoBench robot completed all eight tasks in one separate run each.

| Task | Frames | Native stop reason | Evidence from the three replays |
| --- | --- | --- | --- |
| [`cup_hang`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/cup.py#L81-L93) | 1527 / 1527 / 1527 | `Unreachable cup pose` | Cup centre ended 28.50–28.87 mm from the workspace target. |
| [`lift_pot_lid`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/appliances.py#L88-L94) | 367 / 366 / 370 | `Arm limit` | Lid heights reached 51.75 / 51.21 / 52.12 mm, above the 45 mm opening threshold. |
| [`insert_pipette`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/insertion.py#L47-L58) | 322 / 322 / 322 | `Incomplete grasp` | No measurable tool translation. |
| [`swap_dslr_lens`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/lens_swap.py#L74-L81) | 417 / 417 / 417 | `Lost grip` | Camera drift was 1.39–1.84 mm, within the 10 mm limit. |
| [`hammer`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/hammer.py#L62-L73) | 851 / 851 / 851 | `Hammer slipped` | Maximum rise was 0.91–1.14 mm. The check requires 45 mm lift and 15 mm clearance. |
| [`kitchen`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/kitchen.py#L126-L145) | 506 / 506 / 506 | `Ingredient slipped` | The potato rose at most 0.13 mm. The check requires over 100 mm. |
| [`real2sim_desk_tidy`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/desk_tidy.py#L74-L97) | 903 / 603 / 903 | `Paper slipped` / `Missed bin` / `Paper slipped` | Second ball peaked at 863 / 865 mm in runs 1 / 3, below 963 mm. The first ball landed 141 mm from the bin centre in run 2, outside 60 mm. |
| [`solve_burr_puzzle`](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/burr.py#L88-L109) | 656 / 656 / 656 | `Frame shifted` / `Lost grip on bar` / `Key still in frame` | Frame drift before extraction was 11.08 / 11.57 / 10.53 mm. Final drift limit is 12 mm. |

Open [the interactive plots](postgrip.html) locally in a browser after cloning. Select a task to compare the same motion phase in additional simulations. The horizontal axis shows progress through that phase. Each series spans its own recorded samples.

<a id="planning"></a>
## Two planning failures

### Cup rotation

In a diagnostic run the official right-arm targets reached J6 +45° at frame 1324 and J5 +100° at 1394. At the end of the turn their forward kinematics missed the requested palm by 30.00 mm and 29.24°. The measured palm differed from those joint targets by only 1.48 mm and 0.32°. The fingers still held the cup.

Before ServoP received the next alignment segment, the original virtual arm requested a 0.402 rad step against a 0.25 rad limit. An offline replay removing just the orientation discrepancy reduced the largest step to 0.109 rad. Removing only the position discrepancy left 0.359 rad. Check wrist travel through the turn, including the roll about the cup axis.

### Pot lid return

Four additional runs with the current settings gave two return-planning failures, one slip during lift and one completion. The original [shift routine](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/physics.py#L144-L162) reports `Arm limit` when the [solver](https://github.com/BrainCoTech/RevoBench/blob/2866d9fb8623d44173f120ffb1a9c603d9dd8da5/src/revobench/motion.py#L29-L46) exhausts 16 iterations. Replaying the failed 51.54 and 51.80 mm return requests offline with a larger iteration budget converged at iterations 20 and 22. The nearest joint limits still had 1.31° and 1.28° of margin. This isolates a convergence issue for those two requests. A full run with a revised solver remains unverified.

<a id="contact"></a>
## Contact at the point of failure

These measurements come from additional instrumented runs. The [clearance guard](../revobench_tron2/control/clearance.py) and [pickup adjustments](../revobench_tron2/control/approach.py) can shift the palm away from the original request.

| Task | Measurement | What to check next |
| --- | --- | --- |
| Pipette | Stand clearance added 20.07 mm at the end of the hold. The left palm was 21.22 mm high. Thumb, index and middle support were all 0 N against a 0.5 N minimum each. The original robot produced 2.66 / 1.05 / 1.04 N. | Check individual fingertip paths through the cradle opening against the actual collision hulls. |
| Lens | The right hand held the lens at 43.94 N, above 0.06 N. Left-hand support on the camera was 0 N against 1 N. The left palm offset was about (−34, −19, +66) mm. Removing only its pickup adjustment caused a timeout before `Clamp` at 35.60 mm and 10.89°. | Check camera bracing and thumb clearance together before unlocking. |
| Hammer | Thumb contact reached 20.36 N at closure. Only 98/300 lift frames met the 0.15 N criterion on both sides of the handle, versus 300/300 originally. | Inspect contact normals and grip depth under load. |
| Kitchen | Both fingertips exceeded 0.08 N for 10/94 lift frames, versus 94/94 originally. | Measure support through lift and transfer, including the 30 checks after lift. |
| Desk | Closing pushed the second ball about 175 mm horizontally. Extending closure from 34 to 68 frames reduced this to about 17 mm, but final contact was still 0 N. In the missed throw the first ball was only 4 mm off centre before release. | Separate ejection on closing from drift after release. |
| Burr | Right-hand closure increased frame drift from 2.75 to 11.10 mm, versus 0.97 to 1.18 mm originally. The third formal trial moved the key 99.71 mm against 101 mm. | Check left-hand bracing and lateral pressure together. The native checks stop at the first failure in grip, extraction and drift order. |

<a id="dynamics"></a>
## Finger drive and pad experiments

The [adapter](../revobench_tron2/assembly.py) uses joint-specific PACE values and a shared hand material. For example, the right index MCP has stiffness 5.444 N·m/rad, damping 0.117 N·m·s/rad and a 0.364 N·m effort limit. The original robot uses 80, 8 and 5 in the same units for all 42 finger joints. The pad experiment added only the original compliant contact stiffness 280 and damping 20 to ten rubber fingertip collision shapes.

Peak rise in mm is measured from the frame immediately before lifting. The replay table above uses the first frame of the trial. The kitchen column tracks the first potato.

| Simulation condition | Hammer | Kitchen |
| --- | ---: | ---: |
| TRON2 defaults | 1.03 | 0.04 |
| Keep the hammer correction through lift or lower the potato pickup path by 3 mm | 2.87 | 0.18 |
| Original pad compliance only | 0.51 | 110.47 / 130.25 / 152.19 |
| Original stiffness and damping only | 1.06 | 0.17 |
| Original effort limits only | 0.82 | 0.09 |
| All three original drive parameters | 205.74 | 151.57 |
| Original robot | 245.49 | 152.70 |

With compliant pads the potato slipped twice during lift and once on the way to the bowl. With all three drive parameters changed, the kitchen task passed once in 3114 frames. The hammer reached aiming before `Arm limit`. Desk tidying cleared both balls but timed out on the phone. Burr extraction fell to 37.52 mm. These settings exceed the PACE profile and remain experimental.

<a id="scope"></a>
## Scope and verification

1. Use the [pinned dependencies](../README.md) and [live run instructions](skills.md#run) with Isaac Sim 5.1, official ServoP V2.8.7, 60 Hz commands and a fresh VM per trial. Use a task ID from the first table and a distinct output path each time.
2. In `SCENE_RESULT` compare `arrivals` with `skill_passed` and `reason`. Replays show object motion. Detailed contact and solver measurements required separate instrumentation. The standard CLI reproduces the default setup only.

The TRON2 trials kept Revo3 mass and inertia, the 0.45 m physical base height above the table, collisions and native checks. Contact magnitudes at command samples do not establish sustained normal grip force. Frames are numbered from 1. Frame drift uses the first replay sample as an approximation to the initial pose. The comparisons are small simulation samples with timing variability. They do not update the full 32-task results or establish hardware performance.
