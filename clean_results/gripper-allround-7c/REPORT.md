# G7C · Stationless pickup without live recentering

**Skip this print for the 20–40 mm experiment.** The side blades worked on both pure sideways approaches at 40 mm. They left the lengthwise alignment problem unsolved. At placement the blades could hit the supporting bricks. With the final camera vetoes, the fork completed [5, 1 and 0 of 100 first attempts](results/confirm/summary.json) at the three requested radii. The 95% goal remains open.

**Simulated, uncalibrated contact.** All outcomes below come from offline free-body simulations. The cameras use synthetic observations. No parts were printed or weighed, and no radio, drone or live camera was used.

[Cycle replays](cycles.mp4) · [Assembly movie](assembly.mp4) · [Editable X2D project](gripper7c.3mf) · [Bench checks](BENCH_PLAN.md) · [Files and reproduction](GRIPPER_MANIFEST.md)

## First attempts with full residual error

Pickup and placement have independent horizontal errors. The carrier follows an initially biased command throughout each approach. The overhead D455 and fixed side D405 can refuse, stop or authorize the next step. Neither supplies a correction command. A failed placement can trigger a return to the pre-surveyed pickup area. There is no retry and every refusal counts against the first attempt.

|XY radius at both ends|Successful lifts|Complete cycles|95% Wilson interval for completion|Clean misses|
|---|---:|---:|---:|---:|
|[20 mm](results/confirm/summary.json)|10/100|5/100|2.2–11.2%|95/95|
|[30 mm](results/confirm/summary.json)|10/100|1/100|0.2–5.4%|99/99|
|[40 mm](results/confirm/summary.json)|5/100|0/100|0–3.7%|100/100|

The [independent panel](results/confirm/rows.jsonl.gz) used seeds 739120, 739130 and 739140. For each radius, 80 pairs were sampled uniformly by area inside the discs and 20 pairs were exactly on the outer circles. **All 60 boundary cases stopped before pickup.** Of the [300 attempts](results/accounting.json), 273 stopped outside the pickup window, two stopped at the test pull, and 19 carried the brick back after a placement veto. Six completed. There were zero recorded unintended contacts and zero incorrectly approved lifts in this panel. All 294 misses cleared under the model's recovery assumptions. Most never made contact.

The separate [5 mm check](results/final-near/summary.json) gave 95/100 with all five misses clear. Its 95% interval is 88.8–97.8%. This smaller error was also used during development. The result supplies a starting point for a hand test, with no demonstrated reliability at larger errors.

## What the blades actually do

![Assembled G7C with the two red side guides and its separated parts](assembly.png)

Two smooth, ribbed plates slope down and outward from the first bridge. If the carrier is offset across the brick, a plate can slide along the selected brick's crest during descent. The carrier yields laterally and the existing inner guides align the toes. The first bridge must already overlap the correct part of the crest along the length of the brick. The red plates do little to correct that error. The fork still needs four toes to enter their openings at once.

In the [positive 40 mm sideways case](results/final-axes/rows.jsonl.gz), bearing 4, the carrier was still 40 mm off after entry. Its lateral error fell to 2.25 mm during descent and 0.03 mm after the slide. The [replay](cycles.mp4) shows this pickup, an early refusal, a return with the load, and a successful short-offset transfer. The [recorded inputs](render.json) give the actual errors for each clip. The first clip ends at pickup.

![Directional pickup and independent loaded release results](results/directions.png)

|Level test, 16 directions per radius|20 mm|30 mm|40 mm|
|---|---:|---:|---:|
|[Pickup with final vetoes](results/final-axes/summary.json)|2|2|2|
|[Pickup with approach veto disabled](results/pickup/summary.json)|6|2|2|
|[Already loaded, approach veto disabled](results/release/summary.json)|16|8|0|
|[Unintended contact during loaded release](results/release/rows.jsonl.gz)|0|1|6|

The independent diagnostics bypass the approach window and use the earlier visual proof. These are different starting conditions, so the counts cannot be multiplied into a cycle rate. During the seven prohibited contacts the low end of a red blade hit the fixed lower course as the load settled. Some contacts persisted into withdrawal. The [contact records](results/release/rows.jsonl.gz) identify the near blade as `guide_vane_0_4` and the far blade as `guide_vane_0_5`. Repeated contact time steps count only once per trial. Disabling the pickup veto also left [eight misses outside the clean recovery limits](results/accounting.json).

## Why the final checks are conservative

- The [first wider window](results/matched/summary.json) completed 25/100, 7/100 and 2/100, with one disturbed brick. A [second sample](results/fresh/summary.json) completed 24, 7 and 2. Five misses failed the clearance criteria. In 20 mm case 42 the classifier approved a partial grip. The [load separated during lift](results/fresh/rows.jsonl.gz). There was no airframe collision in that trial.
- The [revised test pull](guards7c.py) checks insertion at both ends. It rejects a median shortfall larger than 1.5 mm even when the earlier classifier approves. A [regression test](test_7c.py) disables the initial approach veto to exercise the failed grip again. The revised proof unloads it cleanly.
- The first heading check still allowed [30 mm case 11](results/guard-fresh/rows.jsonl.gz) to displace the brick beyond the recovery limit. The [final check](guards7c.py) reserves another millimetre for observation error on long lateral approaches. On the [same inputs](results/final-fresh/summary.json), it completed 12, 2 and 0, with all misses clear. This is development evidence. The table above uses new seeds.
- On the [previous G7B inputs](../gripper-allround-7b/results/final/summary.json), G7C with its [final limits](results/final-matched/summary.json) and G7B with its earlier residual veto both completed 11, 4 and 0. The G7B results came from earlier work. There is no measured improvement in full-cycle completion on those paired cases.

The [operating window](guards7c.py) accepts estimated offsets within ±6 mm lengthwise and ±9 mm across the brick when the measured heading is within 10°. A wider sideways approach up to 42 mm also needs the estimated skew across the 58 mm pitch to stay within 1.5 mm and the combined lengthwise error and yaw shift at the wing within 1 mm. The [stack approach](guides7c.py) is refused above an estimated 18 mm radius. This rule alone excludes accurately detected 20–40 mm boundary placements. The independent release test explains why simply opening it is insufficient.

## Manufacturing and stack compatibility

The dedicated [C brick](brick/flat-key-x1.step) reuses the deeper keel flats and unequal flared slots from the [G7B control](../gripper-allround-7b/design7b.py). It keeps the [58 mm pitch and 11 mm course](test_7c.py). The two outer openings are 12.45 and 8.95 mm. They distinguish the ends for setup. The simulation assumes the intended stack seat has already been identified. Repeating the shape every 58 mm cannot by itself resolve which seat was intended when a lengthwise offset exceeds half a pitch.

The [earlier stack-only C grid](../gripper-allround-7b/results/stack-C/grid.json) gave Z of 1.0000 at 16 mm, 0.8790 at 28 mm and 0.4913 at 40 mm. The [earlier stock 16 mm score](../gripper-allround-4b/results/STACKING.md) was 0.9833. These are previous brick-only simulations. The present [geometry checks](verification.json) found zero overlap at the sampled stroke poses and in stock and C combinations on a full stack. The nearest adjacent row overlapped the gripper by 42.55 mm³. Leave both long sides clear. Nominal unloaded clearances are 7.11 mm to the tabletop and 21.43 mm from the guard envelope to the brick. Overhangs are outside this study.

The [first slice](before-trim.json) exceeded budget at 5.037 g. Narrowing the mount flats and using the thin spine gave [4.825 g](results/flat/audit.json). The final blades retain a 0.32 mm skin and add a 2.08 mm rib to the back of each plate. The [X2D audit](audit.json) estimates 4.644 g printed on plate 1, 0.20 g for hardware and 0.10 g for glue. That gives **4.944 g assembled**, 22.924 g for the cleaned brick and **30.568 g including the 2.7 g Lighthouse allowance**. Blade flex, layer adhesion, mount strength, markings and the tiny remaining mass margin need physical checks.

## Model limits and next design decision

The [sampling code](../gripper-allround-7b/panel7b.py) varies height by ±40 mm, roll, pitch and yaw inputs by ±5°, friction from 0.2 to 0.5, fork tolerance by ±0.15 mm, acceleration from 0.5 to 2 m/s², unloading from 3 to 5 mm, timing and tracking stiffness. Placement lean is a transient demand. The [fixed motion](guides7c.py) adds 10 mm of pickup headroom to every case. It halves the stiffness toward the biased pickup setpoint and switches to yaw-rate damping after 3.3 seconds of the nominal 4.3 second approach. The settling oscillation is scheduled in advance.

A [pass](../gripper-allround-4b/cycles4b.py) requires lift, carry, braking, a seat within 1.5 mm and 2° both before unloading and after withdrawal, separation and no forbidden contact. A [clean miss](../gripper-allround-7b/run7b.py) requires an empty retreat over 80 mm, the brick back within 1 mm vertically, under 3 mm horizontally and within 2° of its starting orientation, with no forbidden contact. Only the fork and guide surfaces may touch the selected brick. The [return model](../gripper-allround-7b/feedback7b.py) uses ideal carrier state feedback and the stored survey. It does not simulate new positioning drift during recovery.

The table and supporting bricks are fixed. Collision models use rigid guides, the inherited conservative mount envelope and a convex keel approximation. The [camera model](../gripper-allround-7b/sight7b.py) uses proposed landmarks, ray occlusion, losses, delay and assumed noise. It excludes measured Lighthouse drift, real image detection, downwash and structural compliance. No real-world success or safety rate follows.

**Next design decision.** The first constraint is lengthwise capture before the toes descend. A subsequent prototype should locate one distinguishing feature on the selected brick before asking four narrow slots to line up. The second constraint is keeping the low guides out of the lower course after pickup. A passive guide that folds up once loaded would address that interference. Neither change has been validated here.
