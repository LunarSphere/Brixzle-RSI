# G7D · A passive sliding guide for 20 mm pickup and placement

**96 of 100 complete first attempts with errors up to 20 mm. At exactly 20 mm, 83 of 100 completed and three misses failed to clear cleanly.** The mixed sample reached the requested point estimate. Reliable operation at the limit and clean recovery on every miss remain open. Hold off on printing a complete gripper.

**Simulated, uncalibrated contact.** No live recentering, retries or pickup fixture. No hardware was tested.

[Watch a success and a failed recovery](cycles.mp4) · [CAD and reproduction](GRIPPER_MANIFEST.md) · [Bench checks](BENCH_PLAN.md)

![Fork and sliding guide](assembly.png)

## First attempts

|Independent horizontal error at pickup and placement|Successful lifts|Complete cycles|95% Wilson interval|Clean misses|Trials with unintended contact|
|---|---:|---:|---:|---:|---:|
|[Up to 20 mm, seed 747120](results/confirm/summary.json)|96|96/100|90.2–98.4%|4/4|0|
|[Exactly 20 mm, seed 747220](results/edge/summary.json)|86|83/100|74.5–89.1%|14/17|2|

The [mixed panel](results/confirm/rows.jsonl.gz) follows the earlier G7C protocol. It includes 80 pairs sampled uniformly by area inside the discs and 20 pairs on the circles. Of those 20, 19 completed. The separate [edge test](results/edge/rows.jsonl.gz) puts both errors on the circles every time. Keep these estimates separate. Neither interval establishes a 95% lower bound. The radius applies to the XY vector, not each axis independently.

The [previous G7C report](../gripper-allround-7c/REPORT.md) recorded 5/100 at the same nominal radius on another seed. Its approach check refused most trials. G7D changes the mechanism, motion and refusal policy together. The difference cannot be attributed to the guide alone.

## How it works

The existing [flat-footed G7C brick](../gripper-allround-7c/brick/flat-key-x1.step) retains the 58 mm pitch. Four rounded pads touch two valleys before the hooks enter. The vertical sleeve compresses while the opposed guides square the fork. A fore-aft shuttle lets the pads stay in the valleys while the hooks move under the lips. The hooks carry the load. Extra downward force during release helps the hooks reverse without picking the brick back up.

[Motion settings](results/confirm/summary.json) specify a nominal 9.4 s approach with 12 mm extra starting height, a light descent from 0.5 to 8 s, pickup tracking scaled to 7%, yaw damping after 1.2 s, a 34 mN push for 1.55 s and an additional 0.8 s to settle. This depends on a very compliant carrier. The [sampler](../gripper-allround-7b/panel7b.py) also varies height by ±40 mm, roll, pitch and yaw by ±5°, friction, tolerance, acceleration, timing and tracking.

The [driver](pilot7d.py) uses the biased approach commands throughout. It bypasses the previous residual-distance veto. The overhead D455 and fixed side D405 are [synthetic observations](../gripper-allround-7b/feedback7b.py) in a common reference frame. They can authorize the test pull, abort or veto release and trigger a return. They never steer XY. A cycle must lift, carry, settle on the intended full stack, unload and withdraw with the brick within 1.5 mm and 2°. The [recovery check](../gripper-allround-7b/run7b.py) requires empty withdrawal over 80 mm, less than 3 mm lateral displacement, less than 1 mm vertical change, under 2° rotation and no prohibited contact. Each abort counts as a miss.

## What failed

The mixed panel had one empty pull and three unloads. On the edge panel seven pulls were empty, two held for a visual check, three unloaded, three failed the seat check and two had prohibited contact. The three failed recoveries are identified by zero-based index in the [edge records](results/edge/rows.jsonl.gz).

|Case|What happened|
|---|---|
|69|The first pad crossbar touched the target brick during pickup. Only pad contact is allowed on the follower.|
|76|The fork withdrew 112.5 mm but left the brick 10.69 mm from its starting point. The replay shows this miss.|
|80|The second crossbar and lower stem touched the target brick. The simulated retreat failed, with a reported −50.5 mm air gap and about 460 mm brick displacement. Treat that trajectory as a loss of control in the model. Its final position is unreliable.|

The two recorded violations were frame-to-target contacts during pickup. The negative clearance in case 80 is an additional warning. The table and supporting course are fixed. This study covers an open-sided full stack only. Adjacent rows and overhangs are outside its scope.

## Why this remains a concept

- [CAD checks](cad/geometry.json) found zero solid overlap at the sampled slide positions. The estimated gripper is **4.906 g before the springs and retention parts**, leaving only 0.094 g of the 5 g allowance. The [earlier brick and Lighthouse allowances](../gripper-allround-7c/REPORT.md) bring the provisional payload to 30.53 g. No final G7D slice or scale measurement exists.
- The solver uses soft stops. Counting successful rows with the first `pilot_mm` value below −7.2 gives 42 in each panel. Maximum successful travel was 7.332 mm in the mixed panel and 7.297 mm at the edge. A hard stop could change the results. The ideal joints omit stiction, bending, damping hardware and wear. The CAD lacks vertical retention and spring attachments.
- Cameras use assumed noise, delay and visibility. Tracking and rate damping use simulated state. There is no measured Lighthouse drift, image processing, downwash or flight validation.

The next mechanical test should check whether the shuttle returns under real friction and whether the crossbars can stay clear at the two failed offsets. Preserve the failed cases when testing any change.
