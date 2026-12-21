# Gripper 7 · Stationless rigid fork

**Choose the rigid fork for an unpowered bench test.** It completed 96 of 100 first attempts with independent errors up to 20 mm. With both errors fixed at 20 mm, it completed 87 of 100 and then 20 of 24 on fresh inputs. All 21 misses across those three final panels cleared cleanly. The 95% target remains open at the boundary.

**Simulated, uncalibrated contact.** This is a model of a supported hand experiment and a compliant carrier. No hardware, camera images, radio or flight were used.

[Watch a pickup and a rejected placement](cycles.mp4) · [Hand test](BENCH_PLAN.md) · [Editable X2D project](gripper7.3mf) · [STEP, STL and reproduction](GRIPPER_MANIFEST.md)

![G7E over the free-standing brick and its eight fixed parts](assembly.png)

## What changed

The [G7B control C fork](../gripper-support/gripper-allround-7b/results/control/build.json) already had the stronger spine and fixed guides needed here. G7E reuses it with a revised brick and a different approach motion. It removes G7D's telescoping arm, the long follower crossbeam, both sliding joints and their spring requirements. The [spine is 2.4 mm thick](test_7e.py) compared with the [lighter 1.12 mm part](../gripper-support/gripper-allround-7c/guides7c.py). Each bridge fits its matching spine. The 1.2 mm guide webs and the hook roots still need a bending and impact check.

The [brick openings](rigid7e.py) flare toward both outer edges. The rear cut reaches 13 mm back from the crest instead of the [previous 10.5 mm](../gripper-support/gripper-allround-7b/design7b.py). The inner lip allowance drops from 2.65 to 2.4 mm. This gives the tips more room and leaves less material at the grip. The 58 mm pitch, flat feet and stacking faces remain. The new and existing openings each gave 21/24 in the [matched G7E](results/check/summary.json) and [control C](results/control/summary.json) tests with the same earlier motion. The control brick is worth keeping if already printed. No advantage from widening alone has been established.

The main change is how the **whole rigid fork** moves. The guides rest on the crests. Briefly unloading them while sweeping backward helps the hooks cross the crest and find the openings. The carrier then presses forward under the lips. There is no internal PLA slide. Dry contact between the guides, hooks and brick still matters.

## Final first attempts

|Horizontal error at both ends|Lifts|Complete cycles|95% Wilson interval|Clean misses|Unintended contacts|
|---|---:|---:|---:|---:|---:|
|[Up to 20 mm, seed 757120](results/confirm/summary.json)|97/100|96/100|90.2–98.4%|4/4|0|
|[Exactly 20 mm, seed 757220](results/edge/summary.json)|89/100|87/100|79.0–92.2%|13/13|0|
|[Fresh 20 mm boundary, seed 757320](results/fresh/summary.json)|21/24|20/24|64.1–93.3%|4/4|0|

The [mixed run](results/confirm/rows.jsonl.gz) uses 80 pairs drawn uniformly by area inside the discs and 20 pairs exactly on their circles. Of the latter, 19 completed. The error is the radius of the XY vector at each end. The directions are independent. The [separate edge run](results/edge/rows.jsonl.gz) and [fresh edge run](results/fresh/rows.jsonl.gz) put every pair on the circles. The mixed point estimate reached 95%. Its interval still includes lower performance.

Success requires a first pickup, carry, correct full-stack seat, unloading and withdrawal with a final seat error at most 1.5 mm and 2°. No retries. Each veto counts as a miss. The [recovery audit](../gripper-support/gripper-allround-7b/run7b.py) requires withdrawal over 80 mm, a free brick within 3 mm laterally, 1 mm vertically and 2° of its starting pose, and no prohibited contact. Neither a wrong seat nor a brick carried back to its origin is a completed cycle.

**The remaining weakness is nearly sideways arrival.** Seven of the nine pre-sweep refusals in the [100 boundary records](results/edge/rows.jsonl.gz) started with more than 19 mm of lateral error. The fork had not settled far enough onto the guides. The other four misses were one empty pull, one unload after the visual check and two rejected placements. A stronger sideways motion during pickup produced unclean misses in the [recovery comparison](results/recovery/summary.json), so it was discarded.

### What happened to the three stuck hooks

The first [mixed](results/first/summary.json) and [edge](results/limit/summary.json) runs left one and two misses uncleared. In mixed case 29 and edge cases 53 and 58 the fork rose only about 2.5 mm. The [revised backout](rigid7e.py) increases the reverse effort from 14 to 23 mN only after an abort. Both full panels were rerun on the same inputs. [Regression checks](test_7e.py) compare the pickup traces and outcomes case by case. These are matched reruns. Only the final 24 boundary cases used a fresh seed after that change.

## Why the other mechanisms were dropped

Small development comparisons reused the [same 12 error pairs](rigid7e.py) on the 20 mm boundary. Each family had its own motion settings. These best development scores guided selection and do not estimate independent success rates.

|Mechanism|Best complete cycles|Evidence and failure|
|---|---:|---|
|Rigid fork|[9/12](results/pulse/summary.json)|A tip could settle on the far side of a lip. A short backward sweep helped. The revised [pressure relief](results/unload/rows.jsonl.gz) subsequently cleared all 12 in the ease variant.|
|Flexible arms|[3/12](results/flex/summary.json)|The pads could bend away from their valleys. The [higher](results/higher/summary.json) and [softer](results/softer/summary.json) configurations also allowed arm contact.|
|Single pivot|[7/12](results/pivot/summary.json)|The link could strike the brick. Other pivot settings caught the load again on release, including the [revised stop trials](results/stops/summary.json).|

[Flexible and pivot models](arms7e.py) use capsule links, estimated inertias and passive rotational joints. The flexible version approximates two bending regions per arm. The pivot includes axle friction. These are early mechanism checks without measured material behavior, attachment stress or detailed hinge hardware. Only the rigid design advanced to a print project.

## Motion, sensing and limits

The [frozen settings](results/confirm/summary.json) use a nominal 10 s approach, a 65 mN backward command from 7.10 to 7.45 s with pressure relief, then a 30 mN push for 1.55 s after the approach. The placement motion includes a scheduled lateral oscillation and 0.8 s of additional settling. These are simulation inputs. The [sampler](../gripper-support/gripper-allround-7b/panel7b.py) also varies height by ±40 mm, angle inputs by ±5°, friction from 0.2 to 0.5, tip tolerance by ±0.15 mm, timing, tracking stiffness and acceleration. The model reduces pickup tracking stiffness to 7% of the sampled value. Real carrier compliance and force control are unverified.

The [overhead D455 and fixed side D405 model](../gripper-support/gripper-allround-7b/sight7b.py) uses synthetic landmarks, noise, loss, occlusion and delay in a shared frame. The overhead camera can cancel the sweep. The paired test pull can wait briefly for missing frames. A seat veto sends the brick back to its surveyed start. No observation commands an XY correction. Lighthouse drift, live detection, downwash, flex, layer roughness and joint strength are unmeasured.

The [X2D slice audit](audit.json) estimates 4.842 g assembled including hardware and adhesive, 22.828 g for the brick and 30.370 g including the 2.7 g Lighthouse allowance. The [fit audit](verification.json) found zero solid overlap at the sampled stroke poses and stock/G7E stack combinations. The adjacent row intersects the gripper by 9.42 mm³. Keep both sides clear. The table and lower course were fixed. This is a full-stack study only. No new brick-only Z grid or overhang score is claimed.
