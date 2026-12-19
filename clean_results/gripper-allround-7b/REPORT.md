# G7B · How much error can a stationless fork tolerate?

**The 20–40 mm residual-error target remains open.** The safest tested approach rejected most pickups at those radii. At 40 mm it finished **0 of 100** cycles. Disabling the approach veto raised that to **2 of 100** and produced unintended contact in 14 trials. With an additional camera-guided move at both ends, the same gripper finished **99 of 100**. That last result depends on reducing the error before contact.

**Print only for an unpowered fit and visibility test.** Nothing was printed, weighed, connected to a radio or flown. All dynamic results below are **simulated, uncalibrated contact**. The camera model is synthetic.

[Editable X2D project](gripper7b.3mf) · [Checked slice](sliced.3mf) · [Assembly](ASSEMBLY.md) · [Parts and mass](SHOPPING_LIST.md) · [Bench procedure](BENCH_PLAN.md) · [Assembly video](assembly.mp4) · [Cycle replay](cycles.mp4) · [Files and reproduction](GRIPPER_MANIFEST.md)

![First-attempt success with full error and with extra camera correction](results/cycles.png)

## First attempts

All three modes used the same [inputs](panel7b.py) from seeds 727120, 727130 and 727140. Each column contains 100 independent cycles per radius. The percentages in parentheses are 95% Wilson intervals. Every refusal and recovery counts as a miss.

|XY radius at each end|[Residual with camera veto](results/final/summary.json)|[Residual with veto disabled](results/open/summary.json)|[Extra camera correction](results/final/summary.json)|
|---|---:|---:|---:|
|20 mm|11 (6.3–18.6%)|29 (21.0–38.5%)|98 (93.0–99.4%)|
|30 mm|4 (1.6–9.8%)|16 (10.1–24.4%)|95 (88.8–97.8%)|
|40 mm|0 (0–3.7%)|2 (0.6–7.0%)|99 (94.6–99.8%)|

The radius defines a disc. For each radius, 80 cases use area-uniform offsets and 20 start exactly on the boundary. Pickup and placement directions are independent. Both residual modes completed **zero** of the boundary cases. Extra correction completed 20, 18 and 20 of the boundary cases respectively. None of the lower confidence bounds for the corrected mode reaches 95%.

- **Residual with veto.** The gripper approaches with the full specified offset. The cameras can prevent descent, reject a partial grip or stop a release. They do not recenter the carrier. Of 300 cases, 272 stopped outside the pickup window, two failed the visual proof, 11 returned the load after a placement veto and 15 completed. All 285 misses cleared in this panel.
- **Veto disabled.** This simulation keeps the proof and seat checks and removes only the approach limits. [Raw contact records](results/open/rows.jsonl.gz) show the central spine hit the selected brick in 12 trials, a guide hit the pickup table in eight and a fork struck a lower brick in two. Multiple time steps during one collision count as one trial. These are the prohibited contacts. Only a fork, guide or heel touching the selected brick is allowed.
- **Extra correction.** Before each descent the carrier spends up to 1.1 s recentering from the delayed overhead observations. In the 40 mm panel the 95th percentile of the estimated horizontal discrepancy after this step was **0.73 mm** at pickup and **0.89 mm** at placement. These [model estimates](results/comparison.json) depend on assumed landmark accuracy and the motion controller. They are not measured RealSense or Lighthouse precision. The eight misses across all three radii cleared. Both veto-enabled modes recorded zero unintended contacts and zero approved lifts that failed to pick up the load.

A separate [5 mm check](results/bench/summary.json) completed 92 of 100 cycles. The gripper released on all eight misses but left one brick rotated beyond the 2° limit. A [revised backout](results/backout/summary.json) cleared that case in replay. No tested residual radius has demonstrated 95% completion.

The [video](cycles.mp4) shows [three cases](render.json). Case 13 came from the 30 mm disc but began only 6.95 mm off at pickup. Case 14 picked up successfully and returned the load when the stack was out of reach. Case 0 started exactly 40 mm off at both ends and used the extra correction. The [frame archive](frames.json.gz) includes the sampled poses, commands and camera records.

## What changed on the brick

![Loaded gripper and exploded parts](assembly.png)

The dedicated [E brick](brick/flat-key-x1.step) retains the [58 mm lattice and 11 mm course](test_7b.py). The two pairs of flared openings measure [11.8 and 8.8 mm at the outer edge](results/screen.json). Their unequal widths identify the short and long ends. The long guides span from −23 to +29 mm relative to the first crest. A ramp on each far heel helps align the second pair of toes. The bottom is trimmed at Z = 1 mm to leave small standing flats. G7 used 4 mm. The shallow feet preserve more of the keel but are easier to tip under a side load. The carrier still needs a short horizontal slide under the wing lips. It has no powered gripper parts and requires no station.

The [slice audit](audit.json) estimates **4.831 g** for the assembled gripper, **23.406 g** for the cleaned brick and **30.936 g** including the deck. At equal solid density the brick is 0.815 g lighter than stock. [CAD verification](verification.json) found zero overlap at sampled hand-stroke positions and at ideal mixed stock/E seats in either order. Stock bricks lack the pickup slots. A neighboring row intersects the gripper by 9.42 mm³. Leave both long sides clear. The guards have 21.43 mm of vertical clearance in the nominal unloaded pose. The closest gripper part is 23.33 mm above the table in that pose. These are rigid CAD clearances.

## Why the wide approaches failed

The [small pickup screen](results/probe/summary.json) compared original G7, widened openings B, a longer saddle and heel C, and narrower flares D. At 16 mm they lifted at 4, 3, 5 and 5 of eight bearings. None lifted at 25 or 40 mm. On [matched full cycles](results/baselines/summary.json), C improved G7 from 34 to 44 completions at 20 mm and from 11 to 18 at 30 mm. Both managed five at 40 mm. C also increased unintended contacts at 40 mm from nine to 14. E was selected for the stack capture and optical trials. Its [early mechanical panel](results/confirm/summary.json) completed 32, 10 and four. C remains the better mechanical control for smaller errors. Neither is a reliable wide-capture fork.

**Predicted, quasi-static 2D.** At 40 mm lateral displacement even the nearer guide is [3.9 mm beyond the wing edge](results/screen.json). It cannot produce a centering force there. A toe opening out to clear the opposite wing would need 43.4 mm of lateral travel. A short gravity arm pivoted at the current bridge would sweep only 19.42 mm from vertical to horizontal. This rules out that particular short arm. The [earlier G6](../gripper-allround-6/REPORT.md) used a station and exceeded the gripper mass allowance.

An outward funnel spanning 142 mm adds an estimated 0.660 g at solid PLA density, above the remaining 0.169 g allowance. The [passive screen](results/passive/summary.json) nevertheless tested its contact faces, ideal spring-centered XY slides with ±40 mm travel, and both together. None lifted at any of the eight 25 or 40 mm bearings. The slide model omits the mass and bulk of rails and approximates carriage inertia. Free travel alone supplies no signal about which way to move before contact.

Lengthwise, a 40 mm displacement can put a repeating crest only 18 mm from its neighbor. The unequal openings give a survey cue but cannot block the wrong seat mechanically. The [nominal](results/stack/map-full.png) and [corner](results/stack/map-full-corner.png) maps still contain wrong-valley outcomes near ±35 mm. A mechanically tolerant successor needs a feature that reaches beyond the wing **and** indexes the intended pair of cells before the periodic guides engage.

## Stack-only comparison

The full seat spans the two lower bricks. Overhangs are excluded from this allround decision. The [original stack Z](../gripper-allround-4b/results/STACKING.md) was 0.9833, giving a 95% retention cutoff of 0.934135. These scores are distinct from pickup or transport success.

|Brick|Z at 16 mm|Z at 28 mm|Z at 40 mm|
|---|---:|---:|---:|
|[G7, previous run](../gripper-allround-7/results/stack/grid.json)|0.9750|0.8616|0.4987|
|[C](results/stack-C/grid.json)|1.0000|0.8790|0.4913|
|[E](results/stack/grid.json)|0.9750|0.9052|0.5381|

E lost 0.84% relative to stock at 16 mm. Its nominal 16 mm grid recorded 119 seated and one jammed fine-cell equivalent out of 120. At the corner it recorded 118 seated and two jammed out of 120. Across the full 40 mm radius the corresponding counts were 509 seated and 38 jammed out of 789 nominal, 453 seated and 75 jammed out of 789 at the corner. These are area-weighted grid equivalents. The grid uses the inherited convex keel approximation, clipped to the same floor as the CAD. The [geometry test](test_7b.py) checks the wing cut volumes against CAD at equal floor height.

![Independent pickup and loaded release at level attitude](results/capture.png)

The [pickup](results/pickup/summary.json) and [loaded placement](results/release/summary.json) maps use the development stroke, level attitude, nominal geometry and friction 0.35. With the original travel proof alone, pickup at 20 mm succeeded at zero of 16 bearings, while loaded placement passed all 16. At 40 mm neither succeeded. The [historical check](results/historical/summary.json) reused [24 recorded error magnitudes](../../src/brixzle/data/error-exp3-r4.json) at generated directions. The development stroke finished 10 with the travel proof, five with the veto and 22 with extra correction. These are synthetic transfers.

## What the models actually check

[The trial generator](panel7b.py) varies height by ±40 mm, yaw and tilt inputs by ±5°, friction from 0.2 to 0.5, fork offsets by ±0.15 mm, acceleration from 0.5 to 2 m/s², residual tracking stiffness, timing and unloading by 3–5 mm. The placement tilt is a transient lateral demand. The carrier and target are free bodies. The table and lower course are fixed. The body-axis controller uses simulated state and the proof decisions use time-delayed observations. The model excludes downwash, structural flex, live Lighthouse drift, marker detection failures beyond the modeled losses and movement of the lower bricks.

A pass requires a secured lift, transport and braking, a seat within 1.5 mm and 2° before unloading and after withdrawal, separation, and no forbidden contact. A clean miss requires more than 80 mm of withdrawal, the brick back on the table within 1 mm vertically, less than 3 mm laterally and within 2° of its initial orientation, an empty gripper and no prohibited contact. [Recovery](feedback7b.py) follows the recorded pickup reference using idealized carrier state feedback. It never resets a body, retries a pickup or converts a return into a pass.

[Camera views and bench checks](BENCH_PLAN.md) cover the D455 survey and deck references, the fixed D405 stem and wing landmarks and prerequisites for Lighthouse registration. The simulator assumes correct identification of the target before approach. The proposed live adapter consumes external 3-D detections and does not extract them from camera images. The [iteration record](ITERATIONS.md) describes the failed proofs and recovery changes.
