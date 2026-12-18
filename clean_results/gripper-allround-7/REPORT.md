# Gripper 7 · Direct pickup from a flat surface

**Print for an unpowered bench test only.** G7 can pick up a loose, specially keyed allround brick without using a station. All centering surfaces travel with the fork. In the [final 100 stack trials](results/confirm/summary.json), 70 cycles finished cleanly and the model recorded **zero unintended contacts**. One rejected pickup left the fork wedged. G7 misses the 95% cycle goal. A previous trial without the short-pull check ended in a guard strike. No parts were printed, weighed, mounted on a working vehicle or flown.

[Editable two-plate project](gripper7.3mf) · [Assembly video](assembly.mp4) · [Simulation replay](cycles.mp4) · [Build instructions](ASSEMBLY.md) · [Parts and mass](SHOPPING_LIST.md) · [Bench plan](BENCH_PLAN.md) · [CAD and reproduction](GRIPPER_MANIFEST.md)

![G7 with the modified brick and an exploded view of all eight airborne prints](assembly.png)

## What keeps the drone clear

The [G7 brick](brick/flat-key-x1.step) keeps the rectangular G4 wing openings and cuts the bottom of each keel flat at Z = 4 mm in the original CAD frame. The brick stands freely on these two patches. There is no nest, ramp, locating edge, fixture or clamp. **The original 22-allround brick lacks the required slots.** The existing family and its files are unchanged.

The [gripper](gripper/) carries two long angled guides at the first crest and two short heels at the far crest. The rising faces of the brick guide both pairs sideways. The longer ramps also guide fore-and-aft motion. The heels give the second fork a way to correct yaw. The orange toes enter the slots, move 6.4 mm under the crests and take the load. After seating, the carrier lowers 4 mm, reverses the slide under light pressure and rises clear. The grip has no powered joint, battery, magnet, latch or spring. The carrier still has to move and recognize a failed pickup.

The [CAD check](verification.json) found 21.43 mm vertical clearance from the guard mesh to the brick at the level unloaded pose, 35.52 mm to the frame and 46.05 mm to the propeller mesh. The lowest gripper part is 25.51 mm above the table at that pose. Sampled strokes cleared the target and both lower bricks. A neighboring row at Y = 56 mm intersected the gripper by 9.42 mm³. **Leave both long sides open.** These ideal poses exclude adhesive fillets, build errors and bending.

## How often did it work?

All dynamic results are **simulated, uncalibrated contact**. The [independent panel](results/confirm/summary.json) uses seed 707251. A complete success requires pickup, transport, seating, release, withdrawal and no unintended contact. There were no retries.

|Outcome|Count out of 100|
|---|---:|
|Full cycle|70|
|Short pull rejected the pickup and the carrier withdrew|25|
|Short pull rejected the pickup and the fork stayed stuck|1|
|Passed the pull check but failed to lift|2|
|Lifted but missed the seat before unloading|2|

The model lifted 72 bricks. The 95% Wilson interval for completion is 60.4–78.1%. The minimum sampled lower bound on airframe clearance was **12.37 mm**. The contact audit treats any contact involving the carrier as a failure except a guide, heel or fork touching the selected brick. This includes gripper contact with the tabletop, floor, base or lower courses. The safety result applies only to the sampled poses, motions and rigid shapes. The [replay](cycles.mp4) follows cases 52, 80 and 27. [Case details](results/cases.md) include the collision, failed retreat and closest approach.

![Pickup positions and trial outcomes without interpolation](results/capture.png)

In the [separate level pickup test](results/rings/summary.json) the center passed, as did 16 of 16 bearings at 5 mm, 15 of 16 at 10 mm and 8 of 16 at 16 mm. The lengthwise directions remain difficult. The rings use fixed friction and no attitude, build or timing errors. The right panel shows pickup coordinates for full cycles, which also vary placement error independently. No guaranteed capture radius follows from these samples.

## Why the short pull matters

- The [first motion](results/initial/summary.json) completed 54 of 100 cycles and re-lifted 14 seated bricks. The [longer reverse command](results/extended/summary.json) still re-lifted eight in a selected set of 12. A [slower reverse with downward pressure](results/return/summary.json) cleared all 12. This was a tuning set.
- A [subsequent trial without a travel check](results/unguarded/summary.json) completed 69 of 100 and recorded one floor strike. In [case 21](results/cases.md) the carrier rose only 0.51 mm during take-up. Applying full lifting effort to a partial grip tipped the carrier. The guards remained installed in this model. The word “unguarded” in the directory refers to the missing travel check.
- The [revised simulator](cycle7.py) measures carrier rise during the 0.24 s light pull. It rejects travel outside 1.7–6.0 mm. Excess travel leads to empty withdrawal. Short travel triggers a simulated unload, reverse with side motion, then an empty withdrawal. This uses exact relative travel from the simulator. **No onboard ability to resolve this displacement has been established.** The gripper is passive. The rejection procedure needs independent measurement on the test sled.
- On the [same 100 inputs](results/repeat/summary.json), 69 completed and the strike was avoided. Case 21 withdrew 98.80 mm. In the fresh panel, [case 27](results/cases.md) managed only 0.34 mm of withdrawal and remained stuck. Two other pickups passed the travel test without securing a load. Do not rely on this check alone or force a partial grip free.

## Mass and stacking

|Measure|Result|Evidence|
|---|---:|---|
|Gripper with estimated screws, nuts and adhesive|4.748 g|[Plate 1 and allowances](audit.json)|
|Cleaned G7 brick|23.196 g|[Plate 2 labeled extrusion](audit.json)|
|Change from stock at equal solid density|−1.016 g|[Mesh volumes](audit.json)|
|Combined payload including 2.7 g positioning deck|30.644 g|[Mass budget](SHOPPING_LIST.md)|
|Stock stack Z|0.9833|[Previous G4B study](../gripper-allround-4b/results/STACKING.md)|
|G7 stack Z|0.9750|[New grid](results/stack/grid.json) · [nominal](results/stack/map-full.png) · [corner](results/stack/map-full-corner.png)|

Allround uses the full running-bond stack only. The nominal Z of 1.0000 and corner Z of 0.9500 have equal weight. G7 is 0.84% below the previous stock baseline, within the 5% limit. The stock run was not repeated for G7. The [static mixed-seat check](verification.json) found zero overlap for stock and G7 in both orders. Mixed dynamic placements were not tested. The grid uses free drops while the pickup trials use a moving fork and fixed lower courses.

## What was modeled

The [input generator](evaluate7.py) uses the [shared benchmark](../gripper-comparison-4-5-6/benchmark/cases.py) and [pickup perturbations](../gripper-allround-4/pickup-study/study.py). Pickup and placement are sampled independently over a 16 mm radius disc, with height error up to 16 mm and angular inputs up to 5°. The trials vary friction from 0.2 to 0.5, fork build offset by ±0.15 mm, acceleration scale from 0.5 to 2 m/s², effort, timing and damping. Placement tilt is a transient disturbance. The simulator suppresses position feedback during the slide so the carrier can follow the guides.

The [pickup](../gripper-allround-4/pickup-study/pickup.py) and [carry and placement](../gripper-allround-4b/cycles4b.py) use the same free brick and body-axis carrier throughout. At 2 ms steps the audit checks contact pairs and bounds the airframe with a box spanning the reference meshes. For the moving brick it uses the greater of two separating distances, along world Z and carrier Z. For the table and lower courses it uses their highest possible Z. The minimum across these checks bounds clearance. Positive separation certifies a gap in the model at that sample. A negative projection alone cannot establish contact.

Lift requires suspension error under 6 mm and brick height over 160 mm. Braking must retain suspension. The initial and final seat limits are 1.5 mm and 2°. Withdrawal must separate the load by more than 30 mm and raise the carrier over 100 mm above the loaded reference. A rejected attempt counts as a failure even if it retreats cleanly. A retreat shorter than 80 mm or a brick displaced vertically by over 1 mm counts as failed. The model does not cover downwash, flexible guards, adhesive strength, tracking resolution, payload deck geometry, moving supports or real contact coefficients. Start with the [bench checks](BENCH_PLAN.md).
