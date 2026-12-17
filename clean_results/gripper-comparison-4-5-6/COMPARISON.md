# Passive allround grippers · independent review for #249

**Print G4's fork and keyed brick first for a manual release experiment.** G6 is the first choice if the carried brick must stay stock. G5 is a useful spring-calibration experiment. All three need further work before autonomous use. In particular the carrier can catch a tilted brick, or a falling hook can strike the course below, even when the final photo looks correct.

[Decision and first build](FINAL_RECOMMENDATION.md) · [Consolidated purchases](COMBINED_SHOPPING_LIST.md) · [Plate sequence](PRINT_PRIORITY.md) · [Matched CAD motion](comparison.mp4) · [Repeat the checks](benchmark/README.md)

![Carried configurations at a common scale, with conditional transport checks](comparison.png)

The poster and movie compare **transport starting in an established grip**. Numbers in their bars count trials out of 100. All dynamic results here are **simulated, uncalibrated contact**. All section and energy estimates are **predicted, quasi-static 2D**. No printer or airborne hardware was operated.

## Load and machine limits

The [Bitcraze Brushless datasheet](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf) gives 37 g guarded, 40 g recommended maximum payload and up to 30 gf per motor. Count the [2.7 g Lighthouse](https://www.bitcraze.io/products/lighthouse-positioning-deck/) against the payload. The [stock model](validation/g1-geometry.json) leaves 15.35 g without the deck and 12.65 g with it. Any other accessories reduce those limits gram for gram.

|Design and source|Air PLA|Installed|Brick|Payload / spare without deck|Payload / spare with deck|Hover / 2 m/s² thrust|
|---|---:|---:|---:|---:|---:|---:|
|[G1 weighted](../gripper-allround/REPORT.md)|7.42|11.79|24.65|36.44 / 3.56|39.14 / 0.86|0.747 / 0.762 N|
|[G4 fixed forks](../gripper-allround-4/REPORT.md)|3.95|4.25|23.83|28.07 / 11.93|30.77 / 9.23|0.665 / 0.679 N|
|[G5 spring](../gripper-allround-5/REPORT.md)|4.99|6.37|24.65|31.03 / 8.97|33.73 / 6.27|0.694 / 0.708 N|
|[G6 gravity](../gripper-allround-6/REPORT.md)|5.95|7.37|24.65|32.03 / 7.97|34.73 / 5.27|0.704 / 0.718 N|

Mass units are grams. The [independent ledger](mass-comparison.json) uses Studio plate totals less supports and known nonpart extrusion, CAD solid mass for the original A, estimated nylon pairs at 0.20 g total, actual rod cut lengths times catalog linear mass, four 0.73 g steel nuts on G1, and 0.08–0.12 g of cured glue per aircraft. G6 per-path integration differs from total-plate accounting by 0.003 g. The stock mass is a planning estimate at 1.24 g/cm³. The slicer uses 1.26. G4 removes 0.386 g in a like-for-like solid comparison. The larger apparent saving includes slicing differences. Weigh both bricks.

The [thrust calculation](benchmark/ledger.py) uses gross mass times the magnitude of gravity and commanded horizontal acceleration. The 1.177 N peak leaves no guarantee about battery sag, motor headroom for torque, thermal limits or flight duration. A 5° lean supplies only 0.058–0.062 N horizontally for the three new designs in loaded level flight. A sustained 2 m/s² takes 11.5° lean. Approach attitude error and deliberate transit tilt are different quantities. The simulations omit rotor wash, drag, ground effect and detailed motor or estimator response. Neither battery endurance nor the deck's installed clearance was established.

## Geometry and load paths

[Mesh measurements](validation/g4-geometry.json) give 115.70 × 56.00 × 67.84 mm, 19,882 mm³, and solid centroid (1.076, 0, 30.205) mm. The [family and scene definitions](benchmark/geometry.py) confirm 58 mm longitudinal pitch and 11 mm courses. The two wing peaks at x = −8 and +50 straddle a very off-center load. The nearer peak takes about 84% of the weight by moment balance. Keep both stations and both sides. The steep guide surfaces can convert vertical motion into lateral seating, but a frictional false seat can unload the carrier early.

The [previous bore sections](../gripper-allround-4/results/geometry.json) explain why larger entry horns were rejected. Even with the trimmed bodies fitting, each old 1.2 mm tine crosses about 2.80 mm³ of lower wing. The untrimmed 7.6 mm horn would intrude by about 33 mm³. The [old latch](../gripper-allround-2/REPORT.md) also exposed the small budget for reset travel. The new approaches keep purchases simple and place much of the alignment task on the station. The three designs were independently developed. G5 and G6 share the repository's opposing-hook interface and rod stock. Their reset physics differ.

|Load path|Independent check|Risk that must be tested|
|---|---|---|
|[G4](../gripper-allround-4/results/mechanics.json) slips four toes through cutouts then moves 6.4 mm onto intact ledges|For the 23.83 g brick, each near toe sees 0.099 N. A 6 mm cantilever at 0.24 N, 1.8 mm wide and 1.53 mm deep, gives about 2.05 MPa nominal stress by 6FL/bh². At 18 mN preload and friction 0.50, ideal sled drag is 9 mN vs 22 mN in the retest.|A tilting carrier can leave the keyways. Deeper contact places the load on a glued lap. A 4 mm unload and reverse motion can re-lift a partly seated brick.|
|[G5](../gripper-allround-5/results/mechanics.json) station bends two flat leaves, load holds hooks shut|At assumed 2,500 MPa, 39 × 2.4 × 0.60 mm leaves give k = Ebt³/(4L³) ≈ 0.00546 N/mm. Between 3 and 7.52 mm deflection the two store about 0.260 mJ extra. The nominal closed return moment of 0.346 N·mm is well below the 1.38 N·mm loaded moment.|Only ~0.0095 N·mm conservative dock margin. Thickness enters cubically. Both excessive stiffness and a relaxed spring can defeat the mechanism.|
|[G6](../gripper-allround-6/results/mass-budget.json) station raises followers, integral PLA tails open each pair on unloading|0.242 N × 11.45 mm / 2 = 1.38 N·mm closing per side. Gravity opens with ~0.103 N·mm near closed. Allow 0.040 N·mm drag and the residual opening moment is ~0.063 N·mm. Minimum locking mass about 2.73 g on a symmetrical lift. G6 removes the four airborne M4 weights and saves 4.42 g over G1.|A nearly unloaded pair can open first. Rough pivots consume the small return margin. Gravity has no independent confirmation that both seats are home.|

The [G1](validation/g1-geometry.json), [G4](validation/g4-geometry.json), [G5](validation/g5-geometry.json) and [G6](validation/g6-geometry.json) nominal booleans at registered carry, open or reverse, and withdrawn poses found no overlap above 0.001 mm³ with the target and prior stack or overhang courses. Mixed stock/keyed seats also fit. **All need open long sides.** A same-height row at y = ±56 mm intersects the loaded gripper by 13.57, 10.71, 8.35 and 8.35 mm³ respectively per side. G4 reaches 18.59 mm³ during release. Do not fill a slot between existing rows. Taller obstacles, the guards in arbitrary access corridors and continuous misaligned motion are outside this limited pose check. The dynamic tests below found additional conflicts.

## Slicing and build audit

All [30 STEP solids](validation/exports.json) reopened singly and passed OpenCascade validation. The largest relative volume difference against their meshes was below 0.016%. All 63 supplied printable instances matched the oriented STL quantity labels and embedded project volumes. The independent [inspection](benchmark/project.py) applies instance and part transforms and checks per-plate shadows, extruder, one closed shell per object, bottom contact, labels and sliced object counts. The [X2D volume](https://blog.bambulab.com/xcellence-made-simple-bambu-lab-presents-the-x2d/) used for the envelope was 256 × 256 × 260 mm, stricter than the primary profile's Z allowance.

|Editable Studio project|CLI audit|Layer example|Air / all prints|Min XY gap|Total PLA / support|All plates|
|---|---|---|---:|---:|---:|---:|
|[G4](../gripper-allround-4/print/gripper4.3mf)|[6 plates](validation/g4-project.json)|[Fork and slots](validation/g4-layer.png)|4 / 16|13.51 mm|190.40 / 1.51 g|10 h 22|
|[G5](../gripper-allround-5/print/gripper5.3mf)|[5 plates](validation/g5-project.json)|[Spring and hubs](validation/g5-layer.png)|10 / 25|4.25 mm|208.68 / 0 g|10 h 06|
|[G6](../gripper-allround-6/print/gripper6.3mf)|[6 plates](validation/g6-project.json)|[Arm and bearing](validation/g6-layer.png)|8 / 22|4.30 mm|237.17 / 0 g|10 h 53|

I re-sliced each project in Studio's CLI, plus [G1 plate 1](validation/g1-project.json). All new plates completed. Each starts at 0.20 mm on the embedded 0.4 mm X2D PLA Basic profile, then 0.16 mm on G4/G6 or 0.20 mm on G5. PLA keeps the loaded paths stiff. Changing the leaves to an uncalibrated TPU or PETG changes both the spring and the balance. Inspect the three layers of G5's blade and the G4 internal bridge and tree supports. [Separate plate runs](validation/tray.json) localized four extra ZFiller diagnostics to G6’s station tray. Inspect the [bridge layer](validation/tray.png) around 3.08 mm. The Studio parser reported invalid T65279/T65535 in inherited machine instructions, also on G1. **Re-slice and check the active machine sequence and Preview locally.** GUI opening, support removal, adhesion, fit and machine execution remain unverified. Read [plate gates](PRINT_PRIORITY.md) first.

## What the tests actually measured

### Common transport challenge

[100 identical inputs per design and motion](benchmark/transport.py), seed 508912. The gripper starts loaded and the bodies are free. A bounded attitude controller tilts the thrust axis. Tests vary heading, initial angles, peak acceleration from 0.5 to 2 m/s², friction from 0.2 to 0.5, pivot drag from 1 to 40 µN·m, spring factor from 0.5 to 2 and available thrust from 82 to 100%. The step commands 0.35 s each way. The sine reversal has the same peak and theoretical translation. Relative drift must stay under 6 mm and 8° at 5 ms samples with contact observed and no early abort. Exceeding either bound is a loss of registration and need not mean a dropped brick.

|Starting engaged|Abrupt reversal / Wilson 95%|Smooth reversal / Wilson 95%|Exceeded 20 mm, abrupt|
|---|---:|---:|---:|
|G1|[51/100](results/g1-carry.json) · 41–61%|[99/100](results/g1-eased.json) · 95–100%|5|
|G4|[100/100](results/g4-carry.json) · 96–100%|[100/100](results/g4-eased.json) · 96–100%|0|
|G5|[36/100](results/g5-carry.json) · 27–46%|[100/100](results/g5-eased.json) · 96–100%|1|
|G6|[74/100](results/g6-carry.json) · 65–82%|[100/100](results/g6-eased.json) · 96–100%|1|

Use smooth acceleration, especially for the spring return. G4's positive capture tolerates abrupt reversal once the brick is on all four toes. Angular overshoot reached about 24° on the step versus about 12° with the sine. Motion planning matters as much as peak acceleration.

### Matched end-to-end checks

[Inputs](benchmark/cases.py) use a uniform-area 16 mm disc independently at pickup and placement, ±16 mm vertical offsets, ±5° roll, pitch and yaw, friction 0.2–0.5, local tolerance ±0.15 mm and 0.5–2 m/s² requested acceleration. The trial starts at the station. The simulations do not weld the payload to the gripper. Support bricks are dynamic in this review. Contacts and clearances use convex decompositions, with higher detail evaluated separately by mesh intersection.

1. The [original controllers](results/score.json) bound force and torque independently. With seed 892306, final seated and clear counts were 8, 8 and 10 out of ten for G4, G5 and G6, or 8, 7 and 7 before recovery. G6 improved from [7/10](results/g6-before-retry.json) by detecting a fast empty climb and retrying once. Treat this rerun as diagnostic. Counting seating **before** the unload command reduces these to 8, 7 and 8. The [G4](results/g4-boundary.json), [G5](results/g5-boundary.json) and [G6](results/g6-boundary.json) boundary cases use exactly 16 mm radial displacement at both ends, simultaneous ±5° angles and full ±16 mm heights. Final results were 6, 5 and 7 of ten. Only **6, 1 and 2** respectively were seated before unloading and clear afterward. These are deliberately severe points, without an all-direction guarantee.
2. A [body-axis controller](benchmark/tilt.py) makes lateral force require actual lean. The original [fork](results/g4-tilt.json) missed every pickup on a centered pose and one offset per layout. The [spring gripper](results/g5-tilt.json) met the final gate once. Its repeated nominal brake excursion was 6.148 mm. [G6](results/g6-tilt.json) cleared all ten but three settled late. Centered repeats share the same pickup geometry. This test preserves initial attitude error but lets the controller set the final tilt. It cannot simultaneously enforce an independent attitude error at touchdown.
3. A reduced station force and settle oscillation [restored G4 pickup](../gripper-allround-4/results/tilt-dither-check.json) in 14/20 separate trials. [Sine acceleration](../gripper-allround-5/results/eased-axis.json) improved G5. I then paired these revisions with G6 on **the same 20 new inputs**, four per layout from seed 610249. This is the scored comparison. Different routes, gear, and local tolerance models remain. G4 translates 236 mm, G5 transits then transfers the whole relative grasp into a destination scene and G6 transports longitudinally in one continuous world. No instantaneous correction is applied to the grasp. The longer G6 series includes these same 20 and is never added to them.

[Paired results and intervals](results/review.json) · [G4 inputs and logs](results/g4-paired.json) · [G5](results/g5-paired.json) · [G6 subset](results/g6-qualify20.json)

|Out of 20|Picked / retained|Separated / withdrew|Final seat and clear|Also seated before unload|Pass including native checks|95% Wilson|
|---|---:|---:|---:|---:|---:|---:|
|G4|17 / 17|17 / 17|16|16|16|58–92%|
|G5|20 / 20|20 / 20|17|16|13|43–82%|
|G6|20 / 20|20 / 20|20|16|16|58–92%|

The final gate requires successful lift and transit, translation ≤1.5 mm and orientation error ≤2°, at least 100 mm withdrawal and at most 2 mm prior-course displacement. The strict gate requires the same pose bounds immediately before commanding unload. The last column of counts also respects native mechanism vetoes such as incomplete jaw opening. All accepted cases here were first attempts. G4 had three misses and one failed seat. G5 had three unseated endings, one late seat and three other endings with an arm below the 20° opening criterion. G6 had four late seats. The accepted counts by foundation, stack, overhangs 1, 2 and 3 were 2/2/4/4/4 for G4 and G6, and 2/2/3/2/4 for G5, each out of four. The small panel cannot statistically distinguish the leaders. These checks measure through withdrawal. They do not qualify repeated station resets, brief adverse impacts, or a 1,000-cycle life.

### Why the gravity design still needs a stop

I expanded the body-axis test on the stock-brick candidate to [20](results/g6-qualify20.json) plus [80](results/g6-qualify80.json) per layout, seeds 610249 and 610250. [Full counts and Wilson intervals](results/review.json) include the matched subset. Treat all five layouts separately.

|Out of 100|First pickup|After retry / retained|Released / withdrew|Seated and clear|Seated before unload too|With native vetoes|First-pass accepted|
|---|---:|---:|---:|---:|---:|---:|---:|
|Foundation|97|100|100|100|43|27|27|
|Stack|99|100|100|100|44|34|34|
|Overhang 1|96|99|99|98|77|65|62|
|Overhang 2|98|100|100|97|79|66|65|
|Overhang 3|98|100|100|99|80|69|68|

A final-pose-only score of 494/500 (97.4–99.4% Wilson interval) hides 171 late seats and 62 premature openings. Requiring the full sequence gives **261/500** (47.8–56.5%) with recovery, 256 first pass. G6 rejects opening beyond 18° before the unloading phase. These gates deliberately reject ambiguous sequences. In a [separate 15-case comparison](results/g6-events.json) the first toe passed the nominal wing edge at about 13° with the brick already within the pose gate in 14/15 baseline cases. The pre-command rule can be conservative. Extending the settling motion from 0.42 to 1.10 s triggered premature opening in all 15 versus six with the baseline. I rejected that change.

In 198/500 the carrier center passed 5 mm below nominal before both pairs reached 12°. This scalar alone cannot prove a collision. Direct post-solver observations [found a 0.764 N transient](../gripper-allround-6/results/reactions.json) in the design team's sample. I instrumented [the two deepest descents per supported layout](results/g6-stroke.json) from the first batch independently. **Six of eight** contacted prior bricks with peak direct net force up to 0.712 N. Halving the commanded stroke from 3.5 to 1.75 mm still left six contacts, up to 0.577 N. Selection favors severe events. Neither fraction estimates their frequency. All eight were native successes, showing why those success counts are upper bounds on clean operation. Gate bench motion with a physical stop. A software setpoint alone cannot do this job.

### Baseline and separate design studies

- [G1 station and height gate](results/tongs.json) gave 8/8 independent station lifts, 10/40 seated releases from already-loaded starts with two chances and a 1 mm height gate under biased altitude. [Stall-only](results/stall.json) gave 36/40 on the same placement inputs, split 7/8, 8/8, 6/8, 7/8 and 8/8. Height bias was applied at placement. These phases cannot be multiplied into a whole-cycle rate. Prior G1 figures are historical. No demonstrated overall superiority over G1 is claimed.
- [Free drop](results/free.json) at 22 ±16 mm clearance and friction 0.35 gave 97, 96, 4, 3, 4 successes per 100. Premature release is especially costly on overhangs.
- [G4](../gripper-allround-4/results/rates.json) had 499/500 lifts and retained loads, 471 separations and 414 clean cycles with fixed lower courses and independently commanded forces. [G5](../gripper-allround-5/results/validation.json) had 15/20 native completions and [89/100](../gripper-allround-5/results/station.json) separate station lifts allowing backoff. [G6](../gripper-allround-6/results/holdout.json) had 40 first and 44 eventual native completions in 50. Each design report includes its controls and manufacturing variants. Different protocols and sample sizes preclude a rate ranking from those studies.
- Full moving-course checks cost considerably more than isolated transport checks. I used the 20 paired cases for all three, the full 500 for the original G4 fixed-support experiment and the expanded G6 risk study. The G5 and G6 500-row geometry screens are not dynamic success counts. Beyond 16 mm the [G4 level +Y probe](../gripper-allround-4/results/axis.json) completed through 20 mm and failed at 25–40 mm. [G5](../gripper-allround-5/results/capture.png) and [G6](../gripper-allround-6/results/capture.png) envelope graphics must be read with their respective model limitations.

## Decision matrix

Scores indicate **priority for a bench prototype** within an open row. They do not authorize flight or unattended handling. They use only the common controller comparison for cycle performance, and the separate matched severe panel for positioning. They exclude the different-sized native studies. Whole points are a decision aid. A difference of a few points is not significant.

|Criterion · maximum|G4|G5|G6|How awarded|
|---|---:|---:|---:|---|
|Complete reliability · 30|24|20|24|30 × fraction accepted on the matched 20, nearest whole point, halves up. Includes the native mechanism checks.|
|Carried mass · 25|25|20|20|Deck included. 25 at ≤32 g, 20 at ≤35, 10 at ≤38, 5 through 40. Over 40 is disqualifying.|
|Print and assembly · 15|12|6|9|Start at 15. Deduct 3 for a supported replacement brick, 3 for rod cutting, 3 for controlled pivot fits, 3 for spring preload and calibration where applicable.|
|Position tolerance · 10|6|1|2|One point per pre-seated and cleared case at the simultaneous limits. Original force-controller test, a diagnostic of position sensitivity.|
|Predicted durability · 10|8|4|6|Base 8 with bonded joints and no fatigue validation. Deduct 2 for sliding journals and 2 for cyclic thin flexures.|
|Hardware and availability · 5|5|3|4|5 for common nylon fasteners and glue. Deduct 1 per additional stock type, carbon and station weights.|
|Repair · 5|4|4|3|Deduct one for bonded assembly and one for retained pivot hardware. Restore one when the primary wear element is a separate replaceable leaf.|
|**Bench priority / 100**|**84**|**58**|**68**|Order G4, G6, G5.|

The same mass rule assigns G1 5/25. It has no paired full-cycle or boundary result and so no defensible total. Keep a working G1 as a control, especially if the deck is absent. At 39.14 g with the deck, only 0.86 g remains for mass variation. All three new designs are passive and below 40 g by estimate. None qualifies for tight adjacent rows. If no special upper brick is allowed, remove G4 and test G6 with the travel stop. G5's blade can be printed and calibrated separately. A material change alone does not solve its station margin.

The lead reflects G4's mechanical simplicity and mass. With the position column removed completely G4 would still lead 78 to 66. The primary uncertainty is whether a real guard strut and unloaded fork execute the short indexing stroke. Validate that before pursuing a combined design. See [the independent recommendation](FINAL_RECOMMENDATION.md) and [release audit](validation/README.md).
