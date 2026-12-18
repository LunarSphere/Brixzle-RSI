# G4B bench build

[Assembly animation](assembly.mp4) · [Editable X2D project](gripper4b.3mf) · [Studio slice](sliced.3mf) · [Mass and plate audit](audit.json) · [Bench sequence](BENCH_PLAN.md)

This is an experimental build. Use a stationary dummy board and a guard template. The video shows the fasteners schematically and omits the Lighthouse envelope. Check the real envelope before fitting hardware.

## Print order and inspection

1. Open the project with the embedded X2D 0.4 mm, 0.16 mm High Quality profile, textured PEI and PLA Basic. The six plates passed [Studio's slice](result.json) with empty plate warnings. The [CLI log](cli.log) still flags T65279 and T65535 for each plate. Check the installed machine profile, nozzle changes and start/end sequence in Studio and resolve any remaining machine warnings before using the slice.
2. Begin with **plate 6**. The [coupon](fit-gauge-x1.step) checks the 7.6 mm root width, 7.8 × 3.1 mm spine tab opening and 2.3 mm clearance bore. Reject deviations larger than 0.15 mm, the envelope in the [test inputs](cycles4b.py). Check the real lap fit separately.
3. Print **plates 1 and 2**. Keep the fork bridges flat. Leave the brick upright with its tree supports and brim. Check Preview for closed shell walls, support under the central closure and clear keyway mouths. Remove supports without grinding the lifting faces. Examine the four lips for cracks, strings or delamination. The identifying feature of 4B is the taper from 7.6 mm at the root to 8.8 mm at the outside. A parallel 7.2 mm slot belongs to G4.
4. Wait until the loose release test passes before committing PLA to the ground station on **plates 3, 4 and 5**. Mark the first two saddles on plate 5 as +Y and the other two as −Y before removal. The existing [G4 ramp station](../gripper-allround-4/pickup-study/print/PRINT_GUIDE.md) can be reused intact.

|Plate|Contents|Studio PLA with support|Studio time rounded to minutes|
|---|---|---:|---:|
|1|Two fork bridges, spine and mount|3.80 g|20 min|
|2|Tapered brick|25.20 g|147 min|
|3|Frame and nest|78.74 g|214 min|
|4|Four end stops|33.20 g|94 min|
|5|Two handed pairs of ramps|48.08 g|136 min|
|6|Gauge|1.13 g|9 min|

All plate totals come from the [path audit](audit.json), including support and brim. Allow extra time for handling. The [STEP and STL sources](GRIPPER_MANIFEST.md) use millimetres. For the intended orientations use the project.

## Airborne assembly

![Dimensions and lost motion at one crest](fit.png)

Orient +X from the short end of the spine toward the long end. Viewed from the short end, the yokes straddle the brick and all toes point inward. Seat the two bridges in the lower notches, vertical and parallel, on 58 mm centres. Check both directions with a square. The width across each printed bridge in X is 1.6 mm. Use the matching 4B spine with 1.9 mm lap slots. The G4 spine has a different fit.

Dry fit the offset spine tab into the mount with its bosses up. Check both toe pairs against the same level datum, allowing 0.25 mm spread and ±0.2 mm fork spacing as in the [G4 assembly tolerances](../gripper-allround-4/ASSEMBLY.md). Run the first bench check. Apply small gel CA fillets only at the lap and tab shoulders and hold square through full cure. Keep all sliding surfaces dry. Weigh the cured assembly with two screws and nuts. Insert M2 × 8 nylon screws from below through the 30 mm hole pattern on an inert fixture, nuts on top. Verify boss seating, thread projection and free space around the guards and deck.

## Station

Seat the nest in the central frame pocket. The short stops face inward along X. The −X inner plane sits 74.7 mm from centre and the +X one 72.3 mm. Install the +Y saddles along the far side with +X pointing right, then the −Y pair nearest you. Tall guide flares face outward. All four short shelves must **descend toward +X** by 4.48 mm over 14 mm. The loaded span travels only 6.4 mm along those shelves. Use the [handed ramp check](../gripper-allround-4/pickup-study/print/PRINT_GUIDE.md) for the height comparison. Temporarily clamp the feet from outside and verify that all four guard spokes bear on the shelves. Bond only after the station test passes. Keep both long sides of the destination open.
