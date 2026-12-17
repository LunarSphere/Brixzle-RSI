# Assembling the fallback gripper and its pickup base (#249)

**What this is.** Gripper 2 (the self-closing gripper with a plunger and latch) was not made printable: see [REPORT.md](REPORT.md). This is the fallback: gripper 1's weight-locked tongs, unchanged except for a new mount plate held on the Crazyflie by rubber bands, and gripper 1's pickup base, unchanged. Nothing here has been printed, built or flown. The figures are renders of the CAD (`gripper2-fallback-assembly.mp4` plays the same seven steps). Parts to buy are in [SHOPPING_LIST.md](SHOPPING_LIST.md), the tests to run by hand are in [BENCH_PLAN.md](BENCH_PLAN.md).

Where this file says a number about a printed part, it is from the CAD (`g2_fallback.py`, `g2_mount.py`). Which files were copied unchanged from gripper 1 is listed at the end of this file.

## Before you glue

**Cut the 2 mm carbon rod** (wet or outdoors, dust mask on). Lengths are from `design.rods()` of gripper 1.

| Rod | Length (mm) | Goes in |
|---|---|---|
| Pin | 66.6 | The centre hole of all arms and both hubs |
| Outer tie | 63.6 | The two outer arms |
| Inner tie | 57.6 | The two inner arms |
| Short stub | 18.3 | The outer arm at the stub end |
| Long stub | 21.3 | The inner arm at the stub end |
| See-saw pivot (base) | 53 | The see-saw stand and both see-saws |

**Fit the holes.** Printed holes often come out small. Gripper 1's list, unchanged: arm centre (pin) hole must spin freely on the rod (drill 2.2 mm if not); hub centre hole, tie holes and stub holes should be a snug push fit (drill 2.0 mm); the curved slots in the hubs should let the tie rod slide (file them). The mount plate has no hole under 3 mm.

**Names.** The *front end* is the end where the spine's tab sits close to a hub. The other end is the *stub end*.

## The gripper

1. **Sort the arms.** All four print the same. Turn two over so their fingers point the other way. Two matching arms make the **outer pair**, the two turned ones the **inner pair**. Mark them: front outer, front inner, back outer, back inner.
2. **Spine and hubs.** Drop the spine into the slot on top of each hub until its notches seat. Push the pin through both hubs to line them up, glue the spine to the hubs, and pull the pin out before the glue reaches it.

   ![Step 1](fallback-g1/figures/step1.png)
3. **Mount plate.** Glue it onto the spine's tab, the two round pads facing up, its 50 mm side across the spine. The two 3.4 × 5 mm slots are at the ends.

   ![Step 2](fallback-g1/figures/step2.png)
4. **Nuts and arms.** Press an M4 nut into each arm's tail and glue it. The nut is 0.6 mm thicker than the arm: push it flush on the face that touches the neighbouring arm, so the extra sticks out the other way (flush on the inner face for outer arms, on the outer face for inner arms).

   ![Step 3](fallback-g1/figures/step3.png)
5. **Pin.** In a row, front to back: front outer arm, front inner arm, front hub, back hub, back inner arm, back outer arm. Push the pin through all of them. It sticks out about 1.5 mm past each outer arm. **Glue it to the two hubs only.**

   ![Step 4](fallback-g1/figures/step4.png)
6. **Tie rods.** The 63.6 mm rod through the front outer arm, through the curved slot of both hubs on that side, and into the back outer arm. The 57.6 mm rod for the inner pair in the other slot. Ends flush with that pair's arms. **Glue to the arms only.**

   ![Step 5](fallback-g1/figures/step5.png)
7. **Stubs.** On the two back arms only, glue a stub into the small lower hole by the nut, pointing away from the gripper: the short one in the outer arm, the long one in the inner arm. Their inner ends sit flush with the arm's front face and the tips end level.

   ![Step 6](fallback-g1/figures/step6.png)
8. **Check the swing.** Hold it level, squeeze the arms shut and let go. Both pairs must swing fully open on their own. If one sticks, free it before going on.
9. **Mount on the Crazyflie.** Lay the plate against the board's underside with the two pads on the board where gripper 1's screws went (the two 2.1 mm holes, 15 mm either side of the centre; the pads are flat and must not go into the holes). Pass a rubber band through each end slot and round the drone's body so that it presses the plate up. In the CAD the pads end 0.05 mm below the board's underside and the plate body is 1.67 mm clear of the frame. How the bands are routed on your drone is yours to decide: the picture shows two bands over the top of the board, drawn only as an illustration. The closing and lifting loads go through the pads, not through the bands; if the plate rocks, add a band or a second turn. Check by eye that nothing on your drone is in the way.

   ![Step 7](fallback-g1/figures/step7.png)

**Possible play** (gripper 1's note, unchanged): the arm pairs can slide up to about 2.8 mm along the pin, which the sim does not model. If the fingers wander, thread a short spacer (about 2.4 mm) onto the pin between each inner arm and its hub in step 5. Untested.

## The pickup base

1. **Ribs.** Glue the eight ribs into the base plate's outer pockets: thick straight end down, small ledge and slope facing inward.
2. **Nest.** It only works one way round. Along its top are two high points; one is close to one end (8 mm in). **That end faces the see-saw stand.**
3. **See-saw stand.** Glue it into the pocket at that end.
4. **See-saws.** Place each between its pair of cheeks, nut holes at the end **away from** the nest. Push the 53 mm pivot rod through everything. Glue the rod to the stand only. Both see-saws must swing freely, with the nut end resting on the stand's ledge.
5. **Weights.** Press and glue one M4 nut into each hole, two per see-saw. By design each free end then pushes up about 2.5 g (predicted from CAD); 2 to 3.5 g on a scale is fine.

**Using it.** The brick sits on the nest the same way round as the nest: its high point close to an end goes toward the see-saws. The drone lands with the gripper's stub end toward the see-saws.

## Files copied unchanged from gripper 1 (`clean_results/gripper-allround/`, commit `c6a0d10`)

`bambu-x2d-settings.json` (the printer profile), and the geometry of the arms, hubs, spine and every base part, regenerated by the same code (`design.py`, `station.py`, imported read only) into `fallback-g1/stl/` and `fallback-g1/step/`. The only new printed part is the mount plate (`g2_mount.py`). The print project is `fallback-g1/gripper1-rubberband-and-base.3mf`; the same parts lying as they print are in `fallback-g1/stls/`.
