# X2D • G4 print sequence

Open **[gripper4.3mf](gripper4.3mf)** as a project in Bambu Studio. Use a 0.4 mm nozzle and dry PLA Basic on clean textured PEI. Only bench prototypes are proposed. First make plate 6, then 1 and 2. Check the fork in the loose brick and a stack by hand before spending time on 3–5.

|Plate|Parts|PLA incl. support|Slicer total time|
|---|---|---:|---:|
|6|fit-gauge ×1|1.14 g|9m 28s|
|1|fork ×2, spine ×1, mount ×1|3.95 g|20m 27s|
|2|keyway-brick ×1|25.33 g|2h 27m 04s|
|3|frame ×1, nest ×1|78.74 g|3h 33m 54s|
|4|stop ×4|33.20 g|1h 34m 25s|
|5|saddle ×4|48.05 g|2h 16m 33s|

[Studio CLI estimates](slice-summary.json), 190.40 g and 10h 21m 51s across six separate jobs, about $3.81 at the profile's $19.99/kg. Airframe, brick and coupon alone take 2h 56m 59s. No extras on the plates. Startup purging, machine calibration, drying, transfers and failed parts may add time or material. The toolpath tally assigns ~1.51 g to tree support and ~23.83 g to the cleaned brick assuming all non-support extrusion remains. No support on the other plates. Weigh finished pieces.

## Setup and inspection

1. Retain the embedded X2D High Quality 0.16 mm profile, Arachne walls, 0.2 mm first layer, 0.15 mm elephant-foot compensation and machine PLA cooling/flow. Preserve filament slot 1. Confirm your build plate and calibrated flow. The [profile](../bambu-x2d-settings.json) sets defaults. Object-level loops, gyroid percentage and support are in the project. Avoid changing all parts together.
2. Gauge first. Measure the 7.2 mm open keyway, 7.8 × 3.1 mm rectangular pocket and 2.3 mm clearance bore. Aim for within 0.15 mm on flat dimensions and free M2 passage. Calibrate extrusion, elephant-foot or hole compensation on the gauge alone and recheck the joint before copying a correction.
3. Air parts lie flat in their bending planes, mount bosses up. Three perimeters, 15% gyroid, 60/90 mm/s external/internal walls. The narrow fork tips fill primarily with perimeter lines. No support. Verify both tips, the 2.1 mm spine slots and the 3.1 mm fork slots. Approximate targets per [path tally](slice-summary.json) are 0.86 g per fork, 1.38 g spine, 0.85 g mount. Check deviations above 10%. Reject missing lines or lifted corners.
4. Brick stands upright in the family frame. Use three perimeters, 12% gyroid and automatic tree support with a requested 5 mm outer brim. Verify Preview for first-layer anchoring and access. Remove outside trees first with flush cutters. Ease thin branches away from under each wing and throat without twisting the teeth. Deburr the four keyways without rounding their bearing edges. Check for trapped material with a backlight. Inspect the underside and teeth closely. The slicer generated a floating vertical shell path, so confirm continuity on the actual part. Support removal and surface quality remain untested.
5. Frame and nest print foot down. The long guides lie on their sides to preserve alignment and resist sliding loads. Two walls and 12% gyroid except three walls on the nest. Dry-fit the feet in the frame before glue. Four stops are 8 mm thick, four saddles 14 mm. Check frame flatness and matched saddle heights within 0.25 mm.
6. Studio CLI 02.09.02.65 loaded and sliced all six plates successfully with empty per-plate warnings. The parser logged invalid T65279 and T65535 commands in the machine profile. **Re-slice in your installed Studio and inspect Preview before printing.** No raw G-code is supplied. GUI opening, printer firmware compatibility, fit and print quality are unverified. See [raw summary](slice/result.json) and [inspected toolpaths](slice/toolpaths.png).
7. To replace one part, save a copy of the project, retain a single instance on the relevant plate and re-slice. Preserve orientation and material. Loose bed-oriented STLs are in [stls](stls/). Reprint plate 1 as a set if an adhesive joint splits.

The target assembled airborne mass is 4.25 g. Stop and investigate above 5 g, or at any visible skew or binding. Check total payload including positioning hardware against 40 g before any further development.

### What the shell flags mean here

The [tag audit](slice/shells.json) and [two-layer overlays](slice/shells.png) use Bambu's generated motion, including arcs. The plate 1 “Floating vertical shell” tag is inside the **spine** at Z 1.64 mm over surrounding walls and gyroid. The joint's perimeter is present below. Neither fork, the mount nor the screw holes have that tag. On plate 2 at Z 30.28 mm, a small internal closure at the brick center spans about 2.33 × 5.37 mm in path centers. Short paths cross sparse material there. It is away from the wing cuts. Reject visible sag or loose material that disrupts the central joint. Plates 3, 4 and 5 have 872, 4 and 4 such feature tags. The first tags correspond to interior fill on the frame and guide ribs. Inspect Preview for unsupported islands, especially at the nest, and check the cured parts for flat feet and intact guide faces. These are feature names, not Studio error messages. The overlays are not a physical bridging test.

Profile defaults include six top layers, four bottom, a 0.42 mm default line width, aligned seams, 25 mm/s bridges, two top support-interface layers, 0.16 mm upper separation, 0.98 flow ratio and zero XY contour/hole offset. [Settings](../bambu-x2d-settings.json) retain the machine preset's speed, acceleration and cooling tables. Check changes to bed adhesion on the gauge and flat frame.
