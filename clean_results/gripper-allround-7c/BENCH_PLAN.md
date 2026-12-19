# G7C assembly and optional unpowered checks

**Skip the print if the purpose is reliable pickup and placement with 20–40 mm residual errors.** The [results](REPORT.md) do not justify that experiment. A single unpowered pair can answer narrower questions about blade stiffness, sliding friction and camera visibility. No hardware trial has been run.

[Editable project](gripper7c.3mf) · [Checked slice](sliced.3mf) · [Part files](GRIPPER_MANIFEST.md) · [Static clearance checks](verification.json)

![Loaded assembly and separated print parts](assembly.png)

## What to print

Use the editable project if you choose to test. Plate 1 contains the twelve airborne prints. Plate 2 contains one dedicated C brick, flat keels down. Start with one copy of each. A full G7C stack needs two more copies of plate 2. The C brick has different keel flats and keyways from the E brick in the G7B project. The archived [slice](audit.json) uses a Bambu Lab X2D, 0.4 mm nozzle, PLA Basic, 0.16 mm profile and tree support on the brick. Review the plate and profile on the intended machine before printing.

Keep both flat strips under the brick level. Remove the brim and clear support residue from the slots and undersides of the wing peaks. Reject rocking feet or curled blades. The two narrow ribs must each run continuously up the back of a flat blade. A broken rib, visible layer separation or a blade that takes a set after a gentle push is a reason to stop. All dynamic models treat these parts as rigid.

Use the [previously sourced nylon M2 × 8 screws, nuts and PLA-compatible gel CA](../gripper-allround-7b/SHOPPING_LIST.md). Two screw and nut pairs and a small amount of cured glue were budgeted. The listings have not been rechecked. Weigh the actual gripper with hardware and markings. The [estimate](audit.json) leaves only about 0.056 g below 5 g.

## Assemble on a dummy carrier

Dimensions in millimetres follow the [assembled solids](guides7c.py), [print orientations](build7c.py), [guide profiles](../gripper-allround-7b/design7b.py) and [fork planes](../gripper-allround-7/g7.py). Use a square and calipers. There are no transverse locating stops.

1. Take the short end of the green spine as the starting end. Positive X runs lengthwise toward the long end. Positive Y runs across the brick away from the fixed side camera. Seat the two orange bridges in their spine slots, tips pointing inward. The bridges sit 58 apart. The first bridge sits 10 from the mount center. The second sits 48 from it.
2. Slip the purple guides up under the first bridge, centered at Y = ±7.5. Their flat sections extend toward the second bridge. Fit the short teal heels at the same Y positions under the second bridge. Point their sloping tails back toward the long guides.
3. Fit the two little brackets to the face of the first bridge that looks toward the second. The short horizontal bars run along positive X. The near bracket is on the camera side, negative Y. The far bracket is its mirror. Center their bar ends at Y = ±30.6 and Z = 65.9 in the brick frame. This places the bar tops 11.8 below the top of the orange bridge. The vertical stems point down, 12.4 ahead of the first bridge center plane.
4. Center a red blade on each sloping pad with its rib facing up and smooth face toward the brick. At the top of the rib, the end closest to the blade edge goes against the bracket. The rib should butt against the outside edge of the pad. The blades slope down and out, reaching Y = ±71. Both tips should have the same height.
5. Fit the raised tab of the spine into the gold mount from below with the two bosses up. Dry-fit the parts before bonding. Keep the strokes below clear of the blade tips and glue. Follow the adhesive label, allow a full cure and recheck alignment and mass. Attach to an inert board template only. Reference meshes omit the installed deck and cables.

## Hand checks

Keep both long sides open. The [adjacent row interference check](verification.json) rules out an occupied neighboring lane. Use a loose brick on an ordinary flat surface with no cradle, alignment rails, tape or clamp. Support the dummy carrier throughout.

- Match the wider slot pair to the first bridge. At the outside wing edge the openings measure 12.45 and 8.95 according to the [profile test](test_7c.py). Position the toes 6.4 toward the short end from the carrying position and lower them through all four slots. At the bottom of the stroke the fork is 4 below the carrying position.
- Slide 6.4 along positive X. Take up slack gently and check the four toes separately from both sides. If any toe misses, support the brick, lower the fork, reverse the slide and lift the fork out. Stop on a snag, tip, scrape, or movement of a lower brick.
- Rest the brick fully across the two lower bricks. Lower only the fork by 4, reverse the 6.4 slide, then withdraw vertically. Keep the guards, frame, mount and spine clear. These are the [ideal CAD positions](verify7c.py). The simulated approach starts farther back and uses force to slide into engagement.
- Only after repeatable centered dry fits, compare small signed offsets along and across the brick with the same initial heading. Measure blade-tip flex, brick drift, rotation and contact location. Record refusals as misses. Do not push through a stalled blade or use the 40 mm placement misses as hardware instructions.

## Fixed camera checks

Register the overhead D455, fixed side D405 and Lighthouse work frame using stationary references. The [digital views](../gripper-allround-7b/sight7b.py) assume a known target and orientation. The wider slot pair identifies the intended end. Confirm that the two deck marks, both near-side stems and both wing marks stay visible past the new brackets through the pull and release. Record actual timestamps, occlusions, disagreement and known offsets before trusting any label. A missing view, inconsistent pose or partial engagement should end the attempt. Use marks for a decision only. Do not correct position, change heading from a live image or retry within the same trial.

For each miss, record whether the fork came away empty, how far the load moved, and whether anything besides the intended grip surfaces touched it. Use the [reported limits](REPORT.md) to compare with the simulation. A camera approval on an incomplete grip is a stop condition even when the brick appears to lift briefly.
