# G7 build and fit

[Editable Bambu project](gripper7.3mf) · [Assembly movie](assembly.mp4) · [Parts](SHOPPING_LIST.md) · [Checks before loading](BENCH_PLAN.md)

![Exploded assembly and seated fork](assembly.png)

## Print

Use the [two-plate project](gripper7.3mf) with the [checked profile](audit.json). Plate 1 has eight flat PLA pieces. Plate 2 has one G7 brick, feet down, with tree supports and a brim. For a stack of three G7 bricks repeat only plate 2 twice. Keep support scars off both keel flats, all four slot walls, the undersides of the wing peaks and the inner sloping faces. Check for rocking on a plain flat surface. Reject a warped brick. The files in [gripper](gripper/) are unpositioned print solids in millimetres. [The brick](brick/) keeps the family coordinate system, including a bottom plane at Z = 4 mm. Drop each individual file to the bed before slicing if importing separately.

The [sliced copy](sliced.3mf) records the check on a Bambu Lab X2D with a 0.4 mm nozzle, 0.16 mm profile and PLA Basic. Inspect profiles and supports on your machine. Use the editable file for changes. Colors identify parts in the figure. A single PLA spool suffices.

## Dry fit on a plain surface

All dimensions below come from [the generator](g7.py) and [the G4 lap and wing definitions](../gripper-allround-4/g4_cad.py). Positive X runs from the short end of the green spine toward its long end. The fork nearest the raised tab is the first fork. The drawing shows the installed orientation, looking toward the long side of the brick.

1. Fit the two orange forks up into the two spine slots. Both sets of toes point inward. Set the bridges square and level with their centers 58 mm apart. The mount center is 10 mm from the first fork and 48 mm from the far one.
2. Feed the two long purple guides up under the first bridge. Their U slots straddle the bridge. Set their center planes 7.5 mm either side of the spine center plane. The longer descending ramp points toward the far fork. Check both guides face the same way.
3. Fit the two short teal heels on the far bridge at the same transverse offsets. The projecting flat toes of the heels point along positive X, away from the long guides. Use calipers and a square to hold the offsets. There are no transverse locating stops.
4. Push the raised spine tab up into the underside of the gold mount. The bosses face up, holes on the transverse axis. Check that all four lifting tips can enter their slots together. Confirm the dry stroke below before bonding.
5. Bond the two bridge laps, four guide laps and mount shoulder sparingly with PLA-compatible gel CA. Keep the sliding faces dry. Follow the adhesive label and allow full cure. The total adhesive allowance is 0.10 g. Weigh after curing.
6. Fit two nylon M2 × 8 screws upward and nuts above an inert board template. Check boss contact, thread length, headroom, deck and cable clearances independently. The reference meshes omit the installed positioning deck and wiring.

## Hand stroke

Keep both long sides clear. Put a G7 brick upright on its flats. No cradle, alignment rail, tape, stop, or clamping force should act on it. Use a supported dummy carrier. Keep all four guard arms off the surface.

- Align each fork with its pair of wing slots, 6.4 mm toward the short end from the corresponding crest. Lower the toes through the slots to the unloaded position, 4 mm below their carrying position. The long guides run on the inner sloped faces. The short heels square the far end.
- Slide 6.4 mm toward the long end. Take up the slack gently. Confirm four engaged tips before lifting. The skids guide the motion. The orange tips carry the load.
- Let the brick rest fully across both lower bricks. Lower the carrier alone by 4 mm, hold gentle downward pressure, reverse the 6.4 mm travel, then lift through the slots. Stop if a tip catches or either lower brick moves.

The hand travel is the relative motion between the parts. The bench simulation also tests force and travel commands that can produce different displacements when a tip sticks. A stalled proof pull is a failed pickup. Support the load and inspect the engagement by hand before proceeding.
