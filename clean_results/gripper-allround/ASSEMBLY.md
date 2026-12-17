# Assembling the gripper and the pickup base (#249)

Nothing here has been printed or built yet. The steps follow the CAD. Parts to buy are in [SHOPPING_LIST.md](SHOPPING_LIST.md).

![Assembly drawing](assembly-guide.png)

## Before you glue

**Cut the 2 mm carbon rod** (cut it wet or outdoors, and wear a dust mask):

| Rod | Length (mm) | Goes in |
|---|---|---|
| Pin | 66.6 | The centre hole of all arms and both hubs |
| Outer tie | 63.6 | The two outer arms |
| Inner tie | 57.6 | The two inner arms |
| Short stub | 18.3 | The outer arm at the stub end |
| Long stub | 21.3 | The inner arm at the stub end |
| See-saw pivot (base) | 53 | The see-saw stand and both see-saws |

**Fit the holes.** Printed holes often come out small.

| Hole | Should be | Drill if needed |
|---|---|---|
| Arm centre (pin) hole | Spinning freely on the rod | 2.2 mm |
| Hub centre hole, tie holes, stub holes | A snug push fit | 2.0 mm |
| Curved slots in the hubs | The tie rod slides without catching | Sand or file |

## Gripper

**Names.** The *front end* is the end where the spine's tab sits close to a hub. The other end is the *stub end*.

1. **Sort the arms.** All four print the same. Turn two over so their fingers point the other way. Two matching arms make the **outer pair**, the two turned ones the **inner pair**. Mark them: front outer, front inner, back outer, back inner.
2. **Spine and hubs.** Drop the spine into the slot on top of each hub until its notches seat. Push the pin through both hubs to line them up, glue the spine to the hubs, and pull the pin out before the glue reaches it.
3. **Mount plate.** Glue it onto the spine's tab, round bosses facing up, long side across the spine.
4. **Nuts.** Press an M4 nut into each arm's tail and glue it. The nut is 0.6 mm thicker than the arm. Push it **flush on the face that will touch the arm beside it**, so the extra sticks out the other way. That means flush on the inner face for outer arms, and on the outer face for inner arms.
5. **Pin.** In a row, front to back: front outer arm, front inner arm, front hub, back hub, back inner arm, back outer arm. Push the pin through all of them. It sticks out about 1.5 mm past each outer arm. **Glue it to the two hubs only.**
6. **Tie rods.** Slide the 63.6 mm rod through the front outer arm, through the curved slot on that side of both hubs, and into the back outer arm. Do the same with the 57.6 mm rod for the inner pair, in the other slot. Ends sit flush with that pair's arms. **Glue to the arms only.**
7. **Stubs.** On the two back arms only, glue a stub into the small lower hole by the nut, pointing away from the gripper. The short one goes in the outer arm, the long one in the inner arm. Their inner ends sit flush with the arm's front face, and their tips should end level.
8. **Check the swing.** Hold it level, squeeze the arms shut and let go. Both pairs must swing fully open on their own. If one sticks, free it before going further.
9. **Mount.** Put the two M2 screws up through the plate and the Crazyflie's two side holes, and fit the nylon nuts on top. Don't overtighten on the circuit board. In CAD it clears the drone by at least 1.7 mm whichever way round it is mounted. Check by eye that nothing on your drone is in the way.

**Possible play:** the arm pairs can slide up to about 2.8 mm along the pin, and the sim didn't model that. If the fingers wander, thread a short spacer (about 2.4 mm) onto the pin between each inner arm and its hub in step 5. This is untested.

## Pickup base

1. **Ribs.** Glue the eight ribs into the base plate's outer pockets: thick straight end down, small ledge and slope facing inward.
2. **Nest.** It only works one way round. Along its top are two high points. One is close to one end (8 mm in). **That end faces the see-saw stand.**
3. **See-saw stand.** Glue it into the pocket at that end.
4. **See-saws.** Place each between its pair of cheeks, nut holes at the end **away from** the nest. Push the 53 mm pivot rod through everything. Glue the rod to the stand only. Both see-saws must swing freely, with the nut end resting on the stand's ledge.
5. **Weights.** Press and glue one M4 nut into each hole, two per see-saw. By design each free end then pushes up about 2.5 g (predicted from CAD). A reading of 2 to 3.5 g on a scale is fine.

## Using it

- The brick sits on the nest the same way round as the nest: its high point that is close to an end goes toward the see-saws.
- The drone lands with the gripper's stub end toward the see-saws.

Next: the hand tests in [BENCH_PLAN.md](BENCH_PLAN.md).
