# G5 • build the two spring returns

Use the [order list](SHOPPING_LIST.md), [X2D print guide](print/PRINT_GUIDE.md) and [bench criteria](BENCH_PLAN.md). First build on an inert mount fixture. Leave the real aircraft disconnected. Work over a tray and keep adhesive away from moving interfaces.

![Exploded assembly](assembly-guide.png)

The [CAD film](gripper5-assembly.mp4) shows part locations. Installation paths are illustrative. Gold parts are the flat leaves, orange parts are jaws, gray parts are carbon rods. No nuts go in the air except the two M2 mount fasteners.

## Identify the ends

The brick peak only 8 mm from an end faces the station stand. Call that end **back**, toward increasing X. The four hook fingers surround the two peaks. The two jaws farthest apart along X are **P**, both on the same side of the brick. The other pair are **M**, pointing the opposite way. Place the assembly over the brick with the stub end toward the stand. Keep the orientation throughout. The mount's long axis crosses X.

## Gripper

1. Print the coupon and gauge on plate 2. Measure the leaf force in both directions. Only then print plate 1. Check that you have one spine, one mount, one spring-hub with two angled *rectangular* holes, one stop-hub without those holes, two leaves and four identical jaws.
2. Cut the six pieces of round carbon with the [cut schedule](SHOPPING_LIST.md#8-rod-cuts). Dress both ends without reducing working diameter. Check the 64.6 mm pivot turns freely in every jaw. Fit by hand using the gauge and pin vise. Aim for 0.15–0.25 mm **diametral** clearance at the rotating jaw pivots. The two fixed hub bores and fixed tie/stub seats should accept a rod with slight finger pressure. Do not hammer, force, or spin a power drill into the thin eyes.
3. The front end of the spine is the end nearest the rectangular mounting tab. Seat **spring-hub at the front** and stop-hub at the back. Slide the spine into both hub top notches and use the pivot as a dry alignment mandrel. Set center spacing to 49.2 mm. Wick a pinhead of CA onto each *spine* interface only, then remove the mandrel before glue can reach it.
4. Slip the mount over the spine tab with the round bosses uppermost. Center the tab within the slot, seat the two contact faces and bond the tab shoulder. Confirm the plate is level and square to the spine. Let the adhesive cure per its instructions.
5. Install a leaf on each side. From the space between hubs, feed the narrow, straight end forward through a rectangular socket. Leave **0.4 mm** of root protruding outside the front face. The wide short **paddle points inward toward the pivot axis** and sits near the back hub. Its inside corner should begin 39 mm behind the spring-hub's inner face. Use the gauge as a fit check. Bond only at the outer face of the socket using adhesive transferred on a pin. Flooding farther down the beam shortens the 39 mm bending span and raises the force. The tip is free and has no adhesive.
6. Alternate jaw directions. Facing along X, slide the common pin through front P, front M, spring-hub, stop-hub, back M and back P. Verify the hand-assembled positions against the table below. Pin ends protrude about 1.5 mm outside the P jaws. Bond only to the two hubs. Keep jaw faces apart and keep the arm pivots dry.
7. Preload one leaf at a time. Hold both jaws in a pair at the open stop with the tie eyes aligned to the **upper ends of the curved slots**. Slip the 61.6 mm P tie through the front P eye and corresponding hub slot. With a smooth blunt tool, depress the paddle along the slot toward the closed end by about 3 mm. Pass the rod over the paddle, through the rear hub and into the matching back eye. Release the tool. The leaf must urge the tie upward toward open. Install the 57.6 mm M tie on the opposite side the same way. With tie ends flush with matching outside faces, tack each end to its jaw only. Never glue a curved slot or the paddle.
8. Insert the 18.3 mm P and 20.3 mm M stubs into the rear jaws' tail holes. Their inner ends sit flush with the forward faces. Their outer ends should finish level at X = 68.5 mm. Check they engage separate station levers and bond at the fixed eyes only. Total airborne cured glue allowance is 0.08 g.
9. Close and release each side separately. The full range is 0° to 30°. Each must return to at least 28°, without a sticking point. Check for axial walk. The jaw pair can shift about 1.8 mm before it meets a hub. If it shifts more than 0.5 mm from center under repeated load, reject the test assembly pending thrust spacers and recheck the mass and sweep. Keep the mechanism unloaded when stored.
10. Check mounting on a rigid 1.5 mm dummy board with two 2.1 mm holes 30.0 mm apart. The intended unpowered Brushless interface puts the bosses against the board and the brick length parallel to the drone X axis. Two nylon M2 × 8 screws pass upward through plate and board into two M2 nuts. Confirm screw end and header clearance before any real installation. Tighten only enough to prevent movement. The checked mesh lacks some board details. Do not power or operate a drone for these tests.

| Airborne center positions, brick X in mm | Front | Back |
|---|---:|---:|
| P jaws | −9.0 | 51.0 |
| M jaws | −7.0 | 49.0 |
| Hubs | −3.6 | 45.6 |

[CAD coordinates and parts](print/gripper5.json) place the pivot at brick Z = 76 mm in carry and the motor-plane center at X = 4.93 mm, Z = 100 mm. This is a different reference from the original steel-weighted tongs.

## Station

1. Place the floor pockets upward on a flat, stiff table. The large rectangular stand pocket identifies the back. Dry-fit eight ribs, two per side. Wide feet enter the pockets, guide mouths flare outward and ledges face inward. Square the walls to the floor. Dry-fit a dummy guard template before bonding. A warped plate or unequal rib heights invalidates pickup tests.
2. Glue the nest in the long center pocket with its short peak-to-end distance facing the back, like the brick. The keel hooks must hang free in the central channel. Verify a vertical hand lift from the nest before bonding.
3. Bond the stand into the rear pocket with the stop shelf under the weighted ends. Place the two levers flat between their cheek pairs. Long flat noses face the nest. Put one plain steel M4 nut in each hex pocket, centered across the 13 mm width. Bond the nuts, two per lever. Keep them clear of the cheeks.
4. Feed the 53 mm carbon axle through both free-running levers and all cheek holes. Glue to the fixed cheeks only. The levers must settle onto their stops and return immediately when released. Verify left and right lift independently. Do not add weight blindly. Too much force increases wing insertion resistance.
5. Fit the brick. At full dock the station ledges allow 6 mm below suspended height. This is only for pickup. At the destination allow about **4 mm** of relative sink and wait for opening. A station-depth press on a stack can hit the lower brick. Keep both sides open to the gripper.

![Assembly with reference mesh](assembly.png)

## Troubleshooting and replacement

- **One side shuts late.** Check the corresponding nose force, straightness of the stub, paddle seating and slot burrs. Recheck the throat at the bottom of the funnel. A static balanced lever alone cannot correct a tilted landing.
- **One side fails to reopen.** Release all load and check the pin and paddle. A short or glued leaf is too stiff to close. A cracked or permanently set one fails to open. Replace both from the same calibrated batch. Cut the root flush with the inner hub face while unloaded, press out the remainder and clean the socket by hand. Replace the hub if the socket grows or splits.
- **Jaw walks, bends or develops a white line.** Stop. Sacrifice the damaged jaw and bonded tie, inspect the remaining eyes and rebuild the pair. The carbon and glued eyes complicate servicing. No solvent on the printed parts.
- **The brick follows during withdrawal.** Lower onto the padded support and unload fully. Never pull it free by climbing. Inspect the lower wing clearance, both return angles and peak registration.
