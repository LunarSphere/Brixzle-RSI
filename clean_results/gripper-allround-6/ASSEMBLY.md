# G6 · Workshop assembly

Read the [shopping and cutting sheet](SHOPPING_LIST.md) and [print card](print/PRINT_GUIDE.md) first. Allow roughly 60–90 minutes of hands-on work as a planning estimate, plus the adhesive manufacturer's cure time. Use an inert plate jig throughout, with no battery, aircraft connection or radio. For orientation, [watch the exploded CAD animation](gripper6-assembly.mp4).

![Part order and rods](assembly-guide.png)

## 1. Lay out the fixture

Use the gauge, calipers, square, 0.20 and 0.40 mm shims, protective eyewear and dust control, a fine saw, hand drill, a fine glue applicator, 0.01 g scale, Phillips driver and pliers. Mark **+X toward the rockers**. In plan view with +X to the right, +Y points away from you. Label the pair whose hooks reach toward +Y **P** (orange, outer pair). The two with hooks toward −Y are **M** (teal, inner pair). Flip the same printed arm over for the opposite hand. Keep the broad balance lobes above the finger ends. All dimensions below come from [airborne CAD](g6_design.py), [station CAD](g6_station.py) and the [cut and mass table](results/mass-budget.json).

1. Measure the stock, use the gauge and cut Ø2 solid carbon to 64.6, 61.6, 57.6, 18.3, 20.3 and 53.0 mm. Mark each length. Dress ends square and remove dust away from electronics. Check all fits dry before applying any adhesive. Never force carbon through thin PLA.
2. Set the two 1.6 mm hubs upright with the slots high and pivot bores low. Insert their forked tops into the shallow notches in the underside of the 3.2 mm spine. Hub centers are 52.4 mm apart. The taller tenon is **toward −X**. Slide the plate onto it from above, two pads upward, broad axis across the spine and tenon flush on top. Square the frame using the bare 64.6 mm pin through the hubs. Apply tiny gel CA fillets at spine/plate and hub/spine interfaces only. Keep the arcs clear. Let cure.
3. Establish the following center positions along the 64.6 mm pin. Measure from the pin's −X end. The [CAD reference](results/mass-budget.json) starts at brick x = −11.3 mm.

|From pin end, mm|2.3|4.3|6.1|58.5|60.3|62.3|
|---|---|---|---|---|---|---|
|Part|P|M|hub|hub|M|P|
|Brick x, mm|−9|−7|−5.2|47.2|49|51|

4. Slide the pin into this order, leaving 1.5 mm exposed at each end. Set a 0.40 mm gap between neighboring arms, 0.20 mm between each hub and M. Keep the hooks parallel and closed in the jig. Place small gel dots **on the two inward-facing hub bores only** to secure the pin. Keep the 2.25 mm arm bearings dry. Hold square while curing. Prevent wicking with removable release-film shims.
5. Feed the 57.6 mm M tie through both inner arms and both hub slots on the −Y side. Pass the 61.6 mm P tie through both outer arms and the +Y slots. Each tie lies 8 mm sideways and 3.5 mm above the journal at closed stop. Verify both rods move together with their own pair through the arc. Keep ends flush at their respective arm faces. Bond the ties only where they meet their own arms. Use a fine pick on the accessible faces. Do not glue the slots or neighboring pairs. Leave shims in until set.
6. At the +X end only, insert the 18.3 mm stub in P and the 20.3 mm stub in M, in the lower holes toward the balance lobes. Start both flush with the corresponding inboard faces. Their free ends should align at x = 68.5 mm, past the end of the brick. Bond each to its own arm only. Leave the other end's two follower holes empty.
7. Remove shims. Tip the frame to close the pairs, then hold it level. Both must fall open to about 30° unaided and close again independently under gentle pressure on the stubs. There is no spring, weight insert or preload adjustment. Check for axial walk at each end of travel. Reject a binding pair. Confirm the tips clear a centered 56 mm brick by about 3 mm per side when open.

![Closed and open detail](mechanism.png)

## 2. Mount check

Use a dummy 1.5 mm board with two Ø2.1 mm through holes on a 30 mm pitch aligned with the plate. For later human inspection, the intended interface is under the guarded Crazyflie 2.1 Brushless, using the existing board holes at x = 0 and y = ±15 mm. The pads meet the board. No drilling or adhesive on the board. Insert two M2 × 8 nylon screws upward from below and start both nuts by hand on top. Tighten evenly just until seated without bowing the board. Confirm about 1.6 mm protrusion above the nuts with this stack. Check the actual board thickness, nearby components, deck, battery wiring, guard and rotor volume with a template before any hardware fit. Require at least 1 mm free clearance to all moving parts. No flight testing is authorized by this procedure.

![Finished carrier and mount](assembly.png)

## 3. Assemble the pickup station

1. On a flat surface seat the nest in the long center pocket. The high point approximately 8 mm from one end faces the rocker stand. Put the stand in the outboard rectangular pocket with the small back stop facing away from the nest. Square both to the tray. Keep adhesive thickness below the parts negligible. Tack at outside edges and cure.
2. Place the two see-saws between the upright cheek pairs. Solid broad lobes point away from the nest, narrow ends toward it. Slide the 53 mm axle through all cheeks and both levers. Center it and bond **only at the two external stand cheeks**. At rest the broad ends fall onto the back stop. Press each narrow end down individually and release. It should return level without bouncing into the other's path.
3. Insert the eight ribs, two per side, thick straight foot down. The small ledges face inward, the funnel flares outward. Dry-check opposite inner faces 140.8 mm apart at the straight section. Square each rib and tack in the shallow pocket. Recheck spacing after curing. The ledges support the guard struts. A fitted dummy frame's motor plane should be approximately 110 mm above the pocket floor at rest. Keep the feet and rim clear of unintended stops.
4. Lower the brick onto the nest with its near-end crest toward the rockers. Align the carrier's follower end the same way. The tips should close underneath both wing crests before lifting, the two stubs should stay on their respective levers, and the levers should follow briefly on lift. Check by hand above a padded surface before [testing](BENCH_PLAN.md).

![Pickup fixture orientation](station.png)

## Repairs

* One side closes late. Check follower length, rocker return, rib squareness and nest orientation. Measure the pushes before adding any material.
* Stays closed or drags. Check axial play, cured glue flash, tie scuff marks and pin straightness. Never pull a brick loose with the mount. Support its weight and manually swing each pair outward. Ream a bare spare or replace the affected pair.
* Cracked hook or oval bearing. Cut out the bonded ties with protection and containment, replace both arms in the pair and use a new tie and stub. If disassembly threatens a neighboring joint, rebuild plate 1 as a cartridge. Replace a loose rocker by sacrificing its axle, cleaning the stand bores, installing a fresh axle and repeating return tests. Keep adhesive and dust away from the aircraft.
