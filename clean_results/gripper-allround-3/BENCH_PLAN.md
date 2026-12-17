# Bench plan, gripper 3 and 4 (#249)

Measure first, design second (maintainer, 2026-12-17). Nothing here has been done. Each step says what number it gives and what it changes.

1. **Hole gauge** (`coupon-gauge-bar`, PLA, 20 mm deep like the brick). Seven holes, 1.4 to 2.0 mm, the 1.6 mm one marked with a notch. Measure each with pin gauges or the candidate tine. Record: which nominal size gives a 1.2 mm tine a free slide, and what the nominal 1.6 mm really is.
   Changes: the tine size, and whether the bore needs a larger nominal diameter.
2. **Funnel gauge** (`coupon-funnel-gauge`): does the horn print (it hangs, so use tree supports), and does a hand-held tine find the hole from 3 mm off.
3. **Pull-out and retention.** Brick seated on the station nest (or on a second brick), tine in a bore: (a) pull the tine out with a spring scale while the brick hangs on it (tine carrying the weight), and (b) with the brick resting on the lower course and the tine lowered 0.3 mm so it touches nothing; (c) the force to lift the seated brick off its seat by hand.
   Record the three forces. Changes: the sim's friction, and whether backing out drags the brick off (the predicted 0.1 N loaded, near 0 unloaded: untested).
4. **TPU leaf strips** (`coupon-leaf-strips`, TPU: 0.8, 1.2, 1.6 mm thick, 6 mm wide, 30 mm long). Hang a known mass on each tip, measure the deflection: E = 4 F L^3 / (w t^3 d) for a cantilever. Changes: the stiffness in `g3_fork.stage_stiffness` (assumes E = 26 MPa) and so every capture number in REPORT.md.
5. **Stage stiffness.** Weigh a printed stage's sideways and vertical deflection under 5 g and 20 g at the tine's tip. Target: the stages' total sideways stiffness around 10 N/m or lower (REPORT.md). If a 0.8 mm leaf cannot get there, widen and lengthen the leaves (`z_leaf_l`, `y_leaf_l`, `stage_w`).
6. **Hand run.** With the fork held by hand over the station: how far off the tines can arrive and still go in with the horn and with the plain bore (gripper 4); then pick up, carry and stack the brick by hand on a second brick, and back out. Say how many of 10 each.
7. **Drone push.** How much forward force the Crazyflie with the fork can give at its tines (a spring scale, drone held, nose-down command). REPORT.md assumes 0.15 N, a guess.
8. **Weights.** Fork alone, brick alone, together; compare with 8.7 g, 25.1 g, 33.9 g (CAD solid) and the 40 g limit.

Only after steps 1 to 5 is a flight-scale sim of stacking worth running (the plan's step 4): its friction and stiffness inputs come from them.
