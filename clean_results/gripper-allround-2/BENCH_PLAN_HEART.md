# Bench plan for the heart-cam gripper 2 (#249)

Nothing here has been done. The heart gripper has never been printed, weighed or flown. Do the tests in order and stop at the first one that fails: each answers a question the simulation could not.

Print only what each test needs. Files: `heart-g2/stl/` (names end in the count to print), parts table `heart-g2/parts.json` (each part's orientation is the axis-aligned one with the least overhang by a face-angle rule). **I did not run a slicer.** By that rule only the spine needs real support (about 330 mm^2 of overhang standing on its side, 60 x 45 x 50 mm), the yoke a little (40 mm^2); the rest print without. **Sliced with Bambu Studio's command line (`heart-g2/slice-summary.json`, `heart-g2/heart-gripper.3mf`, light print profile: 15% gyroid, 2 walls on the spine, mount plate and heart plate, 3 walls elsewhere): 18 PLA parts on one plate are 11.16 g without supports and 13.19 g with tree supports on the spine, 1 h 13 min; two TPU strips 0.11 g. The 100% reference is 11.63 g.** Open the 3mf in Bambu Studio and check the spine's supports on your own printer profile. **The heart gripper has no nuts on its arms.**

## Test 1: the springs (30 minutes, no printing)

The springs are Lee Spring stock parts: four CI 008C 05 M (toggle, catalogue 0.907 lbf/in = 0.159 N/mm, 12.7 mm free) and three CI 008C 07 M (return, catalogue 0.718 lbf/in = 0.126 N/mm, 15.88 mm free).

1. Measure each spring's free length with calipers. Lee's tolerance is +-0.5 mm. For the toggle, keep the **two closest to 12.7 mm**: a spring 0.5 mm short loses most of its open-end hold (predicted 0.22 mN m, against 0.70 at nominal).
2. Press each spring down on the scale by 0.5 mm steps (calipers beside it) and read the force. Rate = force / compression. Expect 0.14-0.18 N/mm for the toggle springs and 0.11-0.14 for the return springs (the catalogue rate +-10%, my guess at the tolerance).
3. Keep the return spring whose rate is closest to 0.126 N/mm.

**Stop if** a toggle spring measures outside 0.13-0.19 N/mm or the return spring outside 0.09-0.15: tell me the rates and I redo the geometry.

**What the return spring has to do** (predicted, `g2_energy.plunger_window`, quasi-static 2D): its force at 2.1 mm of retraction must be at least 1.3 times the force that breaks the toggle's closed hold, and its force at 3.0 mm at most 0.9 times what presses (the brick's 0.24 N, or 0.49 N with half the drone's weight leaning on the plunger). For the stock toggle (hold 0.25-0.49 mN m over tolerances) the window with the lean is 0.09 to 0.148 N/mm at zero preload, so the 0.126 N/mm spring fits, with 6% to spare at the stiff end if its rate is 10% high, and **its preload must stay under about 0.03 N (0.25 mm of compression)**. Without the lean there is no window at the stiff end of the hold range. The pocket and counterbore leave the spring 0.1 mm slack, so a spring 0.5 mm over nominal length would be preloaded by 0.06 N: put shims (0.2 mm) under its seat until the plunger rests just touching it. A return spring that is too stiff stops the press short of the latch; one that is too soft leaves the arms closed on the way out.

## Test 2: the toggle hold, on the printed arms (needs: 2 arms of one pair, 2 hubs, spine, 2 toggle rings, 4 collars, a tie rod, a pin)

Assemble one pair (ASSEMBLY steps to be written once this passes). With the spring in:
- The arm should rest closed at 0 deg and also rest open at about 30 deg, and **flip between them at about 4 deg** (predicted barrier; the stock spring's is small, so the flip is gentle). Push the arm slowly: it should snap past a point and stay.
- Measure the force at the arm's tail pad that takes it past the barrier, from closed (predicted closed hold 0.36 mN m, 0.25-0.49 over the catalogue's tolerances, about 0.02 N at a 20 mm arm; a guess at the lever).
- Look at the ring: it should turn freely on the tie rod and keep its post inside the spring. The spring should not rub the spine bar or the bracket.

**Stop if** the arm sticks half-way, the spring jumps off a post, or the ring does not turn.

## Test 3: the heart latch by hand (needs: spine, heart plate, rocker, TPU strip, yoke, tip ball, plunger rod, return spring, tip pin, M2 screw and nut, two post rods)

1. Press the plunger by hand to its stop and let go. It should **stay latched** with the tip in the pocket (about 2.2 mm in from rest). Press and release again: it should return to rest. Press-release should alternate latched and extended ten times in a row.
2. Count failures in 20 presses, and press slowly and fast. Note which presses jam or skip.
3. With a scale under the tip, read the force that **toggles** the latch (press until it flips) and the force that moves the plunger to the stop. The press the drone can give is **0.24 N (the brick's weight) at the placement unload**, and **0.5 N (drone and gripper with the motors off) at the pickup landing** (predicted, `g2_energy.py`). **The latch must toggle below about 0.2 N.**
4. Check the TPU strip: the tip pin should ride in the track without the strip bending over a wall or jumping a step. If it does, try a stiffer strip (thicker, or PLA) and tell me which.

**Stop if** the toggle needs more than 0.2 N: the design cannot work from the brick's weight and the latch needs another approach.

## Test 4: the whole gripper on the brick (needs everything; the base from `fallback-g1/`)

1. Weigh the gripper without bands and the brick. The limits are 15.3 g and 40 g together. The CAD predicts **14.3 g without steel nuts** (100% infill, with the mount plate and 2 bands, not weighed) and 38.9 g with the 24.65 g brick; if the 2.7 g Lighthouse deck counts against the payload it is 41.6 g, over. Real prints at 15 to 20% infill should be lighter, but thin parts are mostly walls.
2. Seat the brick in the base and lower the gripper onto it by hand with the drone's weight (about 0.5 N). The arms should close and the plunger latch. Lift: the brick should come with it. Lower the brick onto the stack and press with the brick's weight only (0.24 N): the latch should toggle and the arms should open.
3. Repeat 10 times at the nominal position, then offset by 15 mm and 30 mm.

## Test 5: the flight

A human flies it, from aerial-assembly, never from this repo. There is no flight procedure that pushes about 0.5 N on the plunger yet; the sim assumes the drone leans on it with half its weight during the unload (`Flight.unload_thrust` 0.5).
