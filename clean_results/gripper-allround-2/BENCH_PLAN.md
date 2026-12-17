# Bench plan for the fallback gripper (gripper 1 with rubber-band plate) (#249)

Go/no-go tests you run by hand, in order. Stop at the first failure and see the last column. No test before 8 needs a flying drone, and only a human flies. Parts are in [SHOPPING_LIST.md](SHOPPING_LIST.md), assembly in [ASSEMBLY.md](ASSEMBLY.md). Every pass criterion below comes from a named source: the CAD, a sim run in [REPORT.md](REPORT.md), or gripper 1's own plan. Nothing has been printed or built.

## Print (PLA, 0.4 mm nozzle)

Open `fallback-g1/gripper1-rubberband-and-base.3mf` in Bambu Studio. It carries gripper 1's printer profile unchanged (`bambu-x2d-settings.json`: Bambu Lab X2D, Bambu PLA Basic), solid infill for the gripper parts and the see-saws, 15% for the rest of the base. No supports. No TPU is needed. I did not slice it, so there are no time or gram estimates from the slicer; CAD masses are in SHOPPING_LIST.md.

| Plate | Parts | Notes |
|---|---|---|
| 1 Gripper | 4 arms, 2 hubs, spine, **mount plate** | The plate lies flat, pads up. The arms print on their flat face. |
| 2 Base plate | 1 | |
| 3 Ribs | 4 | |
| 4 Ribs and the rest | 4 ribs, nest, see-saw stand, 2 see-saws | |

**Print plate 1 first** and do tests 1 to 5 before printing the base. The same parts, lying as they print, are in `fallback-g1/stls/`; STEP files are in `fallback-g1/step/`.

## Tests, in order

| # | Test | Pass | If it fails |
|---|---|---|---|
| 1 | Weigh every printed part and the finished gripper with its two bands | Plate 1.95 g (CAD), arms 0.90 g each, hubs 0.60 g, spine 1.69 g; finished gripper at most 15.3 g (CAD predicts 12.77 g), gripper + brick at most 40 g (predicts 37.42 g) | Fewer walls in the spine, then thinner hubs. Gripper 1's plan has the same step. |
| 2 | Plate fit: lay the plate on the Crazyflie's underside, pads on the board (not in the holes), put on two bands, press and shake the drone | The plate does not slide or rock when you push it about 5 mm with a finger; a 20 g load pulled straight down does not move it | Add a band or a second turn; widen the pads (they are 3.2 mm radius). The CAD pad gap is 0.05 mm, so a sagging band is the first suspect, a thick solder joint the second. **Assumption to check:** that two bands hold; the sim does not model the mount. |
| 3 | Hold the empty gripper level, push the arms shut and let go, 20 times | Both pairs swing fully open within about half a second, every time (gripper 1's criterion) | Ream the arm holes, or add a second nut to each tail (2.9 g more). **Assumptions:** hinge friction 5 micro-N m a pair (guess in `g2_sim.py`), opening moment about 200 micro-N m (CAD, gripper 1 REPORT). |
| 4 | Hook it under a printed allround by hand and lift. Tilt it 20 degrees each way and bounce it gently | Never lets go (gripper 1's criterion) | Look for fingers not under the wing. Note angle and direction. |
| 5 | By hand, set the brick on a seated course, lower the gripper 5 mm and lift away, 20 times on the stack and 20 on an overhang | Arms open and the brick stays seated in at least 19 of 20 each (gripper 1's criterion) | Note which finger catches. The sim sinks about 2 mm and creeps up 0.02 m/s for 0.3 s: try the same by hand (the creep is an assumption of the drop-zone runs). |
| 6 | Print the base and assemble it. Stand it flat. Weigh each see-saw's free end | 2 to 3.5 g each (2.5 g by design) | Move or add nuts. Too weak and the arms stay open; too strong and the drone can't settle. |
| 7 | Motors off: drop the drone (with the plate on) into the station by hand from up to 30 mm off and 5 degrees of yaw and tilt, and lift it straight out, 20 times | Picks the brick up at least 19 of 20, which is the 95% target (the sim gave the number in REPORT.md) | Sand the fingers and wing edges smooth: rough surfaces were the sim's one weak case. |
| 8 | **Human pilot.** Hover with a dummy mass hung as low as the brick's centre (about 70 mm below the motors): 12 g, 25 g, then 37 g | Hovers 30 s, no growing wobble, thrust below 85% (gripper 1's criterion) | Retune attitude gains. If thrust is the limit, stop: the gripper cannot fix it. |
| 9 | **Human pilot.** Hover with the real brick, then place it on a seated stack, then on an overhang | Brick released and seated, drone flies away; repeat 20 times each, at least 19 seated | Compare with the sequence in REPORT.md. |

## What to measure while you are there

These replace guesses in the sim: hinge friction (tilt the empty gripper until an arm just moves), the mass of each part, the mass of the two bands, thrust with and without the brick under the rotors (the wash loss), and the force that pulls the brick off sideways. Also: whether the bands let the plate move under the closing push.

## Assumptions the sim made that this plan tests

| Assumption (source) | Tested in |
|---|---|
| Hinge friction 5 micro-N m a pair; no play in the hinges (`g2_sim.py`) | 3, 4 |
| Nut opening moment about 200 micro-N m (gripper 1 REPORT) | 3 |
| Drone attitude loop gains `att` (0.2, 0.004), a guess; position loop from crazyflow | 8, 9 |
| The drone sinks with the empty drone's thrust for 0.8 s, then climbs at 0.02 m/s for 0.3 s (the `Flight` of the drop-zone runs) | 5, 9 |
| The plate is rigid and fixed to the drone (no band compliance) | 2 |
| Plate 1.95 g plus two bands of 0.15 g (guess) | 1 |
