# Bench plan for the weight-locked tongs (#249)

Print the gripper first and test it by hand. Print the station only if steps 1 to 4 pass. No step before 7 needs a flying drone, and only a human flies.

## Buy

| Part | Need | Listing |
|---|---|---|
| M4 hex nut, DIN 934, plain steel, 0.73 g | 4 for the gripper, 4 for the station | Fabory 01100.040.001 (sold in boxes of 250); any plain steel M4 DIN 934 nut will do, but weigh it |
| 2 mm solid carbon rod, round | about 350 mm | DragonPlate FDPR.080*48, 48 in, $7.06 when I looked |
| M2 × 10 nylon screw | 2 | Zoro G0570893 (50M020040N010), 25 a pack, nuts not included |
| M2 nylon nut | 2 | Zoro G1909966 (04M020040HN) came up in a search, but its page would not open for me, so check it |
| CA glue | | |

## Print (PLA, 0.4 mm nozzle)

| File | Count | How |
|---|---|---|
| `gripper/arm-x4.stl` | 4 | Flat. 0.15 mm layers, 100% infill. Two go in flipped over |
| `gripper/hub-x2.stl` | 2 | Flat, 100% infill |
| `gripper/spine-x1.stl` | 1 | Flat, 100% infill |
| `gripper/plate-x1.stl` | 1 | Bosses up, 100% infill |
| `station/rib-x8.stl` | 8 | Flat. 214.5 mm long: lay it diagonally on a small bed |
| `station/nest-x1.stl`, `station/see-saw-stand-x1.stl` | 1 each | Upright, 15% infill |
| `station/see-saw-x2.stl` | 2 | On its side, 100% infill |

These settings are my suggestions, not tested ones. No part should need supports, except perhaps small ones under the see-saw stand's ledge.

## Assemble the gripper

1. Cut the rods: 66.6 (pin), 63.6, 57.6 (ties), 18.3 and 21.3 mm (stubs). Cut them wet and wear a mask: carbon dust is harmful.
2. Press a nut into the tail of each arm and glue it.
3. Put the pin through the arms and hubs in this order: outer arm, inner arm, hub, hub, inner arm, outer arm. The outer pair's fingers point to one side and the inner pair's to the other. Glue the pin to the **hubs only**; the arms must turn freely.
4. Slide each tie rod through both hubs' arc slots and its own pair of arms. Glue it to the arms only. The outer pair takes the 63.6 mm rod, the inner pair the 57.6 mm one.
5. Glue the stubs into the tail holes of the two rear arms, pointing back past the brick's end. The inner arm takes the 21.3 mm one.
6. Glue the spine into the hubs' slots and the plate onto the spine.
7. Bolt the plate under the Crazyflie through its two 2.1 mm holes. First check that nothing on top of the board blocks the screws.

## Tests, in order

| # | Test | Pass | If it fails |
|---|---|---|---|
| 1 | Weigh everything | Gripper at most 15.3 g, or gripper + brick (+ deck, if it counts) at most 40 g | Fewer walls in the spine, then thinner hubs |
| 2 | Hold the empty gripper level, push the arms shut and let go, 20 times | Both pairs swing fully open within about half a second, every time | Ream the arm holes, or add a second nut to each tail (2.9 g more) |
| 3 | Hook it under a printed allround by hand and lift. Tilt it 20° each way and bounce it gently | Never lets go | Look for fingers not under the wing. Note the angle and direction |
| 4 | By hand, set the brick on a seated course, lower the gripper 5 mm and lift away, 20 times on the stack and 20 on an overhang | Arms open and the brick stays seated in at least 19 of 20 each | Note which finger catches. Try lowering further: the course below leaves about 5 mm of room |
| 5 | Glue the station onto a flat board using `station/board-template.svg` at 100% scale (205 × 189 mm). Add one M4 nut to each hole in the see-saws | Each see-saw pushes up 2 to 3.5 g at its free end on a scale (2.5 g by design) | Move or add nuts. Too weak and the arms stay open; too strong and the drone can't settle |
| 6 | Motors off: drop the drone into the station by hand from up to 30 mm off and lift it straight out, 20 times | Picks the brick up at least 18 times | Sand the fingers and the wing edges smooth: rough surfaces were the sim's one weak case |
| 7 | **Human pilot.** Hover with a dummy mass first: 12 g, then 25, then 37 g, hung as low as the brick's centre (about 70 mm below the motors) | Hovers for 30 s, no growing wobble, thrust below 85% | Retune the attitude gains. If thrust is the limit, stop here: the gripper can't fix it |
| 8 | **Human pilot.** Hover with the real brick, then land it on a seated stack | Brick released and seated, drone flies away | Compare with the sequence in REPORT.md |

## Measure while you're there

These replace guesses in the sim: the hinge's friction (tilt the empty gripper until an arm just moves), the mass of each part, thrust with and without the brick under the rotors (that is the wash loss), and the force that pulls the brick off sideways.
