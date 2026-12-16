# Gripper 2: four design iterations and what they showed (#249)

All sim numbers are **simulated, uncalibrated contact** (MuJoCo, `g2_tabs.py`, one pickup of the brick alone on its base, no position error, no tilt, so far from the 48-per-case targets). Kinematic numbers are **predicted, quasi-static 2D** (`g2_padkin.py`). Run directories are `runs/gripper2-*-tabs-*` (git-ignored). Nothing here is a hardware result. Codex could not be used (see the end), so these were written in the main session.

Result: **no design closed itself and lifted the brick, in any run: 0 of every cell tried.** No target passed and no Wilson interval was computed, because no variant reached the point of a 48-case run.

| # | Idea | What was run | Result (simulated) |
|---|---|---|---|
| 1 | Tab or nut ring on the tail closes the arms when the drone sinks | 9 cells of tab y (-6, -10, -14 mm) x depth (8, 12, 16 mm) on the 2-course stack, then 18 more cells on y (-12, -18, -24), depth (10, 16, 22) and hinge friction (5e-6, 1e-4 N m) | Never lifted. The tab did not touch the brick before the nut ring did, so all cells gave the same numbers. The arms ended partly closed (7 to 16 deg), and reopened within about 100 ms of the climb |
| 2 | Hinge friction to hold the arms closed through the first 12 mm of climb | Lone brick on its base, friction 5e-6 to 3e-3 N m | 3e-4 or less: arms reopen on the climb. 1e-3 or more: arms never close (stuck at 26 to 28 deg). No value does both |
| 3 | Reverse the logic: nuts moved to the finger side so gravity closes the arms, a pad on the finger side so sinking opens them | y (14, 18, 22 mm) x depth (14, 17, 20 mm), slow first 14 mm of climb | Arms hang shut during the descent and the closed fingertips land on the wing slope 7.2 mm above carrying height. The pad never engages. Not lifted |
| 4 | Shorter fingers (inner tip 25 and 26 mm instead of 24) so the landing contact is farther out | Same as 3 | Lands 4.8 to 6.9 mm above carrying height, arms stay at 0 to 3.4 deg. Not lifted |

## What was learned (each backed by the runs above)

1. **Closing happens at carrying height, not below it.** In `g2_padkin.py` the finger tip swings in under the wing rim (28, 61.25 mm) at about zero sink (predicted). A pad that closes the arms by sinking pushes them closed only when the fingertips are already inside the brick body: in MuJoCo the arms stopped at 7 to 16 deg against the brick at 25 mm of sink (iteration 1). So "sink to close" fights the brick's own geometry.
2. **The two requirements contradict on friction** (iteration 2): holding the arms through the lift needs friction above the nut's opening torque (about 2e-4 N m predicted from the nut mass), but closing and opening both need it below.
3. **A landing finger gets almost no opening torque.** The contact normal on the wing slope passes within about 1.3 mm of the pin (contact at (22.2, -24.7) mm from the pin, normal (-0.64, 0.77), run of iteration 3), so the arm does not open and the gripper rests on the brick.
4. Predicted, quasi-static 2D: the nut ring touches the brick at a sink of 6.7 mm with the arm open and 14.1 mm closed (`test_ring_pad_contact_sink_falls_as_the_arm_opens`).

## Best partial design

Gripper 1 itself (still needs its station to close; pickup 46 of 48 and placement 23, 23, 23, 22 of 24 with tilt, seed 7000, `baseline-g1-tilt-seed7000.json`). Nothing in gripper 2 beats it.

## What would be next (not done, outside the 4-iteration cap)

- A brick or finger change so the fingers land on a bevel that gives a real opening torque (a snap-fit nose), or a mechanism that opens and closes from the same motion (a push-push latch), checked against the kinematic model before any MuJoCo run.
- Changing the brick's wing is a requirements question, not a gripper one.
- Pickup tolerance of 30 mm was never tested: the open fingers clear the wings by only a few mm on each side (a guess from the profile, not measured), so a 30 mm error across the brick would probably land a finger on the wing top.

## Process note

Two `codex exec` runs were blocked by the Codex sandbox (`approval request failed`: it could not run `uv run`, or even `cat`, under `--sandbox workspace-write`). I did not use the bypass flag. The work was done in the main session instead of through Codex.
