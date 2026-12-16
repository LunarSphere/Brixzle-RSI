# Gripper 2: design iterations and what they showed (#249)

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


---

# Continued after the 4-iteration cap (user: "Go beyond 4 iterations", 2026-12-16)

Same labelling: MuJoCo numbers are **simulated, uncalibrated contact** (single pickups, no position error, no tilt, not the 48-per-case
runs); `g2_config.py`, `g2_padkin.py` and `g2_toggle.py` numbers are **predicted, quasi-static 2D** at the brick's peak section (x = -8 mm).

## Geometry that the tests produced (`g2_config.py`, test `test_config_map_has_a_closed_window_and_a_beam_stop`)

Free configuration map of one arm against the brick section, sink s (mm below carrying height) against arm angle theta:
- Closed arm (0 deg): free for s from -1 to 8 mm. Closed fingers land on the wing top between s = -7 and -2 mm (free only if theta is 12 deg or more). The closed beam lands on the wing rim at s of about 9 mm.
- The fingertip swings in under the wing rim at about zero sink, so **closing must happen between -1 and 8 mm of sink**, which is also where the hooks engage on the way up (about 2 mm).
- Open arm (30 deg): free down to about 22 mm of sink. A long tail plate or ring blocks sinking beyond about 9 to 11 mm.

## Iterations 5 to 9

| # | Idea | Result |
|---|---|---|
| 5 | Over-centre (toggle) arm: a steel compression spring between a hub post and an arm post (`g2_toggle.py`), tuned with differential evolution: barrier at 20 deg, 2.8 N mm holding closed, 1.4 N mm holding open (predicted) | The torque profile exists. Not built in MuJoCo, because of finding A below |
| 6 | Tail pad (a point, a tab or a flat plate) that closes the arm by sinking, searched in `g2_padkin.py` | The weakest closing torque over the whole closing path is at best 2.4 mm per N (predicted); a point pad on the slab slope gets a near-radial contact normal, so almost no torque. MuJoCo confirms it: a tab landing at (-18.4, -20.7) mm from the pin with normal (0.64, 0.77) gave torque -0.9 mm per N, and the arms stayed open (iteration 6 runs, 9 tab cells plus faster descents of 0.15 and 0.3 m/s) |
| 7 | Flat tail plate to the opposite rim corner (vertical normal, lever of about 28 mm) | Closing torque is large in 2D, but the plate blocks the nut from opening the arm on release, and in MuJoCo the arms still stalled at 20 to 28 deg |
| 8 | Hold-through-lift by timing: nut-only opening takes about 37 ms for 8 deg (estimate), a 5 mm fast climb takes 20 ms | Not testable until something closes the arms (iterations 6 and 7) |
| 9 | **Ideal push-push flip-flop** (`FlipFlop` in `g2_tabs.py`): each sink past a threshold toggles the arms between closed and open with a bistable torque; closed 2.8e-3 N m, open 1.5e-3 N m | The arms close (about -2 to 0 deg) and the brick is lifted 53 to 65 mm in 4 of 12 single runs, always hanging about 7 mm off the carrying pose and rolled 4 to 5 deg (gripper 1: median 1.0 mm and 0.8 deg). With less closing torque (0.5e-3) the pickup failed. Results are sensitive to climb speed and sink threshold. Not robust, not a pass |

## Findings (the new ones)

A. **Pickup and release are the same stimulus with opposite responses.** In both, the brick is seated and the gripper sinks onto it; at pickup the arms must go open to closed, at release closed to open. A single pad gives a one-way response. With a closing pad (active while the arm is open) and an opening pad (active while it is closed), the contact curves of the two cross at one arm angle; passing the toggle barrier in both directions needs the barrier to be at that angle from above and from below, a knife-edge (derived in this session from the s_c(theta) and s_o(theta) curves of `g2_padkin.py`; no tolerance exists). So a passive gripper that closes and opens by the same sinking motion needs a flip-flop element (each press alternates the state), such as a push-push latch, a heart cam or a compliant bistable beam as in the MIP gripper, or a different state signal.
B. **Closing torque from the brick is geometry-limited**: where the pad can reach inside the free window, the contact normal is nearly radial from the pin.
C. **The brick hangs rolled with an idealised flip-flop**, so even a perfect trigger needs the hooking posture tuned (closing torque and finger_in).

## Next, if continued

1. Design the real push-push element (flat profiles, PLA or TPU plus one steel spring) and check it in `g2_graph.py` before MuJoCo, then replace the ideal `FlipFlop` with its geometry.
2. First fix the roll and 7 mm offset with the ideal flip-flop (sweep the closing torque, finger_in, hinge stop stiffness), since a real latch will not be better than the ideal one.
3. Only then spend CAD time.
