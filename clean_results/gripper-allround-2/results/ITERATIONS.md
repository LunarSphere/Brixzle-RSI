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
| 9 | **Ideal push-push flip-flop** (`FlipFlop` in `g2_tabs.py`): each sink past a threshold toggles the arms between closed and open with a bistable torque; closed 2.8e-3 N m, open 1.5e-3 N m | The arms close (about -2 to 0 deg) and the brick is lifted 53 to 65 mm in 5 of 12 single runs, always hanging about 7 mm off the carrying pose and rolled 4 to 5 deg (gripper 1: median 1.0 mm and 0.8 deg). With less closing torque (0.5e-3) the pickup failed. Results are sensitive to climb speed and sink threshold. Not robust, not a pass |

## Findings (the new ones)

A. **Pickup and release are the same stimulus with opposite responses.** In both, the brick is seated and the gripper sinks onto it; at pickup the arms must go open to closed, at release closed to open. A single pad gives a one-way response. With a closing pad (active while the arm is open) and an opening pad (active while it is closed), the contact curves of the two cross at one arm angle; passing the toggle barrier in both directions needs the barrier to be at that angle from above and from below, a knife-edge (derived in this session from the s_c(theta) and s_o(theta) curves of `g2_padkin.py`; no tolerance exists). So a passive gripper that closes and opens by the same sinking motion needs a flip-flop element (each press alternates the state), such as a push-push latch, a heart cam or a compliant bistable beam as in the MIP gripper, or a different state signal.
B. **Closing torque from the brick is geometry-limited**: where the pad can reach inside the free window, the contact normal is nearly radial from the pin.
C. **The brick hangs rolled with an idealised flip-flop**, so even a perfect trigger needs the hooking posture tuned (closing torque and finger_in).

## Next, if continued

1. Design the real push-push element (flat profiles, PLA or TPU plus one steel spring) and check it in `g2_graph.py` before MuJoCo, then replace the ideal `FlipFlop` with its geometry.
2. First fix the roll and 7 mm offset with the ideal flip-flop (sweep the closing torque, finger_in, hinge stop stiffness), since a real latch will not be better than the ideal one.
3. Only then spend CAD time.


---

# Iterations 10 to 13: the plunger, a push-push memory and a lost-motion cam (user: "Go on with the real push-push latch")

Labels as above: MuJoCo numbers are **simulated, uncalibrated contact**, single runs. The plunger, the latch and the cam are **ideal** here
(a kinematic function of the sink, or a plunger body with a latch stop, driving the arm hinges with a servo): no latch geometry exists yet.
Code: `g2_plunger.py` (`PlungerSim`, `TipSim`); test `test_ideal_plunger_latch_and_lost_motion_cam_pick_up_and_place_at_no_error`.

| # | Idea | Result |
|---|---|---|
| 10 | Ideal flip-flop, sweep of friction, closing torque and press depth | The hang offset of 4 to 8 mm and 4 to 5 deg is a real resting posture, not a swing (it is the same after 3 s of hover), and it changes with friction and torque. It is the same chaotic hooking of the fingers without a station, not a flaw of the trigger |
| 11 | Plunger with a push-push memory: the tip presses the brick (retraction r), a press to the stop B toggles its rest position between extended (0) and latched (`latch`); a continuous cam maps r to the arm angle | Pickup closes and lifts (hang 2.5 mm and 2.4 deg at c = 0), but **release fails**: with a continuous cam the arms open only when r has fallen back to about 0.5 to 1 mm, which is where the hooks already carry the brick, so the brick comes up with the drone (problem (a) again) |
| 12 | The sink limit: with the arms closed, the gripper cannot sink more than about 3.8 mm on the stack, because the closed fingers land on the wing of the brick below (`place`, contacts at the stall: P0_2 and P1_2 on brick0 and brick1) | The stroke of a plunger, c + B, must fit in about 3.5 mm. Gripper 1's "sink about 2 mm" is the same limit |
| 13 | **Lost-motion cam**: a slot with play. The arms are driven closed when r rises through `r_close`, and driven open when r falls through `r_open` (> `r_close`); between the two nothing drives them (the nuts and the weight lock act) | **A full cycle closes, carries and releases, at no position error, in every one of 24 parameter sets** (c in -1, -0.5, 0; B in 3, 3.5; r_close 0.3, 0.8; r_open from B-1 to B-0.7; latch B-0.5). Pickup lifted 54 mm with the brick hanging 1.9 to 2.6 mm and 1.8 to 2.5 deg off (gripper 1: median 1.0 mm and 0.8 deg), and the placement on the stack seated at 0.0 mm error. The arm opening starts at the plunger's r_open, which is early enough in the rise, before the hooks take the weight |

## What this changes in the picture

- The memory plus the lost-motion cam is the mechanism that answers findings A and (a): the state is held by the latch, closing is driven on the way in, opening is driven on the way out, early in the rise, so no knife-edge and no waiting for the nuts.
- **It only works if the plunger's sink reading is right to about 1 mm.** Two things break that with this brick.

## Why it does not pass the pickup targets yet (the new findings)

D. **No centring.** At pickup the drone is up to 30 mm off. With the ideal (kinematic) plunger, single runs with the arms driven, no latch geometry: dx 10, -10, 30, dy 10, -10, 30 and yaw +5 all failed (the brick was not lifted); yaw -5 lifted it hanging 10.8 mm and 7.5 deg off; roll +5, 8.8 mm and 7.4 deg; roll -5, 6.2 mm and 4.0 deg; pitch +5, hang 80.8 mm; pitch -5, 0.8 mm and 0.5 deg (the only one inside 6 mm and 8 deg). The fingers sit at the brick's peaks, where the brick's top changes about 1 mm per mm along x, and the finger tips need to be under the wings to within a few mm across. Gripper 1 gets that from its station; gripper 2 has nothing that centres it.
E. **The brick has no flat top to sense the sink on.** At the pit (x = 22, y = 0) the brick falls about 1.1 mm per mm of x and 1.2 to 1.7 mm per mm of y (rays through the STL), and everywhere else it is a 45 degree slope. A plunger whose ball is 4 mm off in x (which is where the drone had drifted by the end of the descent) touches the slope 7 mm too high and presses the plunger. With the real plunger body (`TipSim`, spring 20 N/m, damping 0.15 N s/m, 2 mm ball) the arms closed 7 mm above the carrying height and landed on the wing top. In placement the brick hangs 2 mm off in x, which is a 2 mm error in the plunger reading, bigger than the 1 mm windows of the cam; the placement with the real plunger body did not toggle.

So the push-push plus lost-motion cam is sound in the ideal case, but its trigger needs a sink reference that is not a slope of this brick, and the pickup needs a separate centring stage, as the station is for gripper 1.

## Next, if continued (in order of value)

1. Find a flat reference for the plunger: the wing tops under the finger, or a pin that enters the hook region (the sink signal can come from the hooks' own engagement), then redo E.
2. Add a centring stage for pickup (a cone and the motors-off landing, as gripper 1 does at its station) and repeat D with 48 cases.
3. Only then design the latch geometry (heart cam in a PLA plate, a steel wire follower) in `g2_graph.py` and go to CAD.

## Iteration 14: force-gated soft landing to centre the plunger tip (not working)

Idea: a preloaded plunger (0.2 N, 50 N/m) does not compress while the drone leans on it with less than 0.2 N, so the drone lands with a thrust that leaves 0.12 N on the brick (`settle_s`, `soft_N` in `TabSim.pickup_seated`), lets the ball slide to the pit's centre, and then cuts the thrust (0.5 N, the weight), which presses the plunger.
Simulated, uncalibrated contact, 6 single runs (dx 0, 10, -10, 30; dy 10, -20): **none lifted the brick** (dy 10 lifted 1.9 mm and hung 5.3 mm and 3.8 deg off, not carried).
In all of them the gripper stopped at 1.4 mm sink with the plunger unpressed (r about 0). At dx = 0 the contacts at that moment were the ball at x = 20.6 on the slope and the **rod** against the bowl wall at x = 18.6 (z 13.4), with the drone pitched 5 deg. The sim's hover pitch is 2.5 deg in free air already (centre of mass of the gripper off the thrust line, soft attitude gains of `Drone`), which moves a ball 67 mm below by about 3 mm, so the rod leans on the bowl and holds the gripper off. Then the motors-off step pressed the plunger past B and closed the arms at the wrong place.
So centring through the plunger is not shown to work. It needs the tilt dealt with (a shorter, stiffer or conical guide, or a stiffer attitude model, which is a statement about the drone, not the gripper) before it can be judged.

## Iteration 15: a stiffer attitude loop, then gripper 1's station as the landing and centring stage (user: "try stiffer model, if that doesn't work do the landing station")

Simulated, uncalibrated contact, single runs; the plunger, latch and cam are still **ideal**. The stiffer attitude loop is `Drone(att=(0.2, 4e-3))` instead of `(0.02, 8e-4)` (both are guesses; the real drone's loop is not known here). With it the 2.5 deg hover pitch is gone.

- **Stiffer drone, soft landing on the plunger (no station)**: 12 single runs (dx 0, 10, dy 10, -30 and -30, and 20/20, with two attitude gains): **none lifted the brick**. The gripper still stopped 1.6 mm down with the ball and rod wedged in the pit (ball 2 to 3 mm off the centre, rod on the wall). So the pit does not centre the gripper.
- **Station** (`station_pickup` in `g2_plunger.py`: gripper 1's funnel, ledges and nest, its levers inert, motors off on the ledges, then climb; with the back-off and yaw-turn retry of `Sim.pickup`). Plunger c = -0.5, B = 3.5, latch 3.0, r_close 0.8, r_open 2.5; station height `down` = -8 so that the plunger's stop, not the ledges, ends the sinking and the press always reaches B:
  - **Kinematic plunger (sink read exactly)**: dx 0, 10, -30, dy -20, 30 and (20, 20) all lifted 175 mm; hang 0.8 to 1.4 mm and 0.8 to 1.2 deg (gripper 1: median 1.0 mm and 0.8 deg). 6 of 6. The latch toggled at 3.0 to 3.1 mm sink in all.
  - **Plunger as a body in the scene (`TipSim`, ball in the pit)**: dx 0, 10, dy -20 and 30 lifted 167 mm, hang 1.7 to 2.1 mm and 1.6 to 2.0 deg; **dx -30 and (20, 20) dropped the brick**. The latch was set (rest 3.0), but during the climb the brick bumped the latched plunger (r fell through r_open at 2.24 s) and the cam opened the arms. The clearance between the latched tip and the pit is only about 3 mm (it equals the 3.5 mm sink limit on the stack minus the 0.5 mm latch step) and the pit rises 1.1 to 1.3 mm per mm of x, so a 2 to 3 mm x offset of the hanging brick closes the clearance. 4 of 6.
- **Placement with the ideal plunger** (stack, overhang 1, overhang 3, each the same six error samples of `window_samples(6, seed=7000)`, the stiffer drone, `place` with unload 0.5 s): **17 of 18 seated**; the failure was a stack sample (5.05 mm and 3.24 deg off; "caught, drone did not get away"). Not the 48-per-case evaluation, only 6 per case, no overhang 2.

Status: pickup and release both work in simulation with an ideal plunger, latch and cam when the station does the centring; they depend on a drone attitude loop stiffer than the repo's default, and the physical plunger tip in the pit is marginal in carry. Neither 48-case Wilson intervals nor the real latch geometry exist yet.

## Evaluation of the ideal plunger with the station (48 per case, Wilson 95%; `g2_plunger_eval.py`)

Simulated, uncalibrated contact; ideal plunger, latch and cam (c -0.5, B 3.5, latch 3.0, r_close 0.8, r_open 2.5); drone attitude gains (0.2, 4e-3), a guess; pickup from the station with the drone off by up to 30 mm (disc), 5 deg yaw, 5 deg tilt; placement over the window (29 mm along, 28 mm across, 5 deg). A pass means an observed rate of at least 95%.

| Case | Run A: seed 9100, climb 0.25 m/s after the release | Run B: seed 9200, 0.02 m/s for the first 0.3 s of the climb |
|---|---|---|
| Pickup | 48/48 [0.926, 1.000] pass | 45/48 [0.832, 0.979] |
| Stack | 39/48 [0.681, 0.898] | 34/48 [0.568, 0.818] |
| Overhang 1 | 45/48 [0.832, 0.979] | 45/48 [0.832, 0.979] |
| Overhang 2 | 45/48 [0.832, 0.979] | 45/48 [0.832, 0.979] |
| Overhang 3 | 46/48 [0.860, 0.988] pass (95.8%) | 45/48 [0.832, 0.979] |

Run directories: `runs/gripper2-20261216T184445Z-plunger-station-kin` (A, commit 3856eaf) and `runs/gripper2-20261216T185436Z-plunger-station-kin-creep` (B, commit 44da067). Gripper 1 with tilt (seed 7000, 24 per case): pickup 46/48, placement 23, 23, 23, 22 of 24.

What the failures look like:
- Run A stack: 8 of 9 failures are "caught, drone did not get away": the brick went up with the drone (57 mm), the arms closed. One "wrong valley" (dx -29).
- Run B stack: 11 "caught" with the brick lifted only about 12 mm, 2 "fell" (dy about +-27), 1 wrong valley. Overhangs: 3 "kept (not released)" in each, all at dx of about +-28 or -27.
- Run B pickup: 3 failures, at dy -23 / dx -11, dx -21 / dy 18 and dy 18 / pitch 4.9 (two did not lift the brick, one hung 16 mm off).
- Both runs use the same 3 or 4 extreme placement samples that fail on every overhang (dx near +-28).
- I cannot separate the effect of the slow climb from that of the new seed: the two runs differ in both, and run B is worse on the stack. I did not investigate the 12 mm lift.

Result: **only pickup (run A) and overhang 3 (run A) reach the 95% bar; no run passes all targets.**
