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

---

# Iterations 16 to 21: fixing the release of the ideal plunger (user's goal prompt, 2026-12-16)

All MuJoCo numbers are **simulated, uncalibrated contact**; the plunger, latch and cam are still **ideal** (`g2_plunger.py`); the drone attitude gains (0.2, 4e-3) are still a guess. Every run directory is in `runs/gripper2-*` (git-ignored); the two 48-case confirm runs are copied to `results/`. The evaluation now takes `--cfg`, `--flight` and `--cases` (`g2_plunger_eval.py`). Pickup and place samples are the seeded ones of `g2_evaluate.py`; a pass means an observed rate of at least 95%.

## What the stack failures were

Traced one by one with the sink logged per phase (`sink_max` in each row of `result.json`).

- **Stack "caught: drone did not get away"** (old stroke, c+B = 3.0 mm): `runs/gripper2-20261216T191130Z-sweep-base-stack24` (seed 9100, 24 samples) is 20/24. In every failure the gripper sank only 2.3 to 2.7 mm in the unload phase, below the stop at 3.0 mm, so the plunger never reached its stop, the latch never toggled and the arms stayed closed. Every success sank 3.0 to 3.4 mm. The "brick lifted 12 mm" cases are the same: arms closed, drone climbs with the brick.
- **Fix 1, shorter stroke** (c -0.5, B 2.5, latch 2.3, r_close 0.6, r_open 2.0; stop at c+B = 2.0 mm): stack 23/24 on the same 24 samples (`...191312Z-sweep-B2.5-stack24` and `...191710Z-sweep-B2.5-ro2.0`; r_open 1.7 and 2.0 give the same 23/24; r_open 1.4 with r_close 0.8 gives 20/24, `...191446Z-sweep-B2.5-stack24`: it opens too late). The one miss never reaches the unload phase (the brick does not seat at dx -12, dy -16, yaw -4.5).
- **The slow first climb (creep) is not the cause**: with the new stroke, seed 9200, the same 24 samples with creep 0.02 m/s for 0.3 s (`...192014Z-B2.5-creep`) and without (`...192425Z-B2.5-nocreep`) give identical counts: pickup 24/24, stack 23, overhang 1/2/3 19, 20, 20 of 24. So the earlier run B (worse stack) differed because of the seed, not the creep.
- **A bounce toggles the latch twice** (overhang 1, sample dx 2.1, dy 2.5, trace of `...192014Z-B2.5-creep`): the first press unlatches and the arms start to open, the drone rebounds (sink 2.59 to 0.99 mm), and the second press latches the arms closed again. Fix 2, a re-arm rule (`rearm` 0.3 mm: armed again only once r is back within 0.3 mm of its rest): overhang 1/2/3 20, 22, 22 of 24, stack 23 (`...193348Z-B2.5-rearm0.3`, seed 9200, 24 samples).
- **Pressing before the brick is seated**: with the stop at 2.0 mm, a few overhang samples (dx -28; dx +25, dy -24) press the plunger during the settle phase, when the drone pushes the brick into the seat (settle sink up to 2.6 mm), so the arms open early and the brick is not released at its seat (3 to 4 of 24 per overhang). Gripper 1 (no plunger, same drone, same flight) seats those samples. Raising the stop (c = 0.0 and 0.25, c+B 2.5 and 2.75) does not help: the stack then fails where the unload sink is only 2.2 to 2.3 mm (stack 22/24 and 21/24, `...194148Z-B2.5-c0.0`, `...194508Z-B2.5-c0.25`). The window between "pressed too early in settle" (up to 2.6 mm) and "not pressed in unload" (down to 1.8 mm) overlaps, so no single stop height removes both.
- **Cam torque**: dropping the cam's torque once the arms are closed (`free_closed_deg` 1.5, so the nuts and the weight lock act alone, as a slot with play would) changed nothing outside noise (stack 22, overhang 1 21, overhang 3 23 of 24, `...194856Z-B2.5-free`). An ablation on one sample (dx 5.1, dy 24.2, yaw 4.0, overhang 1) seated or failed depending on small changes, so those edge samples are chaotic; I did not run a torque sweep (T_Nm), see "not done".

## The fresh-seed confirm (seed 9300, 48 per case; Wilson 95%)

| Case | `...195427Z-confirm-9300` (stop 2.0, re-arm 0.3) | `...200939Z-confirm-9300-latchedlockout` (+ lockout 1.5 when latched) |
|---|---|---|
| Pickup (station) | 1/48 [0.004, 0.109] | 22/48 [0.326, 0.597] |
| Stack | 45/48 [0.832, 0.979] | 45/48 [0.832, 0.979] |
| Overhang 1 | 44/48 [0.804, 0.967] | 42/48 [0.753, 0.941] |
| Overhang 2 | 44/48 [0.804, 0.967] | 43/48 [0.778, 0.955] |
| Overhang 3 | 44/48 [0.804, 0.967] | 42/48 [0.753, 0.941] |

**Nothing reaches the 95% bar on the fresh seed (it needs 46 of 48).** Placement is 87.5 to 93.8%; pickup broke with the shorter stroke. The old stroke (B 3.5, run A, seed 9100) passed pickup (48/48) and overhang 3 but had stack 39/48.

**Why pickup broke** (trace of one failure in the second run, pickup sample dx -4.3, dy 8.6): the first press latches at 1.061 s (sink 2.03 mm); the drone rebounds off the plunger's stop (sink 2.0 to 0.46 mm in 0.1 s; the ideal stop is a 1500 N/m spring) and presses again at 1.156 s, which toggles the latch back to extended and opens the arms. Of the 26 failures, 19 end with the plunger extended (rest 0) and the arms open at landing, 5 with it extended after closing at landing, 2 latched. The old stroke hid this: with the old rule a latched plunger could never be armed again, which a real push-push latch cannot do. A real latch toggles on every press, so **the stop must not bounce the drone**: a damped (TPU) stop, or a lockout that needs the plunger fully released (here a rebound of 1.6 mm already re-arms it at the lockout of 1.5 mm). I did not test either.

## Weight (predicted from guessed part sizes, `g2_weight.py`, test `test_plunger_group_fits_the_mass_budget`)

Plunger group on top of gripper 1's 11.76 g: 3 mm carbon rod 40 mm 0.44 g, ball foot 0.04 g, steel spring 0.15 g (guess), heart-cam plate 0.58 g, steel wire follower 0.04 g, yoke 0.24 g, housing on the spine 0.5 g (guess), arm slots and pins 0.1 g (guess): +2.09 g, gripper 13.85 g (limit 15.35 g), with the brick 38.50 g of 40 g. These sizes are placeholders: no latch exists, nothing was weighed.

## Energy check for the cam (predicted, quasi-static; hand calculation, not in a file)

Gripper 1's arm opening moment is about 20 g mm per pair near closed (`design.balance`), about 0.2 mN m. Swinging two pairs 30 deg (0.52 rad) against that alone is about 0.2 mJ, plus hinge friction (unknown). The drone's weight on the plunger, about 0.4 to 0.5 N over a 1 to 2 mm stroke, gives 0.4 to 1 mJ. So a mechanical cam is not excluded, but it has little margin and the ideal servo's 3 mN m cap is far above what the press can give. This was not tested in MuJoCo (no T_Nm sweep).

## Step 2 (a physical plunger tip): not done, with one finding

I did not re-run `--kind tip`. The brick's top has no flat area to put a foot on: a height map of the STL (1 mm grid, every cell within 0.15 mm/mm of level) found no patch of 12 cells or more. The pit is a V-groove along y (floor 5.9 mm at x = 20, rising about 1.1 mm per mm on both sides, 8 mm wide only in y). The carry clearance of a latched tip is about the latch height plus c, 2.1 to 2.3 mm here, which a 1.1 slope turns into about 2 mm of sideways play; the brick hangs 2 to 3 mm off in x. So a ball or a flat foot at x = 22 cannot clear in carry; a different carry position or a retracting tip would be needed.

## Status against the targets (seed 9300, 48 per case, simulated, uncalibrated contact, ideal plunger)

- Pickup: fails (22/48 with the best setting here; 48/48 with the old stroke on seed 9100).
- Stack: 45/48 (93.8%), below 95%.
- Overhang 1, 2, 3: 42 to 44 of 48 (87.5 to 91.7%).
- Gripper at most 15.3 g: predicted 13.85 g with a guessed part list.
- No physical plunger, latch or cam has been designed or simulated, so steps 4 and 5 (CAD, 3mf, ASSEMBLY, SHOPPING_LIST, BENCH_PLAN, REPORT, video) were not started.

## Not done / next

1. A damped stop (or a full-release lockout) so the landing rebound cannot toggle the latch twice; then pickup with the stroke of 2.5 mm.
2. A flight that seats before the plunger can press (a gentler settle push, or a gate on the press), because the stop height cannot separate settle from unload.
3. A torque sweep of the cam servo (T_Nm 0.3, 1, 3 mN m) to check that the press can drive the arms.
4. Only then the heart-cam latch in `g2_graph.py`.

---

# Iterations 22 to 27: the damped stop and the press gate (user: "Go on with the damped stop and the press gate")

Simulated, uncalibrated contact; plunger, latch and cam still **ideal**; drone attitude gains (0.2, 4e-3) still a guess. Tuning on seed 9200 (24 per case), confirm on seed 9400 (48 per case, not used before).

| # | Change | Check (seed 9200, 24 per case) | Run |
|---|---|---|---|
| 22 | **Damped stop** `b_stop`: force k·over + b·(downward speed), never pulling the drone down (a TPU stop) | pickup, last config (rearm 0.3, lockout 1.5): 11/24 undamped, **23/24 at b = 10 N s/m**, 22/24 at b = 30 | `...203302Z-stopb10`, `...203413Z-stopb30` |
| 23 | Gentler settle: the drone's target may run only 30 mm below the brick (`Flight.lead`, was 150 mm) | worse: stack 18, overhangs 21, 20, 22 (b = 10 with lead 0.15: 23, 21, 22, 22) | `...203955Z-b10-lead0.03`, `...203550Z-b10-lead0.15` |
| 24 | Stop height 2.25 and 2.35 mm (c -0.25, -0.15) | identical counts to 2.0 mm | `...204600Z-b10-c-0.25`, `...205009Z-b10-c-0.15` |
| 25 | **Cam as a real lost-motion slot** (`drive_until`): the cam drives an arm only after an event and until the arms reach their target | ablation on three failing overhang samples: with the cam torque off or `drive_until` on, (25, -23) and (5, 24) seat like gripper 1; with the stiff always-on cam torque they jam or are kept. (dx -28) still kept | scratch ablation, not kept |
| 26 | **Press gate** `dwell_s` = 0.2 s: the latch toggles only after the plunger has been held at its stop that long; unload lengthened from 0.5 to 0.8 s so the dwell fits | the dx -28 sample seats and releases (dwell 0.2 and 0.3). Full run: stack 23, overhangs 22, 24, 24, **pickup 0/24** | `...210624Z-du-dwell.2` |
| 27 | **Soft hold** `hold_Nm` = 0.5 mN m: after the arms reach their target the cam link holds them with at most this torque (a spring-loaded link): enough against the nuts' opening moment (about 0.2 mN m per pair, `design.balance`), soft enough that the brick can turn the arms while it settles | pickup 21/24, stack 23, overhang 1/2/3 23, 23, 23 | `...211320Z-du-hold0.5` |

What each step found:
- **Why the settle press happened** (dx -28, overhang 1): in the settle phase the sink rises to 2.5 mm for about 0.15 s while the drone shakes the brick against the jammed seat, so any stop height up to 2.5 mm is reached and the latch toggles; the unload press is held for 0.3 s or more. A stop height cannot separate them (iteration 24); a dwell can. In a real latch the dwell is a dashpot or a slow pawl, which is **an assumption, not a design**.
- **Why a stiff cam hurts seating**: the always-on servo held the arms closed with up to 3 mN m, so they could not turn with the brick as gripper 1's free arms do.
- **Why the cam must still hold** (iteration 26 failure, trace): once the drive stopped at "arms closed" the arms overshot to -12 deg, the drive switched off, and the nuts opened them to 35 deg because no brick weight was on them yet. The hold torque stops that.

## Fresh-seed confirm: seed 9400, 48 per case, Wilson 95% (`...211825Z-confirm-9400`, copy in `results/confirm-9400.json`, code diff in `results/confirm-9400-code.diff`)

Config: c -0.5, B 2.5 (stop at 2.0 mm), latch 2.3, r_close 0.6, r_open 2.0, re-arm 0.3 (extended) and lockout 1.5 (latched), `b_stop` 10, `drive_until`, `dwell_s` 0.2, `hold_Nm` 0.0005; unload 0.8 s; creep 0.02 m/s for 0.3 s.

| Case | Result | Wilson 95% | 95% bar |
|---|---|---|---|
| Pickup | 42/48 (87.5%) | [0.753, 0.941] | **fail** |
| Stack | 47/48 (97.9%) | [0.891, 0.996] | pass |
| Overhang 1 | 46/48 (95.8%) | [0.860, 0.988] | pass |
| Overhang 2 | 46/48 (95.8%) | [0.860, 0.988] | pass |
| Overhang 3 | 48/48 (100%) | [0.926, 1.000] | pass |

The four placements pass the "observed rate at least 95%" rule on a seed not used for tuning (the lower Wilson bounds are 0.86 to 0.93). Pickup fails. Its six failures: three lift the brick but it hangs 7 to 11 mm off (limit 6 mm) with the arms 9 to 15 deg open at landing; three end latched with the arms open (30 deg) and the brick not lifted. I did not trace those three; my hypothesis is that the cam's open event fires in a landing bounce before the dwell is done, after which nothing closes the arms again (r must fall below r_close and rise again).

## Caveats

- The dwell, the damped stop (b = 10 N s/m, a number picked from two values) and the hold torque (0.5 mN m, one value) are model assumptions; no mechanism that provides them exists yet.
- Unload 0.8 s is a flight choice (a longer wait seated on the brick).
- The two overhang samples that still fail (and one stack) were not traced.
- Tuning samples (seed 9200) and confirm samples (seed 9400) are different; seeds 9100, 9200 and 9300 were seen during tuning.

## Next

1. Pickup: trace the three "latched, arms open" failures; if it is the landing bounce, keep the open event from firing before the latch has set (in a heart cam the exit path is one-way), and look at the 7 to 11 mm hangs (the arms landed partly open).
2. Torque sweep of the cam (T_Nm 0.3, 1, 3 mN m), now that the drive is only a transit force.
3. The latch geometry in `g2_graph.py` with a dwell element and a spring-loaded link, if pickup passes.

---

# Iteration 28: tracing the pickup failures (user: "Yes, trace the pickup failures")

Simulated, uncalibrated contact; ideal plunger, latch and cam. Traces by `station_pickup` with the confirm-9400 configuration (scratch scripts, not kept; the numbers below are read from them and from the run files).

## What the traces show

- **The three "latched, arms open" failures (confirm-9400, samples 2, 3 and 6 of the failing list) are the landing rebound, as hypothesised.** At first contact the sink overshoots to 2.35 to 2.45 mm and rebounds to 1.2 to 1.5 mm within about 30 ms. That is r < r_open = 2.0, so the cam's **open** event fires and the drive opens the arms to 45 deg before the 0.2 s dwell has latched anything. About 0.25 s later the dwell completes and the latch sets (rest 2.3), but the arms are open and nothing closes them: the close event needs r to fall below r_close (0.6) and rise again, and the latched plunger never falls that far. Evidence: sample dx 14.9, dy -13.7: close event at 1.17 s, arms to -12.5 deg at 1.20 s, open event at 1.22 s (sink 1.24), arms 46 deg at 1.26 s, latch at 1.436 s.
- **Fix, `open_after_unlatch`:** the open drive fires only after a press that unlatched the plunger (an exit-path rule: in a heart cam the open drive sits on the exit path). A rebound before the latch has set can then not open the arms. Pickup on the same 48 samples of seed 9400: **46/48** (was 42/48; `runs/gripper2-20261216T213007Z-pk-openafter-9400`). This seed was used for the diagnosis, so it is not a test.
- **The other failures** (both runs): tilted landings (pitch -3 to -4.6 deg, three of them at the window corners dy about -25 or +17 to +24). The arms are still 9 to 15 deg open after the 0.5 s rest although the cam drives them at 3 mN m; the closed fingers presumably catch the wing rim at that tilt. Two more (seed 9500) land at sink 1.85 and 1.98 mm, just under the 2.0 mm stop, so the plunger is barely pressed (rest 0.0 at the end, brick lifted but hanging 16 mm and 15 deg off). I did not trace these further.

## Fresh seed 9500, 48 per case (`runs/gripper2-20261216T213126Z-confirm-9500`, copy in `results/confirm-9500.json`)

Same configuration as confirm-9400 plus `open_after_unlatch`.

| Case | Result | Wilson 95% |
|---|---|---|
| Pickup | 43/48 (89.6%) | [0.778, 0.955] |
| Stack | 45/48 (93.8%) | [0.832, 0.979] |
| Overhang 1 | 45/48 (93.8%) | [0.832, 0.979] |
| Overhang 2 | 44/48 (91.7%) | [0.804, 0.967] |
| Overhang 3 | 44/48 (91.7%) | [0.804, 0.967] |

**No case reaches 95% on this seed**, although four did on seed 9400 (stack 47, overhangs 46, 46, 48). The placement misses on 9500 are mostly the window corners (|dx| about 28 with |dy| about 25 to 28 and tilt 4 to 5 deg; the same three or four samples fail on every overhang), "kept (not released)" with no unload press (never seated in six tries) and one "fell".

## Pooled over seeds 9400 and 9500 (96 per case)

Placements pool the 9400 run (before `open_after_unlatch`, which only acts after an unlatching press, so I expect the same behaviour but did not re-run it) with the 9500 run; pickup pools the 9400 re-run (46/48) with 9500 (43/48).

| Case | Pooled | Wilson 95% |
|---|---|---|
| Pickup | 89/96 (92.7%) | [0.857, 0.964] |
| Stack | 92/96 (95.8%) | [0.898, 0.984] |
| Overhang 1 | 91/96 (94.8%) | [0.884, 0.978] |
| Overhang 2 | 90/96 (93.8%) | [0.870, 0.971] |
| Overhang 3 | 92/96 (95.8%) | [0.898, 0.984] |

So the honest summary: stack and overhang 3 are at about 96%, overhangs 1 and 2 at 94 to 95%, pickup at 93%, and the seed-to-seed spread is about plus or minus 3 of 48. Whether the targets "pass" depends on the seed; none of the cases is clearly above the bar, and the lower Wilson bounds are 0.86 to 0.90.

## Next

1. The corner samples (|dx| about 28 with large |dy| and tilt) fail on every overhang and on pickup with tilt; gripper 1 itself is at 22 to 23 of 24 there (`results/baseline-g1-tilt-seed7000.json`), so part of this is the brick's own window, not the plunger.
2. Pickup on tilted landings: the arms do not close within 0.5 s (10 to 14 deg open). Try a longer rest on the station, or the stop slightly lower so a 1.85 to 1.98 mm landing still presses.
3. Cam torque sweep (T_Nm), then the latch geometry in `g2_graph.py`.

---

# Iteration 29: the tilted pickups (user: "Yes, fix the tilted pickups")

Simulated, uncalibrated contact; ideal plunger, latch and cam. Traces are scratch scripts; the numbers are read from them and from the run files.

## Cause

Trace of a seed 9500 failure (dx 7.5, dy 16.9, yaw -4.7, pitch -4.4): at the 0.5 s rest the arms sit at 10 and 14.5 deg under the full 3 mN m drive. A contact dump at that moment shows the fingers P and M touching the **brick's wing edge** (y = +-28 mm, z 59 to 61 mm), not swinging under it, with the brick hanging 6.8 mm off and the drone pitched -3 deg: the two finger pairs sit at different heights (about 1.5 mm for pitch 3 deg over the hub spacing, my estimate) and the plunger's stop (2.0 mm, nearly rigid at 1500 N/m) ends the sinking at about 2.3 mm, too shallow for the higher pair. With the old stop (3.0 mm, B 3.5) the same kind of pickup passed (48/48, seed 9100), but the placement needs the short stroke.

## Fix: a softer stop

`k_stop` (force per overtravel past the stop) 1500 -> **300 N/m**, damping unchanged (10 N s/m). The drone's weight on the plunger at pickup then sinks the gripper deeper; the lighter unload press still reaches the stop. Pickup only, seed 9500, 48 samples: k_stop 300 **46/48** (`runs/gripper2-20261216T214402Z-pk-kstop300`), 600 45/48 (`...214517Z-pk-kstop600`), 1500 43/48 (`...213126Z-confirm-9500`). Seed 9500 was the diagnosis seed.

## Fresh seed 9600, 48 per case (`runs/gripper2-20261216T214706Z-confirm-9600`, copy in `results/confirm-9600.json`)

Config: c -0.5, B 2.5, latch 2.3, r_close 0.6, r_open 2.0, re-arm 0.3 / lockout 1.5, `b_stop` 10, `k_stop` 300, `drive_until`, `dwell_s` 0.2, `hold_Nm` 0.0005, `open_after_unlatch`; unload 0.8 s.

| Case | Result | Wilson 95% | 95% bar |
|---|---|---|---|
| Pickup | 46/48 (95.8%) | [0.860, 0.988] | pass |
| Stack | 44/48 (91.7%) | [0.804, 0.967] | fail |
| Overhang 1 | 44/48 (91.7%) | [0.804, 0.967] | fail |
| Overhang 2 | 44/48 (91.7%) | [0.804, 0.967] | fail |
| Overhang 3 | 45/48 (93.8%) | [0.832, 0.979] | fail |

The two pickup failures are the same two samples as on seed 9500 (dy -12 with pitch 3.6, and dy 23.7 with pitch 4.5), with the arms closed and the brick lifted but hanging 16 mm and 15 deg off. A trace of the second shows the brick already hanging 11.9 mm and 6.1 deg off at the station (the nest did not centre the drone at dy 23.7 with 4.5 deg of pitch) and swinging to 15.9 mm and 14.5 deg on the lift. That is the station's centring limit, shared with gripper 1 (gripper 1 with tilt: 46/48, `results/baseline-g1-tilt-seed7000.json`), not a plunger problem.

The placement misses are four or five window-corner samples that repeat across cases (|dx| 19 to 29 with |dy| 12 to 27 and tilt 3 to 5 deg): "fell" off the seat after the arms opened (release sink 2.3 to 3.8 mm), "kept" because the brick never seated, and "wrong valley". Gripper 1 misses the same kind of corners (23, 23, 23, 22 of 24).

## Pooled results

| Case | Seeds | n | Observed | Wilson 95% |
|---|---|---|---|---|
| Pickup | 9500 (k_stop 300 re-run) + 9600 | 96 | 92 (95.8%) | [0.898, 0.984] |
| Stack | 9400 + 9500 + 9600 | 144 | 136 (94.4%) | [0.894, 0.972] |
| Overhang 1 | same | 144 | 135 (93.8%) | [0.885, 0.967] |
| Overhang 2 | same | 144 | 134 (93.1%) | [0.877, 0.962] |
| Overhang 3 | same | 144 | 137 (95.1%) | [0.903, 0.976] |

Caveats: the three placement runs use different settings (9400: before `open_after_unlatch` and with k_stop 1500; 9500: k_stop 1500; 9600: k_stop 300), so the pooled placement rate is a mixture; the pickup pool includes the seed used for diagnosis.

## Status against the targets (simulated, uncalibrated contact, ideal plunger)

- Pickup within 30 mm, 5 deg, 5 deg: 95.8% pooled, passes on the fresh seed 9600 (46/48) with the lower Wilson bound at 0.86.
- Placements: 93 to 95% pooled, 91.7 to 93.8% on the fresh seed 9600; **below the 95% bar** on the fresh seed, at the bar pooled only for overhang 3.
- The residual misses are mostly window corners where gripper 1 also fails, so a bar of 95% on the full window may be out of reach for any gripper with this brick and this flight; I did not check gripper 1 on these seeds with the current flight.
- Weight: 13.85 g predicted of 15.3 (guessed parts). No physical plunger, latch or cam exists; steps 4 and 5 are not started.

## Next

1. Run gripper 1 (no plunger) on seed 9600's placement samples with the same flight, to see how much of the miss rate is the window and how much the plunger.
2. Cam torque sweep (T_Nm), then the latch geometry in `g2_graph.py` with the dwell element, the spring-loaded link, the damped soft stop (300 N/m, 10 N s/m) and the exit-path open drive as requirements.

---

# Iteration 30: gripper 1 on the same seed-9600 samples (user: "Yes, run the gripper 1 baseline")

Simulated, uncalibrated contact. Gripper 1 (`Sim`, no plunger; its levers working at its own station for pickup) on exactly the samples of the gripper 2 confirm on seed 9600, with the same flight (unload 0.8 s, creep 0.02 m/s for 0.3 s) and the same drone (`att` (0.2, 4e-3), a guess). Code `g2_g1_baseline.py`; run `runs/gripper2-20261216T215919Z-g1-baseline-9600`, copy `results/g1-baseline-9600.json`. Gripper 1's own files are untouched.

| Case | Gripper 1 | Wilson 95% | Gripper 2 (`confirm-9600`) |
|---|---|---|---|
| Pickup | 48/48 | [0.926, 1.000] | 46/48 |
| Stack | 46/48 | [0.860, 0.988] | 44/48 |
| Overhang 1 | 43/48 | [0.778, 0.955] | 44/48 |
| Overhang 2 | 44/48 | [0.804, 0.967] | 44/48 |
| Overhang 3 | 44/48 | [0.804, 0.967] | 45/48 |

Overlap of the failing samples (same sample, same case): stack 2 shared (gripper 2 has 2 more), overhang 1 4 shared (gripper 1 has 1 more), overhang 2 all 4 shared, overhang 3 3 shared (gripper 1 has 1 more). Over all placements, gripper 2 fails at 5 distinct samples, gripper 1 at 6, and **4 are the same**. The window corners (|dx| about 19 to 29 with |dy| 12 to 27 and tilt 3 to 5 deg) fail for both grippers.

What this says:
- **Placement**: with this flight, gripper 1 is at 89.6 to 95.8% and gripper 2 at 91.7 to 93.8% on the same 48 samples; the counts differ by 1 or 2 per case, within the seed spread seen before. So the placement misses are mainly the window, not the plunger. The 95% bar is about where gripper 1 itself sits (only the stack reaches it, 46/48).
- **Plunger-specific placement misses**: two stack samples (dx 11.4, dy -19.3 and dx 25.3, dy -6.6) end "caught: drone did not get away" with a release sink of only 2.03 to 2.06 mm, just over the 2.0 mm stop, so the dwell-gated press is marginal there. I did not run a fix.
- **Pickup**: gripper 1 picks up 48/48 where gripper 2 fails two (the two station-centring samples at dy -25 and dy +28; dy -12 and 24 at seed 9500). Gripper 1's station has working levers; gripper 2's station runs them inert, which may matter for centring at large dy, but I did not test that.
- Gripper 1 was not re-tuned for this flight (unload 0.8 s, creep), so this is a like-for-like comparison, not gripper 1's best.

## Next

1. Plunger-specific stack misses: release sink 2.0 to 2.06 mm against a 2.0 mm stop; try a stop at 1.8 mm with the dwell (placement only, 24 samples), then re-confirm.
2. Pickup at large dy: try gripper 1's station with working levers under gripper 2 (they were made inert for the plunger test).
3. Cam torque sweep, then the latch geometry in `g2_graph.py`.

---

# Iterations 31 to 34: the stop at 1.8 mm, the station, the cam torque (user: "run through the next 3 steps")

Simulated, uncalibrated contact; plunger, latch and cam still **ideal**. Scratch scripts for the ablations are not kept; numbers are read from the run files named.

## Step 1: stop at 1.8 mm (B 2.3, latch 2.1, r_open 1.8)

Seed 9600, 48 per case, stack and overhang 1 (`runs/gripper2-20261216T221640Z-stop1.8-9600`): stack **45/48** (was 44 at the 2.0 mm stop), overhang 1 44/48 (was 44). One of the two marginal stack samples (release sink 2.03 to 2.06 mm against a 2.0 mm stop) is fixed; the other still ends "caught". Small gain, kept. It was run on the seed that showed the problem, so it is not a test.

## Step 2: the station (pickup at large dy and tilt)

- **Levers**: gripper 2's arms have no lifting stubs (`g2_tabs.py` switches their collision off), so the station's see-saw levers cannot act. Re-enabling the stubs (a gripper 1 feature) lifted 1 of the 4 missed samples (seeds 9500 and 9600); the other three hang in the same wrong posture (15.7 to 16.0 mm, 14.5 deg) with or without stubs. So the levers are not the cause; I did not adopt them.
- **Station height**: gripper 2 had used `down` = -8 (so that the plunger's stop ends the sinking). With the soft stop, gripper 1's own height **down = -6** lets the gripper sink to 3.1 to 3.7 mm (the plunger over-travels 1 to 1.5 mm against the soft stop), where the fingers get under the wing. Ablation on the four missed samples: down -6 picked up 3 of 4 (down -7: 0 of 4; down -9: 1 of 4).
- Pickup only, 48 samples, `station_down` -6: seed 9500 **47/48** (`runs/gripper2-20261216T221312Z-pk-down6-9500`), seed 9600 **47/48** (`...221427Z-pk-down6-9600`). The one miss in each landed at a sink of 1.3 mm (caught on the funnel, dy -21 / +24 mm, pitch 4.5 deg). Both seeds were used for diagnosis.

## Step 3: the cam torque

Seed 9200, 24 per case, stop 1.8 mm, down -6, `T_Nm` = the largest torque the cam can put on one arm hinge (a cap, not a measured need):

| T_Nm | Pickup | Stack | Overhang 1 | Overhang 2 | Overhang 3 | Run |
|---|---|---|---|---|---|---|
| 3 mN m | 23/24 | 24/24 | 23/24 | 23/24 | 23/24 | `...222019Z-torque0.003` |
| 2 mN m | not run | 24/24 | 23/24 | not run | not run | `...223609Z-torque0.002` |
| 1 mN m | 24/24 | 16/24 | 11/24 | 11/24 | 12/24 | `...222431Z-torque0.001` |
| 0.5 mN m | 24/24 | 15/24 | 10/24 | 10/24 | 10/24 | `...222846Z-torque0.0005` |

At 1 mN m and below the cam still closes the arms (pickup 24/24) but cannot open them in time: nearly all placement failures are "caught: drone did not get away". **The opening drive needs between 1 and 2 mN m per arm hinge in this simulation; closing needs 0.5 mN m or less.**

Predicted, quasi-static, hand estimate (not a run): opening two hinges 30 deg (0.52 rad) at 1 to 2 mN m is 1.0 to 2.1 mJ as an upper bound (the real need lies below the cap). The press that drives the cam is at most the brick's weight (24.7 g, 0.24 N) over the 2.3 mm stroke, 0.56 mJ, and the plunger spring and latch take part of it. So **a press-driven cam alone looks short by about a factor of two or more; the latch needs an energy store** (an over-centre or bistable spring charged during the closing press and released at the opening), as in the MIP and ICRA 2019 grippers. This is the main open design problem; I did not design it.

Also tested: a latch step of 0.5 mm (B 2.3, latch 1.8, r_open 1.5), because 0.2 mm is finer than a printed notch: stack 24/24, overhang 1 23/24 (`...223921Z-step0.5`), the same as 0.2 mm. The final confirm uses the 0.5 mm step.

## Fresh-seed confirm: seed 9700, 48 per case (`runs/gripper2-20261216T224216Z-confirm-9700`, copy `results/confirm-9700.json`) against gripper 1 on the same samples (`runs/gripper2-20261216T225020Z-g1-baseline-9700`, copy `results/g1-baseline-9700.json`)

Config: c -0.5, B 2.3 (stop at 1.8 mm), latch 1.8 (step 0.5), r_close 0.6, r_open 1.5, re-arm 0.3 / lockout 1.5, `b_stop` 10, `k_stop` 300, `drive_until`, `dwell_s` 0.2, `hold_Nm` 0.0005, `open_after_unlatch`, `T_Nm` 3 mN m, station down -6; unload 0.8 s, creep 0.02 m/s for 0.3 s.

| Case | Gripper 2 | Wilson 95% | Gripper 1 | Gripper 2 at 95%? |
|---|---|---|---|---|
| Pickup | 45/48 (93.8%) | [0.832, 0.979] | 48/48 | no |
| Stack | 44/48 (91.7%) | [0.804, 0.967] | 44/48 | no |
| Overhang 1 | 46/48 (95.8%) | [0.860, 0.988] | 43/48 | yes |
| Overhang 2 | 46/48 (95.8%) | [0.860, 0.988] | 44/48 | yes |
| Overhang 3 | 46/48 (95.8%) | [0.860, 0.988] | 46/48 | yes |

Failures. Pickup: two with the arms still 10 to 15 deg open after the rest at pitch 4.6 to 4.7 deg, though the sink is deep (2.95 and 3.12 mm), one latched with the arms closed but the brick not lifted. Stack: two "wrong valley" (|dx| 27.5 and 27.8 mm, tilt 4 to 5 deg), one never seated, one "caught" with a release sink of 2.3 mm. The overhang misses are the window corners (dy -27.7 with pitch 4.8; dx 19, dy -21) that gripper 1 also misses.

## Where this leaves the targets (all simulated, uncalibrated contact, ideal plunger)

- Overhangs 1 to 3 reach the 95% bar on seed 9700 (46/48 each) and match or beat gripper 1 on those samples; the earlier seeds were at 91.7 to 95.1% (mixed configurations), so the seed spread of about plus or minus 3 of 48 still decides the pass.
- Stack 91.7% (44/48), the same as gripper 1 on those samples.
- Pickup 93.8% on 9700; pooled with the station-height runs on 9500 and 9600 (47/48 each, other stop settings): 139/144 = 96.5% [0.921, 0.985].
- Gripper at most 15.3 g: predicted 13.85 g (guessed parts; an energy-store spring would add to it).
- **The real latch is not designed.** Requirements from these runs: stroke 2.3 mm to a stop at about 1.8 mm of sink, latch step 0.5 mm, a dwell of 0.2 s before the toggle (a dashpot or slow pawl), a damped soft stop (300 N/m, 10 N s/m, overtravel about 1.5 mm), an exit-path open drive that fires only after an unlatching press, a spring-loaded link holding the arms with at most 0.5 mN m, an open drive of 1 to 2 mN m per hinge and an energy store to supply it.

## Next

1. Design the energy store and the latch in `g2_graph.py` against the requirement list above (the energy shortfall is the first thing to settle, since without it the cam cannot open the arms).
2. Pickup at pitch 4 to 5 deg: arms 10 to 15 deg open at rest on some tilted landings.
3. Only if the latch design works: CAD, 3mf, ASSEMBLY, SHOPPING_LIST, BENCH_PLAN, REPORT and a video (step 5 of the goal).

---

# Iterations 35 to 39: the energy store and the memory question (goal file `NEXT_GOAL.md`, steps 1 and 2; 5 of the 15 allowed design iterations)

All numbers are simulated, uncalibrated contact (ideal plunger, latch and cam) or predicted, quasi-static 2D, as labelled. Seed 9200, 24 per case, the 9700 config (`c` -0.5, `B` 2.3, latch 1.8, `r_close` 0.6, `r_open` 1.5, rearm 0.3 / 1.5, `b_stop` 10, `k_stop` 300, `dwell_s` 0.2, `open_after_unlatch`, station down -6, unload 0.8 s, creep 0.02 m/s for 0.3 s) unless said otherwise.

## Iteration 35: the energy budget and the over-centre spring on paper (`g2_energy.py`, test `test_press_work_and_the_chosen_toggle_spring`)

Predicted, quasi-static 2D. What a press can put in (force over the 2.3 mm stroke): brick weight alone (the sim's unload: the thrust carries the empty drone) 0.242 N = **0.556 mJ**; drone and gripper with the motors off (the pickup landing) 0.505 N = **1.161 mJ**; all three with the motors off 0.747 N = 1.717 mJ. The arms need about 1 to 2 mN m per hinge to open in the sim (iterations 31 to 34).
The memory element for the opening energy is an over-centre steel compression spring on each hinge (`g2_toggle.Toggle`). A grid search over post positions, rate and free length (compression only, not stretched, post moves of 0.3 mm must not change the sign of the hold) gave **K1: post A (8, 6), post B (5, 3) in the pin frame, 0.05 N/mm, 10 mm free, squeezed to 4.2 to 5.2 mm**: barrier at 5.9 deg, hold 0.41 mN m closed (inside the sim's soft hold of at most 0.5), 1.08 mN m pushing open at the stop. Crossing the barrier from closed costs 0.04 mJ for both hinges; closing against the spring costs **0.57 mJ** for both (charged by the landing press, which can give 1.16 mJ); the spring releases 0.53 mJ on opening. A first pick, an extension spring, changed length by only 0.2 mm over the swing: its torque would swing wildly with print tolerance, so it was rejected. Chosen: K1, because it is the cheapest to open, keeps the 0.5 mN m hold the sim used and needs a spring of 0.05 N/mm that exists as a catalogue part (not checked with a supplier).

## Iteration 36: the toggle in the sim, replacing the hold torque (`Plunger.toggle`, cam work counted)

The cam now drives an arm only until it is 2 deg past the barrier on the target side; the spring finishes the swing and holds (`hold_Nm` 0), cam cap 3 mN m as before.

| Run | Pickup | Stack | Overhang 1 | Overhang 2 | Overhang 3 |
|---|---|---|---|---|---|
| K1 (0.05 N/mm), `runs/gripper2-20261216T231129Z-tg-K1-k1`, copy `results/tg-K1-k1.json` | 23/24 | 24/24 | 23/24 | 22/24 | 23/24 |
| K1 at twice the rate, `...T231528Z-tg-K1-k2`, `results/tg-K1-k2.json` | 24/24 | 23/24 | 22/24 | 22/24 | 23/24 |
| earlier, ideal hold 0.5 mN m, no spring (iteration 33 table, cap 3 mN m) | 23/24 | 24/24 | 23/24 | 23/24 | 23/24 |

The spring does the job of the ideal hold with no loss. **But the cam's own work is far above what a press can give**: the sim now sums the cam's positive work. Median per run: 1.2 to 1.4 mJ at a placement (max 1.7) against 0.556 mJ available; 2.9 mJ at a pickup (max 3.2) against 1.16 mJ. That count includes the servo working against friction and the brick, so it is not a design number, only a sign that the budget does not close with this cam.

## Iteration 37: cam torque limited to what the press can give through a 4 mm lever arm

A lever arm of 4 mm is about what 2.3 mm of stroke gives for the 26 degrees of closing (`g2_prong.py`, `design`): closing torque cap 2 mN m (0.5 N), opening cap 1 mN m (the brick's weight, 0.24 N), new `Plunger.T_open_Nm`. `runs/gripper2-20261216T232047Z-tg-K1-Tc2-To1` (`results/tg-K1-Tc2-To1.json`): pickup 24/24, **stack 14/24, overhang 1 9/24, overhang 2 8/24, overhang 3 6/24** (nearly all "caught: drone did not get away"). With the weight of the brick alone, the arms do not open. (A 0.5 mN m run was started and stopped: it could only be worse.)

## Iteration 38: the drone leaves more of its own weight on the press during the unload (`Flight.unload_thrust`, a flight change, not a mechanism)

`unload_thrust` is the share of the hover thrust the drone keeps while it sinks. 0.5 leaves about 0.25 N of the drone's weight on the plunger on top of the brick's 0.24 N: about 0.49 N, 2 mN m on 4 mm. `runs/gripper2-20261216T232537Z-tg-K1-To2-ut0.5` (`results/tg-K1-To2-ut0.5.json`): stack 23/24, overhang 1 23/24, overhang 2 22/24, overhang 3 23/24. With 0.7 and a 1.6 mN m cap (`...T232954Z-tg-K1-To1.6-ut0.7`, `results/tg-K1-To1.6-ut0.7.json`): 23, 21, 19, 20 of 24. So **opening needs about 2 mN m, which needs the drone to push about 0.5 N on the plunger during the unload**; at 1.6 mN m it already falls under 90% on three of the four placements. That is a flight procedure that does not exist yet (and the sink with less thrust may change the unload; the check above covers the sim's version of it).

## Iteration 39: a push-toggle with no memory element cannot work (`g2_prong.py`, test `test_a_push_toggle_without_memory_squeezes_the_arm`)

The idea: each arm has a closing lobe on its tail side and an opening lobe on its finger side; two prongs on a yoke at y = -R and +R rise with the plunger; the arm's own angle (and the over-centre spring) selects which lobe is pushed, so the press toggles without any latch, dwell or heart cam. Predicted, quasi-static 2D, a random scan of 4000 geometries (lobe radius 3 to 9 mm, lobe heights, prong heights, engagement points): 346 close an open arm below the barrier, 2536 open a closed one, **272 do both, and in all 272 the arm is squeezed between the two prongs at the end of the stroke** (the opening prong reaches the lobe the closing push has just brought down). The reason is general: any stroke that can open a closed arm also opens one that the same stroke has just closed. The toggle needs a memory of the last press, that is a latch with hysteresis in time; the sim found the same (iteration 5 onwards).

## Where this leaves the latch (decision, step 3 of the goal)

- The sim (ideal latch and cam) passes the placements only if the arms get about 2 mN m to open, which a press at 0.24 N cannot give (iteration 37) and 0.5 N can (iteration 38, a flight change that has not been designed).
- A heart-cam latch for a 2.3 mm stroke, with a 0.5 mm notch step and 0.8 mm printable features, does not fit; a 4:1 rocker to make the step 2 mm needs about 9 mm of travel in a column of about 10 mm between the pin and the mount plate (19 mm), next to a plunger rod that has to cross the pin line and the tie rods (the pin would have to be split). I did not design it, and I could not verify one by simulation: the sim's latch is a state machine.
- Iterations used in this goal run: 5 (35 to 39), of the 15 allowed for step 2 and the 40 allowed in total.
- **Decision (logged, not asked): the real latch is not made to work in this session, so the printable deliverable is gripper 1 with its station and a new rubber-band mount plate**, named `fallback-g1` and `gripper2-fallback-*`. The gripper 2 work stays in these files; the energy store, the budget and the no-memory result are its findings.

## Iterations 40 to 45: a latch-free "release toggle" with the real plunger and tip (`Plunger.release_toggle`, `TipSim`; simulated, uncalibrated contact)

Idea: drop the latch. The arms' own over-centre spring is the memory. A press that is held arms the cam; when the plunger comes back down (the drone lifts off) the cam toggles the arms (open to closed at a pickup, closed to open at a placement). The plunger's preload force stands in for the dwell. It needs no heart cam, but it needs a flight that presses and then lifts. All runs: 24 samples, seed 9200, `--kind tip` (the plunger body and the tip in the brick's pit, in the MuJoCo contact model), `unload_thrust` 0.5, a 0.02 m/s creep for the first 0.3 s of a lift. Copies in `results/rt-tip-*.json`.

| Iteration | Run | Pickup | Stack | Overhang 1 / 2 / 3 | What changed |
|---|---|---|---|---|---|
| 40 | `rt-tip-A` | 0/24 | 13 | 16 / 15 / 16 | fire when r falls below 1.2 mm; closing cap 1 mN m, opening cap 3 |
| 41 | `rt-tip-K2` | 3 | 11 | 16 / 15 / 15 | weaker open-side toggle (K2), pickup creep |
| 42 | `rt-tip-K2c1` | 4 | 3 | 1 / 3 / 2 | c = 1 (the tip sits about 2.3 mm lower than assumed, so r never armed) |
| 43 | `rt-tip-K2f` | 3 | 8 | 16 / 15 / 16 | r_arm 2.2, r_fire 2.0 |
| 44 | `rt-tip-K2d` | 0/24 | 11 | 15 / 11 / 11 | 0.2 s dwell to arm; the closing cap of 1.2 mN m cannot close on the brick (the brick drops) |
| 45 | `rt-tip-D1` | 18/24 | 13 | 17 / 14 / 18 | fire on a 1.0 mm drop below the press peak (`r_drop`), closing cap 3 mN m, opening cap 2 |

Findings:

- The tip's sink jitters by about 0.5 mm while the brick settles during the unload, so a fixed threshold fires too early (iterations 40, 41, 43). Arming only after a held dwell, and firing on a drop from the peak, fixes the timing at a pickup (trace in iteration 45: closes after 1.0 mm of lift, the fingers are still 3.5 mm under the wing).
- A pickup needs a closing cap of about 3 mN m. That is 0.75 N on a 4 mm lever, **more than the 0.5 N that the drone's weight gives, and the sim's cam work at a pickup is 2.2 to 2.5 mJ against the 1.16 mJ available**. So the sim only passes because its cam servo is stronger than a press can be. With 1.2 mN m it drops the brick.
- Placements stay at 13 to 18 of 24 (54 to 75%). The misses are "caught: drone did not get away" (4 to 8 of 24 per case) and "kept (not released)" (2 to 3): the opening on the lift-off is not always done before the fingers reach the wings.
- **Result: no working gripper 2 in this session.** The best latch-free variant reaches 75% pickup and 54 to 75% placement in the sim, with a cam stronger than the press, so it does not close even in simulation. The ideal-latch sim result (iteration 33 and the seed 9700 confirm) is unchanged; the real mechanism is still the open problem.
- Iterations used in this goal run: 11 (35 to 45) of the 15 allowed for step 2 and the 40 allowed in total.

## Iterations 46 to 48: the heart-cam latch as a real track (`g2_heart.py`, `Plunger.heart`; simulated, uncalibrated contact)

The user asked for the real heart-cam latch. What was designed and checked:

- **The mechanism (predicted, quasi-static 2D):** the plunger turns a rocker (plunger lever arm 4 mm, long arm 26 mm); the long arm's spring-wire tip rides in a track cut in a fixed plate. The tip's position along the track is s = 26 mm x atan(r / 4 mm), across it x (the wire bends). The track is a loop around an island: left channel up (E), over a one-way step (G1) to the top, release slides down the sloped top into a pocket (L, latched); the next press rises along the pocket's wall to a sloped ceiling that pushes the tip right over the right lobe, release goes down the right channel through a second one-way step (G2), and the next press is steered by the foot of the island back into the left channel (E). **No bias spring**: the sloped walls steer the tip; the steps are printed floor steps the wire drops over. The track is drawn for the tip's centre; `g2_heart.printed()` gives the printed widths.
- **The check (`g2_heart.py`):** a small sliding-contact model of the tip (walls, one-way gates, vertical drive, slides along any slope). Full presses alternate L, E, L, E (test). A random search over widths, slopes, depths and gaps (4000 draws per stroke) picked the layout; `thresholds_coarse` gives the smallest press that toggles from each state, `robustness` perturbs the starting x of the tip by up to 0.25 mm, `clearances` the smallest gaps a tip must pass.
- **Wired into the sim (`Plunger.heart`):** the follower replaces the ideal latch state machine: the plunger's retraction is the follower's, so the pocket stops the plunger at the latched rest, and the cam's close and open events come from the slot (close when r rises through `r_close` with the arms open, open when r falls through `r_open` with the arms closed), with **no dwell and no flags**.

| Iteration | Run (seed 9200, 24 per case, `--kind kin`) | Pickup | Stack | Overhang 1 / 2 / 3 | What |
|---|---|---|---|---|---|
| 46 | `heart-1`, `results/heart-1.json` | 22 | 23 | 20 / 21 / 20 | stroke B 2.3, pocket 1.5, toggle at r 2.12: a settle spike (sink 1.7 to 1.8, r 2.2 to 2.3) toggled the latch early on window-edge samples |
| 47 | `heart-3`, `heart-4` (`runs/gripper2-20261217T025553Z-heart-3`, `...T030022Z-heart-4`) | 24 / 24 | 24 / 24 | 21 / 21 / 22 and 22 / 21 / 21 | stroke B 3.0, pocket 2.2 (r_open 1.2, then 2.1), toggle at r 2.8: the toggle is now above the spike and below the unload press (sink 3.1, r 3.6) |
| 48 | `heart-5`, `results/heart-5.json` (`runs/gripper2-20261217T031314Z-heart-5`) | 24 | 24 | 22 / 21 / 21 | the layout with a 0.83 mm tip clearance over the right lobe's ridge (iteration 47's layout passed with a 0.02 mm gap, which cannot be printed) |

For comparison the ideal latch with the toggle spring, same seed and samples (iteration 38): placements 23 / 23 / 22 / 23, pickup 24 (iteration 37). The placement misses that remain are almost all the window-edge samples that gripper 1 and the ideal latch fail too (`kept (not released)` on the same three samples).

Findings: (1) the spike is told apart from the unload press by **amplitude**, not by a dwell: a 3.0 mm stroke with the toggle at 2.8 gives 0.5 mm over the spike and 0.8 mm under the unload press; this replaces the 0.2 s dwell with no timing element (it is an assumption that bench settle spikes stay below sink 2.3 mm: BENCH_PLAN). (2) A press that crosses the toggle and then dips below about r 2.4 before the release drops into the pocket and toggles back: a bounce of 0.6 mm or more at the stop in the real unload would double-toggle (the sim's unload does not show one). (3) The stack takes the deeper stop (sink 2.5 mm at B 3.0, the sim stack seated 24 of 24), the ideal latch at B 2.3 needed the dwell. (4) Not yet modelled: the rocker's friction, the wire's real stiffness, the floor steps as 3D contacts, and the energy path (the cam's drive is still the servo with a 2 mN m cap, so the press-energy budget of iterations 36 to 38 still applies). Iterations used in this goal run: 14 of the 15 allowed for step 2.

## Iteration 49: fresh-seed confirms of the heart-cam latch, 2 seeds x 48 per case, against gripper 1 on the same samples (simulated, uncalibrated contact)

Config of `heart-5` (`g2_plunger_eval.py`, `--kind kin`, c -0.5, B 3.0, latch 2.2, r_close 0.4, r_open 2.1, toggle K1 `[8, 6, 5, 3, 0.05, 10.0]`, caps 2 mN m, `b_stop` 10, `k_stop` 300, `unload_thrust` 0.5, creep 0.02 m/s for 0.3 s, station down -6, no dwell, no flags), seeds 9810 and 9910 (not used before). Runs: `runs/gripper2-20261217T031919Z-heart-confirm-9810` (`results/heart-confirm-9810.json`, 439 s), `...T033748Z-heart-confirm-9910` (`results/heart-confirm-9910.json`, 496 s); gripper 1 on the same samples: `...T033026Z-g1-baseline-9810`, `...T034607Z-g1-baseline-9910` (`results/g1-baseline-9810.json`, `-9910.json`).

| Case | Heart seed 9810 | Heart seed 9910 | Heart pooled 96 | Wilson 95% | Gripper 1 pooled 96 | Heart at 95%? |
|---|---|---|---|---|---|---|
| Pickup | 45 | 46 | 91 (94.8%) | [0.884, 0.978] | 96 (100%) | no (one short) |
| Stack | 47 | 44 | 91 (94.8%) | [0.884, 0.978] | 89 (92.7%) | no (one short) |
| Overhang 1 | 44 | 45 | 89 (92.7%) | [0.857, 0.964] | 84 (87.5%) | no |
| Overhang 2 | 45 | 46 | 91 (94.8%) | [0.884, 0.978] | 87 (90.6%) | no (one short) |
| Overhang 3 | 44 | 44 | 88 (91.7%) | [0.844, 0.957] | 88 (91.7%) | no |

Gripper 1 per seed (9810 / 9910): pickup 48 / 48, stack 44 / 45, overhang 1 42 / 42, overhang 2 44 / 43, overhang 3 44 / 44.

Failures (both seeds): pickup 5 `failed` (seed 9810: 3, seed 9910: 2); placements are mostly `kept (not released)` (stack 1, overhang 1 5, overhang 2 4, overhang 3 6), then `wrong_valley` 3 (stack, seed 9910), `caught: drone did not get away` 2 (overhang 3, seed 9910), `fell` 3 and `jammed` 1. The `kept` misses are the window-edge samples that gripper 1 and the ideal latch also miss; the pickup `failed` cases were not analysed.

Reading: with the heart track in place of the ideal latch the simulated gripper 2 **places as well as or better than gripper 1 on the same samples** (stack 91 vs 89, overhang 1 89 vs 84, overhang 2 91 vs 87, overhang 3 88 vs 88), but **picks up less often** (91 vs 96 of 96), and **no case reaches 95% observed** (91 of 96 is 94.8%). The ideal latch on seed 9700 (48 per case) had 45 / 44 / 46 / 46 / 46. Iterations used in this goal run: 15 of the 15 allowed for step 2.

## The heart-cam latch as CAD (`g2_latch_cad.py`, `results/latch/`; predicted from CAD volumes, not weighed)

One module, placed in gripper 1's pin frame between the hubs, with every pair of solids checked for overlap in five states. What it holds:

- **Plunger**: a 2 mm carbon rod at brick x = 22 (the pit), from a PLA ball tip (R 2, socket for the rod) up through a guide ear on the wall, a **yoke** and a flange hole in the spine bar, with a steel compression spring (OD 4) over the rod. The pin is split (a short pin each side of the hubs), so no rod crosses a pin hole.
- **Yoke** (PLA, 2.4 mm plate, bridge of at least 1 mm round the rod's bore): two obround slots, one round each **lobe rod** (2 mm carbon, through a tab on each arm at y = -+6.5, z = -3.75, found by a search: 0.40 mm from the other pair's arms, the hubs and the tie rods over the arm's 30 deg). The slot is 2.95 mm high (2 rod radii + travel 2.75 + r_close 0.3 - r_open 2.1) and 5.2 mm long in y (the rod follows an arc). Closing needs a rod travel of 2.31 mm after the closing event (the stroke is 2.7).
- **Rocker** (PLA, 2.3 mm, M2 screw through a 1.6 mm wall hanging from a flange on the spine bar outside the tie rods, y 10 to 11.6): the input arm (4 mm) has a slot for a 1.2 mm pin on the yoke's lug; the output arm (26 mm) carries a **TPU arc strip** (0.8 radial x 2.3 x 12.0 mm long, in a socket of its own shape, tip trailing so it is in tension when pressed) with a 0.6 mm steel tip pin that rides in the plate's track.
- **Heart plate** (PLA, y 14.6 to 17.6, on two carbon posts outside the rocker's sweep, 1.5 mm from the brick): the `g2_heart` track cut as grooves 0.6 / 1.1 / 1.6 mm deep, with a five-step stair under the island's foot; the printed widths are in `g2_heart.printed()` (at least 1.02 mm everywhere) and the ridge clearance is 0.83 mm.

Checks (`results/latch/latch-checks.json`, produced by `g2_latch_cad.export`): **no overlap above 0.05 mm^3 in the open, half-closed, latched and pressed-closed states and with the plunger swept from 0 to 3 mm in 0.25 mm steps**; the one listed overlap, 0.71 mm^3 per rod, is the state with the plunger at the stop and the arms still open (the slot's lower face pushes the rod: the slot working, not a collision). Clearance to the held brick (sampled surface points): plate 1.5 mm, rocker 6.1, strip 7.1, spine 6.4, post rods 4.3 (the rod and ball are in the pit). **Predicted mass (CAD volumes, PLA 1.24, TPU 1.21 (a guess), carbon, steel): parts of the gripper 14.34 g, plus the rubber-band mount plate (1.95 g, `g2_mount.py`), the rubber bands (about 0.3 g, a guess) and the toggle springs (about 0.2 g, a guess, not modelled in CAD): about 16.8 g against 15.3 g allowed, so about 1.5 g over (the brick and gripper would be about 41.5 g against 40 g).** The nuts (4 x 0.73 g) are the lever: M3 nuts would save about 1.9 g and close the gap, but the sim has not been run without the M4 weights, so this is untested.

Not checked and assumed (all go to BENCH_PLAN): the TPU strip's lateral stiffness (0.01 to 0.03 N/mm, a guess from E about 50 MPa); the floor steps as 3D contacts; the return spring (about 0.25 N at r 2.1) against the sim's 2 mN m opening cap; friction in the rocker and the slots; bench settle spikes below sink 2.3 mm; the CAD's r_close is 0.3 mm and the sim's was 0.4 mm; **the press-energy budget** (the cam's drive in the sim is stronger than a press can give, iterations 36 to 38).

## Iterations 50 to 52: the over-centre spring as a buildable part (`g2_toggle_cad.py`, `g2_latch_cad.py`; heart gripper 2, 2026-12-17)

**Finding (iteration 50, predicted, quasi-static 2D):** the sim's toggle K1 (`g2_energy.CHOSEN`: post A (8, 6) on the hub side, B (5, 3) on the arm, 10 mm free) was never in the CAD (the latch CAD and the 14.3 g / 16.8 g masses had no over-centre spring), and it cannot be built. Post A is at radius 10.0 mm from the pin, the arm pair's tie rod moves on a circle of radius 8.73 mm and passes A's angle at 13 deg of opening, so the rod hits the post; and the spring is squeezed to 4.17 mm, which is about the solid length of a 0.2 mm wire spring of 0.05 N/mm (2.95 mm by the textbook formula, plus the 1 mm the checks keep). `test_the_first_toggle_spring_could_not_be_built_and_the_chosen_one_can`.

**Search (iteration 51):** `g2_toggle_cad.search` kept the toggle model and added the parts' constraints (clear of the tie rod and the spine bar, spring never within 1 mm of solid, post turn at most 28 deg). A first answer with a fixed post on the arm (A (14, 2), B (7, 0)) failed on a second look: the post fixed on the arm turns 56 deg against the spring (the arm turns 30 deg one way, the spring 27 deg the other), which a post inside a coil cannot follow. **The chosen design pivots the arm end on the tie rod itself** (`tie_pivot`): a free ring on the rod with a seat boss 2.2 mm from the rod's centre and a post toward the spring; the fixed end is a bracket under the top of the spine bar: **A = (15.5, 10.0) mm, 0.2 mm wire, 3.0 mm OD, 12 mm free, 0.05 N/mm.** Predicted, quasi-static 2D: barrier 9.0 deg, closed hold 0.55 mN m, open hold 0.92 mN m, spring 7.5 to 8.5 mm long (never within 1 mm of solid or 0.4 mm of free), post turn 24.9 deg, 0.20 mJ to close and 0.05 mJ to open per hinge (the first K1: 0.29 and 0.02). **The barrier is geometric: a spring rate of 0.04 to 0.06 N/mm and a free length of 11.5 to 14 mm all give 9 deg, with a closed hold of 0.39 to 0.98 mN m** (`test_the_chosen_toggle_still_toggles_with_a_30_percent_off_spring_rate_and_half_a_mm_off_free_length`). The rate is from a textbook formula (G = 70 GPa, mean diameter 2.8 mm): **not a catalogue value, to be measured** (BENCH_PLAN_HEART.md).

**CAD:** a bracket on the spine bar for each spring (P at x 8, M at x 14, M mirrored in y), the ring, two collars, and the spring as a hollow tube; the closing and opening drives of the cam are now computed from the new barrier (`lobe_travel`: close drive 1.98 mm, open drive 1.17 mm; the stroke gives 2.7 mm and 2.1 mm). **No overlap (0.0 mm^3) at 0, 9, 15, 22 and 30 deg** (`toggle_interference`), latch states, the plunger sweep and the brick clearance as before (`results/latch/latch-checks.json`; spine 6.4 mm from the brick, heart plate 1.51 mm). Predicted mass, 100% infill, not weighed: the latch group and frame 14.96 g (was 14.34 g); with the plate (1.95 g) and the bands (0.3 g) **17.2 g against the 15.3 g limit, so 1.9 g over, and about 41.9 g with the 24.65 g brick against 40 g.** The spine alone is 3.10 g (gripper 1's is 1.69 g).

**Sim (iteration 52, simulated, uncalibrated contact, 48 per case, the heart latch with the new spring, `toggle` [15.5, 10.0, 8.0, 3.5, 0.05, 14.2] where the last number is the free length plus the 2.2 mm seat; the ideal plunger as before):**

| Run | Seed | Pickup | Stack | Overhang 1 | Overhang 2 | Overhang 3 |
|---|---|---|---|---|---|---|
| `heart-confirm-9810` (first toggle K1) | 9810 | 45 | 47 | 44 | 45 | 44 |
| `toggle-tie-9810` (`results/toggle-tie-9810.json`, `runs/gripper2-20261217T192510Z-toggle-tie-9810`, 514 s) | 9810 (same samples) | 46 | 47 | 45 | 46 | 44 |
| `toggle-tie-9920` (`results/toggle-tie-9920.json`, `runs/gripper2-20261217T193432Z-toggle-tie-9920`, 561 s) | 9920 (fresh) | 43 | 44 | 44 | 44 | 44 |

On the same 48 samples the buildable spring does as well as K1 (+1 in four of five cases, within the seed noise of about +-3 of 48 seen before). On a fresh seed no case reaches 95% (43 to 44 of 48 is 89.6 to 91.7%), as with K1 on seeds 9810 and 9910 (91 to 91 of 96 pickup and stack). No gripper 1 baseline was run on seed 9920. The first attempt at a fixed-post toggle (A (14, 2), B (7, 0), run `toggle-c3-9810`) was stopped before it finished when its mounting turned out not to work; nothing is recorded from it.

**Not changed by this, and still open:** the return spring (the sim's `kin` plunger has none; the CAD's 0.05 N/mm at a 2.2 mm stroke is about 0.25 N, as much as the press the brick's weight gives); the press-energy budget (the cam's own work in the sim is still stronger than a press); the TPU strip's stiffness; the weight; supports for the spine.

## Iterations 53 to 55: the heart gripper without the steel nuts, the return spring's window, and print orientation (2026-12-17)

**Weight (iteration 53).** With the buildable toggle spring the heart gripper was predicted at 17.2 g against 15.3 g (about 41.9 g with the brick against 40 g). Gripper 1's four M4 nuts (2.92 g) are what weight-lock its tongs and open its arms; the heart gripper's arms are driven by the cam and held by the toggle springs (hold 0.55 mN m against about 0.28 mN m from two nuts per pair). `G2_NUT_G=0` in the eval (gripper 1's `design.py` is not edited: `g2_plunger_eval.py` sets its constant before anything is cached) runs the sim with massless nuts, and the nut pockets stay in the arms empty. Simulated, uncalibrated contact, 48 per case, the heart latch with the buildable spring:

| Run | Seed | Pickup | Stack | Overhang 1 | Overhang 2 | Overhang 3 |
|---|---|---|---|---|---|---|
| with nuts, `toggle-tie-9810` | 9810 | 46 | 47 | 45 | 46 | 44 |
| **no nuts, `nonuts-9810`** (`results/nonuts-9810.json`, `runs/gripper2-20261217T195025Z-nonuts-9810`, 517 s) | 9810 (same samples) | 46 | 47 | 47 | 47 | 45 |
| with nuts, `toggle-tie-9920` | 9920 | 43 | 44 | 44 | 44 | 44 |
| **no nuts, `nonuts-9920`** (`results/nonuts-9920.json`, `runs/gripper2-20261217T200036Z-nonuts-9920`, 547 s) | 9920 (same samples) | 47 | 46 | 46 | 46 | 45 |
| **no nuts, pooled 96** | | 93 (96.9%) | 93 (96.9%) | 93 (96.9%) | 93 (96.9%) | 90 (93.8%) |

Without nuts it is as good or better on both seeds: four of five cases reach 95% observed when pooled, overhang 3 does not (93.8%). The decision to drop the nuts was taken after seeing seed 9810, so only seed 9920 is a clean confirm of it (nothing was tuned on 9920; it had been run with nuts first). With the nuts out the predicted mass is **12.04 g for the latch group and frame, 14.29 g with the mount plate and the 2 bands (limit 15.3 g) and 38.95 g with the 24.65 g brick (limit 40 g)** (CAD volumes at 100% infill, `latch-checks.json`, not weighed). If the 2.7 g Lighthouse deck counts against the payload it is 41.65 g, over, as for the fallback. No overlap in the rerun checks.

**The return spring (iteration 54, `g2_energy.plunger_window`, predicted, quasi-static 2D).** It is both what drives the yoke's upper face against a closed arm on the way out and the load the press must beat on the way in. Breaking the toggle's closed hold (0.555 mN m per hinge) takes 2 x 0.555 / 6.5 mm = 0.171 N at the yoke (two lobes, 6.5 mm lever). With a preload of 0.07 N, the spring must give 1.3 times that at r 2.1 mm and at most 0.9 times the press at r 3.0 mm. Press: the brick's weight 0.242 N alone, or 0.494 N with half the drone's weight (0.252 N) leaning on the plunger as the sim's unload does. **Toggle at 0.05 N/mm (hold 0.555): brick weight alone, no spring works; with the lean 0.072 to 0.125 N/mm. Toggle at 0.04 N/mm (hold 0.44): no-lean none, with lean 0.05 to 0.125. Toggle at 0.03 N/mm (hold 0.33): no-lean 0.03 to 0.049 N/mm, with lean 0.03 to 0.125.** So the pair has to be found on the bench, and SHOPPING_LIST_BOTH.md buys the range (six toggle springs between 0.03 and 0.06 N/mm and four return springs between 0.03 and 0.12 N/mm). My first version of the shopping list said "the softest return spring": that was wrong, it would leave the arms closed on the way out.

**Print orientation (iteration 55, `g2_heart_export.py`).** Each part lies in the axis-aligned orientation with the least overhang by a face-angle rule (faces steeper than 45 deg from the vertical, not a slicer): only the spine needs real support (328 mm^2 standing on its side, 60 x 38 x 50 mm), the yoke 40 mm^2, the rest under 10 mm^2 (`heart-g2/parts.json`).

**Slicer (iteration 56, `g2_heart_3mf.py`, `heart-g2/heart-gripper.3mf`, `heart-g2/slice-summary.json`; Bambu Studio 02.09.02.65 command line, gripper 1's X2D PLA Basic profile, 100% infill, 3 walls, 0.16 mm layers, not printed).** The 18 PLA parts on one plate slice to **11.58 g without supports and 13.53 g with tree supports on the spine** (the CAD's 11.73 g at 100% infill and 1.24 g/cm^3 is within 1.3%, so the CAD masses were right for the printed parts); the supports (1.95 g, 239 support and 26 interface segments) come off after printing. Print time 1 h 3 min without and 1 h 13 min with supports (plus 5 min of preparation), and the two TPU strips 0.11 g, 1 min. The slicer used the PLA profile for the TPU plate too. This replaces my earlier guess that the spine "very likely needs supports": it does, and the slicer makes them.

**Videos rebuilt (2026-12-17):** `gripper2-heart-assembly.mp4` now shows no nuts and the toggle rings, collars and springs (step 5b; the springs and the return spring are hidden while the mechanism moves, the rings turn with their arm pair without their own small turn); `gripper2-heart-simulation.mp4` is rebuilt from `results/nonuts-9810.json` with `G2_NUT_G=0`.

## Iteration 57 - can the toggle use a stock spring? (predicted, quasi-static 2D; not simulated, not built)

Stock Lee Spring CI 008BC 07M (0.008 in wire, OD 2.39 mm, 12.7 mm free, 1.017 lbf/in = 0.178 N/mm, solid 2.54 mm; published rate).
Tie-pivot search, seat 2.2 mm, spring body clear of the tie bar by 1.6 mm, robust to rate x0.9/x1.1 and free length +-0.5 mm: 5 geometries, all with the fixed end at y 18-18.5 (the current bracket is at y 15.5, so the CAD would change).
Best compromise A = (18.5, 10.5): barrier 6 deg, closed hold 0.62 mN.m (0.44-0.83 over tolerances), spring 10.3-11.6 mm.
Verdict: usable as a fallback only. The hold is about the same as the custom spring's 0.555 and the spread is large, so the upper end (0.83) is above what the press window allows even with lean. Not adopted: the custom 0.05 N/mm spring stays the design, the Lee spring is the stock-part fallback if a custom quote fails, and either needs the bench (BENCH_PLAN_HEART.md test 1-3).


## Iteration 58 - springs can be ordered

McMaster made-to-order compression springs (302 stainless 9643N301, pack of 10; wire 0.008-0.035 in) are orderable online with the OD, length and coil spacing set by the buyer. Coil counts for the toggle (0.05 N/mm) and return springs (0.03-0.12 N/mm) are in SHOPPING_LIST_BOTH.md, predicted from k = G d^4 / (8 D^3 n). Price, lead time and whether the form accepts 0.008 in wire were not verified.

## Iteration 59 - all-stock spring set check (predicted, quasi-static 2D; not built)

`g2_energy.plunger_window` at the stock-Lee toggle's hold range, with lean: hold 0.44 mN.m -> return 0.050-0.125 N/mm; hold 0.62 -> 0.085-0.125; hold 0.83 -> 0.125 only (closed). Two Lee CI 008BC 07M in series give 0.089 N/mm, inside the window at the nominal hold and outside it at the top of the tolerance. So an all-stock set is marginal and would need the bracket moved to y 18.5 (not done). The McMaster made-to-order set remains the primary plan.


## Iteration 60 - lighter print settings, 3mf for both grippers (Bambu Studio command-line slices, not printed or weighed)

Sweep of the heart gripper's 18-part PLA plate, brim off: 100% zig-zag 3 walls 11.50 g; 15% gyroid 3 walls 11.21; 25% gyroid 3 walls 11.26; 15% gyroid 2 walls 10.87 (all parts); 2 walls plus 3 top and bottom layers 10.88. Infill barely matters because the parts are 2.3 to 3.7 mm thick, so walls and skins are nearly all of each part. Chosen (light profile, `g2_heart_3mf.py`): 15% gyroid with 2 walls on the spine, mount plate and heart plate (the thick parts), 15% gyroid with 3 walls on the arms, hubs and rocker, and the tiny parts and the yoke solid: 11.03 g without brim in the sweep, **11.11 g with the brim in the project (100% reference 11.58 g, saves 0.47 g)**; with the spine's tree supports 13.06 g (13.53 g before). Gripper 1's fallback plate (arms, hubs, spine, rubber-band mount plate; `g2_make_3mf.py`): 8.16 g against 8.31 g. Strength of the lighter walls is not tested: print and flex an arm and the spine on the bench first. A bigger saving needs a design change (the spine is 3.1 g of the 11.6 g), not print settings.

## Iteration 61 - the heart latch redesigned around stock springs (2026-12-17; predicted, quasi-static 2D, and simulated, uncalibrated contact)

**Why.** McMaster's made-to-order springs for iteration 58 cost $250 a pack of 10 (about $1000 for the four packs, before shipping and tax; the user's cart check). The latch was redesigned to use stock catalogue springs only.

**Catalogue.** Lee Spring's stock compression catalogue (`compression-springs-lee-spring-us.pdf`, 187 pages, parsed to a table of 4473 rows; the parse reproduced CI 008BC 07's 1.02 lbf/in) has no 0.2 mm-wire spring softer than about 0.16 N/mm at 12 mm free length. Two product pages were read (2026-12-17): CI 008C 05 M (OD 0.102 in, free 0.5 in +-0.02 in, 0.907 lbf/in, $7.68 each for 1-19) and CI 008C 07 M (free 0.625 in, 0.718 lbf/in, $7.68 each).

**Toggle.** A search over the fixed seat A for every stock CI spring (OD 2.2-3.2 mm, 9-20 mm free, rate to 0.25 N/mm), robust to rate +-10% and free length +-0.4 mm, found a geometry for all 23 candidates. Chosen: **CI 008C 05, A = (19.0, 10.0)** (pin frame): barrier **4.0 deg**, closed hold **0.36 mN m** (0.25-0.49 over Lee's free-length tolerance and a 10% rate), open hold 0.70 (0.22 at the short end of the tolerance), spring length 10.5-11.9 mm. Versus the custom spring: barrier 9.0 deg, hold 0.555, energy barrier 0.013 mJ against 0.20 mJ, so it holds with less margin (bench test 2).

**Return spring.** `plunger_window` at the toggle's hold range, zero preload, with the drone leaning: 0.09-0.148 N/mm. **CI 008C 07 (0.126 N/mm, 15.88 mm free, solid 2.7 mm)** fits; the 11.3 mm gap the old spring had was too short, so the CAD gets 4.5 mm more gap: a 3 mm counterbore in the yoke's boss, a pocket in the spine bar (a boss round the plunger's axis widens the 4 mm bar), the spring slack 0.1 mm at rest.

**CAD** (`g2_latch_cad.py`, `g2_toggle_cad.py`): bracket moved out to A (the spine is 44.6 mm wide in y, was 37.6), spring tube OD 2.59 / ID 2.19, pocket and counterbore. Rerun of the checks: **toggle interference [], sweep [], states clean except the known slot working (0.709 mm^3), brick clearance spine 6.36 mm, latch mass 12.022 g (was 12.039)**. Gripper predicted 14.27 g, 38.93 g with the brick (CAD, 100% infill, not weighed); about 0.47 g less with the light print profile (slicer).

**Sim** (`results/stock-springs-*.json`; 48 per case, simulated, uncalibrated contact, G2_NUT_G=0, same flight settings as before):

| Run | pickup | stack | ovh 1 | ovh 2 | ovh 3 |
|---|---|---|---|---|---|
| stock springs, cam drives the opening to barrier + 2 deg, seed 9810 | 46 | 44 | 42 | 43 | 42 |
| the same, seed 9920 | 48 | 41 | 45 | 44 | 45 |
| **stock springs, opening drive to 11 deg, seed 9810** | 46 | 47 | 47 | 47 | 47 |
| **the same, seed 9920** | 48 | 45 | 45 | 45 | 47 |
| the same, pooled 96 | 94 | 92 | 92 | 92 | 94 |

With the barrier at 4 deg the spring has little torque 2 deg past it, so with the sim's margin of 2 deg the arms opened slowly and the brick was caught (3-5 'caught: drone did not get away' a case, 4 more on stack). Driving the opening to 11 deg (the same angle as the custom spring: 9 + 2) fixes it. That is a design change as well as a sim setting: `OPEN_MARGIN_DEG` = 7 in `g2_latch_cad.py` makes the yoke's open drive 1.17 mm, which the 2.1 mm of plunger fall allows. The 11 deg was chosen after seeing the seed 9810 failures, so seed 9920 is the clean confirm (it was run with margin 2 first and then with 7, nothing else changed). **Pooled open-drive-7: 97.9% pickup and overhang 3, 95.8% stack and overhangs 1 and 2 (observed; the no-nuts custom-spring pooled was 96.9/96.9/96.9/96.9/93.8).**

**Not done / open for the bench:** the stock toggle holds with less margin (barrier 4 deg), the closing drive has 0.18 mm of the stroke to spare (2.52 mm of the 2.7 mm after the closing event), the spring rates and free lengths are the catalogue's, nothing is printed.
