# Grippers 3 and 4: a compliant fork for 22-allround with 1.6 mm bores (#249)

Status 2026-12-17: designed, CAD'd, checked and sliced. **Not printed, weighed, bench-tested, simulated in MuJoCo or flown.** Every number below is
labelled: *CAD* (volume x density), *predicted, quasi-static* (hand-derived from the CAD, with stated guesses), *contract* (`check_family`) or
*sliced* (Bambu Studio CLI). None is a hardware rate. Not produced by a simulation of the flight: see "What was not done".

## What was built

- **The brick** (`g3_brick.py`): 22-allround plus two 1.6 mm through-Y bores, 58 mm apart, at z = 18.3 mm, with the centre of mass (x = 1.1 mm) between them.
  22-allround's body is two thin V-sheared walls with a hollow between, so each bore runs in a 4.04 mm tube across the hollow, fused to the walls. The tube is
  cut away wherever the course above or below (the same brick, 11 mm up or down) has material, so the brick stacks as 22-allround does: the overlap of a brick with
  a copy 11 mm above it is 0 mm3 (test `test_bricks_stack_...`). **Gripper 3** adds a printed horn in front of each bore (7.6 mm mouth, 6 mm long, on the y = -10 face,
  the side the drone comes from). **Gripper 4** is the plain bores.
- **The fork** (`g3_fork.py`): two 1.2 mm bought tines (music wire; see SHOPPING_LIST.md), each pressed into a TPU stage that hangs from a PLA frame. A stage is a block
  hung from a second block by two vertical leaves (soft sideways) that hangs from the frame by two horizontal leaves (soft vertically); every leaf is a wall that
  contains the tine axis, so the stage is stiff along the tine. The PLA frame is gripper 2's rubber-band mount plate plus two rails and two legs. The tines are
  horizontal, 65 mm below the motor plane, so the brick hangs under the drone with its wings 4.8 mm below the prop guards (CAD, `clearance_mm`).
- **The station** (`g3_station.py`): a board, gripper 1's nest as the brick's seat, and two conical gates on the bore axes just behind the horns (22 mm mouth, 3 mm neck).
- **Coupons** (`g3_coupon.py`): a 1.4-2.0 mm hole gauge, a funnel gauge, three TPU leaf strips.

## Results

Brick contract (`check_family`, `runs/gripper3-20261217-173507`): both variants pass R2 (inside two cells, 56 mm deep), R9 (mass), R10 (grip feature) and the sim-bodies
coverage check; no violations. R13 bore wall 1.22 mm (margin +0.02 mm over the 1.2 mm minimum: this is the tightest margin). One watertight solid each.

| | Gripper 3 (funnel) | Gripper 4 (plain) |
|---|---|---|
| Brick mass, CAD solid | 25.15 g | 25.04 g |
| Fork, CAD solid (frame 5.2, stages 2.4, tines 0.8, bands 0.3 g, bands a guess) | 8.68 g | 8.68 g |
| Brick + fork | 33.9 g | 33.8 g |
| Limit (maintainer, 2026-12-03) | 40 g | 40 g |

`runs/gripper3-numbers-20261217-173443/numbers.json`. Spare: about 6 g. Sliced filament (`print/slice-summary.json`, PLA profile, 15% gyroid, tree supports): brick 26.5 g
(funnel) and 26.4 g (plain) *including supports*, station 63.7 g, 3 h 15 min; the fork frame, the two PLA coupons and supports 35.9 g on one plate. The TPU plate was sliced
with a PLA profile, so its time and grams are not a TPU estimate.

Clearances (CAD, sampled points): brick wing top to guard underside 4.8 mm; frame to drone 12.9 mm (excluding the pads, which touch the board by design); TPU
stages to the brick 3.0 mm; frame to brick 9.0 mm. The inserted fork and the brick clear the station (exact intersection volumes, tests) and the brick lifts straight out
(0 mm3 at 10 mm up; 46-57 mm3 at the seat, from gripper 1's convex nest pieces overshooting the true shape: under 0.1 mm over the contact area).

### The main finding: capture is force-limited, not geometry-limited (predicted, quasi-static)

Geometric capture radii (centre offset of a tine that still goes in): plain bore **0.2 mm**; horn **3.2 mm**; gate **21.4 mm**. But the stages must be pushed sideways by the cone,
and the only thing that pushes is the drone leaning forward. Assuming 0.15 N forward push (a guess: about m g tan 20 deg for a 45 g drone), tine-on-PLA friction 0.4 (a guess)
and the stage stiffness from beam theory with E = 26 MPa (a guess, not measured), `g3_capture.py` gives:

| total stage stiffness | horn capture | gate capture |
|---|---|---|
| 116 N/m (as designed) | 1.1 mm | 0.2 mm |
| 30 N/m | 3.2 mm (geometric limit) | 0.8 mm |
| 10 N/m | 3.2 mm | 2.4 mm |

To move the stages 20 mm with the gate's 59 deg cone the drone would have to push 14 N at 116 N/m, or 1.2 N at 10 N/m. **So as designed the gate does not take out a 20 mm landing error**,
and neither does anything a 0.15 N push can do with a printed TPU stage: a wide shallow cone gives little sideways force per forward force once friction is in. What does work on paper:
a horn on a soft stage for a few mm, and for tens of mm the position has to come from something stiffer than the drone's push, such as a landing or a guard-channel that
holds the drone itself (gripper 1's ribs do this for a vertical landing), which this horizontal fork has not got. The question for the bench is the stage's real stiffness (leaf strips) and how
hard the drone can really push.

Other findings, each from the CAD:

- **A funnel wider than about 10 mm cannot stack.** Course pitch is 11 mm, so two horns at the same x touch. The first design had a 12 mm mouth; the stacking test caught it. The horn is now 7.6 mm
  (outer 10.4 mm) and the course below clips part of its lower side, which is cut away. The funnel is therefore not symmetrical: its capture below the axis is smaller.
- **A rigid tine passes a 1.6 mm bore only within 1.1 deg of straight** (0.4 mm of play over the 20 mm bore). The drone's 5 deg tilt needs the stage to rotate, which is what the leaves are for.
- **The predicted stage stiffness is far too high for placement.** 116 N/m for two stages, against about 10 N/m or less for the stack joint's guide faces (about 0.2 N) to move a fork that arrives 40 mm
  off: not measured, from the earlier discussion. Wider, longer leaves would get there on paper (a 3 mm wide, 20 mm long leaf gives about 10 N/m per stage, 20 N/m for two) but they are untested.

## What was not done

- **No MuJoCo pickup or stacking sim.** The plan said to simulate pickup at the full error and stacking, but the bore is 1.6 mm with 0.2 mm clearance: below what the sim's uncalibrated
  contact resolves, and the stage's stiffness, the hole friction and the stack's retention are all unmeasured. The bench plan measures them first (the decision made with the maintainer).
  So there is **no simulated pickup rate or stack Z** for either gripper; the capture table above is a prediction.
- **Pull-out drag on a seated brick is not tested** (predicted about 0.1 N if the tines still carry the weight, near zero if they are centred and unloaded: BENCH_PLAN step 3).
- **Overhangs:** out of scope. The tubes are cut against a same-x neighbour only; a staggered neighbour (an overhang) may touch a tube or a horn. Not checked.
- The brick's tubes were not printed: whether a 1.6 mm bore prints at 1.6 mm is what the hole gauge answers.
- R10's text (35 g, `docs/requirements.md`) still disagrees with the 40 g decision; reported, not edited. The brick's bores are above the "hangs below the tines" rule
  (`rules.fork_margins`, not part of the loop's rule set) because the through-hole holds the brick by its bore length, not by hanging from a point; that reasoning is mine and untested.

## Tests

`uv run pytest clean_results/gripper-allround-3 -q`: 19 passed (2 min), run in this session. They cover the contract, the bores' size and clearance, the stacking overlap, the fork's validation, mass, clearances, the station and the coupons.
The fork's tests were written after its first code (the brick's before it).
