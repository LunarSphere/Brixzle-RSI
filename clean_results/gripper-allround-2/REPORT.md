# Gripper 2 report, and the fallback to print instead (#249)

> **Update after this report was written (heart-cam latch, `results/ITERATIONS.md` iterations 46 to 49).** The latch was designed after all, as a heart-shaped track on a rocker (`g2_heart.py`) with a lost-motion yoke, and the real parts exist as CAD (`g2_latch_cad.py`, `results/latch/`): no overlaps in five states or over the plunger's stroke, 1.5 mm from the brick, **predicted 16.8 g against 15.3 g allowed (about 1.5 g over, M3 nuts untested)**. In simulation (simulated, uncalibrated contact; two fresh seeds, 96 per case, gripper 1 on the same samples in brackets) pickup 91 (96), stack 91 (89), overhang 1/2/3 89/91/88 (84/87/88): **no case reaches 95% observed**, placement is as good as gripper 1's, pickup is worse. It is **not** bench-tested and the sim's cam is stronger than a press can drive (the press-energy budget is open), and the TPU strip's stiffness is a guess; ASSEMBLY.md, SHOPPING_LIST.md, BENCH_PLAN.md, the 3mf and the videos below are still those of the fallback.

**Verdict.** **Gripper 2 did not become a printable design in this session: the latch that gives it a memory is not designed, and the sim says the arms open only if the drone pushes about 0.5 N on the plunger, which no flight procedure does yet.** It did not reach the 95% target in simulation either (best fresh-seed confirm before this session: pickup 45/48, stack 44, overhangs 46/46/46 of 48, `results/confirm-9700.json`; ideal plunger, latch and cam). What I made printable is the **fallback the goal asked for: gripper 1 (the weight-locked tongs, geometry unchanged) with its pickup base and a new mount plate held by rubber bands.** In simulation it picks up 99.0% and places on the stack 95.8% of 96 samples from the full error window, and **misses the 95% bar on overhangs 1 to 3 (93.8%, 90.6%, 92.7%).** Print the gripper plate first and do the bench plan; the bench decides.

Every sim number is **simulated, uncalibrated contact**, not a hardware rate. Analytic numbers are labelled **predicted, quasi-static 2D**. Nothing was printed, weighed or flown, and no slicer was run.

## Targets (observed rate on 96 fresh-seed samples, pooled; a pass means at least 95%)

| Target | Result | Wilson 95% | Passes |
|---|---|---|---|
| Pickup within 30 mm, 5 deg yaw, 5 deg tilt | 95/96 = 99.0% | 0.943 to 0.998 | **yes** |
| Placement on the stack, window 29 mm along, 28 mm across, 5 deg yaw and tilt | 92/96 = 95.8% | 0.898 to 0.984 | **yes** (observed), lower bound 0.90 |
| Overhang 1 | 90/96 = 93.8% | 0.870 to 0.971 | no |
| Overhang 2 | 87/96 = 90.6% | 0.831 to 0.950 | no |
| Overhang 3 | 89/96 = 92.7% | 0.857 to 0.964 | no |
| Gripper at most 15.3 g, with brick at most 40 g | 12.77 g, 37.42 g | n/a | **yes** (from CAD volumes, supplier nut mass, guessed bands) |

Source: gripper 1 with the rubber-band plate, 48 per case on each of two fresh seeds, drop-zone error window, station landing for the pickup: `runs/gripper2-20261216T233446Z-fallback-rubberband-9800` (copy `results/fallback-rubberband-9800.json`: pickup 48, stack 46, overhang 1/2/3 45/44/44 of 48) and `runs/gripper2-20261216T234140Z-fallback-rubberband-9900` (copy `results/fallback-rubberband-9900.json`: 47, 46, 45, 43, 45). Flight: sink with the empty drone's thrust for 0.8 s, then climb at 0.02 m/s for 0.3 s, drone attitude gains (0.2, 0.004), which are a guess. Both seeds were used for nothing else. A run takes about 7 minutes (404 s and 428 s, 13 workers). For comparison, gripper 1 with its own screw plate on the seed-9700 samples (`results/g1-baseline-9700.json`): 48, 44, 43, 44, 46 of 48. Seed spread is about plus or minus 3 of 48, so the overhang rates and the 95% bar are within the noise of each other.

**Where it misses (fallback, both seeds; the failing samples are in the two result files).** The 26 failing placements (case by sample) come from 10 distinct samples. Seven of them (21 failing placements) are near the window's edge, with |dx| above 19 mm or |dy| above 24 mm, as before. Three (5 failing placements) are **inside the window with a tilt of 4.6 to 5 degrees**: dx 0.4, dy -3.6, tilt 4.6 (overhangs 2 and 3, "caught: drone did not get away"); dx 4.9, dy -1.3, tilt 4.9 (overhang 2, "caught"); dx 16.4, dy 1.5, tilt 5.0 (overhangs 1 and 2, "jammed"). The one pickup miss (dx -20.2, dy 19.5, tilt 3.5) was a station landing. I did not trace these failures this session.

## What the mount plate is

`g2_mount.py`: 16 x 50 x 2 mm plate, two flat pads of 3.2 mm radius that touch the board's underside where gripper 1's screws went (no screw hole), two 3.4 x 5 mm end slots for rubber bands, the spine's tenon slot as in gripper 1. No printed hole is under 3 mm and the thinnest wall is 0.8 mm (slot to pad). The pads end 0.05 mm under the board (CAD), the plate body is 1.67 mm from the Crazyflie frame mesh. Mass 1.95 g (gripper 1's plate with screws was 1.04 g + 0.2 g). The band routing is yours; the picture in ASSEMBLY.md is an illustration. Whether two bands hold the plate under the closing push is **not tested** (bench test 2).

## Weight, from the real parts

CAD volumes times PLA density 1.24 g/cm^3, nuts at the supplier's 0.73 g, rods from the CAD volume at 1.55 g/cm^3, bands guessed (`g2_fallback.py`): arms 3.61 g, hubs 1.19 g, spine 1.69 g, plate 1.95 g, 4 nuts 2.92 g, rods 1.11 g, 2 bands 0.30 g: **gripper 12.77 g** (limit 15.3 g) and with the 24.65 g brick **37.42 g** (limit 40 g). The 2.7 g Lighthouse deck may count against the payload as well: 40.1 g if it does, over the limit. **Weigh it** (bench test 1).

## Videos

- `gripper2-fallback-assembly.mp4` (21 s): the CAD parts of the fallback fly into place in the seven steps of ASSEMBLY.md; the last step puts the Crazyflie mesh on top and draws two bands as an illustration. No physics. Script `g2_assembly_video.py`. I looked at frames of steps 2, 3, 5 and 7 (the stills in `fallback-g1/figures/` are taken from the video) and fixed the first version, which was too small and too dark.
- `gripper2-fallback-simulation.mp4`: MuJoCo renders of a pickup at the station, a placement on the stack and one on overhang 2 (all nominal), then a worst-corner pickup (25 mm off) and two corner placements on overhang 1, one that seats and one that fails, with the outcome of each run in its caption. Script `g2_sim_video.py` (95.7 s, 4x slow motion). I looked at frames from the nominal pickup (9 s), the nominal stack placement (24 s), the seating corner placement (60 s) and the failing corner placement (88 s): the arms, the brick, the station and the outcome caption are visible and match the run outputs; the first render's caption ran off the edge and its arm angles read "-0", both fixed before this version. Both videos are git-ignored by the repo (`*.mp4`), as gripper 1's `gripper-demo.mp4` is.

## Gripper 2: what the work found (iterations 35 to 39, `results/ITERATIONS.md`)

1. **Energy.** A press can put in 0.556 mJ (the brick's weight over the 2.3 mm stroke), 1.161 mJ with the motors off at a landing, 1.717 mJ with the brick's weight on top (predicted, quasi-static 2D, `g2_energy.py`). An over-centre compression spring on each hinge (K1: 0.05 N/mm, 10 mm free, barrier 5.9 deg, hold 0.41 mN m) replaces the ideal hold torque without loss (iteration 36: 23/24, 24, 23, 22, 23 of 24 against 23/24/23/23/23 before). But the ideal cam's own work in the sim is 1.2 to 1.4 mJ at a placement and 2.9 mJ at a pickup, above the press budget.
2. **The press is not enough alone.** With the cam torque limited to what 0.24 N gives on a 4 mm lever (1 mN m) the placements fall to 14, 9, 8 and 6 of 24 (`results/tg-K1-Tc2-To1.json`). With the drone also leaving half its weight on the plunger during the unload (about 0.49 N, 2 mN m) they return to 23, 23, 22 and 23 of 24 (`results/tg-K1-To2-ut0.5.json`); at 0.39 N and 1.6 mN m they are 23, 21, 19, 20 of 24. **Opening needs about 2 mN m, so about 0.5 N, and that is a flight procedure that does not exist.**
3. **No memory, no gripper.** A push-toggle without a latch (lobes on the arms, two prongs on a yoke) squeezes the arm between the prongs in 272 of 272 random geometries where one stroke could both close and open (`g2_prong.py`, predicted, quasi-static 2D). A memory with hysteresis in time, a latch, is needed.
4. **The latch is not designed.** A heart cam for a 2.3 mm stroke with a 0.5 mm notch step does not print (features of at least 0.8 mm); a 4:1 rocker needs about 9 mm of travel in a column of about 10 mm, and the plunger has to cross the pin (it would have to be split). Not designed, not simulated: the sim's latch is a state machine.

So the goal's fallback applies: gripper 1 plus its station, with the same documents and videos. Iterations used: 5 of 40.

## Not verified, and not produced in this session

- **Nothing was printed, weighed, flown or sliced.** The 3mf was written by gripper 1's layout code with the new plate; I did not open it in Bambu Studio.
- No gripper 2 CAD (no plunger, latch, cam or toggle parts), no gripper 2 3mf, no weight from its parts. The goal's step 4 and 5 were done for the fallback only.
- The mount: whether rubber bands hold the plate against the closing push; the band mass is a guess.
- Flight: none exists. The drone's attitude gains, the 0.8 s unload and the 0.02 m/s creep are the sim's guesses; rotor wash, hinge play and friction, real position estimates are not modelled (gripper 1's [REPORT.md](../gripper-allround/REPORT.md) lists them).
- The new plate is heavier than gripper 1's (1.95 g against 1.04 g plus screws), which the seed-9800 and 9900 runs include; gripper 1's published results do not.
- The failing samples were not traced.

## Files and rebuild

`ASSEMBLY.md`, `SHOPPING_LIST.md`, `BENCH_PLAN.md`, `fallback-g1/` (3mf, `stl/`, `step/`, `stls/`, `figures/`), the two mp4 files, `GRIPPER2_MANIFEST.md` (every file) and `results/ITERATIONS.md`.

```sh
.venv/bin/python -m pytest clean_results/gripper-allround-2 -q                # about 1 to 2 minutes
.venv/bin/python clean_results/gripper-allround-2/g2_fallback.py             # mass table, STL and STEP into fallback-g1/
.venv/bin/python clean_results/gripper-allround-2/g2_make_3mf.py             # the Bambu Studio project and fallback-g1/stls/
.venv/bin/python clean_results/gripper-allround-2/g2_assembly_video.py       # about 1.5 minutes
.venv/bin/python clean_results/gripper-allround-2/g2_sim_video.py            # about 6 minutes
G2_PLATE=rubberband .venv/bin/python clean_results/gripper-allround-2/g2_g1_baseline.py <name> --n 48 --seed <new seed> --flight '{"unload_s":0.8,"creep":0.02,"creep_s":0.3}'
```
