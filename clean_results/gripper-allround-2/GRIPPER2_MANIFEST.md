# Gripper 2 manifest (#249)

Everything gripper 2 created, so it can be scrapped on its own. Gripper 1 (`clean_results/gripper-allround/`) is never edited.

- Branch `249-passive-gripper`, issue #249, worktree `/Users/kevius/Repos/Brixzle-RSI-249`. Baseline commit of gripper 1: `c6a0d10`.
- Scrap gripper 2 only: `git rm -r clean_results/gripper-allround-2 && git commit`, then `rm -rf runs/gripper2-*`.

## Files (all in `clean_results/gripper-allround-2/`)

| Path | What |
|---|---|
| `g2_sim.py` | Copy of gripper 1's MuJoCo sim with pitch and roll added to `place()` and `pickup()` (imports gripper 1's `design.py` and `station.py` read-only) |
| `g2_evaluate.py` | Seeded evaluation: the brick's window (29 mm along, 28 mm across, yaw and tilt up to 5 deg) and the pickup disc |
| `g2_graph.py` | Kinematic graph: joints, links, springs, contacts, states, transitions; an embedded planar solver |
| `g2_mip.py` | The MIP gripper as a graph, and its printed equations (8), (2), (3) |
| `g2_mip_check.py` | Checks the printed equations against the paper's published numbers |
| `g2_tabs.py` | `TabSim`: gripper 1's sim with tabs, flipped nuts and a seated pickup (`pickup_seated`) |
| `g2_tabs_run.py` | Grid runner for tab position, depth and hinge friction (multiprocessing) |
| `g2_padkin.py` | Predicted, quasi-static 2D pad kinematics: sink at which a pad touches the brick against arm angle |
| `g2_config.py` | Predicted, quasi-static 2D free configuration map of one arm against the brick section |
| `g2_toggle.py` | Over-centre (bistable) arm with a compression spring: torque profile |
| `g2_plunger.py` | Ideal plunger, push-push latch and lost-motion cam (`PlungerSim`), and the plunger as a real body (`TipSim`) |
| `g2_plunger_eval.py` | Seeded 48-case evaluation of the ideal plunger (`--cfg`, `--flight`, `--cases`, `--kind kin|tip`) |
| `g2_g1_baseline.py` | Gripper 1 (no plunger) on the same seeded samples and flight as `g2_plunger_eval.py` (imports gripper 1's code read-only) |
| `NEXT_GOAL.md` | The autonomous goal prompt for the printable design, the assembly video and the simulation video (written 2026-12-16) |
| `g2_weight.py` | Predicted mass of the plunger group from guessed part sizes |
| `results/ITERATIONS.md` | Design iterations 1 to 39: what was run and what failed |
| `results/confirm-9700.json`, `results/confirm-9700-code.diff`, `results/g1-baseline-9700.json` | The seed-9700 confirm of gripper 2 (station down -6, stop 1.8 mm, 0.5 mm latch step) and gripper 1 on the same samples |
| `results/g1-baseline-9600.json` | Gripper 1 on the seed-9600 samples (copy of `runs/gripper2-20261216T215919Z-g1-baseline-9600/result.json`) |
| `results/confirm-9600.json`, `results/confirm-9600-code.diff` | The fresh-seed 48-case confirm with the soft stop (copy of `runs/gripper2-20261216T214706Z-confirm-9600/`) |
| `results/confirm-9500.json`, `results/confirm-9500-code.diff` | The fresh-seed 48-case confirm with `open_after_unlatch` (copy of `runs/gripper2-20261216T213126Z-confirm-9500/`) |
| `results/confirm-9400.json`, `results/confirm-9400-code.diff` | The fresh-seed 48-case confirm after the damped stop and the press gate (copy of `runs/gripper2-20261216T211825Z-confirm-9400/`) |
| `results/confirm-9300-rearm0.3.json`, `results/confirm-9300-latchedlockout.json` | The two 48-case confirm runs on seed 9300 (copies of `runs/gripper2-20261216T195427Z-confirm-9300/result.json` and `...T200939Z-confirm-9300-latchedlockout/result.json`) |
| `g2_energy.py` | Predicted, quasi-static 2D: what a press can put in (0.556, 1.161, 1.717 mJ) and the over-centre spring K1 (barrier 5.9 deg, hold 0.41 mN m) |
| `g2_prong.py` | Why a push-toggle with no memory element cannot work (4000-geometry scan: 272 both-stroke draws, all squeezed) |
| `g2_mount.py` | The rubber-band mount plate (two flat pads, two 3.4 x 5 mm band slots, no hole under 3 mm) and its checks |
| `g2_fallback.py` | The fallback deliverable: mass from CAD volumes, STL and STEP export of every printed part into `fallback-g1/` |
| `g2_make_3mf.py` | Bambu Studio project for the fallback (copy of gripper 1's `make_3mf.py` with the new plate) |
| `g2_assembly_video.py`, `g2_sim_video.py` | The two videos: CAD assembly (no physics) and MuJoCo pickup and placement of the fallback |
| `bambu-x2d-settings.json` | Gripper 1's printer profile, copied unchanged |
| `ASSEMBLY.md`, `SHOPPING_LIST.md`, `BENCH_PLAN.md`, `REPORT.md` | The documents of the fallback (they agree with each other and with the files above) |
| `fallback-g1/` | `gripper1-rubberband-and-base.3mf`, `stl/`, `step/`, `stls/` (lying as printed), `figures/` (assembly steps rendered from the CAD) |
| `gripper2-fallback-assembly.mp4`, `gripper2-fallback-simulation.mp4` | The two videos (`*.mp4` is git-ignored in this repo, as gripper 1's `gripper-demo.mp4` is: they exist on disk only) |
| `results/tg-K1-*.json`, `results/fallback-rubberband-*.json` | Copies of the iteration 36 to 38 runs and of the fallback's 48-per-case runs (seeds 9800, 9900) |
| `g2_heart.py` | The heart-cam latch as a track and a sliding-contact follower (predicted, quasi-static 2D): the layout, thresholds, robustness, printed widths and clearances |
| `g2_latch_cad.py`, `g2_latch_figure.py` | The latch module as cadquery parts in gripper 1's pin frame (spine with a wall, yoke with lost-motion slots, rocker, TPU strip, heart plate, plunger), interference, sweep, brick clearance, mass, export, and the layout figure |
| `results/latch/` | `latch-checks.json` (interference, sweep, clearances, predicted masses), STL of the six printed parts, STEP of all but the heart plate, `g2_latch_layout.png` (the heart plate's STEP and the assembly STEP are 6 and 25 MB: `export(..., big=True)`) |
| `results/heart-1.json`, `heart-5.json`, `heart-confirm-9810.json`, `heart-confirm-9910.json`, `g1-baseline-9810.json`, `g1-baseline-9910.json`, `rt-tip-*.json` | The heart-latch runs (seed 9200, 24 per case; fresh seeds 9810 and 9910, 48 per case) with gripper 1 on the same samples, and the release-toggle runs (iterations 40 to 45) |
| `g2_heart_assembly_video.py`, `g2_heart_sim_video.py` | The videos of the heart-cam gripper 2: CAD assembly in ten steps then the mechanism moving (front and side views, kinematics only), and six slow-motion MuJoCo clips from the seed-9810 run: the CAD of this gripper (arms with tabs, lobe rods, walled spine, yoke, rocker, plunger) is drawn over the sim as visual-only parts that follow the sim's drone, arm angles and plunger travel (the sim still collides with gripper 1's arm hulls), with a latch close-up view and the track follower in a fourth panel |
| `gripper2-heart-assembly.mp4`, `gripper2-heart-simulation.mp4` | Their output (git-ignored like the other `*.mp4`) |
| `g2_toggle_cad.py` | The over-centre spring as a buildable design (iterations 50 to 52): the constraints of the real parts, the search, the chosen tie-pivot geometry (`CHOSEN`, `tie_pivot`) |
| `g2_heart_export.py`, `heart-g2/` | STL and STEP of every printed part of the heart gripper, laid on its thinnest side, and `parts.json` (counts, materials, CAD masses; no slicer run, supports unchecked) |
| `SHOPPING_LIST_BOTH.md` | Parts for gripper 1 and the heart gripper 2 from three vendors (Lee Spring for the stock springs, McMaster-Carr, DragonPlate) |
| `BENCH_PLAN_HEART.md` | Five bench tests of the heart gripper, in order (nothing done yet) |
| `results/toggle-tie-9810.json`, `results/toggle-tie-9920.json` | The 48-per-case runs with the buildable toggle spring (copies of `runs/gripper2-20261217T192510Z-toggle-tie-9810` and `...T193432Z-toggle-tie-9920`) |
| `results/nonuts-9810.json`, `results/nonuts-9920.json` | The heart gripper without steel nuts (`G2_NUT_G=0`, iteration 53; copies of `runs/gripper2-20261217T195025Z-nonuts-9810` and `...T200036Z-nonuts-9920`) |
| `results/stock-springs-9810.json`, `stock-springs-9920.json`, `stock-springs-open7-9810.json`, `stock-springs-open7-9920.json` | The four 48-per-case runs of the stock-spring design (cam drives the opening to barrier + 2 deg: worse; to 11 deg: as good as the custom spring) |
| `g2_heart_3mf.py`, `heart-g2/heart-gripper.3mf`, `heart-g2/heart-gripper-solid.3mf`, `heart-g2/slice-summary.json` | Bambu Studio projects of the heart gripper's printed parts (a PLA plate, a TPU plate; tree supports on the spine): the light print profile, and a 100% reference; and the numbers from slicing them with Bambu Studio's command line (not printed) |
| `test_gripper2.py` | Tests |
| `results/baseline-g1-tilt-seed7000.json` | Gripper 1 re-run with tilt (copy of `runs/gripper2-20261216T054608Z-baseline-g1-tilt/result.json`) |
| `results/mip-check.json` | The MIP equation check: not reproduced |

## Git-ignored outputs

`runs/gripper2-*` in the worktree (deleted with it).

## Dependencies and downloads

None new. Papers read: the MIP paper and the ICRA 2019 bistable gripper paper (PDFs saved by the fetch tool under `~/.claude/projects/.../tool-results/`, outside the repo).
