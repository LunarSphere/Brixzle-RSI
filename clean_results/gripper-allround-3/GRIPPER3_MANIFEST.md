# Gripper 3 and 4 manifest (#249)

Everything for this attempt is in this folder and in `runs/gripper3-*` (git-ignored, local). Delete the folder and the runs to scrap it. Nothing outside this
folder was changed: `src/`, `docs/`, `rules/`, `clean_results/22-allround`, `gripper-allround/` (gripper 1) and `gripper-allround-2/` are untouched (gripper 2's
19 uncommitted files from the earlier goal are still uncommitted, and are not part of this).

| File | What |
|---|---|
| `g3_brick.py`, `rsi_g3_funnel/`, `rsi_g3_plain/` | the brick variants (22-allround + two 1.6 mm bores): `Allround` subclasses, exporting `FAMILY` for `check_family` |
| `g3_fork.py` | the fork: PLA frame, two TPU stages, two bought tines; mass, clearance, stiffness (predicted) |
| `g3_station.py` | the docking station: board, the brick's seat (gripper 1's nest, imported read only), two conical gates |
| `g3_capture.py` | predicted, quasi-static capture of plain bore, horn and gate; the push each would need |
| `g3_coupon.py` | the first print: hole gauge, funnel gauge, TPU leaf strips |
| `g3_make_3mf.py`, `print/` | Bambu Studio project (5 plates), laid STLs, `slice-summary.json` |
| `g3_export_all.py`, `g3_export_bricks.py`, `g3_numbers.py` | write `stls/` (STL + STEP), the brick checks, and every number in REPORT.md |
| `test_gripper3.py` | 19 tests (about 2 minutes: the contract check dominates). `uv run pytest clean_results/gripper-allround-3 -q` (the root `testpaths` skip this folder) |
| `REPORT.md`, `ASSEMBLY.md`, `SHOPPING_LIST.md`, `BENCH_PLAN.md` | the documents |

Run directories cited in REPORT.md: `runs/gripper3-20261217-173507` (brick contract checks, final design), `runs/gripper3-numbers-20261217-173443` (masses, clearances,
capture). `runs/gripper3-20261217-165036` and `runs/gripper3-numbers-20261217-173320` are from earlier versions of this design (bosses, a 12 mm horn): ignore them.
