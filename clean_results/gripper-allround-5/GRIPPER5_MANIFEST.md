# G5 • release manifest and reruns

Use the [report](REPORT.md) and [shopping list](SHOPPING_LIST.md) first. [Build instructions](ASSEMBLY.md) and [bench qualification](BENCH_PLAN.md) apply to this gripper only. [Iterations](results/ITERATIONS.md) preserves the rejected variants. No flight software, physical measurements or hardware orders.

## Manufacturing release

- **[print/gripper5.3mf](print/gripper5.3mf)** is the editable five-plate X2D project. [Plate sequence](print/PRINT_GUIDE.md), [machine profile](bambu-x2d-settings.json), [layout and CAD mass](print/gripper5.json), [slice summary](print/slice-summary.json), [CLI output](print/slice/result.json), [diagnostics](print/slice/cli.log) and [actual extrusion preview](print/slice/paths.png).
- [gripper](gripper/) and [station](station/) hold STEP and oriented STL files for all production prints. [print/stls](print/stls/) includes identical production meshes plus the sacrificial leaf and fit gauge. Names end in required quantities. STEP files are in local part frames. Use the project for placement.
- The [original brick](../22-allround/fable_allround-A.stl) stays unchanged. Drone meshes are referenced read-only [here](../gripper-allround/ref/SOURCE.md). No separate brick, reference or duplicate top-level STL folder is needed.
- [Assembly](assembly.png), [exploded CAD](assembly-guide.png), [leaf and tie interface](mechanism.png), [wing cuts](results/wing-sections.png), [sequence](sequence.png), [CAD animation](gripper5-assembly.mp4) and [trajectory replay](gripper5-simulation.mp4). The videos show nominal part geometry. Hardware heads are envelopes. Replay uses logged poses every 40 ms shown at 15 fps, with a cut when the same suspended assembly is transferred to the destination world. It is not a station-to-wall path planner.

## Evidence and sources

- [g5_design.py](g5_design.py), [g5_print.py](g5_print.py), [g5_inspect.py](g5_inspect.py) generate the CAD, project and per-object [mass budget](results/mass-budget.json). Shared G1 and G2 Python modules remain unchanged. The printed BOM is encoded in the project and CAD JSON.
- [g5_sim.py](g5_sim.py), [g5_cycles.py](g5_cycles.py) and [g5_analysis.py](g5_analysis.py) produce [mechanics](results/mechanics.json), [validation](results/validation.json) and the [28 gzipped traces](results/cycles/), including three spring controls, five centered cycles and 20 randomly sampled cycles. Each trace contains sampled world poses in mm, wxyz quaternions, arm angles in degrees and lever angles in radians. [Station](g5_station.py) and [ballast](g5_ballast.py) generate [dock data](results/station.json) and the [rejected six-weight alternative](results/ballast.json).
- [g5_review.py](g5_review.py) supplies poses and the static screen for the parent reviewer. [Screen inputs and checks](results/screen.json), [geometric envelope](results/capture.png), [failure map](results/failures.png), [mesh audit](g5_fit.py), [intersection volumes](results/fit.json), [pilot records](results/first-pass/), [tests](test_gripper5.py), [test result](results/tests.txt).
- [g5_ease.py](g5_ease.py) applies the reviewer’s thrust-axis constraint, changing only the transit command for a [paired ten-case probe](results/eased-axis.json). [Travel test](test_g5_ease.py) and [result](results/test-eased.txt) check the target displacement and peak acceleration.
- [g5_sections.py](g5_sections.py) draws critical cuts and failure maps. [g5_views.py](g5_views.py) and [raster.c](raster.c) rasterize the CAD and logged motion with a depth buffer.

## Reproduction

Run from the #249 repository root with its Python 3.12 environment. Use fresh run directories. The following creates new simulation and inspection data without overwriting archived traces. The fit script requires manifold3d 4.0.0, supplied during review through the named local dependency directory. The CAD videos need clang, FFmpeg and the macOS Arial font. Bambu Studio CLI 02.09.02.65 is used via the shared serializing wrapper.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 BRIXZLE_WORKERS=2
d=clean_results/gripper-allround-5
r=$(mktemp -d runs/gripper5-replay-XXXXXX)
export MPLCONFIGDIR="$r/mpl"
.venv/bin/python -m pytest "$d/test_gripper5.py" "$d/test_g5_ease.py" -q
.venv/bin/python "$d/g5_review.py" "$r/screen"
PYTHONPATH="$PWD/runs/gripper-review-249/deps" .venv/bin/python "$d/g5_fit.py" "$r/fit"
.venv/bin/python "$d/g5_cycles.py" "$r/a" --n 4 --layouts stack foundation overhang1
.venv/bin/python "$d/g5_cycles.py" "$r/b" --n 4 --layouts overhang2 overhang3
.venv/bin/python "$d/g5_station.py" "$r/dock"
.venv/bin/python "$d/g5_ease.py" "$r/eased-axis"
.venv/bin/python "$d/g5_ballast.py" "$r/ballast"
mkdir "$r/slice"
.venv/bin/python clean_results/gripper-comparison-4-5-6/benchmark/slice_locked.py --slice 0 --outputdir "$r/slice" "$d/print/gripper5.3mf" > "$r/slice/log.txt" 2>&1
```

The following are **release regeneration** commands. They update the indicated generated copies in this folder. For a new revision archive the previous folder before using them. Generated STEP timestamps and project zip metadata can differ. Re-run the locked slice above on a freshly generated project in a fresh output directory, then point g5_inspect.py at that new directory. The mass budget must precede fresh simulations. g5_analysis.py uses the archived cycle traces in results/cycles. It does not silently substitute new run data.

```sh
.venv/bin/python "$d/g5_print.py"
mkdir "$r/regenerated-slice"
.venv/bin/python clean_results/gripper-comparison-4-5-6/benchmark/slice_locked.py --slice 0 --outputdir "$r/regenerated-slice" "$d/print/gripper5.3mf" > "$r/regenerated-slice/log.txt" 2>&1
.venv/bin/python "$d/g5_inspect.py" "$r/regenerated-slice"
.venv/bin/python "$d/g5_analysis.py"
.venv/bin/python "$d/g5_sections.py"
.venv/bin/python "$d/g5_views.py" "$r/cad"
.venv/bin/python "$d/g5_views.py" "$r/film" "$d/results/cycles/overhang3-34-1.0.json.gz" "$d/results/cycles/overhang2-34-1.0.json.gz"
```

Re-slice locally and confirm machine-specific diagnostics before printing. Reported success is rate within a small simulated sample. A bench candidate still needs actual force and wear checks.
