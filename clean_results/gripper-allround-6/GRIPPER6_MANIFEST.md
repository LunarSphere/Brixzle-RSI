# G6 · Release manifest and verification

**Revision for bench inspection only** · issue #249 · 2026-12-17. The recommended editable manufacturing file is [print/gripper6.3mf](print/gripper6.3mf). Never send unattended G-code. For unresolved limits see [REPORT](REPORT.md). Use the [shopping sheet](SHOPPING_LIST.md), [print card](print/PRINT_GUIDE.md), [assembly order](ASSEMBLY.md) and [bench gates](BENCH_PLAN.md).

[Editable CAD archive](gripper6-step.zip) contains individual STEP files for the airborne parts and the station.

## Contents

|Path|Purpose|
|---|---|
|[gripper](gripper/)|STL files for arm-x4, hub-x2, spine-x1, plate-x1 and optional pin-gauge-x1. Suffix gives quantity, each CAD file contains one part.|
|[station](station/)|STL files for base-x1, nest-x1, rib-x8, see-saw-stand-x1 and see-saw-x2.|
|[print/stls](print/stls/)|One laid-flat STL per shape. The 3MF embeds actual quantities and settings. No second top-level STL tree. [STEP reopening and volume checks](results/step-audit.json).|
|[Original A](../22-allround/fable_allround-A.stl) and [guarded frame](../gripper-support/gripper-allround/ref)|Read-only reference meshes. No brick modification, extra brick plate, duplicate local reference directory or alternate powered components.|
|[Embedded settings](bambu-x2d-settings.json), [object settings](print/parts.json), [slicer summary](print/slice-summary.json)|X2D project settings, production part count, SHA-256, per-object checks, estimated time and mass. [Native response](print/slice/result.json), [CLI diagnostic log](print/slice/cli.log), [path plot](print/toolpaths.png), [hole metrics](print/toolpaths.json).|
|[Iterations](results/ITERATIONS.md)|Superseded nominal logs, source deltas, variant slices and tuning trials, separate from production artifacts.|
|[Simulation summary](results/holdout.json), [50 compressed traces](results/traces/)|All commands and labels, trial outcomes and compressed JSON arrays of phase and recorded state. Position in metres, scalar-first quaternions, angles in radians. [Failure map](results/capture.png), [contact diagnosis](results/diagnostics.json), [force replays](results/reactions.json), [sensitivity](results/sensitivity.json).|
|[Mass and loads](results/mass-budget.json), [sections](results/section.png), [clearances](results/clearances.json), [screen](results/screen.json)|CAD, quasi-static screening and sparse mesh intersections. Static rows with unresolved contact have null success fields.|
|[Assembly](assembly.png), [exploded view](assembly-guide.png), [mechanism](mechanism.png), [station](station.png)|CAD illustrations. Color identifies parts. [Assembly movie](gripper6-assembly.mp4) uses prescribed illustrative motion.|
|[Sequence](sequence.png), [failure](failure.png), [physics movie](gripper6-simulation.mp4)|Replay of saved successful overhang 3, jammed overhang 2 and failed stack pickup. Frame samples visually inspected. No physical footage.|

## Repeat on the project machine

Run from repository root using the existing project environment. Simulation uses MuJoCo 3.16.0 and NumPy 2.5.4. CAD uses CadQuery 2.8.0, Shapely 2.2.0 and trimesh 4.12.2. Boolean audits require manifold3d 4.0.0 on the Python path or in the comparison's optional local dependencies. Plots require Matplotlib 3.11.2, media use Pillow, Numba 0.68.1 and ffmpeg. Preserve existing records. Trial scripts write unique directories below `runs/`. The export and plotting scripts regenerate their named deliverables in place. Use a disposable copy of this directory beside the original for regeneration.

```sh
export BRIXZLE_WORKERS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
py="$PWD/.venv/bin/python"
g=clean_results/gripper-allround-6
"$py" -m pytest -q "$g/test_gripper6.py"
"$py" "$g/g6_run.py" --mode holdout --seed 249617 --n 10 --workers 2
"$py" "$g/g6_run.py" --mode sensitivity --seed 660652 --n 4 --workers 2
```

[Run driver](g6_run.py) imports [contact model](g6_sim.py) and [review API](g6_review.py), sharing [cases](../gripper-support/gripper-comparison-4-5-6/benchmark/cases.py). Compare returned `result.json` summaries and row labels to the archived evidence. Host time and gzip timestamps vary. Holdout selects the first n rows in each layout's 100-row block. The paired inputs and saved contact traces can be inspected independently of CAD regeneration. [Tests](test_gripper6.py) cover mass, opening, contact, labels, stroke clearance, project generation, trajectories, media and force signs.

For a full rebuild, set `g` to the disposable export folder. Retain the original sibling project layout for [airborne CAD](g6_design.py), [station](g6_station.py), the existing X2D project writer, profile and shared benchmark. [Manufacturing source](g6_print.py) calls the prior writer for packing and then installs this project's exact settings. [Slicing](g6_slice.py) uses the shared lock around the installed Bambu Studio macOS CLI. Set `slice_folder` to the newly printed run path.

```sh
"$py" "$g/g6_print.py"
"$py" "$g/g6_slice.py"
"$py" "$g/g6_inspect.py" "$slice_folder"
"$py" "$g/g6_check.py"
"$py" "$g/g6_reaction.py"
"$py" "$g/g6_charts.py"
"$py" "$g/g6_media.py"
"$py" "$g/g6_media.py" overhang3-003 overhang2-001 stack-007
```

[Path inspection](g6_inspect.py) uses plate G-code from the newly created run. [Calculations](g6_check.py) read back the slice masses. [Reactions](g6_reaction.py) observe unmodified cycle solves, assert outcomes agree, then export net interface loads. [Charts](g6_charts.py) and [rendering](g6_media.py) use the archived holdout and traces unless replaced in the disposable copy. To repeat the thickness sweep supply `--sweep runs/gripper6-UNIQUE` to the print writer, then pass that same new directory as the sole argument to the slice script. The [release slice sweep](results/gripper6-draft2.json) preserves the original measurements. Do not combine draft parts with the released station.
