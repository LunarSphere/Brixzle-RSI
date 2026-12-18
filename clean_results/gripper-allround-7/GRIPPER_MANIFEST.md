# Issue 249 · G7 files and reproduction

[Decision and measurements](REPORT.md) · [Assembly](ASSEMBLY.md) · [Parts](SHOPPING_LIST.md) · [Unpowered bench procedure](BENCH_PLAN.md)

G7 lives in `clean_results/gripper-allround-7/`. It adds no parts to the pickup surface. The model reuses the repository’s G4 rectangular slot, G4B trial helpers, reference meshes and comparison tools at parent commit `5b11c57`. The allround family in the engine remains unchanged. All generated run directories start with `runs/gripper-7-` and have unique UTC timestamps.

|Component|Qty|STEP|STL|
|---|---:|---|---|
|Flat keel allround|1|[Solid](brick/flat-key-x1.step)|[Mesh](brick/flat-key-x1.stl)|
|Mount|1|[Solid](gripper/mount-x1.step)|[Mesh](gripper/mount-x1.stl)|
|Raised spine|1|[Solid](gripper/spine-x1.step)|[Mesh](gripper/spine-x1.stl)|
|Slotted fork|2|[Solid](gripper/fork-x2.step)|[Mesh](gripper/fork-x2.stl)|
|Long guide|2|[Solid](gripper/guide-x2.step)|[Mesh](gripper/guide-x2.stl)|
|Short heel|2|[Solid](gripper/heel-x2.step)|[Mesh](gripper/heel-x2.stl)|

[Editable X2D project](gripper7.3mf) · [Checked slice](sliced.3mf) · [Plate geometry](build.json) · [Slicer status](result.json) · [Mass and profile](audit.json) · [Verification](verification.json) · [Reference mesh origin](../gripper-allround/ref/SOURCE.md)

## Reproduce from the repository root

Use the repository Python 3.12 environment. The existing benchmark also looks for manifold3d 4.0.0 in `runs/gripper-review-249/deps`. The slicer uses the installed Bambu Studio app. The renderer requires clang, ffmpeg and the macOS fonts used by [G4](../gripper-allround-4/g4_video.py). Paths printed by each script identify the new run directory. The scripts analyze the archived project, CAD and measurements beside them. They never replace the archive.

~~~sh
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd clean_results/gripper-allround-7
python -m pytest -q test_g7.py
python build7.py
python build7.py /absolute/path/to/new/run/gripper7.3mf
python verify7.py
python g7.py
python evaluate7.py screen
python evaluate7.py initial
python evaluate7.py extended
python evaluate7.py return
python evaluate7.py unguarded
python evaluate7.py repeat
python evaluate7.py rings
python evaluate7.py confirm
python summary7.py
python visual7.py
~~~

[Geometry](g7.py) generates solids in mm and clips the collision bodies at the same plane. [Build](build7.py) exports the parts, embeds the X2D profile and checks slicing. [Verification](verify7.py) checks G-code hashes, the project digest, fit, mixed stacks and neighbor interference. [Cycle model](cycle7.py) replaces the G4 receiver with one flat tabletop, adds the guides and checks allowed contacts every step. [Panels](evaluate7.py) select cases and write a compressed JSON line per trial. [Plots](summary7.py) use the recorded rows. [Movies](visual7.py) rerun the selected inputs, assert the same outcome and pickup trace and render the [saved frames](frames.json.gz). [Tests](test_g7.py) also exercise the caught toe, a tilted pickup and a rejected partial lift.

## Evidence and elapsed seconds

Each dynamic summary is **simulated, uncalibrated contact**. Each folder includes its inputs and outcomes in `rows.jsonl.gz`. The initial and unguarded runs retain the stage name used when they were first evaluated. They are development evidence. The stage named `confirm` below is the independent result for the final revision.

|Stage|Seed or source|Wall seconds|
|---|---|---:|
|[CAD export](build.json) and [slicing](audit.json)|Two PLA plates|9.6 and 3.2|
|[CAD and file verification](verification.json)|Archived parts and toolpaths|16.1|
|[Full seat grid](results/stack/grid.json)|[Nominal drops](results/stack/drops.json.gz) and [corner drops](results/stack/drops-corner.json.gz)|193.3|
|[Earlier pickup development](results/early/summary.json)|707248, prior mass allowance and yaw settings, archived only|10.6|
|[Pickup screen](results/screen/summary.json)|707248|12.4|
|[Initial motion](results/initial/summary.json)|707249|33.4|
|[Longer position command](results/extended/summary.json) and [gentle reversal](results/return/summary.json)|707249, selected subset|14.3 and 12.3|
|[No travel check](results/unguarded/summary.json) and [paired replay with check](results/repeat/summary.json)|707250|32.9 and 35.4|
|[Level pickup rings](results/rings/summary.json)|Deterministic|14.2|
|[Final confirmation](results/confirm/summary.json)|707251|33.2|
|[Offset plot](results/chart.json) and [render](render.json)|[Map](results/capture.png), [assembly](assembly.mp4) and [cycles](cycles.mp4)|1.3 and 42.6|

The tabulated times are individual script measurements. Some stages ran concurrently. They exclude manual design, tests, printing and physical assembly.
