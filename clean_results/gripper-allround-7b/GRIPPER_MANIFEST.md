# Issue 249 · G7B files and reproduction

[Decision and measurements](REPORT.md) · [Assembly](ASSEMBLY.md) · [Parts](SHOPPING_LIST.md) · [Unpowered bench procedure](BENCH_PLAN.md)

G7B lives in `clean_results/gripper-allround-7b/`. It adds no parts to the pickup surface. The model reuses the repository’s G7 fork, G4B wing and motion helpers, reference meshes and comparison tools at parent commit `ca756b3`. The allround family in the engine remains unchanged. All generated run directories start with `runs/gripper-7b-` and have unique UTC timestamps.

|Component|Qty|STEP|STL|
|---|---:|---|---|
|Flat keel allround|1|[Solid](brick/flat-key-x1.step)|[Mesh](brick/flat-key-x1.stl)|
|Mount|1|[Solid](gripper/mount-x1.step)|[Mesh](gripper/mount-x1.stl)|
|Raised spine|1|[Solid](gripper/spine-x1.step)|[Mesh](gripper/spine-x1.stl)|
|Slotted fork|2|[Solid](gripper/fork-x2.step)|[Mesh](gripper/fork-x2.stl)|
|Long guide|2|[Solid](gripper/guide-x2.step)|[Mesh](gripper/guide-x2.stl)|
|Short heel|2|[Solid](gripper/heel-x2.step)|[Mesh](gripper/heel-x2.stl)|

[Editable X2D project](gripper7b.3mf) · [Checked slice](sliced.3mf) · [Plate geometry](build.json) · [Slicer status](result.json) · [Mass and profile](audit.json) · [Verification](verification.json) · [Reference mesh origin](../gripper-allround/ref/SOURCE.md)

## Reproduce from the repository root

Use the repository Python 3.12 environment. The existing benchmark also looks for manifold3d 4.0.0 in `runs/gripper-review-249/deps`. The slicer uses the installed Bambu Studio app. The renderer requires clang, ffmpeg and the macOS fonts used by [G4](../gripper-allround-4/g4_video.py). Paths printed by each script identify the new run directory. The scripts analyze the archived project, CAD and measurements beside them. They never replace the archive.

~~~sh
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd clean_results/gripper-allround-7b
python -m pytest -q test_7b.py
python build7b.py E
python build7b.py /absolute/path/to/new/run/gripper7b.3mf
python verify7b.py
python screen7b.py
python design7b.py C
python design7b.py E
python panel7b.py probe G7/mechanical/stock B/mechanical/saddle C/mechanical/saddle D/mechanical/sweep
python panel7b.py probe float/mechanical/sweep combo/mechanical/sweep F/mechanical/sweep
python panel7b.py confirm G7/mechanical/stock C/mechanical/saddle
python panel7b.py confirm E/gate/sweep E/track/sweep E/mechanical/sweep
python panel7b.py pickup E/gate/sweep E/track/sweep E/mechanical/sweep
python panel7b.py release E/gate/sweep E/track/sweep E/mechanical/sweep
python panel7b.py historical E/gate/sweep E/track/sweep E/mechanical/sweep
python panel7b.py verify E/gate/return E/track/return
python panel7b.py faults E/gate/return E/track/return
python panel7b.py final E/gate/paired E/track/paired
python panel7b.py final E/open/paired
python panel7b.py bench E/gate/paired
python panel7b.py faults E/gate/paired E/track/paired
python backout7b.py
python summary7b.py
python visual7b.py
~~~

The [smaller error check](results/bench/summary.json) uses 5 mm residuals. The [backout replay](results/backout/summary.json) tests only the affected misses. The scripts use the checked-in files for geometry verification, inertial inputs, plots and replays. Generating new files under `runs/` does not replace the archive. Commands above use the default worker count. See each summary for the original worker count and elapsed time. Worker count changes throughput. Seeds and motion commands live in [panel7b.py](panel7b.py) and [run7b.py](run7b.py). Dimensional drawing and table coordinates use millimetres, angles use degrees, dynamics use SI and quaternions use w, x, y, z.

## Evidence index

- [CAD and collision geometry](design7b.py), [reach and witness checks](screen7b.py), [Bambu export and slicing](build7b.py) and [part checks](verify7b.py). E is the proposed bench print. [Control C](results/control/) retains the comparison project and its brick inertia inputs.
- [Free-body transfers](run7b.py) build on the previous [G7 trial](../gripper-allround-7/cycle7.py) and [G4B transport](../gripper-allround-4b/cycles4b.py). [Visual decisions](feedback7b.py) use [synthetic observations](sight7b.py). The separate [bench input adapter](bench7b.py) accepts already localized markers.
- The [geometry screen](results/probe/summary.json), [passive alternatives](results/passive/summary.json) and [early pilot](results/pilot/summary.json) are development records. Unsliced screens used common G7 brick inertia and estimated gripper mass. The early pilot predates the tighter approach limits, revised reversal and contact labels. It is provided to document the failure. Use the final rows for current performance.
- [C grid](results/stack-C/grid.json) and [E grid](results/stack/grid.json) contain full-seat results for both releases. The gzip drops and maps sit beside each JSON. Paths embedded by the grid writer refer to the original local run.
- [Matched G7 and C](results/baselines/summary.json), [first E panel](results/confirm/summary.json), [revised stroke](results/verify/summary.json), [final](results/final/summary.json) and [approach veto disabled](results/open/summary.json) preserve the motion changes. [Pickup](results/pickup/summary.json), [placement](results/release/summary.json) and [historical radii](results/historical/summary.json) use the earlier sweep profile. [Sensor faults](results/faults/summary.json) precede the [revised recovery](results/recovery/summary.json).
- Every panel stores the inputs and outcomes in `rows.jsonl.gz` alongside its summary. [Comparison](results/comparison.json) recalculates miss classification, counts retained loads separately and records actual stage seconds. The development `sweep` summaries originally counted a retained retreat as cleared. The comparison and final decision require an empty gripper. No retry counts as a pass.
- [Plots](summary7b.py) use the archive. [Renderer](visual7b.py) repeats three cases, compares outcomes and pickup traces, then draws [saved poses](frames.json.gz) using the actual CAD. [Render metadata](render.json) identifies the modes, radii, case IDs and elapsed seconds. Camera crops illustrate projection and visibility. They are not captured video.
