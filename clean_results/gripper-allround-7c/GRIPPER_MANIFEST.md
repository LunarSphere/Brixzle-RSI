# Issue 249 · G7C files and reproduction

[Decision and results](REPORT.md) · [Assembly and hand checks](BENCH_PLAN.md) · [Assembly movie](assembly.mp4) · [Cycle replays](cycles.mp4)

Everything for this revision lives in `clean_results/gripper-allround-7c/`. It builds on the earlier [G7B package](../gripper-allround-7b/GRIPPER_MANIFEST.md) at `9c79ad0`. G7B, the original allround family, the director and the flight stack are unchanged. There is no pickup fixture.

## Parts and media

|Printed part|Count|STEP|STL|
|---|---:|---|---|
|C brick with unequal openings|1|[Solid](brick/flat-key-x1.step)|[Mesh](brick/flat-key-x1.stl)|
|Narrow mount|1|[Solid](gripper/mount-x1.step)|[Mesh](gripper/mount-x1.stl)|
|Spine|1|[Solid](gripper/spine-x1.step)|[Mesh](gripper/spine-x1.stl)|
|Slotted fork|2|[Solid](gripper/fork-x2.step)|[Mesh](gripper/fork-x2.stl)|
|Long guide|2|[Solid](gripper/guide-x2.step)|[Mesh](gripper/guide-x2.stl)|
|Heel|2|[Solid](gripper/heel-x2.step)|[Mesh](gripper/heel-x2.stl)|
|Ribbed blade|2|[Solid](gripper/blade-x2.step)|[Mesh](gripper/blade-x2.stl)|
|Near bracket|1|[Solid](gripper/bracket-near-x1.step)|[Mesh](gripper/bracket-near-x1.stl)|
|Far bracket|1|[Solid](gripper/bracket-far-x1.step)|[Mesh](gripper/bracket-far-x1.stl)|

- [Editable Bambu project](gripper7c.3mf), [sliced copy](sliced.3mf), [project record](build.json), [slicer result](result.json), [mass and extrusion audit](audit.json) and [clearance measurements](verification.json).
- [Assembly figure](assembly.png), [ideal motion record](assembly.json), [directional tests](results/directions.png), [replay selection](render.json), [pose archive](frames.json.gz) and [reference mesh sources](../gripper-allround/ref/SOURCE.md). The videos show CAD poses and simulated, uncalibrated contact. The reference drone omits the deck and cables.
- The [bench plan](BENCH_PLAN.md) lists fasteners and adhesive. The [toolpath audit](audit.json) totals 4.644 g of airborne PLA and 23.753 g on the brick plate including support and brim. Allow extra material for setup and waste.

## Evidence

Each panel folder contains a summary with elapsed seconds and compressed JSON lines with inputs, decisions and outcomes. [Independent accounting](results/accounting.json) checks the reinforced design's saved inputs, totals and project digest. All positions in the trial records use the units in their field names. CAD files use millimetres. Frame translations use metres and quaternions use w, x, y, z.

|Question|Runs|
|---|---|
|Which data were held out until after the final limits were fixed?|[Confirmation](results/confirm/summary.json) and [raw confirmation trials](results/confirm/rows.jsonl.gz)|
|Can the final fork correct an error across the brick?|[Sixteen bearings per radius with vetoes](results/final-axes/summary.json)|
|What happens if the initial approach check is bypassed?|[Pickup](results/pickup/summary.json) and [already loaded placement](results/release/summary.json)|
|What failed with the wider window?|[Prior seeds](results/matched/summary.json), [additional seeds](results/fresh/summary.json), [5 mm](results/bench/summary.json) and [second 5 mm set](results/near/summary.json)|
|What changed when heading and insertion were checked?|[Paired inputs](results/guard-matched/summary.json), [additional inputs](results/guard-fresh/summary.json), [independent check](results/guard-check/summary.json) and [5 mm](results/guard-near/summary.json)|
|What happened after reserving another millimetre?|[Paired inputs](results/final-matched/summary.json), [failure replays](results/final-fresh/summary.json) and [5 mm](results/final-near/summary.json)|

The [flat blade controls](results/flat/) predate the reinforcing ribs. The firm approach held heading to the end of pickup. The subsequent controls halved the stiffness toward the biased command and switched to yaw damping at [2.7 s](results/flat/early-bench/summary.json), [3.3 s](results/flat/mid-bench/summary.json) and [3.7 s](results/flat/soft-bench/summary.json). The earlier records retain their original names and schemas. The two 2.7 s summaries say `soft` because that was the first compliant stroke. The final recipe uses the middle timing. These are tuning data. The [untrimmed mount](before-trim.json) and [flat blade audit](results/flat/audit.json) are superseded.

## Reproduce

Use the Python 3.12 environment at the repository root. The shared benchmark looks for manifold3d in `runs/gripper-review-249/deps`. The slicer uses the installed Bambu Studio app. The CAD renderer uses clang, ffmpeg and the macOS fonts used by [G4](../gripper-allround-4/g4_video.py). Every invocation creates a new UTC-stamped folder under `runs/gripper-7c-*` and prints its path. The reader scripts inspect the archived assets beside them. They never replace a previous run.

~~~sh
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd clean_results/gripper-allround-7c
python -m pytest -q test_7c.py
python build7c.py
python build7c.py /absolute/path/to/new/run/gripper7c.3mf
python verify7c.py
python panel7c.py confirm final-axes final-matched final-fresh final-near
python analyze7c.py
python visual7c.py --assembly
python visual7c.py
~~~

For the earlier experiments use these stages separately as needed.

~~~sh
python panel7c.py pickup release matched fresh bench near
python panel7c.py guard-matched guard-fresh guard-check guard-near
python panel7c.py flat-matched flat-bench flat-pickup flat-release
python panel7c.py flat-early-bench flat-early-matched flat-mid-bench
python panel7c.py flat-soft-bench flat-soft-matched flat-soft-pickup
~~~

[Geometry and motion](guides7c.py) use the earlier [C brick mesh and inertia](../gripper-allround-7b/results/control/audit.json), the current airborne plate mass and the [G7B simulation](../gripper-allround-7b/run7b.py). [Vetoes](guards7c.py) consume synthetic camera measurements. [Panel construction](panel7c.py) retains every refusal in the denominator. [Analysis](analyze7c.py) checks each recorded row against the seeded input generator. [Rendering](visual7c.py) replays selected rows and checks agreement with recorded outcomes before encoding. [Regression tests](test_7c.py) cover geometry, the budget, independent samples, both approach checks and the earlier partial grip.
