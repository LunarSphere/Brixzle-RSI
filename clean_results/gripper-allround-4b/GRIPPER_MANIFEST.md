# Issue 249 • G4B files and reproduction

[Decision](REPORT.md) · [Iteration record](ITERATIONS.md) · [Assembly](ASSEMBLY.md) · [Parts](SHOPPING_LIST.md) · [Bench procedure](BENCH_PLAN.md)

Everything for this revision lives in `clean_results/gripper-allround-4b/`. Its dependencies are the existing G4 package and pickup study, earlier CAD helpers, the comparison benchmark and the repository engine at parent commit 84d4bc7. Scratch outputs use new `runs/gripper-4b-*` directories. No flight interface is used.

|Component|Qty|Source geometry|
|---|---:|---|
|Tapered allround|1|[STEP](brick/keyway-brick-x1.step) / [STL](brick/keyway-brick-x1.stl)|
|Bridge|2|[STEP](gripper/fork-x2.step) / [STL](gripper/fork-x2.stl)|
|Spine|1|[STEP](gripper/spine-x1.step) / [STL](gripper/spine-x1.stl)|
|Mount|1|[STEP](gripper/mount-x1.step) / [STL](gripper/mount-x1.stl)|
|Frame|1|[STEP](station/frame-x1.step) / [STL](station/frame-x1.stl)|
|Nest|1|[STEP](station/nest-x1.step) / [STL](station/nest-x1.stl)|
|Stop|4|[STEP](station/stop-x4.step) / [STL](station/stop-x4.stl)|
|+Y shelf|2|[STEP](station/saddle-plus-Y-x2.step) / [STL](station/saddle-plus-Y-x2.stl)|
|−Y shelf|2|[STEP](station/saddle-minus-Y-x2.step) / [STL](station/saddle-minus-Y-x2.stl)|
|Gauge|1|[STEP](fit-gauge-x1.step) / [STL](fit-gauge-x1.stl)|

[Editable 3MF](gripper4b.3mf) · [Sliced 3MF](sliced.3mf) · [Project profile](bambu-x2d-settings.json) · [Mesh audit](build.json) · [Studio status](result.json) · [Path accounting](audit.json) · [Checksums and intersections](verification.json) · [Assembly film](assembly.mp4) · [Simulated cycles](cycles.mp4)

## Reproduce

Use the repository Python 3.12 uv environment. The comparison module also needs manifold3d 4.0.0. It already searches `runs/gripper-review-249/deps` for the local copy. Bambu Studio, clang and ffmpeg are needed for the slice and films on macOS. From the checkout root, with the environment activated, set `OPENBLAS_NUM_THREADS=1` and `OMP_NUM_THREADS=1`. These commands write new run directories. The unmodified stock grid command in this session used the engine CLI with the cache enabled. The equivalent script below bypasses the cache by default.

~~~sh
cd clean_results/gripper-allround-4b
python build4b.py
python build4b.py /absolute/path/to/new/run/gripper4b.3mf
python audit4b.py
python drawing4b.py
python study4b.py stock g4 g4b
python study4b.py --stack-only --workers 4 g4b
python cycles4b.py pilot 5 4
python cycles4b.py tune 5 4
python cycles4b.py confirm 100 5
python cycles4b.py maps 1 3
python isolate4b.py
python control4b.py
python report4b.py grid confirm maps control
python movies4b.py assembly
python movies4b.py cycles results/confirm/rows.jsonl.gz
python -m pytest -q . ../gripper-allround-4/test_g4.py ../gripper-allround-4/pickup-study/test_pickup.py ../../tests/test_gridscore.py
~~~

[build4b.py](build4b.py) runs the section screen and injects the fork section, lap slots, brick and paired ramp solids into the G4 exporter. Flat saddle exports in the scratch directory are intermediates. Only the handed pair from the station folder belongs on plate 5. The audit and cycle harness intentionally use the archived 4B brick mesh and slice masses. For a new design, stage those newly generated files in a separate checkout before testing. [report4b.py](report4b.py) reads the packaged raw records under [results](results) and recomputes tables and figures into a new run. The assembly movie illustrates nominal motion. The cycle movie checks each replay against the archived trial before rendering with nominal CAD and simplified fastener envelopes. The deck is included in mass only. Time samples in the movie are resampled to the nearest recorded pose.

For quick allround-only comparisons, use `python study4b.py --stack-only stock g4 g4b`. The family comparison takes the engine's `full` term directly. No other placement affects it. [report4b.py](report4b.py) compares every nominal and corner stack cell in the separate [4B stack run](results/stack-only/grid.json) with the corresponding four-placement maps before publishing either score. The global engine retains its original objective.

The adaptive maps use the engine's default 7.5 mm coarse and 2.5 mm fine spacing to 40 mm. Early stopping is disabled on all designs. [The engine](../../src/brixzle/engine/gridscore.py) retains repeatability checks at the nearest failure, including the default three jitter seeds at four frictions. The additional contact-site jam analysis is disabled. Jam counts and coordinates come from the original outcomes. The free-drop model uses solid PLA mass properties. Matched gripped runs use the slice estimates instead.

[cycles4b.py](cycles4b.py) uses the [G4 pickup model](../gripper-allround-4/pickup-study/pickup.py), the [CAD spoke approximation](../gripper-allround-4/pickup-study/struts.py) and [body-axis driver](../gripper-comparison-4-5-6/benchmark/tilt.py). The retained MuJoCo state continues through the approach to a separate target. Each raw JSON line includes the matched input, varied command, phase endpoints, peak thrust, tilt and outcome. Pilot, tuning, confirmation and map results have separate summaries with their seeds and wall times. Hardware-dependent scheduling and solver differences can change marginal contacts.

## Comparison files

[isolate4b.py](isolate4b.py) repeats 4B with the G4 ramp commands on the 16 mm pickup ring and 5 mm loaded release ring. These diagnostic offsets were chosen after inspecting the maps. The [control panel](control4b.py) runs the same 400 G4 ramp trials with only the lateral settling motion added. [report4b.py](report4b.py) requires exact matches in pickup, carry, brake and approach before comparing the endpoints. The [control slice](results/control/sliced.3mf) was made by passing `../gripper-allround-4/pickup-study/print/gripper4-ramp.3mf` to `build4b.py`. The [audit](results/control/audit.json) identifies that original project by SHA-256. Use the [corresponding G4 print procedure](../gripper-allround-4/pickup-study/print/PRINT_GUIDE.md) for that file. Do not interchange the two spine slots.

## Timing and reproducibility

- [Build](build.json), [slice accounting](audit.json), [mesh verification](verification.json) and [the design screen](screen.json) record the design and manufacturing inputs.
- [Pilot](results/pilot/summary.json), [tuning](results/tune/summary.json), [matched cycles](results/confirm/summary.json), [maps](results/maps/summary.json), [isolation](results/isolate/summary.json) and [control](results/control/summary.json) give elapsed seconds. [Assembly](results/media/assembly.json) and [replay](results/media/cycles.json) record render wall time.
- [Free drops](results/stacking.json) give aggregate wall time per family. Each grid record contains its round timings. Several runs overlapped. Summing the individual durations would overstate the elapsed study time. The required grids exceeded the normal 30-minute design target.

Grid file references in the archive are relative to each grid folder. The run IDs under `runs/` are `gripper-4b-stock01`, `gripper-4b-g4-20261218T023312958708Z`, `gripper-4b-g4b-20261218T033346252736Z` and `gripper-4b-g4b-stack-20261218T033444701864Z`. The engine's combined release score remains intact in each raw record. The comparison's selected metric is `stack_z` in [stacking.json](results/stacking.json).

## Checks in this session

|Command or check|Observed result|
|---|---|
|Repository `python -m pytest -m "not slow" -n 2 -q`|568 passed, 6 skipped. One missing offscreen GL context and five unavailable original local family sources. Slow suite excluded.|
|Initial targeted G4, pickup, 4B and grid regression command above|42 passed before the diagnostic control and stack-only additions|
|Final `python -m pytest -q clean_results/gripper-allround-4b` from repository root|10 passed, including the additional control and allround scoring tests|
|[Matched comparison](results/control/control-pairs.json)|All 400 paired ramp inputs and recorded pickup, carry, brake and approach endpoints matched|
|[Stacking comparison](results/STACKING.md)|Every 4B stack cell matched the independent run for both releases|
|[Assembly](results/media/assembly.png) and [cycle](results/media/cycles.png) frame checks|ffprobe reported H.264, 1280 × 720, 510 and 536 frames respectively. The [stack](results/media/pass.json) and [third reach](results/media/unseated.json) replay endpoints matched the archived trials.|
