# Issue 249 · G7E files and reproduction

[Results](REPORT.md) · [Assembly](assembly.png) · [Cycle video](cycles.mp4) · [Hand test](BENCH_PLAN.md)

Gripper 7 is the G7E rigid fork and brick. The source filenames and trial records retain the historical G7E name. The [shared support directory](../gripper-support/) provides the CAD and simulation dependencies. The stock slot control in the scripts refers to the earlier G7B control C brick.

## Final project

[Editable CAD archive](gripper7-step.zip) contains the individual STEP files for the brick and each gripper part.

[Editable two-plate X2D project](gripper7.3mf) · [Sliced archive](sliced.3mf) · [Build metadata](build.json) · [Extrusion and mass audit](audit.json) · [Fit checks](verification.json)

|Part|Copies|Mesh|
|---|---:|---|
|Mount|1|[STL](gripper/mount-x1.stl)|
|Spine|1|[STL](gripper/spine-x1.stl)|
|Fork|2|[STL](gripper/fork-x2.stl)|
|Long guide|2|[STL](gripper/guide-x2.stl)|
|Heel|2|[STL](gripper/heel-x2.stl)|
|G7E brick|1 per position|[STL](brick/flat-key-x1.stl)|

The [generator](build7e.py) lays out the print solids. [Geometry verification](verify7e.py) compares exported parts, checks the project and both plate checksums, and samples clearances throughout the dry stroke. The earlier [G7B locked slicer wrapper](../gripper-support/gripper-allround-7b/build7b.py) writes a fresh slice directory. The plate settings and estimates in the audit apply to this machine profile only.

## Reproduce

Run from the repository root in the project environment. The simulator uses Python 3.12, CadQuery and MuJoCo. Mesh audits require manifold3d on the Python path. The video also uses clang and the G4 renderer. Bambu Studio is needed only for slicing. Runs get fresh UTC-stamped directories under `runs/`. The scripts leave published evidence in place.

```sh
d=clean_results/gripper-allround-7
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m pytest -q "$d/test_7e.py"
.venv/bin/python "$d/build7e.py"
.venv/bin/python "$d/build7e.py" "$d/gripper7.3mf"
.venv/bin/python "$d/verify7e.py"
.venv/bin/python "$d/panel7e.py" confirm edge fresh
.venv/bin/python "$d/visual7e.py"
```

Use a [results directory](results/) name as an argument to [panel7e.py](panel7e.py) to repeat a development comparison. Earlier stages load their saved parameters, including their original controller settings. For example, `panel7e.py flex pivot` runs the reduced-order alternatives. [arms7e.py](arms7e.py) contains their collision and inertia models. They were rejected in simulation and have no fabrication files. [rigid7e.py](rigid7e.py) defines the brick geometry, controller, trial selection and auditing. [visual7e.py](visual7e.py) reruns selected trials and checks their trajectories against the archive before encoding.

## Evidence index

Each stage stores its settings, per-stage elapsed seconds and results in `summary.json`. Compressed JSON lines contain the exact trial inputs, outcomes, sampled poses, contacts, synthetic observations and withdrawal checks. Timings for concurrent stages overlap. See [render metadata](render.json) for video cases and elapsed time.

|Question|Evidence|
|---|---|
|Can the rigid hooks enter from different bearings?|[Level pickup only](results/axes/summary.json)|
|How much does the backward sweep help?|[Initial rigid](results/rigid/summary.json), [delayed force](results/late/summary.json), [shorter pulse](results/pulse/summary.json)|
|Can the arms bend without catching?|[Folded](results/flex/summary.json), [raised](results/higher/summary.json), [softer](results/softer/summary.json)|
|Can a single axle replace the slide?|[Pivot](results/pivot/summary.json), [revised stops](results/stops/summary.json)|
|Can the rear guides prevent overshoot?|[Rear extension](results/tail/summary.json)|
|How do the brick openings compare?|[Pilot](results/pilot/summary.json), [reinforced](results/check/summary.json), [existing openings](results/control/summary.json)|
|Can the fork unload and settle?|[Placement motion](results/tune/summary.json), [pressure relief](results/unload/summary.json), [vetoes](results/guard/summary.json), [paired edge check](results/guardcheck/summary.json)|
|What prompted a stronger backout?|[First mixed](results/first/summary.json), [first edge](results/limit/summary.json), [selected misses](results/recovery/summary.json)|
|What happened with the final settings?|[Mixed](results/confirm/summary.json), [boundary](results/edge/summary.json), [fresh boundary](results/fresh/summary.json)|
