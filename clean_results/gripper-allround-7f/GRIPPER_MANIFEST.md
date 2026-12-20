# Issue 249 · G7F files

[Design and limits](REPORT.md) · [Assembly instructions](BENCH_PLAN.md) · [Drawing](assembly.png) · [Animation](assembly.mp4)

This revision lives in `clean_results/gripper-allround-7f/` on the passive gripper branch. It imports CAD, project and rendering helpers from the earlier gripper studies. The G7E folder stays intact.

## Print files

- [Mount-only fit test](mount-fit.stl) contains two disconnected, bed-oriented solids at actual scale.
- [Editable X2D project](gripper7f.3mf) contains the fit tests, full gripper and existing G7E brick on separate plates. The [sliced archive](sliced.3mf) records the machine-specific toolpaths.
- [Assembled STEP](assembled.step) shows all eight parts in their final positions. Use the separate meshes or project for printing.
- [Fit samples](fit/) include STEP and STL for the mount, top of spine, lower spine stub, bridge, guide and heel.

|Production part|Copies|CAD|Mesh|
|---|---:|---|---|
|Mount|1|[STEP](gripper/mount-x1.step)|[STL](gripper/mount-x1.stl)|
|Spine|1|[STEP](gripper/spine-x1.step)|[STL](gripper/spine-x1.stl)|
|Bridge|2|[STEP](gripper/fork-x2.step)|[STL](gripper/fork-x2.stl)|
|Long guide|2|[STEP](gripper/guide-x2.step)|[STL](gripper/guide-x2.stl)|
|Short heel|2|[STEP](gripper/heel-x2.step)|[STL](gripper/heel-x2.stl)|
|G7E brick|As needed|[STEP](brick/flat-key-x1.step)|[STL](brick/flat-key-x1.stl)|

## Reproduce

Run in the repository environment with Python 3.12. [joints7f.py](joints7f.py) defines the geometry and measurements in mm. The [build script](build7f.py) writes an editable project and print files. Passing a project to that script invokes the repository's locked Bambu Studio slicer. The [verifier](verify7f.py) checks the published files, G-code checksums, mating surfaces, interference and the nominal stroke. The [renderer](visual7f.py) uses clang and ffmpeg. Each command that produces artifacts creates a fresh UTC-stamped directory under `runs/`. The geometry checks are deterministic.

```sh
d=clean_results/gripper-allround-7f
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m pytest -q "$d/test_7f.py" clean_results/gripper-allround-7e/test_7e.py
.venv/bin/python "$d/build7f.py"
.venv/bin/python "$d/build7f.py" "$d/gripper7f.3mf"
.venv/bin/python "$d/verify7f.py"
.venv/bin/python "$d/visual7f.py"
```

## Evidence from this revision

|Stage|Run under `runs/`|Elapsed|
|---|---|---:|
|[Project and meshes](build.json)|gripper-7f-build-20261220T212601049796Z|11.64 s|
|[Toolpaths and mass](audit.json)|gripper-7f-slice-20261220T212627301521Z|3.39 s|
|[Checks](verification.json)|gripper-7f-audit-20261220T212701298415Z|45.22 s|
|[Assembly visuals](render.json)|gripper-7f-visual-20261220T212759839053Z|6.66 s|

The standalone pair was also exported separately in `gripper-7f-pair-20261220T212637190325Z` using [mount_pair](build7f.py). [Regression tests](test_7f.py) check the two printed bodies, their common bed plane and individually matching volumes. The first prototype had a plain deep socket. The published version uses the two retaining hooks.
