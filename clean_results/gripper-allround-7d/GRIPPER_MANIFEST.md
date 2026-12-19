# Issue 249 · G7D files and reproduction

[Study](REPORT.md) · [Unpowered checks](BENCH_PLAN.md) · [Assembly](assembly.png) · [Replay](cycles.mp4)

The [CAD directory](cad/) contains ten STEP solids and their STL meshes in one assembled coordinate frame in millimetres. Import them without automatic centering. The fixed parts are the mount, spine with two stops, two forks, two guides and two heels. The moving parts are the [shuttle](cad/shuttle.step) and [follower](cad/follower.step). Use the existing [G7C brick](../gripper-allround-7c/brick/flat-key-x1.step). These are inspection models. Springs, vertical retention and a fabrication sequence for fitting the closed channel between the stops are unresolved.

[frame7d.py](frame7d.py) checks three fore-aft and four vertical positions. The [mass estimate](cad/geometry.json) subtracts blades and brackets from the earlier [G7C extrusion audit](../gripper-allround-7c/audit.json), adds the new material as solid PLA at 1.26 g/cm³ and reserves 0.30 g for fasteners and adhesive. The [contact model](pilot7d.py) uses box and capsule proxies and CAD-derived moving inertias. The initial loaded pose is used only by the optional placement diagnostic. Full attempts start with free joints.

## Run from the repository root

Use the existing Python environment with the G7C dependencies. Rendering also uses clang and the earlier G4 renderer. Each script creates a fresh UTC-stamped folder under `runs/`.

```sh
d=clean_results/gripper-allround-7d
.venv/bin/python -m pytest -q "$d/test_7d.py"
.venv/bin/python "$d/frame7d.py"
.venv/bin/python "$d/pilot7d.py" confirm edge
.venv/bin/python "$d/visual7d.py"
```

## Evidence and elapsed time

Each directory includes the stage configuration, elapsed seconds and compressed trial records. Development runs retain the original scoring and geometry of that iteration. The last two panels use the connected guide and the stricter follower contact audit. All cycle results are simulated, uncalibrated contact.

|Stage|Recorded seconds|Observation|
|---|---:|---|
|[First point contacts](results/basic/summary.json)|12.7|Eight re-lifts in 16 attempts|
|[Earlier G7C inputs](results/matched/summary.json)|68.0|Simplified follower, 91/100|
|[Connected pilot](results/pilot/summary.json)|55.0|Selected shallow push, 16/16|
|[Earlier misses](results/replay/summary.json)|29.0|Selected push recovered six, three clean misses|
|[CAD](cad/geometry.json)|3.0|Volume and motion checks|
|[Mixed](results/confirm/summary.json)|86.0|Seed 747120|
|[Edge](results/edge/summary.json)|80.2|Seed 747220|
|[Render](render.json)|27.8|Edge cases 0 and 76 at twice simulation speed|

The two final panels ran concurrently. The elapsed values are per stage. The workstation clock jumped during development, so the recorded stage times are more useful than an overall wall-clock estimate. [Tests](test_7d.py) check input regeneration, archived scores and settings, joint limits, geometry, passive contact, withdrawal and independent placement.
