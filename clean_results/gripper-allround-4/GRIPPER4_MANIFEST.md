# G4 package and reproduction

Start with [the report](REPORT.md), [assembly](ASSEMBLY.md), [US shopping list](SHOPPING_LIST.md), [bench plan](BENCH_PLAN.md), [print sequence](print/PRINT_GUIDE.md) and [editable project](print/gripper4.3mf). The work is scoped to issue #249. No flight interface. Evidence is simulated, uncalibrated contact or calculation. No print run.

## Print and CAD files

|Item|Quantity|Native interchange and mesh|
|---|---:|---|
|Fork|2|[STEP](gripper/fork-x2.step) / [STL](gripper/fork-x2.stl)|
|Spine|1|[STEP](gripper/spine-x1.step) / [STL](gripper/spine-x1.stl)|
|Mount|1|[STEP](gripper/mount-x1.step) / [STL](gripper/mount-x1.stl)|
|Brick|1|[STEP](brick/keyway-brick-x1.step) / [STL](brick/keyway-brick-x1.stl)|
|Frame|1|[STEP](station/frame-x1.step) / [STL](station/frame-x1.stl)|
|Nest|1|[STEP](station/nest-x1.step) / [STL](station/nest-x1.stl)|
|Stops|4|[STEP](station/stop-x4.step) / [STL](station/stop-x4.stl)|
|Saddles|4|[STEP](station/saddle-x4.step) / [STL](station/saddle-x4.stl)|
|Gauge|1|[STEP](print/stls/fit-gauge-x1.step) / [STL](print/stls/fit-gauge-x1.stl)|

Use [print/stls](print/stls/) for centered, bed-oriented meshes. The duplicate root stls folder is omitted. Parts are separate solids. Reuse the [guarded-frame reference](../gripper-allround/ref/SOURCE.md), [original brick](../22-allround/fable_allround-A.stl) and prior printed lower rows in place of copying them. The modified brick must be carried. G3's old “4” plain bores are a different experiment.

- [Bambu preset](bambu-x2d-settings.json), [raw Studio status](print/slice/result.json), [slice accounting](print/slice-summary.json), [paths](print/slice/toolpaths.png) and [floating shell audit](print/slice/shells.json) with [overlays](print/slice/shells.png). Raw printer instructions stay in the ignored runs. Use Studio to re-slice.
- [Assembly](assembly.png), [exploded](assembly-guide.png), [mechanism](mechanism.png), [receiver](station/receiver.png), [sequence](sequence.png), [sections](results/sections.png), [captures](results/capture.png).
- [Assembly MP4](gripper4-assembly.mp4) illustrates CAD. [Simulation MP4](gripper4-simulation.mp4) uses [success](results/replay0.json) and [failure](results/replay1.json) states. [Assembly](results/assembly-samples.png) and [simulation](results/sim-samples.png) frame samples cover the exports. Clips omit camera-obstructing stationary guides in detail shots as marked. Displayed screws and nuts are simplified envelopes. The deck mass is included, the deck itself is not drawn.
- [Iterations](results/ITERATIONS.md), [CAD](results/cad.json), [grades](results/configs.json), [geometry audit](results/geometry.json), [mass](results/mass-budget.json), [beam calculations](results/mechanics.json), [mouth](results/mouth.json), [tune 1](results/tune2.json), [tune 2](results/tune3.json), [tune 3](results/tune4.json).
- [Body-axis tuning](results/tilt-pilot.jsonl), [dither pilot](results/tilt-dither.jsonl), [low-preload check](results/tilt-check.json), [rows](results/tilt-check.jsonl), [revised paired check](results/tilt-dither-check.json), [rows](results/tilt-dither-check.jsonl).
- [Settings](results/parameters.json), [500 trial records](results/trials.jsonl), [rates and Wilson intervals](results/rates.json), [failure bins](results/failures.json), [active supports](results/active.json), [sensitivity](results/sensitivity.json), [dither comparison](results/paired.json), [extended axis](results/axis.json), [body-axis trial](results/tilt.jsonl).

## Repeat from the checkout root on macOS

Use the checkout's Python 3.12 uv environment and Bambu Studio. Additional mesh-intersection dependency is manifold3d 4.0.0. The video generator uses clang and ffmpeg. The scripts below regenerate the named deliverables in this directory. Retain prior releases in version control. The mktemp call ensures each simulation and slice output directory is new. This session used runs/gripper4-pilot1, runs/gripper4-first1, runs/gripper4-tune2 through tune4, runs/gripper4-final1, runs/gripper4-inspect1 (clips), runs/gripper4-inspect2 (corrected probes), runs/gripper4-active1, runs/gripper4-follow1 and runs/gripper4-tilt1 and tilt2.

~~~sh
export BRIXZLE_WORKERS=2 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
p="$PWD/.venv/bin/python"
d="$PWD/clean_results/gripper-allround-4"
b="$PWD/clean_results/gripper-comparison-4-5-6/benchmark"
out=$(mktemp -d "$PWD/runs/gripper4-rebuild-XXXXXX")
export MPLCONFIGDIR="$out/mpl"
"$p" "$d/g4_cad.py" "$out/variants"
"$p" "$d/g4_cad.py"
for v in light balanced reinforced; do
  mkdir "$out/variants/$v"
  "$p" "$b/slice_locked.py" --slice 0 --outputdir "$out/variants/$v" "$out/variants/$v.3mf"
done
mkdir "$out/slice"
"$p" "$b/slice_locked.py" --slice 0 --outputdir "$out/slice" "$d/print/gripper4.3mf"
"$p" "$d/g4_slice.py" "$out/slice" "$out/variants"
"$p" "$d/g4_layers.py" "$out/slice"
"$p" "$d/g4_shells.py" "$out/slice"
uv pip install --target "$out/deps" --no-deps manifold3d==4.0.0
PYTHONPATH="$out/deps" "$p" "$d/g4_geometry.py"
"$p" "$d/g4_math.py"
"$p" -m pytest "$d" -q
~~~

The project generator imports the existing G1 station and G2 packaging code read-only. The [dynamic model](g4_sim.py) clips the family pieces, builds the scene and drives the free carrier. [Review adapter](g4_review.py) defines the frozen settings, common trial entry and assembled comparison poses. [Tuning driver](g4_tune.py) evaluates earlier settings on the current model. The first two historical tuning files used rounded masses and lacked the later ±0.15 mm build offset. Do not expect exact historical outputs from those settings alone.

~~~sh
"$p" "$d/g4_tune.py" "$out/tune" .002 '{"land":0.14,"bias":0.022,"down":0.09,"soft":true,"settle":1.8,"yaw_gain":0.08,"first_s":0.6,"approach_s":2.6}'
"$p" "$d/g4_evaluate.py" "$out/common"
cp "$out/common/parameters.json" "$out/common/rates.json" "$out/common/trials.jsonl" "$d/results/"
"$p" "$d/g4_analytics.py"
"$p" "$d/g4_probes.py" "$out/checks" clips probes active
"$p" "$d/g4_followup.py" "$out/followup"
"$p" "$d/g4_tilt.py" "$out/tilt-pilot" pilot
"$p" "$d/g4_tilt.py" "$out/tilt" '{"bias":0.002,"slide":0.012,"pre":0.004,"c":0.7,"land":0.08}'
"$p" "$d/g4_tilt.py" "$out/tilt-dither" '{"bias":0.004,"slide":0.022,"pre":0.018,"c":1.0,"land":0.11,"shake":0.035}'
"$p" "$d/g4_tilt_check.py" "$out/check-lean"
"$p" "$d/g4_tilt_check.py" "$out/check-dither" dither
clang -O3 -shared "$d/raster.c" -o "$out/raster.dylib"
"$p" "$d/g4_video.py" "$out"
"$p" "$d/g4_video.py" "$out" simulate
~~~

[Tests](test_g4.py) cover airframe construction, release clearance, clipped wings, material/part count and mass-sensitivity initialization. Every result depends on the exact CAD, settings, engine and contact model. No source files under src, previous result directories or physical hardware are changed by these steps.
