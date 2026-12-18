# Reproduce the pickup study

Use the checkout at the study commit and the repo's Python 3.12 environment. Base design and benchmark code are from commit 5f90465. The accompanying [G4 package](../GRIPPER4_MANIFEST.md) documents dependencies including manifold3d 4.0.0 for the triangle audit. This run used MuJoCo 3.16.0, NumPy 2.5.4, SciPy 1.18.1, CadQuery 2.8.0, trimesh 4.12.2, Shapely 2.2.0 and Matplotlib 3.11.2. No external flight software or devices are involved.

## Quick verification

From the checkout root, run the following in a shell. Each simulation, export and analysis uses a new timestamped directory under the checkout's ignored runs. No script needs to change an archived result.

~~~sh
export PATH="$PWD/.venv/bin:$PATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR="$(mktemp -d "$PWD/runs/g4-pick-mpl-XXXXXX")"
cd clean_results/gripper-allround-4/pickup-study
python -m pytest -q ../test_g4.py test_pickup.py
python evidence.py
python traces.py
python clearance.py
~~~

`evidence.py` reads the packaged compressed observations, compares counts with every loaded summary, pairs trial IDs and writes a fresh plot and diagnostics. `traces.py` replays six examples and asserts that the phase endpoints match before writing the sampled contact data. `clearance.py` clips the guard STL and checks for fork-to-brick overlap at 85 level configurations for each station. Output paths print to stdout.

## Trial matrix

Run the desired rows individually from this same directory. Worker counts and wall time are in each linked summary. These commands can be run sequentially. Do not pool the samples across rows. They include paired reruns and different physical assumptions.

|Command|Inputs and purpose|Counts and 95% Wilson intervals|
|---|---|---|
|python pickup.py|Level, fixed-friction compass directions and historical inputs, original global XY lift target|[baseline](results/baseline/summary.json)|
|python study.py|20 historical inputs from seed 476204, local XY lift and force options|[tuning](results/tuning/summary.json)|
|python ramp.py|Same pilot, four slope options and three pushes|[ramp](results/ramp/summary.json)|
|python control.py|481972, remove pose errors one at a time|[control](results/control/summary.json)|
|python study.py --test|481972, paired controls with seed 194821 + index for command variation|[validation](results/validation/summary.json)|
|python challenges.py|756193, circle and level compass map|[edge](results/edge/summary.json)|
|python challenges.py --gain|621356, XY gains and timestep|[feedback](results/feedback/summary.json)|
|python struts.py|192366, guard spoke geometry pilot, slope and no-push trials|[struts](results/struts/summary.json)|
|python confirm.py|895104 disc, 724690 circle. CAD spoke comparison and pose ablations|[confirm](results/confirm/summary.json)|
|python timestep.py|895104, repeat soft hold with 1 ms steps and 3 ms contact time constant|[timestep](results/timestep/summary.json)|
|python compliance.py|332991 disc, 382177 circle. Matched XY hold and command errors|[compliance](results/compliance/summary.json)|
|python isolate.py|332991, only the flat shelf with revised motion variants|[isolate](results/isolate/summary.json)|
|python yaw.py|953411, yaw target and torque scale|[heading](results/heading/summary.json)|
|python staged.py|519920 disc, 250109 circle. Persistent heading error and mixed control|[staged](results/staged/summary.json)|

For a new archive, supply one or more complete run paths to `python evidence.py` as positional arguments. The script checks the row count and writes a compressed copy into a fresh run directory. The archive here contains one summary and one `rows.jsonl.gz` per experiment. To inspect a record, use Python's gzip.open in text mode and json.loads on each line. All inputs are saved. Times and run IDs will differ on repetition. Contact ordering, timestep and platform can flip individual cases.

- Each row contains a variant label, zero-based index, inputs, nominal or perturbed motion configuration, timestep and result. Pair by index within a seed and sampling distribution. The parameter `reference` turns on the guard strips in [struts.py](struts.py). `adjustment` applies a height offset to the experimental alternative supports only. All archived production geometry comparisons use zero adjustment.
- Initial x, y and z are mm relative to the approach aim, Euler angles and heading are degrees, mu is the Coulomb coefficient and tol is the signed fork-envelope offset in mm. The heading target defaults to zero. `tracking` and optional `slide_gain` are lateral feedback stiffnesses in N/m. Commands are in N, damping in N·s/m, time in seconds, offset in mm and slope in mm/mm.
- The recorded poses are carrier x, y, z relative to the registered carry pose in mm, then roll, pitch, yaw in degrees. Hang is the terminal carrier/brick reference separation error in mm. Drift is largest sampled horizontal brick displacement before take-up in mm. Peak thrust is N. The gzip trace files contain time, phase, six carrier pose components and three brick coordinates in mm relative to the nest, plus active contact names at matching samples. The solver's contacts refer to the most recent integration step.
- The normal reference in [control](results/control/) shares inputs with the alternatives in [validation](results/validation/). Only the first baseline sweep uses an absolute XY goal for lift. Its 20 historical inputs reproduce 16 pickups on the single foundation fixture. The [earlier full-layout check](../results/tilt-dither-check.json) recorded 14. Layout coordinates and numerical contacts matter. The regression test checks the first two corresponding foundation cases to 0.03 mm. The earlier 499/500 independent-force pickup model is excluded from the comparisons.

## Manufacturing

Run `python saddles.py` with the repository's macOS Studio CLI setup. The generator reuses the [G4 CAD code](../g4_cad.py) in a temporary output tree, checks the project ZIP against the original and invokes the [serialized slicer](../../gripper-comparison-4-5-6/benchmark/slice_locked.py). Run `python audit_lips.py PATH_TO_NEW_PRINT_RUN/slice` to extract the four slope fits and first, middle and last layer plots. The archived Studio [summary](print/slice/result.json), [CLI log](print/slice/cli.log) and [audited project](print/project-audit.json) correspond to the delivered 3MF. No ready-to-send machine G-code is included.

## Revised pickup video

The [renderer](ramp_video.py) reads [confirmation trials](results/confirm/rows.jsonl.gz) 56 soft and 56 stiff. It reruns both cases, asserts identical inputs except for tracking stiffness and checks all archived phase results before rendering. Full rigid-body poses come from the 2 ms solver steps. The first scene illustrates the revised CAD. Subsequent scenes use the simulated motion with nominal CAD surfaces, including the guard reference mesh. The cutaway clips the wing at Y +25 mm and shows only the near portion of that fork. The deck mass is included but its geometry is omitted. The propellers represent their static envelope. There is no flight footage.

From this directory after setting the environment above, use the original G4 C renderer with macOS clang and ffmpeg.

~~~sh
out=$(mktemp -d "$PWD/../../../runs/g4-pick-movie-XXXXXX")
clang -O3 -shared ../raster.c -o "$out/raster.dylib"
python ramp_video.py "$out"
ffprobe -v error -show_streams "$out/gripper4-ramp.mp4"
~~~

The output is [a 24-second H.264 video](gripper4-ramp.mp4) at 1280 × 720 and 25 fps. Use the optional second argument `--preview` to make a contact sheet in the same run directory.
