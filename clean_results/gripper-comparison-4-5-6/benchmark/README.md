# Reproduce the independent review

From the existing checkout, use the repository's Python 3.12 uv environment. The geometry engine needs an extra wheel. The reviewed installation used CPython 3.12.15, MuJoCo 3.16.0, macOS, Bambu Studio 02.09.02.65, clang and FFmpeg. The media script uses the macOS font paths and shared library extension. No aircraft, networked printer or flight packages participate.

~~~sh
uv sync --frozen
uv pip install --no-deps --target runs/gripper-review-249/deps manifold3d==4.0.0
export PATH="$PWD/.venv/bin:$PATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export BRIXZLE_WORKERS=1
cd clean_results/gripper-comparison-4-5-6
python -m pytest -q validation
python -m benchmark.score
python -m benchmark.review
python -m benchmark.exports
~~~

The three last commands read the checked-in evidence. The score command verifies SHA-256 values for the current projects and matched controller runs, and checks matched inputs. The review command separates late seating and design-specific vetoes. The exports command reads each STEP back through OpenCascade and compares solid volume to the corresponding STL. It also checks quantities and volumes through oriented mesh, project and CLI reports. The fit gauge and leaf coupon of G5 have printing meshes only.

## Regeneration

Each solver and CLI invocation below creates a new timestamped directory in the checkout's ignored runs folder. Each run identifies elapsed seconds in its JSON. Use one Python process per variant to keep the three local module paths independent. The review used a 14-core, 24 GiB machine with one or two workers per design, serial Studio sessions and up to four worker processes for the extended gravity check. Run these sequentially on a smaller machine. The X2D command takes an exclusive file lock. It does not control a shared GUI session.

~~~sh
for n in 1 4 5 6
do
  python -m benchmark.geometry "$n"
  python -m benchmark.project "$n"
done
python -m benchmark.reference tongs --n 8
python -m benchmark.reference stall --n 8
python -m benchmark.reference free --n 100
for profile in step eased
do
  python -m benchmark.transport 1 --mass 11.75 --profile "$profile"
  python -m benchmark.transport 4 --profile "$profile"
  python -m benchmark.transport 5 --mass 6.37344 --profile "$profile"
  python -m benchmark.transport 6 --mass 7.373 --profile "$profile"
done
for n in 4 5 6
do
  python -m benchmark.holdout "$n"
  python -m benchmark.holdout "$n" --edge
  python -m benchmark.tilt "$n"
done
python -m benchmark.qualify
python -m benchmark.qualify --extended
python -m benchmark.paired 4
python -m benchmark.paired 5
python -m benchmark.unload
python -m benchmark.stroke
python -m benchmark.movie
~~~

Compare outputs to the corresponding files in [results](../results/) and [validation](../validation/). The first transport implementation wrote step results as gN-carry.json. Its output is now gN-step.json. Retain the **eased** trace to replay the movie. Project audit renders are archived as gN-layer.png. The ledger reads those audited project JSONs and writes [mass-comparison.json](../mass-comparison.json) with `python -m benchmark.ledger`. The two qualification files use g6-qualify20.json and g6-qualify80.json respectively in the archive. The stroke test replays adverse cases from the first file. Each command is independent of later runs. Compare metrics and inputs, allowing for elapsed-time differences, machine rounding and solver differences near contact. Intermediate G6 before-retry evidence records an earlier source hash. It is diagnostic history.

## What each result can answer

- [cases.py](cases.py) samples a disc by radius times the square root of a uniform draw. Both approaches have their own position and angle draws. Each design interprets the tolerance as a relevant local error, on fork spacing, spring preload or stop angle. It does not move every surface simultaneously.
- [reference.py](reference.py) uses the existing generation 2 simulator's G1 model. Pickup and loaded placement are separate. The drop control mirrors the approach along the repository insertion axis and adds the sampled height bias to 22 mm of release clearance.
- [transport.py](transport.py) tests only retained alignment, starting engaged. Carrier thrust follows the current body axis. The brick has its own free body, without a constraint to the carrier. The horizon includes acceleration, braking and a short hold. Force and attitude control are idealized. Compare the step and sine cohorts row by row. The stiffness draw multiplies the calculated G5 return moment. G1 simulates 11.75 g of mechanism, about 0.04 g below the separate print ledger.
- [holdout.py](holdout.py) preserves each design's original controller, allowing separate bounded force and attitude commands. The extra boundary input uses full 16 mm radius and 5° signed angles on all three axes. Height error is −16 or +16 mm at both stations. Poses and phase logs are stored with each case. The first G6 panel informed a retry improvement and its repeat is a regression check.
- [tilt.py](tilt.py) replaces requested world force at each MuJoCo step with its magnitude along the current body Z axis. A common 0.20 N·m/rad and 0.004 N·m·s/rad roll/pitch controller targets the requested thrust direction. Roll/pitch and yaw torque caps are 6 and 1.5 mN·m. These are assumptions. This retains initial attitude error, height and horizontal offsets and native yaw control. Roll and pitch at the destination now follow actual motion, so this experiment does **not** impose a further independent ±5° attitude at touchdown. Initial profiles, braking and insertion paths remain mechanism-specific. It is a feasibility challenge, without a rotor model or a flight controller implementation.
- [paired.py](paired.py) retests the G4 reduced slide force and G5 sine motion on a fixed four per layout from [qualify.py](qualify.py). G6 uses the first four of 20 directly. Score those same 20 inputs once. The extra 80 per layout use a separate seed. The expanded G6 check is for individual risk assessment only. [review.py](review.py) applies one final position and before-unload test, then respects native release, disturbance and early-opening vetoes. Confidence intervals are two-sided Wilson intervals. Fixed boundary cases and repeated nominal poses are diagnostics.
- [unload.py](unload.py) observes when a hook tip crosses a nominal ±28 mm wing plane in the carrier frame. Relative tilt and translation can change the real clearing point. [stroke.py](stroke.py) records the net direct force on earlier bricks from contact wrenches every physics step in the highest-sink replays. It does not count force transmitted through the carried brick.
- [geometry.py](geometry.py) uses manifold booleans at explicitly listed poses. [project.py](project.py) evaluates build transforms and planar footprints and reads extrusion moves, including arcs. G-code mass partitioning is approximate, especially on tiny parts. [movie.py](movie.py) transforms CAD with the eased-trial body poses in [comparison.mp4](../comparison.mp4). Drone envelopes and hardware are illustrative. [Contact sheet](../validation/preview.png) samples each of the seven videos.

No inferred friction, stiffness, hinge drag, actuator response, 1,000-cycle life or print quality has been calibrated to these physical prototypes.
