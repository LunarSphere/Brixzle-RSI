# Weight-locked tongs: a passive gripper for 22-allround (#249)

**Verdict: print it.** The gripper fits the mass budget, needs no change to the brick, and in MuJoCo it picks up and places bricks far better than dropping them. Four things only the bench can settle: hinge friction, how stable the drone is with the brick hanging low, rotor wash, and pickup when the surfaces are rough (friction 0.5), where it still misses about a quarter of landings.

Every sim number here is **simulated, uncalibrated contact**, not a hardware rate. Unless another source is named, it comes from [results/final-seed3000.json](results/final-seed3000.json) (a copy of `runs/gripper-20261203T210938Z-final/result.json`, commit 0f34d8a, seed 3000). That seed was used for nothing else. Geometry, mass and moment numbers come from `design.py` and `station.py`, checked by `test_gripper.py`.

![The gripper on the drone](assembly.png)

## How it works

![The mechanism](mechanism.png)

- **Grip.** Four flat arms hang on one pin, two to a side, each pair tied by a rod. Each finger sits under a wing at one of allround's two peaks. The wing's underside is an inverted V there, so it centres itself in x.
- **Lock.** The brick's weight pushes the fingers inward, with 129 g·mm a side against the 20 g·mm that tries to open them (predicted, quasi-static 2D, no friction). The arms cannot open while the brick hangs on them.
- **Release.** An M4 nut in each arm's tail opens the arm once the weight is gone. The gripper has to sink only about 2 mm below its carrying height. Two arc slots in the hub plates stop the arms at shut and at 30° open.
- **Pickup.** The gripper cannot shut itself: a station does that (below).

There are no motors, electronics, magnets or springs.

## Mass

| Part | Mass (g) |
|---|---|
| 4 arms (PLA) | 3.61 |
| 2 hubs (PLA) | 1.19 |
| Spine (PLA) | 1.69 |
| Mount plate (PLA) | 1.04 |
| 4 M4 nuts (0.73 g each, supplier figure) | 2.92 |
| Carbon rods, 2 mm: 66.6, 63.6, 57.6, 18.3 and 21.3 mm | 1.11 |
| 2 M2 nylon screws with nuts (a guess) | 0.20 |
| **Gripper** | **11.8** |
| 22-allround | 24.7 |
| **Total** | **36.4 of 40** |

Printed masses are estimates for solid PLA (1.24 g/cm³) until weighed. The repo's brick mass uses the same model.

**The Lighthouse deck may count too.** It weighs 2.7 g (aerial-assembly `drone_params.py`). If Bitcraze's 40 g payload includes it, the total is 39.1 g. Take-off is then about 76 g, a thrust-to-weight of 1.58 at the datasheet's 4 × 30 g.

## Mounting

The mount plate bolts to the Crazyflie's own two 2.1 mm holes, 30.0 mm apart, with M2 nylon screws. The holes are in the datasheet's mechanical drawing, and I found them at (0, ±15) mm in the frame mesh. The plate stays below the header solder joints.

- The brick's top hangs 21 mm below the guards' feet (which end 15.3 mm below the motor plane).
- The gripper stays at least 1.7 mm from the drone at every arm angle (sampled points on the meshes).
- The brick's long side runs along the drone's x axis. The combined centre of mass is under the drone's centre in x and y.

## What the drone must do

This describes the sim's procedure. There is no flight code here.

**Placing**
1. Come down over the seat at about 0.08 m/s until it stops sinking for 0.25 s.
2. Shake gently for 0.2 s or more (±1 m/s² sideways, ±4° of yaw), still holding the brick.
3. If the altitude says the brick is seated (within 1 mm), drop the thrust to what the empty drone needs and sink for 0.25 s. The arms open.
4. Hold the *current* position, not the old setpoint, and climb.
5. If the altitude is wrong, lift 35 mm, shift 8 mm and try again. After six tries, fly home with the brick.

**Picking up**
1. Come down into the station and cut the motors.
2. Check the altitude and tilt. If it's caught, back off and come down again.
3. Climb at 0.05 m/s or faster, adding the brick's weight to the thrust.

Nothing is twisted off, so a seated brick feels no release torque (DR18). The ±4° yaw in step 2 is applied while the gripper still holds the brick.

## The pickup station

![Pickup and placement](sequence.png)

Eight flat ribs centre a drone that arrives up to 30 mm off, and a ledge on each rib carries it. Two weighted see-saws then lift a stub on the arms' tails, and the fingers swing in under the wings. The brick waits on a nest that holds only its flanks, because its leaning teeth would otherwise jam it sideways as it lifts.

**Capture window:** 30 mm in x and y with up to 5° of yaw, which is the range I tested. This is the station's window. The gripper alone clears each wing tip by only about 3.5 mm, so it cannot pick a brick off an open floor.

## Results

**Pickup** (from up to 30 mm and 5° off; success means the brick hangs right and has risen more than 100 mm)

| Case | Picked up | 95% interval |
|---|---|---|
| Friction 0.35 | 48 of 48 (46 at the first landing) | 93–100% |
| Friction 0.2 and 0.5, climb at 0.05 and 0.3 m/s | 28 of 32 | 72–95% |

All four misses are at friction 0.5, where it's 12 of 16.

**Placement**, against the repo's free drop at the same offsets (released 5–40 mm up)

| Within 16 mm and 5° of yaw | Gripper | Free drop |
|---|---|---|
| Stack | 24 of 24 | 23 of 24 |
| Overhang 1 | 24 of 24 | 2 of 24 |
| Overhang 2 | 24 of 24 | 2 of 24 |
| Overhang 3 | 24 of 24 | 2 of 24 |
| **All** | **96 of 96** | **29 of 96** |

Within 40 mm the gripper seats 56 of 96 and the free drop 14 of 96. Split by distance, the gripper seats 16 of 16 inside 16 mm, 28 of 32 at 16–28 mm and 12 of 48 beyond 28 mm. Allround's pitch is 58 mm, so past 29 mm the next valley is nearer. Of the 40 misses, 20 bricks were not released and stayed in the gripper, 14 fell and 6 seated in the wrong valley.

**Robustness** (within 16 mm, 48 placements each)

| Change | Seated |
|---|---|
| Friction 0.2 | 47 (in the other one the drone caught the brick again and lifted it) |
| Friction 0.5 | 48 |
| Altitude reads 1 mm high / low | 48 / 48 |
| No altitude check at all | 46 |

**Carrying:** the brick stays on from 0.1 to 3 g straight down, and with up to 0.3 g sideways. It comes off at 0.4 g across the brick's length. A quadrotor's own acceleration acts along its thrust axis, so a push like that would come from a gust or a knock.

## What went wrong on the way

The design went through several rounds of simulation, and these changes mattered:

- **Yaw-released magnets (your mag2/mag3 idea)** were set aside. I estimate at most about 2 mN·m of yaw torque at this payload (crazyflow's 0.0059 m torque-to-thrust ratio), and about 6 mN·m to shear two pads off at a 10 mm radius. Both are estimates, and #24 can still measure them.
- **Arms opening only 20°** caught the brick again on the way up. They now open 30°.
- **A station with fixed rails** could not close the arms, and foot posts caught the fingers. Both are gone.
- **See-saws** were first too narrow and then too strong. Fresh random seeds exposed that: one version scored 48 of 48 on the seed I was tuning on and 42 of 48 on a new one.
- **My first pickup test was too lenient.** It counted a drone stuck in the station as a success. I fixed the test and the nest that caused it. Pickup scores in runs before `w0` are not valid.

## Not verified

- Nothing has been printed, weighed or flown.
- **Flight stability.** The brick hangs low, which raises roll and pitch inertia 4 to 5 times (about 112 and 146, from 25 and 28 ×10⁻⁶ kg m², from the CAD). The attitude gains will probably need retuning. The sim applies force and torque directly, with guessed torque limits.
- **Rotor wash** on a 116 × 56 mm brick under the rotors. It costs thrust, and thrust is already tight.
- **Hinge play and friction.** The sim uses a guessed 5 µN·m a pair, with no play. The opening moment is about 200 µN·m, so a dirty or tight hinge is what would stop the arms opening.
- **Position noise.** Each run has a constant position error, with no noise during the run.
- Contact between the gripper's own parts is checked in CAD, not in the sim. The pickup sim starts with the brick correctly seated on the nest.
- The station's walls, glue joints and stiffness.

## Doc changes for you to make

Your 40 g covers the brick and gripper together, but `docs/requirements.md` says otherwise:

- **R10:** 35 g for brick and gripper → 40 g.
- **R9 and hard constraint 1:** a brick alone may weigh 40 g, which leaves nothing for a gripper. With this gripper a brick can weigh at most about 28 g.
- `engine/gripper_spec.py`: `payload_max_g` 35 → 40, and `gripper_mass_g` 10 → about 12 once weighed.
- **R10's magnet target** does not apply to this gripper. It needs two peaks with wings whose undersides are clear near the tips.
- **R11 and the score** assume a free drop. If this gripper works on the bench, a held placement is worth scoring again.

## Sources

| Source | Used for |
|---|---|
| [Crazyflie 2.1 Brushless datasheet, Rev 3](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf) | 40 g payload, 37 g take-off with guards, 30 g thrust a motor, hole positions |
| [Bitcraze deck template](https://github.com/bitcraze/crazyflie2-exp-template-electronics) | Header rows 22 mm apart, to keep the mount plate clear |
| aerial-assembly @ fc4f724 (`drone_params.py`, `gripper.py`, `cf/params.py`, `cf/meshes`) | Deck mass, carbon density, controller gains, inertia, torque ratio, Crazyflie meshes |
| Hsiao, Sun, Zhang and Zhao, [A Mechanically Intelligent and Passive Gripper for Aerial Perching and Grasping](https://par.nsf.gov/biblio/10338705-mechanically-intelligent-passive-gripper-aerial-perching-grasping), IEEE/ASME T-Mech 2022 | **Principle only:** a load holds a passive gripper shut, and removing it opens the gripper |
| Wing, [US 10232940 B2](https://patents.google.com/patent/US10232940B2/en) | **Principle only:** a hook that lets go passively when its load touches the ground |
| Supplier pages in [BENCH_PLAN.md](BENCH_PLAN.md) | Nut mass, rod and screw sizes |

The weight-locks, unloading-opens principle is therefore not new. The arms, the tail weights, the fit to allround's wings and the station are my own design; I copied no geometry from these sources.

**Guesses:** screw mass, hinge friction, torque limits, attitude gains, and the friction range.

## Time

About 2.5 hours of work in two sittings on 2026-12-03 (01:04–01:22 and 14:05–16:40 EST). Each design round took well under 30 minutes, but the whole job ran past the 30-minute family target. The final evaluation took 13.6 minutes.

## Rebuild

```sh
uv run pytest clean_results/gripper-allround -q                       # 17 tests, about 3 min
uv run python clean_results/gripper-allround/figures.py               # parts, board template, figures
uv run python clean_results/gripper-allround/make_3mf.py              # the Bambu Studio project and stls/
uv run python clean_results/gripper-allround/evaluate.py final --seed 3000 --n 24 --sets pickup,pickup_hard,place16,free16,place40,free40,mu0.2,mu0.5,no_altitude_check,altitude+1mm,altitude-1mm,carry
```
