**PRINT** — plates 6 and 1 for an unpowered bench test. Keep both long sides of the brick free. Use a carriage stop limiting additional travel to 3.5 mm relative to a fully supported brick. Defer the station until release works in that window. **Hold autonomous use.** Contact with a lower course, a tilted brick unloading too early and a missed station closure remain material risks.

# Gripper 6 · Gravity-return lifting tongs

[Open the X2D project](print/gripper6.3mf) · [Print guide](print/PRINT_GUIDE.md) · [Shopping list](SHOPPING_LIST.md) · [Assembly](ASSEMBLY.md) · [Bench tests](BENCH_PLAN.md) · [Airborne CAD](gripper/) · [Station CAD](station/) · [Simulation](results/holdout.json) · [Assembly movie](gripper6-assembly.mp4) · [Physics replay](gripper6-simulation.mp4) · [Manifest and reruns](GRIPPER6_MANIFEST.md)

![Gravity tongs and brick](assembly.png)

|Decision item|Evidence|
|---|---|
|Mechanism|Two opposing pairs of hooks close on station rockers. Load maintains engagement. Gravity opens integral PLA paddles when supported. No electrical power.|
|[Mass estimates](results/mass-budget.json)|Gripper 7.37 g, original and carried brick 24.65 g, no modification. Total payload 32.03 g bare or 34.73 g with Lighthouse. Margin 7.97 or 5.27 g respectively.|
|[Build](print/parts.json)|8 airborne prints, four arms in two independently moving pairs, 13 station prints including two moving levers, one gauge. Three hardware SKUs plus adhesive.|
|[Manufacturing](print/slice-summary.json)|PLA only. 5.946 g airborne filament, 237.168 g all plates, 29 min airborne or 10 h 53 min total. Allow 60–90 min assembly plus cure, a workshop estimate.|
|[Cost](SHOPPING_LIST.md)|Airborne hardware $1.89 before CA, $2.13 including CA and plastic. Initial hardware and glue $11.64 plus shipping and tax. Approximately $8.06 consumed including station and coupon.|
|[Simulated, uncalibrated contact](results/holdout.json)|45/50 first lifts, 49/50 after one permitted recovery, 49/49 lifted retained on the selected route. Foundation 8/10, normal stack 9/10, overhangs 1–3 respectively 10/10, 8/10 and 9/10.|
|[Release and full cycles](results/diagnostics.json)|49/50 separated and withdrew. Complete 40/50 on first try, 44/50 allowing recovery. Five released bricks were still jammed. The 95% cycle goal was missed.|
|[Limits](results/benchmark/g6-boundary.json)|Successful examples reach 16 mm radial error. Only 7/10 independent boundary cycles passed at 16 mm with simultaneous angular and height extremes. No guaranteed radius.|
|Physical validation needed|Measure pivot drag, station push, safe release stroke and contact impulses, then cyclic wear. No hardware connected, printed, weighed, flown or tested.|

## Why this architecture

The [G1 tongs](https://github.com/LunarSphere/Brixzle-RSI/blob/8b2ee420882632337a1fceafb2a5cdcb86996943/clean_results/gripper-allround/REPORT.md) establish the useful crest contacts and the need to open beyond 20°. The [G2 latch history](https://github.com/LunarSphere/Brixzle-RSI/blob/8b2ee420882632337a1fceafb2a5cdcb86996943/clean_results/gripper-allround-2/REPORT.md) exposes the spring energy, extra travel and packaging cost of a separate memory device. [Hsiao et al.](https://jiefengsun.github.io/pdfs/hsiao2022mech.pdf) provide a published reference for passive engagement and reset. This mechanism develops the repository's own geometry. [Iteration record](results/ITERATIONS.md).

|Candidate|Assessment|
|---|---|
|Sliding gravity sleeve and two wedged hooks|Would need guiding parallel surfaces and enough travel to back-drive. At assumed dry friction 0.5 a simple ramp below arctan(0.5) ≈ 27° risks self-locking after unload. Poor match to the narrow available stroke.|
|Crossed lifting scissors with an over-center toggle|Strong closure when hanging, but additional joints, central links and toggle reversal compete for space above the ridges. The prior 14.27 g heart mechanism plus brick and deck already exceeds 40 g.|
|Opposed crest hooks with integral return paddles|Existing carbon stock and two shared degrees of freedom. No return springs, separate catches or steel weights. Gravity gives a checkable opening moment. Needs a shaped station and releases whenever support takes the load, even on a bad seat.|

### Geometry and energy

The [original STL](../22-allround/fable_allround-A.stl) is approximately 115.7 × 56 × 67.8 mm on a 58 mm pitch and 11 mm course. [Parametric profiles](g6_design.py) place the pin at z = 76 mm and straddle the two wing peaks at x = −8 and +50 mm. The lower edge is at |y| = 28 mm and z = 61.25 mm at each peak. The toes extend to |y| = 24 mm. The open tips move to 31.06 mm. Each side's two hooks share one rigid tie. Contact at only one longitudinal end can therefore still load both longitudinal hooks' common rotation. The two sides remain independent. A wrong ledge carrying the entire weight can mimic a correct seat.

**Predicted, quasi-static 2D.** [Calculations, centers and inertias](results/mass-budget.json) · [calculation source](g6_check.py). Use 1 gf·mm = 9.81 µN·m. Force and friction checks are design estimates.

* Each side carries approximately 0.121 N vertically. The 45° normal gives an effective closing lever of 28 − (76 − 61.25 + 1.8) = 11.45 mm. Nominal moment 1.385 mN·m per pair. This ideal contact ignores sliding friction, print taper and asymmetric shocks. The station stub lever of 14.5 mm gives a nominal moment ratio of 1.27 over the effective toe lever.
* CAD centers of mass lie opposite the toes. Rotating each through 0–30° in 3° steps gives positive opening torque throughout, 10.51–11.53 gf·mm. Even a 40 µN·m drag allowance leaves at least 6.43 gf·mm opening. With μ = 0.3 on a 1 mm radius pin, radial preload near 0.34 N alone can consume the full return. Never clamp the arm faces. The two paddles release about 0.115 mJ gross, 0.073 mJ after the assumed drag. The station stores this energy during landing. Gravity also returns its rockers to the mechanical stop.
* [Station model](g6_station.py) predicts 2.27 gf upward per follower near the free end. At the closed geometry with μ = 0.5, the simple closing margin is 2.27 × (14.5 − 0.5 × 5) − 10.51 − 4.08 ≈ 12.6 gf·mm. Tolerance, tilted stub and sliding over the wing can reduce it. The 6 mm station sink is possible on a narrow open nest. **Never transfer that stroke to a stack.**
* Minimum symmetric lock estimate 2.73 g suspended, or at least 5.53% of full brick weight on each pair. A lateral acceleration acting through the ≈31 mm crest-to-COM drop shifts the load share across the 28 mm half-span. Subtracting the resulting fractional unloading and a lateral force on a 17 mm arm gives a rough 3.37 m/s² bound. Dynamic braking can fail well below that estimate. Use smooth longitudinal translation.
* [Manifold intersections](results/clearances.json) cover 70 centered and asymmetric jaw states. At carrying height the closed mesh touches at numerical precision. Trying to open without sinking produces up to 3.00 mm³ of interference with the held wing. At 2 and 3.5 mm sink there was no positive-volume obstruction from the target, lower pair at ±58 mm, neighboring ends at ±116 mm or other gripper bodies. Closed at 5 and 6 mm sink, the lower course intersects by 1.09 and 14.54 mm³. Neighbor rows at ±56 mm intersect even at pickup height (16.69 mm³ combined). Only an exposed row is compatible. Sampled clearances to guarded aircraft meshes are about 1.75 mm. No continuous collision guarantee.

![Toe section and lower wing](results/section.png)

### Weight and stiffness

[Bitcraze Brushless datasheet](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf) gives 37 g guarded mass, 40 g maximum payload and four 30 gf motors. A 2.7 g deck is an additional project allowance. With deck, expected hover is 0.704 N against 1.177 N nominal total thrust, about 1.67 ratio. [Peak commanded thrust](results/diagnostics.json) was 0.850 N. No inference about endurance or voltage sag. The mount is centered at brick x = 5.23 mm. [Carried-load COM](results/mass-budget.json) is approximately (−0.13, 0.01, −59.49) mm in drone coordinates.

[CAD solid mass](results/mass-budget.json) 7.768 g includes 1.107 g solid carbon, 0.20 g for fasteners and 0.12 g CA. The [actual CLI plate](print/slice-summary.json) gives 5.946 g plastic or 7.373 g installed. Modeling each printed part by its labeled extrusion gives 7.370 g with tessellated rods. Simulation uses those individual masses and shape-scaled CAD inertia, lumping glue with board hardware. The station rocker uses 6.963 g CAD against 6.902 g sliced, a ≈0.9% difference. Inertia of this rocker is a span approximation. [Three actual X2D slices](results/gripper6-draft2.json) and [manufacturing settings](print/PRINT_GUIDE.md) document the section choice. The light version saves 0.78 g against balanced and 1.99 g against reinforced. Going below 7 g needs at least 0.38 g more reduction. Removing that entirely from the four lobes at a representative 38 mm radius would cost about 7.2 gf·mm per side, more than the predicted net return margin. Reject that cut.

|Component and labeled mass each|Load path and likely failure|Design check, predicted, quasi-static 2D|
|---|---|---|
|4 × 0.732 g arms|1.6 mm flat sheets, rounded transitions and 2.4 mm toes, continuous in-plane perimeters. Toe snag and journal wear dominate.|Model each as 34 mm cantilever of depth 2.1 mm with assumed E = 2.3 GPa. 6FL/(th²) and 4FL³/(Eth³) give 1.74 MPa and 0.28 mm nominal, 3.47 MPa and 0.55 mm on two toes, 7.0 MPa and 1.12 mm for entire weight on one toe. A 0.48 N local bump predicts 13.9 MPa and 2.21 mm, a small 1.3× margin to an assumed 18 MPa screening limit. Deflection may cause contact first.|
|2 × 0.378 g hubs|1.6 mm, reinforced arc stops and bore. Edge cracks, wear and friction bind.|0.48 N on a 2 mm journal over one sheet gives 0.15 MPa projected bearing pressure. Stop and glue contact concentrations need inspection.|
|1 × 1.268 g spine|3.2 × 5.5 mm nominal bar, short cross-lap connections. Watch the inside shoulder and tenon bond.|At 0.48 N and 42 mm cantilever, gross solid section gives ≈1.25 MPa and 0.12 mm. Infill, notch and adhesive reduce stiffness.|
|1 × 0.995 g plate|12 × 36 × 2 mm with local pads. Center slot and layer peeling under screw preload are critical.|30 mm simply supported span at 0.48 N center force, conservative 4 × 2 mm effective strip gives ≈1.35 MPa and 0.044 mm. Check board clearance and looseness after cycling.|
|Ø2 carbon stock and fasteners|Smooth bearing, torsional tie, two projecting follower stubs. Splitting and debonding govern.|At 0.023 N on a 20 mm stub, 32FL/(πd³) ≈0.59 MPa. No supplier strength guarantee assumed. Inspect end fibers, prove every bond.|

PLA provides a stiff hook shape, accurate bores and repeatable ballast in one project. PETG would require new bore, creep and stiffness checks. TPU would add contact hysteresis and unintended compliance at the pawls. The thicker 2.0 and 2.4 mm alternatives increase in-plane bending stiffness by 25 and 50% for identical section profiles. No layer strength, friction coefficient, travel limit or 1,000-cycle life has been physically established.

## Contact simulation and findings

[Continuous world](g6_sim.py) · [shared input generator](../gripper-support/gripper-comparison-4-5-6/benchmark/cases.py) · [50 attempts](results/holdout.json) · [saved states](results/traces/) · [force checks](results/reactions.json). **Simulated, uncalibrated contact.** Seed 249617 uses the first ten of 100 shared rows per layout, 158 s with two workers. The 500-row [analytic screen](results/screen.json) resolves no dynamic successes. A dynamics expansion to 500 would take roughly 26 minutes at this throughput. Small per-layout samples leave wide intervals.

Independent pickup and placement errors are uniform in area inside a 16 mm disc, ±5° per Euler axis, ±16 mm in starting height. Surface friction varies 0.2–0.5, travel acceleration 0.5–2 m/s² and a ±0.15 mm slot offset affects stop angles. No snap or payload constraint. Free rigid bricks and aircraft, gravity, friction, two hinge groups and two gravity levers run continuously at 2 ms. Guard rim/struts, levers and hook collision profiles are simplified. Self-contact is masked, with separate CAD checks. No hinge clearance dynamics, rocker stand collision mesh, rotor wash, structural deformation, contact calibration or within-trial estimator drift. Force and torque are capped but commanded independently in world coordinates. The derivative and attitude gains are assumptions. Starting-height variation tests a descent-to-contact strategy. Blind fixed-height release remains untested.

1. Descend open at 0.12 m/s into flared guide ribs. After arrest, rest 0.43 s at 34% empty hover compensation. Rockers close pairs as the carrier lowers. Lift at 0.16 m/s with a payload compensation ramp. A >0.32 m/s ascent between 0.14 and 0.27 s can trigger one level re-entry at the same XY estimate. No direct hinge or brick feedback. Real velocity-estimation latency and false retries remain open.
2. Confirm lift in scoring by height >100 mm, relative displacement ≤6 mm and angle ≤8°. Move 420 mm toward −X using a quintic profile and brake. The transport gate allows ≤9 mm sampled excursion and ≤10° terminal error. Gross endpoint separation >40 mm is a distinct loss metric. Maximum sampled transport offset 4.23 mm, no gross losses on the selected route.
3. Descend at 0.08 m/s until nearly stalled for 0.24 s. Allow 0.42 s for settling with small translational and ±4° yaw excitation. Empty-hover compensation and a 3.5 mm commanded lowering over 0.15 s unload the hooks. Hold for the rest of 0.65 s. Creep up at 0.02 m/s for 0.25 s, then withdraw at 0.23 m/s. Gravity resets each pair.
4. Apply [repository classification](../../src/brixzle/engine/sim/trials.py) at the final frame, |x,z| ≤1 mm, |y| ≤2.5 mm and rotation ≤3°. Release requires >40 mm separation with both arms >22°. Withdrawal requires >100 mm rise. Complete success additionally rejects opening >18° before unloading and final support shift >2 mm. A transient impact can escape these gates. Maximum final support displacement 0.24 mm.

|Stage or layout|Count, all attempts in denominator|Wilson 95%|
|---|---:|---:|
|Pickup, transport, release and withdrawal each|49/50|89.5–99.6%|
|Seat and complete cycle each|44/50|76.2–94.4%|
|Foundation|8/10|49–94%|
|Normal stack|9/10|60–98%|
|Overhang 1|10/10|72–100%|
|Overhang 2|8/10|49–94%|
|Overhang 3|9/10|60–98%|

![Matched capture and failure map](results/capture.png)

* **Failure analysis.** Stack-007 stopped 3 mm high, arms still 16.35° and 9.17° open after retry. Foundation-002/008, overhang2-001/002 and overhang3-009 all unloaded while perched. Their pre-unload height errors were 2.83–4.88 mm. [Diagnostics](results/diagnostics.json) show at most 0.21° station lever reset error. In 39 cases an arm moved positively while the support contacts lay entirely beyond ±6 mm on one end, maximum 4.56°. Limited early opening does not prove secure seating.
* **Overtravel matters.** Before both arms reached 12°, the carrier went more than 3.5 mm below nominal target height 37 times, more than 5 mm 25 times and up to 7.95 mm once. At the deepest saved early frame per successful non-foundation lift, [39 sampled CAD checks](results/diagnostics.json) found no significant lower overlap. A [solver-step force observer](g6_reaction.py) replaying six examples nevertheless found a 0.764 N peak direct gripper-to-other contact in overhang2-008. Across those six, mean vertical force on the carried brick during translation was about 0.242 N. During unload vertical force briefly reached −0.233 N and lateral magnitude 0.451 N. Withdrawal net force was zero throughout those six examples. These short, solver-dependent peaks warrant a stroke stop and physical measurement. The angular slots cannot stop vertical overtravel. An [independent body-axis thrust review](results/benchmark/g6-stroke.json) also found direct contact with an earlier course in 6/8 deliberately selected deep descents, even after halving commanded stroke from 3.5 to 1.75 mm. That risk sample cannot estimate prevalence. A **physical carriage stop is mandatory on the inert bench**. There is no autonomous recommendation.
* [Sensitivity](results/sensitivity.json), seed 660652, separate samples per setting. 40 and 100 µN·m hinge drag gave 3/5 and 4/5 complete cycles, 0.94 N thrust cap and 1 ms step each gave 5/5. Small unpaired groups cannot rank settings. [Radius screen](results/screen.json) tests 24 directions at 0/5/10/16/20/25/30/35/40 mm. Rim entry passes 24/24 through 25 then 21/6/3. Target basin passes 24/24 through 20 then 18/6/4/0. These are approximate geometry filters. The largest successful random radii were 15.91 and 15.86 mm. The independent [interior](results/benchmark/g6-holdout.json) and [boundary](results/benchmark/g6-boundary.json) results were 10/10 and 7/10 with separate seeds.
* **Comparison with original tongs.** Approximately 4.38 g saved from 11.75 g, at the expense of lower gravity opening torque than the original ≈200 µN·m. The independent [paired transport benchmark](../gripper-support/gripper-comparison-4-5-6/benchmark/transport.py), seed 508912, requires <6 mm and <8° throughout and contact observed. Eased commands gave [G6 100/100](results/benchmark/g6-eased.json) and [G1 99/100](results/benchmark/g1-eased.json). Abrupt reversals gave [G6 74/100](results/benchmark/g6-carry.json) and [G1 51/100](results/benchmark/g1-carry.json). This is conditional transport, independent of station capture or release.

![Recorded pickup, transfer and overhang placement](sequence.png)

![Recorded missed pickup](failure.png)

**Next decision.** Test unloaded pivot return, then support one end and measure release stroke and force before printing the full station. A spontaneous unlock on a perched brick or any direct lower-course contact is a redesign trigger. A compliant vertical limiter with independent two-end seat confirmation is the most valuable redesign. Additional simulation seeds alone cannot resolve those physical uncertainties.
