# REDESIGN — G4 fixed keyway fork

**Build the fork and one keyed brick for an unpowered release test. Defer the complete receiver until that test passes.** The station worked with independent force and torque control. The same settings missed even a centered pickup when thrust followed actual tilt. A partly seated brick can also leave with the fork. With revised control, only [14 of 20 fresh body-axis trials](#body-axis-control-test) completed. The simplest useful experiment costs about 29 g of PLA. The design needs its own upper brick and space on both sides of the row.

[Open the X2D project](print/gripper4.3mf) · [Print guide](print/PRINT_GUIDE.md) · [Shopping list](SHOPPING_LIST.md) · [Assembly](ASSEMBLY.md) · [Bench procedure](BENCH_PLAN.md) · [Carrier CAD](gripper/) · [Brick](brick/) · [Station](station/) · [Results](results/rates.json) · [Assembly animation](gripper4-assembly.mp4) · [Sim replay](gripper4-simulation.mp4) · [Reproduction](GRIPPER4_MANIFEST.md)

![The proposed airborne assembly with the keyed brick](assembly.png)

|Decision item|Value and basis|
|---|---|
|Mechanism|Two rigid U-shaped forks, four inward toes, common spine and mount. Friction is secondary to geometric support. Zero powered or articulated gripper parts.|
|Mass|[Calculated](results/mass-budget.json) from actual slicer toolpaths plus hardware allowances. 3.95 g PLA → **4.25 g assembled**. Original 24.65 g solid CAD. Keyed 24.27 g solid CAD, **23.83 g sliced** after support deduction.|
|Payload and reserve|28.07 g plus optional 2.70 g deck → **30.77 g**. Reserve 11.93 g without deck or 9.23 g with it, at 40 g.|
|Build|4 airborne prints, 10 station prints, one modified brick, one gauge. PLA only. Two fastener types plus CA, no cuts.|
|Consumption and time|[Studio](print/slice-summary.json) 190.40 g total, 10 h 21 min 51 s, including coupon and support. Allow 20–40 min for fitting and assembly plus adhesive cure, a planning estimate.|
|Cost|[US listing check](SHOPPING_LIST.md) $4.58 initial hardware and glue, ~$0.70 airborne consumed, ~$5.01 consumed including station, brick, gauge and PLA.|
|Pickup / transport|499/500 and 499/500 unconditional. All 499 lifted samples remained captured at brake.|
|Foundation / stack / reaches 1–3|83, 76, 84, 85, 86 strict successes per 100 attempts.|
|Separation / withdrawal|471/500 separated and reached withdrawal height. Only 414/500 seated **before** release and stayed seated with clear withdrawal.|
|Complete cycle|414/500, **82.8%**. Wilson 95% interval 79.2–85.9%. All rates here use the optimistic independent-force model, **simulated, uncalibrated contact**. No retries.|
|Positioning|[Fresh sample](results/failures.json) includes a successful 15.999 mm destination radius. A separate level +Y check completed at 20 mm. Neither establishes an all-direction guarantee.|
|Risk and decision|Test slot clearance, tip stiffness, adhesive strength, actual guard-ledges, release drag, uneven contact, re-lift on tilted seats and 1,000 cycles. None has been tested physically.|

## Why this fork

[Whitney's insertion study](https://doi.org/10.1115/1.3149634) motivates checking mating forces and geometric access together. The earlier [G3 investigation](../gripper-allround-3/REPORT.md) found that flexure stiffness defeated wide lead-ins. This design uses the guard rails on the ground to center the whole vehicle. Its cutouts only need to accept the short residual movement. It is independent of the “gripper 4” nickname for the earlier plain-bore variant.

- **Two long rods through the existing body** require fine angular registration over the entire bore and cross the lower wing. Reject even though a free wire is very light.
- **A broad blade through one elevated side** has no second lateral support across the center of mass and needs a captured channel or an opposing brace. That restores the insertion and retention problem.
- **A yaw-driven bayonet** can carry load positively, but brings opposite ends across the edge slots in opposite directions, applies yaw to the half-supported joint and needs an additional swept corridor. Reject for the first build.
- **Four fixed toes at two existing peaks** can move together along X. Load engages the inverted V. After all weight has transferred, a vertical 4 mm lost motion puts the tips in an open channel and a 6.4 mm reverse translation aligns all four openings. Withdrawal resets the mechanism with no spring. The drone supplies the translational work. No latch distinguishes a tilted jam from complete seating.

### Independent geometry audit

[Mesh intersections](results/geometry.json) use the actual supplied STL and exported parts. The original body measures 115.70 × 56 × 67.837 mm with centroid (1.076, 0, 30.205) mm. The [family](../../src/brixzle/families/fable_allround/family.py) specifies 58 mm along X and an 11 mm course. The fork seats at X −8 and +50. Four 7.2 × 5.4 mm **edge** keyways, each 6.4 mm before a peak, move the centroid to (0.861, 0, 29.833) mm. They remove 311 mm³ of wing, leaving the central hooks, valleys and primary V unchanged. They can reduce capture on the outer lip. No material was added.

![Old and new section clearances](results/sections.png)

- At X −25.8 and +32.2 mm, each old 1.2 mm wire passes through 2.802 mm³ of a lower wing in a registered stack. Before trimming, a 1.6 mm bore's 4.04 mm tube intersects by 4.150 mm³. The actual G3 7.6 mm horn profile would overlap by 33.24 mm³ before trimming. A 12 mm entrance with the same 1.4 mm radial wall intersects the lower original wing by 29.39 mm³ and a copy of its own horn by 9.25 mm³. The larger opening removes more interior material. Importantly, both **trimmed G3 brick exports** show zero nominal brick-to-brick overlap at X offsets 0 and ±58. Their wire interference remains.
- All four stock/keyed upper and lower combinations show zero nominal overlap at those offsets. A sampled 5 mm final diagonal insertion, 4 mm unload, 6.4 mm reverse and vertical extraction clear the target, same-course back brick, registered lower and staggered lower neighbors. The two-sided slot clearance is ±2.7 mm in X. A 1.8 mm inward error reaches the notch root. For a level 1.8 mm plate, skin gap 9 mm, tip height 2 mm, the approximate vertical window is 1.9–6.1 mm. Prefer 4 mm. Uncorrected yaw of 5° moves the far station about 4.2 mm in Y, enough to bind. The passive funnel and unloaded motion must actually work.
- **A same-course adjacent row at Y ±56 mm is incompatible.** Up to 18.59 mm³ penetration per side. Keep both sides open throughout the operation. Other swept placements or taller neighbors require separate checks. The minimum nominal vertical separation between the lowest guard mesh and brick peak at unload is 11.43 mm. The assembly and station parts have zero internal overlap on the CAD check. Nominal station/brick overlap 0.0056 mm³ disappears after a 0.1 mm lift, consistent with the rounded nest mesh. These samples do not guarantee continuous clearance at arbitrary attitudes.

## Load path and manufacturing choice

All section values below are **predicted, quasi-static 2D**. [Calculations](g4_math.py) and [inputs and results](results/mechanics.json) use N and mm. The cleaned brick supplies 0.234 N. Its 8.86 mm lever from the near crest divides this into about 0.198 N near and 0.036 N far, halved left and right. Gravity supplies centering as an offset tine raises the brick up the underside ramp. On the 40° transverse slopes, tan(40°) ≈ 0.84 exceeds the evaluated friction range. More friction can still jam a multi-contact seating operation.

|Section|Geometry and print direction|0.24 N local bending stress / movement|Design concern|
|---|---|---|---|
|Two flat fork toes per bridge|1.8 mm plate, 2 mm vertical, 1.53 mm normal, 6 mm arm|2.04 MPa / 0.018 mm|Gusseted heel and wear at the crest. Keep supports off the seat.|
|Half bridge|3.8 deep × 1.8 wide, 30 mm, flat|1.66 MPa / 0.146 mm|Square lap and local slot ligament, adhesive peel.|
|Spine|5.6 deep × 2.8, 48 mm long-side bound, flat|0.79 MPa / 0.12 mm|Side load, bending beside tab and thin slot ends.|
|Mount|10 wide × 1.8, 15 mm half span, bosses up|0.67 MPa / 0.031 mm|Clamp damage, slot corners and bond pullout.|

The [PLA Basic technical sheet](https://store.bblcdn.eu/s8/default/073e722a4aa44f7cbfdc419d597475cc/Bambu_PLA_Basic_Technical_Data_Sheet.pdf#page=2) lists 1.24 g/cm³ and XY bending modulus 2,750 MPa. Studio uses 1.26 g/cm³. The model discounts stiffness to 1,800 MPa as an assumption for printed sections. For a point-loaded cantilever, stress = 6FL/(bh²) and deflection = 4FL³/(Ebh³). The table uses full gross sections as a screen, excluding local stress concentrations. At one corner, 0.24 N represents nearly all the weight. An isolated 0.72 N impact proxy is approximately three times static. No impact velocity or lifetime is inferred. At the central bridge lap the residual 1.8 mm ligament alone could see ~7.4 MPa under a 0.24 N one-sided load, or ~22 MPa under a 0.72 N single-toe shock before notch factors. That shock needs load transfer through the glued flanks and can break a poor joint. The 7.5 mm tab's two 1.75 mm high bonded faces average ~0.027 MPa shear at 0.72 N if both fully engage. Peel, layer defects and adhesive compatibility need testing.

|Sliced [variant](results/configs.json)|Fork thickness / spine thickness|Loops / gyroid|Air PLA + hardware|Finger stress with −0.15 mm dimensions, assumed 1.5× concentration, 0.72 N|Decision|
|---|---|---|---:|---:|---|
|Light|1.4 / 2.4 mm|2 / 10%|3.49 g|19.47 MPa|Reject. Thin heel exceeds screening limit.|
|Balanced|1.8 / 2.8 mm|3 / 15%|4.25 g|11.73 MPa|Keep for bench work.|
|Reinforced|2.4 / 3.2 mm|4 / 25%|5.22 g|5.82 MPa|Stiffest, over gripper target.|

The 15 MPa heel screening limit is an engineering assumption, roughly half the sheet's weaker-direction 31 MPa tensile strength. It does not qualify the assembly for impact. Balanced saves 0.97 g over reinforced. At 0.72 N the three bridge deflections are 0.56, 0.44 and 0.33 mm. In-plane PLA paths give predictable stiffness and one material change-free build. PETG may improve impact resistance but its deflection, creep and bonding would require recalibration. TPU would compromise fork indexing. The triangular reinforcements concentrate material at the heels, tab and bridge root. The open plate geometry avoids unsupported closed shells, extra purchased rods or heavy solid modifiers. All three have the same assembly complexity. [Layer plots](print/slice/toolpaths.png) show toolpaths through the tips, lap ends and annular bosses. The full selected airborne CAD at 1.24 g/cm³ is 4.17 g versus 3.95 g sliced.

### Transport and forces

- [Bitcraze](https://www.bitcraze.io/products/crazyflie-2-1-brushless/) lists 37 g guarded. The [stock rating](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf#page=2) is 40 g and the [Lighthouse deck](https://www.bitcraze.io/documentation/hardware/lighthouse_deck/lighthouse_deck-datasheet.pdf) adds 2.7 g. The calculated payload is 0.92 mm forward of the mount centerline, 56.58 mm below the motor plane. See [inertia tensor and masses](results/mass-budget.json). No dangling joint, but slack and roll remain possible.
- With the [existing gripper simulator](../gripper-allround/sim.py) thrust limit 1.177 N, 67.77 g suspended system weight leaves about 0.51 N nominal vertical reserve. A quarter-weight lateral cap gives ~0.166 N per axis in hover. A 2 m/s² move requires ~0.136 N. At the station the modeled slide uses 0.035 N against ≤0.009 N simple Coulomb drag at 0.018 N normal load and μ 0.5. Work over 7.4 mm is 0.259 mJ. Pressing harder on the ledges can defeat that margin. The unloaded target is zero rubbing force in the open slot. Residual full-weight drag could reach 0.117 N before geometric binding. Do not pull a jammed assembly upward.
- Tipping bounds without positive engagement are g times distance to the support edge divided by vertical separation from the mass center. Minimum fore/aft bound ~2.79 m/s², transverse ~7.68 m/s². At 5° pitch gravity adds an equivalent ~0.86 m/s². A 2 m/s² brake in the adverse X direction can erase the fore/aft margin. The simulated transfer is along Y. Bench-test both axes and start at 1 m/s² or less on a hand rig. No aerodynamic or swing qualification.

## Dynamic evidence and limitations

[Common seed 249617](../gripper-comparison-4-5-6/benchmark/cases.py) gives 100 first attempts per layout. Both approaches independently sample a 16 mm **radial disc**, ±16 mm height and independent ±5° roll, pitch and yaw. Coulomb friction varies 0.2–0.5, fork spacing bias ±0.15 mm per side and traverse acceleration 0.5–2 m/s². The [controller](g4_sim.py) applies bounded forces and moments to a free guarded carrier. The brick is another free body with clipped family collision pieces, gravity, inertia and MuJoCo soft contacts. No weld, grasp constraint, snapped alignment or direct applied force on the brick. It uses [Brixzle's layouts](../../src/brixzle/engine/sim/trials.py), 2 ms steps, 4 ms contact time constant and collision approximations for guards and the rigid fork. The visual mount is outside the working region. Elastic bending and adhesive are assessed separately. The main runs hold the preceding structure fixed, which favors the design on overhangs.

The carrier begins 88 mm above carry height plus the sampled vertical bias, centered over the displaced keyways plus XY error. It levels actively. First descend with net 0.14 N for 0.6 s, then add −0.022 N along X for another 2 s. Slide toward +X for 0.52 s at reduced preload, take up slack and climb 190 mm. A cubic move covers 236 mm across Y, brakes and approaches at the destination bias. Switch to lateral damping, low yaw stiffness and 0.09 N downward net force for 1.8 s. With empty mass feedforward, descend another 4 mm relative to the carrier, back out 6.4 mm and climb 132 mm. The support reaction must accomplish alignment. The timing is open-loop, so unload proceeds even after a missed seat. Grasp checks only terminate failed trials early.

This is a **simulated, uncalibrated contact** bench model. It uses position/velocity gains 12 N/m and 1.2 N·s/m, with independently directed forces and attitude torques at the carrier. The gains, damping, direct lateral authority, inertial velocity and precise short relative moves are optimistic. A real quadrotor couples thrust to tilt. Position corrections can be worse with estimator drift, battery sag, rotor wash, guard deformation and controller latency. Height error changes approach height, not an additional independent ±16 mm error on each 4 mm unload command. The sampled attitude is an approach disturbance, not held against the landing guides. The 0.15 mm bias offsets fork collision pieces and does not model all printed shape errors.

|100 attempts each|Lift|After brake|Seated before unload|Separated|Withdrew|Strict cycle and Wilson 95%|
|---|---:|---:|---:|---:|---:|---|
|Foundation|100|100|83|98|98|83 (74.5–89.1%)|
|Stack|100|100|76|97|97|76 (66.8–83.3%)|
|Reach 1|100|100|84|91|91|84 (75.6–89.9%)|
|Reach 2|99|99|85|93|93|85 (76.7–90.7%)|
|Reach 3|100|100|86|92|92|86 (77.9–91.5%)|

[All intervals](results/rates.json) · [Trial endpoints](results/trials.jsonl) · [Failure counts](results/failures.json) · [Run settings](results/parameters.json)

Lift and brake require relative offset below 6 mm, with at least 160 mm lift. Separation means a relative offset above 30 mm and withdrawal adds more than 100 mm clearance over nominal carrier height. These tests alone **do not establish a clean release**. Strict cycles also require translation within 1.5 mm and angle within 2° before unload and after withdrawal. Pickup 99.8% (98.9–100.0%), withdrawal 94.2% (91.8–95.9%), clean seated cycle 82.8%. Of 86 failures, one missed at the station, 28 did not separate, 40 separated but ended displaced and 17 seated only after release. No retry was simulated. Fixed geometry needs no reset actuation. Repeated station returns and wear are untested.

![Capture and destination failure map](results/capture.png)

The solitary lift miss was reach 2 row 69. The carrier finished the slide 5.0 mm **above** nominal carry height. Reach 1 row 6 ended separated but 3.34 mm and 5.23° out. On the 250 lower-friction samples 234 cycles passed versus 180 on the upper half. This is a correlation, not a controlled friction experiment. [Two active-support probes](results/active.json) on the separate tuning seed reproduced both a pass (reach 1) and a failed reach 3 that carried the brick 111 mm away from its seat. Maximum final lower-course displacement was 0.002 and 0.064 mm respectively. Two probes cannot establish stability.

[Secondary +Y check](results/axis.json), level at μ 0.35, succeeded at 0, 5, 10, 16 and 20 mm. At 25, 30, 35 and 40 mm no complete cycle passed. [Guide-mouth geometry](results/mouth.json) alone fits all 72 level azimuths at 16 and 20 mm even with 5° yaw. The sparse ribs allow some approaches outside those bounding planes, and contact can still fail inside them. On [tuning probes](results/sensitivity.json) one favorable approach tolerated reverse travel 4 and 9.5 mm, slack 2 and 6 mm, 5% extra brick mass and 25% less thrust independently. A failed reach recovered with a lateral dither but longer dwell did not fix it. On a [separate paired set](results/paired.json) seed 449305, standard and 0.035 N dither both gave 11/12 on reach 1. No demonstrated improvement. Keep the baseline.

The [weight-locked reference](../gripper-allround/REPORT.md) releases vertically on the stock brick. The fork's measured advantage is airborne material reduction. Different simulations cannot establish better reliability. For a fair comparison use the [independent review](../gripper-comparison-4-5-6/COMPARISON.md). For the next fork iteration prioritize a passive escape path that cannot lift a partly seated brick again. No hardware run, print, fatigue test or flight took place.

### Manufacturing review

Studio recorded no plate warnings. See [the tagged shell layers](print/slice/shells.png) and [their location and interpretation](print/PRINT_GUIDE.md#what-the-shell-flags-mean-here). The relevant closures are inside the spine and the center of the brick, away from the keyways. Confirm physical bonding and joint clearance before loading the article. Re-slice locally to review the profile's tool-change parser messages.

### Body-axis control test

The [comparison controller](../gripper-comparison-4-5-6/benchmark/tilt.py) rotates actual thrust with the body Z axis and applies limited moments to follow requested acceleration. On a [centered foundation pilot](results/tilt-pilot.jsonl), the original approach stopped at −2.04 mm and the slide ended at −1.10 mm rather than the intended −4.0 mm. The tilt needed to move horizontally changes the outboard toe heights. During take-up the drone rose 9.43 mm above nominal carry while the brick stayed on the receiver. This invalidates any inference that the 499/500 pickups with independent applied forces transfer to flight.

A control-only experiment reduced the lateral bias from 22 to 2 mN, slide from 35 to 12 mN, landing force from 140 to 80 mN, preload from 18 to 4 mN and velocity damping from 1.2 to 0.7 N·s/m. With this setting [five centered cycles](results/tilt.jsonl) completed. In one off-center trial per layout at seed 390175, only three lifted and only reach 2 completed. The foundation and stack jammed about 4.4 mm short. Reaches 1 and 3 missed pickup. The new preload equals the weight of only ~0.41 g. A real contact controller would need a very small force error. A passive ground shuttle that moves the nest horizontally after the carrier lands is a more credible next step than relying on that precision. These probes did not change the frozen 500-row benchmark.

A second control setting used a 4 mN X bias, 22 mN slide, 18 mN preload, 110 mN landing load, 1.0 N·s/m damping and a three-cycle 35 mN Y oscillation at 4 Hz during settling. All [five centered and five offset pilots](results/tilt-dither.jsonl) completed, but the result did not generalize. On a fresh paired seed 476204 with four cases per layout, [low preload](results/tilt-check.json) gave 6/20 pickups and 3/20 cycles. [Revised forces and oscillation](results/tilt-dither-check.json) gave **14/20 pickups and 14/20 cycles** (Wilson 95% 48.1–85.5%). The transfer itself required up to 14.7° actual tilt, outside the 5° approach-error window. Four failed carriers sat high already before the slide and two failed during or after it. [The rows](results/tilt-dither-check.jsonl) record both positions. The revised sequence is the better of the two for a bench trial. The multiple changes confound attribution to dither and the lower structures still remain fixed. This evidence reinforces the redesign decision.
