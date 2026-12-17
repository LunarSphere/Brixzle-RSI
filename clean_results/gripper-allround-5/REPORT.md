# PRINT — G5 spring-return gripper, for bench investigation only

**Start with plates 2 and 1.** The gripper is light and demonstrated passive unloading on the original brick. Abrupt braking, dock closure and unloading too early are the main concerns. It missed the requested 95% reliability goal. Build the full station only after the return force and wing release pass by hand. Nothing was printed, weighed or flown. All dynamic outcomes below are **simulated, uncalibrated contact**. Static beam and force calculations are **predicted, quasi-static 2D**.

[Editable X2D project](print/gripper5.3mf) · [print guide](print/PRINT_GUIDE.md) · [buy list](SHOPPING_LIST.md) · [build](ASSEMBLY.md) · [bench tests](BENCH_PLAN.md) · [airborne CAD](gripper/) · [dock CAD](station/) · [evidence](results/validation.json) · [assembly video](gripper5-assembly.mp4) · [simulation replay](gripper5-simulation.mp4) · [manifest and commands](GRIPPER5_MANIFEST.md)

![Spring-return jaws under both wing peaks](assembly.png)

| Item | Result and basis |
|---|---|
| Principle | Opposed preloaded PLA leaf springs press on two carbon ties. The dock closes paired hooks. Gravity keeps the hooks engaged. Unloading releases them. |
| Gripper | [6.373 g assembled estimate](results/mass-budget.json), including 4.987 g from the slicer, 1.107 g catalog carbon and 0.28 g estimated nylon and CA |
| Brick | [Unmodified 22-allround](../22-allround/fable_allround-A.stl), 24.654 g from the family's solid model. Added mass zero. |
| Payload | 31.028 g without positioning deck, 33.728 g with 2.7 g deck. Corresponding margins to 40 g are 8.972 and 6.272 g |
| Moving parts | Ten airborne prints. Two pivoting pairs of jaws and two bending blades. Three purchased airborne hardware types plus CA. Dock adds two levers and one type of steel nut |
| Printing | [PLA Basic, 208.680 g in 10 h 07 min](print/slice-summary.json) including dock and calibration. About 35 min for coupon and airborne parts. [Station](results/mass-budget.json) 202.850 g printed and about 207.03 g installed with axle, four nuts and 1 g CA reserve |
| Assembly | Budget 45–75 min hands-on as a planning estimate, plus adhesive cure and qualification. No time study |
| Costs | [Hardware](SHOPPING_LIST.md) $7.86 initial, $15.84 with glue. Consumed $1.89 airborne hardware and $0.51 dock hardware. About $7.00 including filament and CA for the complete set |
| Pickup | [Standalone holdout](results/station.json) 86/100 first approach, 89/100 after tilt backoffs, 95% Wilson interval 81–94% for eventual pickup |
| Transport | [Cycles](results/validation.json) 15/17 passed the 6 mm relative-deviation gate. Two aborted for excessive excursions. With true thrust direction, the step profile failed nine of ten paired cycle probes. Use the sine profile on the test sled |
| Foundation and stack | 3/4 complete in each. Each of the three that reached its respective destination seated and cleared |
| Corbel reaches 1, 2, 3 | 3/4, 2/4 and 4/4 complete. Every arrival eventually seated in this small sample. Both overhang 2 arrivals needed unloading to finish seating |
| Release and withdrawal | 15/15 arrivals opened and cleared, Wilson 80–100%. No credit for failed approaches |
| Complete cycle | 15/20 final, Wilson 53–89%. Only 13/20, Wilson 43–82%, were seated before unloading under the reviewer’s criterion. An additional centered control passed in each of five layouts |
| Largest sampled successful radius | Pickup 15.96 mm, placement 15.70 mm in successful cycles. No guarantee for all directions at those radii |
| Main risk | Marginal station closing force, asymmetric closure, tilt and jerk, blade stiffness drift, axial play and adjacent lanes. Bench qualification and 1,000 cycles outstanding |

## Why a spring drives this design

[Hsiao et al., IEEE/ASME T-Mech 2022](https://doi.org/10.1109/TMECH.2022.3175649) motivates keeping stored-energy reset separate from weight-supported holding. The new cartridge puts the moving rod against a flat, replaceable printed leaf. Its working direction is tangent to the tie's mid-swing radius. This maintains leverage over the stroke and allows the spring to bend along long printed paths. The [G1 baseline](../gripper-allround/REPORT.md) supplies proven-in-simulation wing and station interfaces. G5 omits all four airborne steel weights, narrows jaws and hubs, shortens the tails, changes the spine and mount datum, and adds two off-axis blade sockets. A no-spring trial fails. The springs are essential.

| Alternative | Attraction | Reason for rejecting it |
|---|---|---|
| Normally closed snap over each peak | Potentially one print and zero hardware | Upward reset loads the seated wing. No demonstrated separation between retention and pull-off force |
| Long C-shaped TPU fingers with integral hinges | Few parts and forgiving contact | Low and poorly known stiffness moves the effective pivot under asymmetric loading. Creep and material hysteresis are difficult to budget within one course |
| Over-center PLA toggle | Holds without continuous spring bias | Unloading cannot cross the energy barrier on its own. [G2's latch studies](../gripper-allround-2/REPORT.md) also exposed reset force, bounce, weight and interference |
| Selected normally open spring return | Can keep the existing brick, separate the force-bearing pin from the spring and calibrate the replaceable wear part | More than four prints. The station and pivot alignment remain necessary |

PETG may improve toughness but changes force at equal thickness. TPU would need a different section and creep characterization. Choose PLA for the stiff, flat jaw paths and accurate bores, for the shallow-strain, easily measured flexure and for economical rigid station pieces. Avoid heat and long loaded storage. The [review of FFF fatigue studies](https://www.mdpi.com/2076-3417/13/2/904) discusses process sensitivity. No published fatigue curve was transferred to this part.

## Mechanical states and energy

```text
OPEN, 30°  →  guide ribs center the guard rings  →  LEVERS ENGAGE
   ↑                                                   ↓
RESET                                           landing work bends leaves
   ↑                                                   ↓
clear vertically                                CLOSED at dock
   ↑                                                   ↓
SPRINGS OPEN  ←  full unloading  ←  SEATED  ←  LOAD LOCKED on lift
                                      ↑         ↓
                                guide contact ← transit
```

1. Descend into the flared dock. The guarded airframe supplies alignment surfaces. The two weighted levers push separate tail stubs and the settling mass supplies work. Their free noses follow the stubs as the load transfers.
2. As the brick rises, each pair bears on both original wing peaks. Weight closes the jaws against their slot ends. The hooks positively support the wing. Friction affects capture and slip.
3. Lift clear, translate with gentle acceleration and brake. The destination uses the original chevrons and hooks. The contact rig continues down until vertical motion stalls, applies small position/yaw perturbations to settle, then reduces thrust to unload. It cannot identify support at both ends independently.
4. As the supported load drops below the return threshold, the leaves rotate the unloaded pairs apart. Withdraw vertically at full open. No upward pull or external release energy is required. A one-ended rest can unload one pair prematurely. Physical partial-support tests are mandatory.

## Static margins and component sizing

[Calculated values](results/mechanics.json) use [G5 CAD](print/gripper5.json) and [g5_analysis.py](g5_analysis.py). No finite-element or fatigue validation. Dimensions below are mm, forces N and moments N·mm. Use N/mm² for MPa.

- The blade is 39 × 2.4 × 0.60 with an inward paddle at the tip. Assumed printed E = 2,500 MPa. With I = b t³/12, k = 3EI/L³ = 0.00546 N/mm. The 8.73 mm radius sweeps 30°, giving 4.52 mm chord travel added to 3.00 mm preload. Force rises from 0.0164 to 0.0411 N. Spring torque per side rises from 0.138 to 0.346 N·mm. Two springs store an incremental 0.260 mJ from open to shut. The loaded 6 mm dock descent of an empty 46.1 g fixture offers an upper bound near 2.71 mJ before friction and ledge loads.
- Peak bending strain 1.5 t δ/L² = 0.445%, nominal stress 11.1 MPa. Assumed 20 MPa working limit gives 1.8× before notches and print defects. A 4.5 mm eccentric tip contact adds about 0.046 rad twist for guessed G = 900 MPa. Small-deflection theory is approximate at δ/L = 0.19. Watch the glue front, layer flaws and paddle root. A ±0.05 mm thickness error alone multiplies stiffness by 0.77 or 1.27. A 0.15 mm preload error shifts the open force by 5%. The model uses 5% motion loss and 5 µN·m pivot resistance. Actual hysteresis, creep, modulus and root clamping must be measured.
- Station nose prediction 2.51 gf. Using 2.4 gf, friction 0.5 at a 15° incline, a 14.5 mm stub arm and jaw gravity 0.083 N·mm, the modeled net closure margin is just 0.0095 N·mm. Return margin at the open stop is about 0.041 N·mm. The wedge-force estimate for landing is 0.216 N versus 0.452 N empty fixture weight. These budgets do not guarantee sliding through a tilted, one-sided contact.
- Wing-edge model with a 45° reaction gives 28 − (76 − 61.25 + 1.8) = 11.45 mm closing arm. Half the brick's 0.242 N supplies 1.385 N·mm per side, about four times the closed spring torque. The balanced unloading estimate is 0.042 N residual suspended load for both sides combined. After unloading the leaves do the release work. Check actual withdrawal reaction below 0.020 N on the bench.
- Estimated hover thrust 0.694 N, ideal magnitude at 2 m/s² lateral acceleration 0.708 N. [Bitcraze's Brushless datasheet](https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf) underlies the 37 g guarded mass and 1.177 N nominal ceiling used by G1. Those figures give an envelope, without wash or sag calibration. The [CAD estimate](print/gripper5.json) puts the carried assembly about 58 mm below the motor plane with nearly zero horizontal offset. The low suspended load increases roll and pitch inertia. [Independent airframe inertia and thrust sensitivity](../gripper-comparison-4-5-6/results/g5-eased.json) include the supported poses and masses.

| Member and load | Beam estimate | Fabrication and risk |
|---|---|---|
| Jaw at 34 mm, minimum representative depth 2.1, width 1.6 | Equal share 1.75 MPa and 0.26 mm. One jaw bearing all static weight or two at twice gravity gives 7.0 MPa and 1.03 mm. A lateral 0.049 N gives 0.36 mm | Flat profile keeps bending paths continuous. Inspect eyes and leg corners. Deflection and out-of-plane loading matter before nominal yielding |
| Hook at 8 mm and 0.242 N | 1.26 MPa and 0.009 mm for a 2.4 mm deep section | Do not thin the wing contact edge. Reject nicks |
| Hub shoulder under 0.12 N | 1.2 MPa and 0.008 mm for 1.5 × 1.6 section | Keep socket surround intact. Ties require smooth curved slots |
| Spine, 41 mm rear span, assumed effective E halved for sparse core | 0.15 MPa and 0.025 mm for an estimated 0.075 N rear reaction | Flat 4 mm print, intact walls around tenon. Inspect notch and glue line |
| Mount side, 15 mm span, 0.242 N | 1.81 MPa and 0.054 mm over a conservative 3 × 2 ligament | Flat bosses upward. Check peeling at boss roots and plate/tab alignment |
| Carbon | Solid 2 mm in five lengths. Rod stiffness is a model assumption. The stub check in the script is a square-section surrogate | Reject undersized or split ends and measure actual fit. Maintain clearance around moving joints |

![Blade deflection and rod contact](mechanism.png)

### Manufacturing alternatives

Pilot X2D plate results are recorded [here](results/first-pass/) and [reconciled here](results/mechanics.json). The pilots precede the hub correction. Force path and print profile were varied together. Width changes scale nominal in-plane stiffness linearly. These estimates assume the fixture can constrain the ties with the narrower eyes. The two wall paths and three top/bottom layers in the selected jaw leave little volume for an extra modifier around an eye.

| Pilot | Jaw and hub thickness, walls, gyroid | Printed g | Installed g | Relative jaw stiffness | Open return margin, N·mm |
|---|---|---:|---:|---:|---:|
| Light | 1.6, 2, 8% | 4.993 | 6.38 | 1 | 0.044 |
| Balanced | 2.0, 2, 15% | 5.617 | 7.01 | 1.25 | 0.023 |
| Reinforced | 2.4, 3, 25% | 6.450 | 7.86 | 1.50 | 0.001 |

Light saves roughly 0.63 g from balanced and 1.48 g from reinforced. The heavier jaws are stiffer and likely to wear more slowly, but gravity would nearly cancel the return torque. The light version keeps a nominal static stress margin and is the first coupon to try. Its physical reset, impact resistance and 1,000-cycle durability remain open.

## Clearance and placement limits

![Contact cuts](results/wing-sections.png)

[Solid intersection sweep](results/fit.json) on the supplied mesh covers the jaw rotation, blade bend, pickup, delivery and withdrawal. The station closes at −6 mm with open space under the wings. That same depth on a lower course produces up to **3.80 mm³** overlap per jaw at closed. The −4 mm destination path clears the original lower courses at sampled angles 0–30° in 5° steps. No detected interference with the fixed spring hub, opposite pair or end-to-end neighbors. The material below the dock differs from the lower course. No brick change means original-to-original stacking geometry is unchanged.

**A flush adjacent transverse lane blocks this design.** A brick centered at Y = +56 mm intersects the working jaw by about 4.18 mm³ at carry. Mirror the restriction on the other side. Build with both side lanes clear. This is a disqualifier for packed transverse walls, outside the five tested layouts. The sweep samples poses without calibration tolerances. It does not cover arbitrary paths or structural motion. The CAD check uses a simplified bent leaf and omits adhesive and screw heads. G1's guards, pitch and X hole pattern are retained. The nominal gap from brick top to foot is about 21 mm. Check actual guard, board, header and station fit before use.

## What the simulations establish

![Contact failures](results/failures.png)

**Simulated, uncalibrated contact.** [Station](results/station.json) and [complete-cycle traces](results/cycles/) use the unchanged family geometry and repository MuJoCo engine with independent rigid brick bodies. The station and carrier derive from G1. The arms and inertia come from final G5 CAD scaled to plate extrusion and catalog rod mass. The MuJoCo gripper is about 6.371 g, within 0.003 g of the assembled estimate because of meshing and the approximated leaf bend. The leaf torque follows the actual tie angle. Two free jaw pairs have hard travel limits approximated by solver stops. Penetration and a few degrees of stop overshoot can occur. Hubs and tails use conservative hulls, the internal leaf is modeled by a spring and joint friction, and the guard model uses cylinders and struts. Dock lever mass uses the G1 solid estimate with hardware. The [sliced lever](print/slice-summary.json) is 5.61 g before nuts versus 5.78 g estimated from G1 geometry. Check nose force directly.

- [Common samples](../gripper-comparison-4-5-6/benchmark/cases.py), seed 249617. A radius-uniform-area disc to 16 mm, independent yaw/roll/pitch commands ±5°, height ±16 mm, μ = 0.2–0.5, acceleration 0.5–2 m/s², tolerance ±0.15 mm mapped to equivalent preload. This tolerance approximation omits joint play. Z changes free approach distance. The controller detects stalls, removing the need to know absolute seated altitude. It does not simulate an uncorrected 16 mm press after impact.
- Station-only indices 50–69 per layout give 100 fresh drops into the dock. Tilt-triggered realignment before lift increased success from 86 to 89. In all 11 misses a jaw remained 8.4–14° from closed. Left/right gravity moments ±20% yielded 7/10 in each orientation versus 6/10 for those same ten balanced inputs. Too few to infer improvement. The [extra ballast probe](results/ballast.json) added one 0.73 g nut per lever in the outer pocket. It yielded 90/100 after backoffs but first approaches fell to 83/100. Retain the four-nut dock and measure both levers.
- Complete-cycle indices 33–36 per layout. The gripper starts open. Pickup requires a lift over 100 mm, hanging error under 6 mm and under 8°. The carrier translates and brakes with a free payload. At destination the world frame changes by a **common translation** keyed to the commanded drone position. The actual brick-to-drone offset, orientations, velocities, joint positions and rates carry over. No re-grasp, mesh alignment or scripted attachment. The controller tracks the sampled attitude until contact. Actual first-touch angles are logged separately. After settling and unloading, require seated classification, both pairs open above 20°, carrier departure over 100 mm and supporter origins within 2 mm of ideal. Also check the [reviewer’s stricter rule](../gripper-comparison-4-5-6/benchmark/score.py) before unloading. [Overhang 2 case 33](results/cycles/overhang2-33-1.0.json.gz) and [case 35](results/cycles/overhang2-35-1.0.json.gz) exceeded a 1.5 mm position norm or 2° angle in the logged `before` field. The other 13 eventual successes passed both limits.
- The full rig uses G1's bounded external Cartesian forces and attitude torques. It approximates a quadrotor. An independent [thrust-axis step test](../gripper-comparison-4-5-6/results/g5-carry.json) retained the tight deviation limits in 36/100, while a [smooth sinusoidal command](../gripper-comparison-4-5-6/results/g5-eased.json) passed 100/100. Both begin already holding. This is a strong reason to avoid abrupt reversal, independent of the less severe actuator approximation in the cycle test.
- In the [controls](results/validation.json), double stiffness or zero spring failed nominal pickup, half stiffness completed one cycle. In [the isolated pilot](results/first-pass/mujoco.log), removing the spring from a pre-engaged grip pulled the seated brick back up 56 mm. A separate [500-input static screen](results/screen.json) found no nominal mouth or force infeasibility, yet dynamic failures remained. The [map](results/capture.png) through 40 mm shows necessary geometric and force checks only. Half stiffness, doubled stiffness, unequal support, high pivot resistance and a 0.65 mm blade each violate at least one static check in some cases. This is not an observed capture envelope.
- Only four complete trials per layout, plus one centered control. The 95% Wilson limits for 3/4, 2/4 and 4/4 are 30–95%, 15–85% and 51–100%. Computational cost rises steeply with moving lower courses. Timing is recorded per case in [validation](results/validation.json). A large full-cycle sweep would not resolve unknown physical friction or stiffness. No comparable claim of improvement over G1 follows from these small numbers.

### Does constrained thrust change the recommendation?

Yes. Treat the gripper as sensitive to the command trajectory. In this follow-up the [review driver](../gripper-comparison-4-5-6/benchmark/tilt.py) redirects the bounded force along the actual carrier Z axis. Attitude torque steers this axis toward the requested acceleration and retains commanded yaw. This removes the independent destination roll and pitch targets. It still lacks motor allocation, rotor dynamics, estimator delay and air disturbance. Results are **simulated, uncalibrated contact**.

[Step](../gripper-comparison-4-5-6/results/g5-tilt.json) and [sine](results/eased-axis.json) use identical seed 390175 inputs. One centered and one disc draw per layout. Only transit changes. The [sine command](g5_ease.py) takes 0.752 s at matched peak acceleration and nominal travel. The abrupt 0.60 s command fails at 6.148 mm excursion on the centered pickup. The smooth command reduces it to 2.190 mm. Peak simulated tilt over the ten smoother cycles was 12.26° and peak thrust 0.7553 N. The maximum relative excursion was 3.455 mm.

| Thrust-axis command | Centered final / strict, of 5 | Disc final / strict, of 5 |
|---|---:|---:|
| Step and reverse | 0 / 0 | 1 / 0 |
| Sinusoidal acceleration | 5 / 5 | 5 / 3 |

Centered cases share the same transit. They add coverage of destinations, without five independent transport samples. On the five disc cases, smooth strict performance is 3/5 with a 95% Wilson interval of 23–88%. The foundation and stack cases started unloading with vertical errors of 3.8 and 4.1 mm. Seating completed during release. Change the bench test to require proper seating first, then verify that deliberate braking leaves enough alignment margin. The replay below depicts the original Cartesian-force runs. The diagnostic leaves the archived controller and projects unchanged.

![Actual trajectory replay](sequence.png)

The first physical decision is whether the leaf can reset both sides without making station closure marginal. Then test an uneven first touch, lower-wing clearance and braking. If either pair opens early, or a pivot shifts enough to unseat a tip, stop and revise. The release has no separate two-contact interlock.
