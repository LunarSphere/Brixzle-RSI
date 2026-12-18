# Gripper 4 • What does 16 mm of positioning error do to pickup?

**Bench-test the sloped station with a gentle, force-limited slide. Keep the fork and brick unchanged.** The most damaging condition was trying to hold a wrong horizontal position while the station was trying to center the carrier. A forward approach error was especially costly on the original flat station. Better positioning alone left failed pickups. This is a pickup improvement, with no change to the original [REDESIGN decision](../REPORT.md) for autonomous placement and release.

[Watch the revised G4 pickup (24 s)](gripper4-ramp.mp4) · [Experimental X2D project](print/gripper4-ramp.3mf) · [Print and install](print/PRINT_GUIDE.md) · [Paired results](results/diagnostics.json) · [Reproduction and all run records](REPRODUCE.md)

![Paired pickup attempts for original fork, proposed supports and stiff XY hold](results/pickup.png)

## Video guide

The [revised station replay](gripper4-ramp.mp4) shows the sloped supports, guard contact and a cutaway of the fork entering the keyed wing. At **00:14**, compare two runs of trial 56 with the same 15.3 mm forward and 2.1 mm lateral error. Only XY stiffness changes. At **00:19**, watch the brick lift on the left and stay in the station on the right. Both cases use the revised hardware. This is simulated, uncalibrated contact. The [original G4 film](../gripper4-simulation.mp4) uses the flat station.

## What failed

A 7.2 mm long keyway around a 1.8 mm thick toe only permits **±2.7 mm** residual error along the brick at level entry. Four toes must pass, and only 1.8 mm separates the tip from the inside edge of the notch. The aircraft can start 16 mm away only if the station removes most of that error. The [original CAD and clearances](../REPORT.md#independent-geometry-audit) explain why enlarging the slots further would reduce the lifting ledge.

The primary evidence here is **simulated, uncalibrated contact**. The carrier and brick are free bodies. Thrust follows the tilted body axis. Each comparison uses the same starting poses, friction and tolerance within each seed. Counts refer to a first attempt ending after lift. No automatic retries, perfect alignment, or attachment joint. The following [100 disc trials](results/confirm/summary.json) use guard spokes derived from the reference mesh.

|Change to flat station's starting error, with lateral velocity damping only|Lifted / 100|95% Wilson interval|
|---|---:|---:|
|All sampled errors|87|79–92%|
|Remove X error|90|83–94%|
|Remove Y error|88|80–93%|
|Remove both X and Y error|91|84–95%|

- **Direction matters.** +X is the insertion direction. The original recovered 47/48 starts on the −X side and 40/52 on the +X side. Eliminating XY fixed 12 cases while losing 8 previously good ones. A net four gains alone is weak evidence. Centering cannot fix a short slide, pitching onto the wing or friction during take-up.
- **Stiffness matters more in this model.** On the ramp, soft XY feedback at 0.4 N/m lifted 97/100. At 2 N/m it lifted 34/100, losing 63 matched cases. With 16 mm of residual position error these terms can request 6.4 or 32 mN, respectively. The intentional forward push is only 17 mN. A position error can oppose the push or drive the tips into the brick too early. These are effective stiffnesses in a simplified model. Firmware gains were not evaluated.
- The red marks in the plot indicate failed pickups with the carrier still above its loaded reference height at the end of descent. This diagnostic uses simulated pose data. No onboard detector was modeled. Six of the flat station's 13 misses and 35 of the stiff ramp's 66 had this signature. The remaining misses include incomplete travel and climbing back out during the push.

![Replayed carrier coordinates for two failed pickups and their successful counterparts](results/traces/traces.png)

[Recorded contacts](results/traces/contacts.json) show two ways to fail. In trial 56 the stiff controller leaves the carrier 3.90 mm high, with multiple toes already against the brick before the push. The soft controller instead bears on three guard spokes and reaches −3.92 mm at the end of the slide. In trial 65 the original carrier reaches its ledges but ends the push 1.89 mm short of the nominal loaded X. It retreats and leaves the brick behind. These are selected examples. The oscillations are a reason to measure actual guard flex and damping.

## Which change helped?

These [fresh matched trials](results/compliance/summary.json) give every alternative the **same 0.4 N/m XY hold**, including a persistent horizontal localization bias. The disc samples area uniformly inside radius 16 mm. The circle samples random bearings at exactly 16 mm on a separate seed. Neither uses independently sampled ±16 mm on each axis.

|Station and motion|Inside 16 mm, lifted / 100|At 16 mm, lifted / 100|
|---|---:|---:|
|Original flat station, original motion|71 (62–79%)|37 (28–47%)|
|Sloped supports, revised motion|96 (90–98%)|97 (92–99%)|
|Sloped supports, varied force and timing|93 (86–97%)|87 (79–92%)|
|Same varied commands, no XY position feedback during contact|91 (84–95%)|98 (93–99%)|

The first row differs from the earlier 87/100 baseline because both the controller and sample changed. On the exact circle, only 6 of 47 initial +X errors succeeded on flat supports with the original motion. On ramps, 45 of those same 47 succeeded. The table's nominal ramp reached the observed 95% objective, but the spread under command variation rules out treating this as a reliable 16 mm guarantee.

[Isolating the mechanical change](results/isolate/summary.json) on the same disc inputs gave 69/100 for the rearward aim alone and 66/100 for the complete revised motion on flat supports. Changing only those supports gave 96/100, recovering 31 cases and losing one. On an already built flat receiver, a gentler slide (14 mN forward, 12 mN down, 0.96 s after the new aim) gave 87/100, falling to 70/100 under variation. It is a useful test before reprinting.

With XY position feedback disabled throughout contact, [another paired comparison](results/confirm/summary.json) gave 87 flat versus 89 ramp on the disc and 92 versus 96 at its edge. With varied commands the disc results were 56 versus 93. The gain from the station depends on controller behavior. A [yaw study](results/heading/summary.json) with soft XY feedback gave 96/100 targeting zero yaw, 98/100 targeting the initial yaw in ±5°, and 97/100 with the biased heading and one tenth of the yaw torque command. There is little evidence here for prioritizing yaw over lateral compliance.

## The proposed motion and hardware

Only the four ground ledges change. The contact surface falls 0.32 mm per mm toward +X (17.7°), so a nominal 6.4 mm forward motion also lowers the carrier 2.05 mm. The end stops, guide mouths, frame, nest, brick and 4.25 g assembled fork are unchanged. The [estimated carried payload](../results/mass-budget.json) remains 30.77 g with the positioning deck.

1. Aim **9 mm farther toward −X** than the old slot-centered approach. That puts the initial carrier center at X −15.4 mm relative to its loaded reference, before error. It leaves more room for a positive approach error. A −16 mm error can now put the center 31.4 mm behind the loaded position, so check the back of the funnel for misses.
2. Let the guides center during descent. The model starts 88 mm above the loaded pose, commands 110 mN below weight compensation for 2.60 s and adds a 4 mN rearward bias after 0.60 s. Vertical and lateral damping are active. The carrier may start sliding before the timed push at low friction.
3. Push gently along +X against the **physical stop** for 0.85 s with 17 mN forward and 35 mN net down at zero velocity. No 6.4 mm position change is commanded to a precision endpoint. The actual usable channel is about 7.4 mm including guide play. A light push is still required. An exploratory [height-corrected ramp without the push](results/struts/summary.json) lifted only 13/30 versus 27/30 with it.
4. Take up slack for 0.24 s at 66 mN above empty weight, then climb over 1.35 s with loaded weight compensation, holding the current XY at take-up. A missed pickup can send the empty carrier up. An instrumented bench jig should abort on a high or one-sided stop. The simulated sequences have no such rescue.

**Predicted, quasi-static 2D.** With slope s, push F and downforce D, the tangential drive is (F+sD)/√(1+s²) and normal load is (D−sF)/√(1+s²). At the nominal push that gives 26.9 mN drive against up to 14.1 mN friction at μ = 0.5. Flat supports give 17 against 17.5 mN. This explains the slope choice, but ignores multi-point binding, tilt, friction at other walls and bevels, and motion of the carrier.

## Final control check

A [last independent set](results/staged/summary.json) retained the sampled ±5° yaw target throughout, with errors in the commands as well. I tested whether to retain a soft XY hold during descent and switch it off for the push and slack take-up. All variants retain lateral velocity damping.

|Ramp feedback during guide contact|Inside 16 mm, lifted / 100|At 16 mm, lifted / 100|
|---|---:|---:|
|Soft throughout, varied commands|88 (80–93%)|86 (78–91%)|
|Position feedback off throughout, varied commands|91 (84–95%)|90 (83–94%)|
|Soft then off, varied commands|88 (80–93%)|85 (77–91%)|
|Soft then off, nominal commands|95 (89–98%)|91 (84–95%)|

**Do not add a timed gain switch on this evidence.** The small differences between free and soft approaches are uncertain. Start by testing passive centering with velocity damping throughout contact. Prioritize checking for high contact before take-up and measuring breakaway force across all four struts. A future mechanical option is a shallow landing pocket that delays forward travel until the guards reach the ledges. It needs an escape path on a missed landing and has not been modeled here.

## Limits and sensitivity

- The [short simulator](pickup.py) uses [G4's clipped brick and carrier](../g4_sim.py), [body-axis thrust driver](../../gripper-comparison-4-5-6/benchmark/tilt.py), the sliced 23.83 g keyed brick, 4.25 g fork with fasteners and adhesive, and a guarded 39.7 g carrier including the deck. Thrust is capped at 1.177 N, torque at 6 mN·m in pitch and roll and 1.5 mN·m in yaw. The final series peaked at 1.098 N and 19.5° tilt. The ±5° input limits initial attitude error only. No motor lag, wind, integral control, structural compliance or state-estimation dynamics. Aircraft control still needs validation.
- Disc error is uniform by area. The separate circle uses random bearings. Both are relative to the chosen aim. Height error ±16 mm and roll, pitch and yaw ±5° are independent uniform starting errors. The height perturbation shifts the start only. Pitch and roll evolve with thrust, and yaw normally recovers toward zero unless a biased setpoint is specified. Horizontal feedback uses the same erroneous world reference in each phase. When XY feedback is off, velocity damping and the commanded push remain active.
- One shared friction coefficient is drawn uniformly from 0.20–0.50. A shared signed ±0.15 mm offset moves the fork collision pieces outward or inward according to their local X and Y signs. This simplified assembly error omits independent per-part warp. The thrust and contact parameters are assumptions. All confidence intervals are two-sided Wilson 95% marginal intervals for simulated samples. They exclude model uncertainty.
- [Command variation](study.py) adds independent uniform offsets to downward approach force (±20 mN), rearward bias (±3 mN), forward push (±4 mN), slide downforce (±15 mN), velocity damping (1 ±0.15 N·s/m), initial straight descent (±0.12 s), whole approach (±0.20 s) and push time (±0.15 s). This can briefly make the lighter flat alternative's commanded downforce negative. Within a trial the offsets are fixed. These assumed sensitivity ranges have no noise calibration. The lift criterion is brick reference height above 160 mm and carry offset below 6 mm after the climb.
- [The first approximation](results/validation/summary.json) used cylindrical guards and centered capsule struts. It gave 99/100 revised nominal and 95/100 varied, versus [78/100 original](results/control/summary.json). Directly clipping the supplied [guard triangles](../../gripper-allround/ref/SOURCE.md) showed that the real contact patches are displaced. At nominal entry, first-contact heights span −3.73 to −2.18 mm across the four new ledges compared with −4.20 to −4.04 mm on flat supports. Expect rocking. [Level snapshots](results/geometry/) found no volumetric intersection of the fork with the keyed brick at 85 sampled poses per station. This does not certify clearance under tilt.
- The main results above use [three convex strips per outer spoke](struts.py) extracted from the reference STL, retaining the cylindrical guard envelopes. The tabled counts supersede the capsule predictions. An alternative 0.24 slope with height offsets gave 91/100 on the confirmation disc versus 89 with the simpler 0.32 slope and free XY. Two more successes do not justify four distinct saddle positions. The unadjusted **0.32** slope is the only printed variant supplied. A [1 ms rerun](results/timestep/summary.json) of the soft ramp check gave 95 instead of 97 at 2 ms, three gains and five losses. The solver contact constant also changes from 4 to 3 ms. Individual trajectories are sensitive.
- A coarse level scan at μ = 0.35 and zero dimensional offset used the earlier capsule model. It is exploratory only. The two sweeps also differ in XY lift reference. [Original](results/baseline/summary.json) and [ramp](results/edge/summary.json) counts are below. The nonmonotonic variation rules out a hard capture radius.

|Radius in mm|0|5|10|16|20|25|30|35|40|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|Bearings|1|16|16|16|16|16|16|16|16|
|Original lifts|1|16|12|12|15|14|13|13|8|
|Ramp lifts|1|16|15|15|16|16|15|11|9|

## Bench decision

Use a nonpowered mock-up with the reference guard shape, scales, calipers and a compliant counterbalance. Do not use a flying aircraft. First do the [fork and keyed brick tests](../BENCH_PLAN.md). If those pass, the four replacement supports cost about **$0.96 in PLA and 2 h 16 min on plate 5**. See [print and install](print/PRINT_GUIDE.md). Keep the frame fixed and the brick free to move.

1. Mark X −6.4 and 0 mm on the station relative to the carrier's registered center. Level the four toes to 0.25 mm. Verify that the struts, rather than the rotor discs or thin outer rims, carry the load. Reject rocking, snagging, a guide top hit or contact between any moving propeller envelope and a guide. Do not glue until a loaded and unloaded cycle clears.
2. Counterbalance the template so the test loads are net loads. Check on a scale, allowing about 11.2 g-force down during descent and 3.6 g-force on the slide. A 1.7 g hanging test mass over a low-friction pulley approximates the 17 mN forward push. Measure breakaway in both directions and subtract pulley drag. A simple hand slide can check geometry, but cannot establish those forces.
3. Start centered and repeat ten times. Then test eight compass directions at 16 mm, three repetitions each. Use ±11.3 mm on both axes for diagonals. Include the bad +X direction first, then the −X funnel edge. Offset the start height by ±16 mm and vary starting tilt and yaw up to ±5° on follow-up runs. Do not steer a missed attempt back into place.
4. Record which toes pass, residual pitch, brick shift before lift, actual push force, stop reached, strut rub and whether the fork retains the brick 50 mm above padding for 10 s. The proposed screen requires ten centered passes, at least 23/24 offset passes, less than 1 mm brick shift before lift, no jam, drop or rim strike. A miss merits inspection even when the count passes. Repeat the worst direction and test smooth and rough surfaces. This screen does not validate a reliability percentage.
5. Stop on high contact, partial engagement, visible damage or binding. Check absolute strut locations and ledge heights before changing the fork. Re-run [the separate unload and overhang checks](../BENCH_PLAN.md) after a successful pickup test. The reverse release stroke still needs a seated brick and open sides. No new release or full-cycle rate is claimed.
