# Gripper 4B • Keep the existing G4 ramp for bench work

**Keep the rectangular G4 brick, original fork and handed ramps. Test the settling motion on an inert fixture.** G4 improved stack Z from 0.9833 to 0.9914. It completed 353/400 matched cycles with the motion, including 84/100 on the stack. The tapered 4B scored 0.9512 and completed 309/400, including 70/100 on the stack. Neither meets the 95% cycle target. Results are **simulated, uncalibrated contact**. Neither the hardware nor the controller has been tested on a vehicle.

**Recommended comparison build** · [G4 ramp slice](results/control/sliced.3mf) · [G4 editable project](../gripper-allround-4/pickup-study/print/gripper4-ramp.3mf) · [G4 print and fit instructions](../gripper-allround-4/pickup-study/print/PRINT_GUIDE.md) · [G4 bench plan](../gripper-allround-4/BENCH_PLAN.md)

**Experimental 4B** · [Assembly video](assembly.mp4) · [Successful stack and missed reach](cycles.mp4) · [4B sliced X2D file](sliced.3mf) · [Editable project](gripper4b.3mf) · [Parts and mass](SHOPPING_LIST.md) · [Assembly](ASSEMBLY.md) · [Unpowered checks](BENCH_PLAN.md) · [CAD and reproduction](GRIPPER_MANIFEST.md)

## Allround stacking decision

Use only the full running-bond seat to assess allround's stacking regression. The original [22-allround record](../README.md) scored capture over error boxes. The [later four-quarter score](../../docs/decisions.md#z-on-four-quarters-the-stack-and-overhangs-1-2-and-3-issue-222) combines stack and three reaches. Those reaches remain separate diagnostics here. The historical numbers are not used as a baseline. All three bricks use the same current 16 mm grid definition, with equal weight for nominal and worst-corner release.

|Brick|Nominal stack Z|Worst corner Z|Stack Z|Change from stock|Decision|
|---|---:|---:|---:|---:|---|
|[Stock](results/stock/grid.json)|0.9829|0.9837|0.9833|—|Reference|
|[Rectangular G4](results/g4/grid.json)|0.9829|1.0000|0.9914|+0.82%|Preferred|
|[Tapered 4B](results/stack-only/grid.json)|0.9187|0.9837|0.9512|−3.26%|Within 5%, benefit insufficient|

The cutoff is 0.9833 × 0.95 = **0.934135**. The 4B change falls in the 2–5% band. Its [nominal map](results/stack-only/map-full.png) contains five jammed fine-cell equivalents of 123, compared with one of 117 on [stock](results/stock/map-full.png). Both scored 0.9837 at the corner. The thinner fork saved about 0.15 g in the airborne assembly and improved some loaded releases. Its pickup loss and lower completion rate against the best control do not justify the stacking regression. No brick reached Z = 1 across both releases.

[Stacking score, jams, seating rates and diagnostic reach maps](results/STACKING.md) · [4B stack-only rerun](results/stack-only/grid.json)

## Which system worked best?

Each entry is the number of complete first attempts out of 100 on a given layout. The overall interval is a two-sided 95% Wilson interval. The [main panel](results/confirm/CYCLES.md) and [additional control](results/control/summary.json) provide individual intervals and counts. The last row was selected after seeing the main comparison. It uses the same matched inputs and needs independent confirmation.

|System|Stack|Reach 1|Reach 2|Reach 3|Overall|95% interval|
|---|---:|---:|---:|---:|---:|---:|
|G4 flat|12|15|14|16|14.25%|11.2–18.0%|
|G4 ramp|61|72|81|74|72.00%|67.4–76.2%|
|4B tapered slots and tuned motion|70|84|79|76|77.25%|72.9–81.1%|
|G4 ramp with 4B settling motion|84|86|96|87|88.25%|84.7–91.0%|

**Pickup and seating move in opposite directions.** The revised G4 ramp lifted 361 bricks. It missed 68 seats before unload and re-lifted five seated bricks. The 4B system lifted only 320. Of those, 309 completed and 11 missed the seat before unload. The remaining 80 attempts failed to lift, five with a high approach endpoint and 75 after descending. These are observed endpoint classes. A low descent alone does not prove all four toes entered. No transport losses were recorded at the brake checkpoint. [Matched outcomes](results/confirm/paired.json) give 69 gains and 48 losses for 4B versus the revised G4 ramp.

**The motion matters more than the flare in this comparison.** A [targeted crossover](results/isolate/summary.json) tested the same nominal commands on both designs. At 5 mm placement error, the unmodified ramp control passed 8 of 16 bearings and 4B passed 9. Adding a lateral oscillation to 4B raised that to 16. At 16 mm pickup error the ramp passed 16, the 4B geometry with that same command passed 12, and the tuned 4B command passed 11. These rings were chosen to explain the observed maps. They cannot estimate an area success rate.

In the [additional control](results/control/control-pairs.json), applying only the settling motion to the G4 ramp gained 66 cases and lost one. It retained the same pickup, transport, braking and destination approach observations in every pair. Five failed to seat before unloading and three re-lifted. The [sensitivity table](results/SENSITIVITY.md) shows the strongest descriptive split on the standard ramp at friction 0.35, with 163/189 below and 125/211 at or above it. With settling these groups passed 167/189 and 186/211. Friction varies alongside all other errors. The model does not establish that shaking a real unsupported reach is safe or effective.

## Pickup and release capture

![Two independent sets of samples through 40 mm](results/maps/capture.png)

The [level maps](results/maps/summary.json) sample the centre and 16 bearings at each [radius](results/maps/ring-passes.json), fixed friction 0.35, no build offset or timing jitter. Pickup ends after lift. Loaded release starts from an independent level carry state, then transports, brakes, seats across a two-brick support, unloads and withdraws. Both G4 release maps coincide because the stationary receiver no longer participates. The 4B run completed at every 16 mm release bearing but missed five pickups on that ring. None of the systems meets a general 16 mm, all-direction guarantee. The dots are isolated samples. Do not interpolate a solid working disc through them.

## Mechanism and limits

The [four independent screens and iteration history](ITERATIONS.md) explain the tradeoff. A tapered side opening and thinner bridge leave 3.3 mm of level longitudinal allowance and 3.2 mm to the inner slot edge, **predicted, quasi-static 2D**. Most of the initial misalignment must still be removed by the ground guides. The ramp assists engagement, but the zero nominal push pilot completed only 10/20. Retain a guided 6.4 mm slide each way and unload by 4 mm. The crest holds the brick without a dedicated actuator or electrical input to the gripper. The extra settling command costs carrier movement and is a complication. Vertical-only operation was not achieved.

The [4B toolpath audit](audit.json) estimates a 4.095 g assembly with adhesive and fasteners, a 23.693 g cleaned brick and 30.489 g including Lighthouse. The CAD removes 0.521 g from stock at equal density. The [G4 ramp reference slice](results/control/audit.json) estimates 4.246 g assembled and 30.771 g including Lighthouse. Both satisfy the planned mass limits on these estimates. Both use four airborne prints. Weigh the actual parts before drawing physical conclusions.

The [mixed geometry check](verification.json) found no positive volume overlap in ideal seats in any of the four layouts with stock, G4 or 4B above or below. Sampled fork motion cleared the 4B courses. The adjacent +Y row interfered by 10.18 mm³. Leave open space along both sides. Stock supports may fit, but a stock brick cannot be lifted through absent slots. The mixed check is geometric only. Mixed stacks were not dynamically qualified.

## What the trials measure

The [matched panel](results/confirm/summary.json) uses seed 484195, with separate area-uniform pickup and destination positions within a 16 mm disc. [Base draws](../gripper-comparison-4-5-6/benchmark/cases.py) include independent ±16 mm height, ±5° yaw, pitch and roll, friction 0.2–0.5, ±0.15 mm fork offset and 0.5–2 m/s² braking scale. [Additional draws](cycles4b.py) vary horizontal stiffness from 0.15 to 0.65 N/m, unload from 3 to 5 mm, and placement duration by ±15%. [Pickup perturbations](../gripper-allround-4/pickup-study/study.py) change forces, timing and damping with the same draws for each system. The placement tilt input is a brief lateral disturbance during the last 70 ms of approach. It does not impose an exact release attitude.

The two free bodies interact in MuJoCo at 2 ms steps. The carrier's thrust follows body Z. Pickup starts 88 mm above the station with the sampled error added. A lift requires under 6 mm suspension error and brick height over 160 mm. Carry and brake precede the second hang check. An initially seated brick must be within 1.5 mm and 2° before unloading. It must stay within those limits at the end, with over 30 mm separation error from the loaded pose and over 100 mm carrier withdrawal. An earlier failed gate counts even if the brick lands later. The 4B settling input is a 40 mN lateral sinusoid at 4 Hz from 0.90 to 1.65 s of settling, truncated by the varied settle duration. It is simulated carrier effort. No flight commands were run.

The gripped trials fix lower courses in their ideal poses. They do not detect damage to a lower brick, guard flex, deck collision, creep, wear, aerodynamic disturbances or actual sensing of load transfer. The independent stacking grids use the repository's free-body drop rigs. Loaded placement rates and grid Z answer different questions. The [bench plan](BENCH_PLAN.md) therefore checks support motion and tilted re-lift explicitly.
