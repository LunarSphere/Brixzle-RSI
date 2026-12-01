# Decisions

Choices made where an issue or the docs left something open, each with its reason. One section per issue, in the order the work merged.

- Add to this file in the same PR that makes the choice.
- A decision the maintainer made on an issue is linked from here, not repeated.
- A choice here can be reversed in a later PR; say so in that PR and update the entry.

## #13 Scorer and diagnoser (PR #45)

- **A target's overall score is the smaller of its placement and pickup scores.**
  A design has to do both, and R11 and R12 use the same box score, so the weaker task caps the target.
- **A failed clean-release check scores pickup 0 at every target.**
  The score is the largest box in which every trial succeeds. The release does not depend on the box, so if it fails, no such box exists.
- **The release check runs once per design, not once per target.**
  It is the same trial for every box. `box_search(..., release=False)` lets the scorer run it once.
- **Failure counts are counts of the drops the bisection ran, not rates.**
  Bisection samples scales unevenly, so a rate over those drops would mean nothing. The report says so in its `flags`.
- **Limiting failures are kept per course.**
  They are the failing drops at the smallest failing scale at or above that course's score, with their contact traces. Each row names its course and scale, so a reader can tell which course caps the target.
- **The predictor's failure class is recorded but marked untrusted (`class_trusted: false`).**
  `docs/predictor-validation.md` shows that it confuses jammed with wrong valley and has no falls. Classes and traces come from the sim.
- **Sim-only scoring for `Solid3D` families is left to #51.**
  The review found that the scorer always runs the predictor, so it cannot score a `Solid3D` family (the decision on #18 says those are scored by the sim only). #13 asks for the baseline's report, which is Prismatic, so the fix is a separate issue.

## #14 End tune

Numbers are for A/B V0 on the mean box, seed 0, on macOS arm64 (simulated, uncalibrated contact). Each comes from the `tune.json` of the run directory named with it. The section sits here, out of date order, so that it does not collide with the section another open PR adds at the end of the file.

- **Result: the tuned A/B scores 0.781 against 0.719 untuned, in 175.5 s.**
  `runs/tune-20261112T012144551435Z-ab-mean/`: 13 candidates scored of 18 tried, search 151.9 s, held-out check 23.5 s. Only U moved, from 25 to 26.4 mm. Both held-out scores also went from 0.719 to 0.781.
- **The tune raises the target box only, and can lower another.**
  The scorer on the tuned design (`runs/report-20261112T012155641634Z-ab/`, seed 0) gives 0.781, 0.344 and 0.281 on the mean, p95 and worst boxes. The untuned scores were 0.719, 0.375 and 0.281 (`runs/report-20261111T191022016036Z-ab/`, not produced in this session). So p95 dropped by one bisection step. The tune does not check the other boxes; a run tunes for its own target.
- **There is no aerial-assembly NSGA-III run to compare the time with.**
  The issue asks for that run's config and directory. At aerial-assembly `fc4f724`, `brixzle/runs/` holds only `v0-bridge`, `v0-ring` and `v0-wall`, with no optimiser history or timing. The config `brixzle/configs/nsga-ab.json` asks for a population of 35 over up to 40 generations, so up to 1,400 evaluations against 13 here. The only time on record is the 45–90 minutes per family in this repo's `CLAUDE.md`, which is for the whole old process, not a measured optimiser run.
- **Stage 1 on the predictor is gone, so every family is tuned the same way.**
  The issue was rescoped on 2026-11-11 to one short tune at the end. The earlier comment that routed `Prismatic` families through the predictor no longer applies, and `Solid3D` families need no special case.
- **The variables are scaled to 0–1, and the search starts with a step of 10 % of each range.**
  Py-BOBYQA uses one trust-region radius for every variable, and A/B's ranges run from 0.5 mm (clearance) to 35° (theta).
- **n + 1 interpolation points, the fewest Py-BOBYQA allows.**
  A/B has 12 bounded parameters, so the first model costs 13 candidates. A full quadratic would need 91.
- **A candidate that cannot be built, or breaks a rule, is not simulated.**
  It gets a fixed objective (1.0 and 0.5) worse than any score, since a score is never below 0. On A/B, 5 of the 18 candidates broke a rule (`R11.nest_cone`, `R5.capture_x`, `R4.seated_play`, `R13.bore_wall`) and cost about 4 s each for the solids, not about 20 s.
- **The first probes are scored side by side.**
  The search starts by stepping each parameter once, and those candidates don't depend on each other. Scored in 6 processes, A/B's 12 probes took 42 s of wall-clock (`runs/tune-20261112T010919892394Z-ab-mean/`: search 313.6 s, 21 scored, solver converged). One after another, the same 12 took 130 s of sim time alone, plus rule checks that run did not time (`runs/tune-20261112T005631361934Z-ab-mean/`, made before this change: search 410.7 s, stopped by the 420 s cap with 19 scored).
- **Patience: stop after 4 scored candidates in a row with no gain, counted after the first probes.**
  In `runs/tune-20261112T010919892394Z-ab-mean/` the 12 candidates scored after the probes took 251 s and none beat the U probe. With patience the search took 151.9 s and gave the same design.
- **The score's tolerance stays at the scorer's 0.05.**
  The box scale moves in steps of 1/32, so a probe that changes the capture edge a little shows no gain. A finer tolerance (0.0125) was tried in `runs/tune-20261112T011724313282Z-ab-mean/`: 0.742 to 0.797 on that finer scale, in 461.5 s against 382.1 s for the same code at 0.05. At the scorer's tolerance that tuned design is still 0.781, so the finer scale bought nothing the scorer sees.
- **Most of A/B's parameters do not move the score at all.**
  Stepping H0, gutter, gutter_flat, tip_chamfer, tooth_taper or mouth_chamfer by 10 % of its range left the score at 0.719. Only U raised it, and tooth_L lowered it (0.688). The limiting failure is a wrong valley on course 0 in every scored candidate, which the capture-limit analysis (#56) also found at the zone's X edge. This is a finding for the critic: on A/B the box is capped by the zone's width, which is a shape question more than a tuning one.
- **The held-out check uses the next seed's interior points at friction 0.2 and 0.5.**
  The search runs at the trial's default friction (0.35) and seed. The corners and face centres of the box are the same for every seed, so a new seed alone changes only 4 of the 19 points; the friction ends are what make the check held out. A tuned design is kept only if neither score got worse. The four box searches run side by side.
- **The time of the rule check counts.**
  Building the solids for the rules takes about 4 s a candidate on A/B, so it is inside each candidate's `seconds` and inside the wall-clock cap.
- **Known cost, not fixed here: every box search starts its own worker processes.**
  A candidate takes about 20 s on A/B however it is run. A pool that outlives one design would cut that for the tune and for the scorer, and needs its own issue.

## #46 Placement only; pickup deferred

The maintainer answered the issue's open question on 2026-11-11: bricks do not have to keep the large pickup openings. They only have to be grippable, which is #50.

- **A task that was not scored is absent from the report, not null.**
  `report.json` gains `tasks`, the list of tasks it scored. `targets`, `score` and the counts hold only those tasks, and `overall` is the smallest of their scores. The schema version goes from 1 to 2, because a reader must now check `tasks` before it looks for `pickup`.
- **A task that is not scored is not run.**
  With placement only, the pickup predictor, sim, release check and cross-check are skipped, which is where the time goes. On A/B the report took 55.7 s with placement only (`runs/report-20261111T185545672167Z-ab`) against 174.1 s with both tasks (`runs/report-20261106T170808361622Z-ab`); simulated, uncalibrated contact.
- **Deferral is data: `status: deferred` in `docs/requirements.yaml`.**
  The design agent reads the requirements as data, so a note in the prose would not reach it. `status` is optional and defaults to `active`. `docs/requirements.md` lists the deferred requirements with the reason, and a test keeps the two files in step.
- **R12's wording is unchanged.**
  Only its status changed. Its text and "R12 in detail" describe the pickup trial as built, and they will be revisited with the gripper (#24).

## #51 Sim-only report for Solid3D families

The section sits here, out of date order, so that it does not collide with sections other open PRs add elsewhere in the file.

- **`report.json` gains `predictor: {used, reason}`, and the schema version goes from 2 to 3.**
  Every report has the key, so a reader never has to infer a sim-only report from what is missing. A/B's report keeps every key and value it had; it gains `predictor: {"used": true, "reason": null}`.
- **A sim-only report leaves the predictor's results out; it does not null them.**
  A target holds `box` and `sim` only. `disagreements` is empty, `disagreement_counts` and `class_mismatches` are `{}`, and `labels` names the sim alone. This follows #46, where a task that was not scored is absent, not null.
- **The predictor is skipped by geometry type, not by trying it.**
  `predictor_skip_reason(family)` is set for any `Solid3D` family, including one that gives a `section`. The decision on #18 (2026-11-06) says those are scored by the sim only, and `docs/predictor-validation.md` says the predictor is only sound for `Prismatic` families.
- **The flag about the predictor's failure class is dropped from a sim-only report.**
  There is no predicted class to distrust. A flag naming the skip and its reason takes its place.
- **A run that raises removes its run directory.**
  Results are now written only after every stage has run (the release check used to be written early), so the directory is empty or holds partial files when something raises. It is this call's own new directory, so nothing earlier can be lost.
- **Evidence.**
  `uv run python -m brixzle.engine.report --family pyramid --seed 0` wrote `runs/report-20261112T012938315613Z-pyramid/`: the dummy pyramid scores 0 on all three boxes (jams at the aim; simulated, uncalibrated contact), in 12.1 s. It is a contract-test dummy, so the score says nothing about a design. The A/B report after the change is `runs/report-20261112T012959361342Z-ab/` (0.719, 0.375 and 0.281; 56.1 s). Against `runs/report-20261111T191022016036Z-ab/` from before it, only `predictor`, `schema_version` and `timing` differ.

## #47 Quick random check

- **The poses come from one Latin hypercube in four dimensions: X, Z, θ and the course.**
  The issue allows Sobol or a Latin hypercube. 40 is not a power of two, so a Sobol sequence would lose its balance. A Latin hypercube puts exactly one pose in each of the 40 equal slices of every axis.
- **40 drops in total, 20 on each course.**
  The issue asks for 40 poses and both courses, and its binomial numbers assume 40 drops. The fourth dimension of the hypercube picks the course, so the split is exact and each course still covers the box evenly.
- **Poses are judged in order, and the check stops at the 9th failure in that order.**
  The verdict and the drops in `check.json` are then the same for any number of worker processes.
- **One process by default.**
  Measured on A/B V0 on 2026-11-11: the 40 drops of the mean box took 5.2 s in one process and 8.6 s on 4 workers, because each worker takes several seconds to start (`runs/check-20261111T191401341107Z-ab-mean`, `runs/check-20261111T191303900392Z-ab-mean`).
- **Only failing drops keep their contact traces.**
  The design agent needs the traces of the failures. Leaving out the seated ones keeps `check.json` small.
- **A non-finite sim result is a failure called `unstable`.**
  A design whose simulation blows up should go back to the design agent with that reason. It should not stop the loop, and NaN is never written to JSON.
- **The poses use the same mapping as the box search, at scale 1.**
  X is about the aim, Z is the release height above the minimum clearance, and θ is pitch (`box_search.pose_sample`). The error model is otherwise ideal, as it is for the score.

## #48 Full sim map on a fitted grid

All numbers here are simulated, uncalibrated contact, on A/B V0 with the mean target box.

- **Three slices through the aim, on both courses, each fitted on its own.**
  The issue asks for X–Z, X–θ and Z–θ slices around the aim. Each slice holds the third coordinate at the aim: zero pitch, the box's centre height, or zero X offset.
- **For fitting, "red" means any cell that did not seat.**
  Jammed and wrong valley stop an edge growing just as fell does. What matters to the fit is where the green zone ends.
- **Cells are U/25 in X, U/5 in Z and 2° in θ.**
  X is the measured error and where the capture edges and jam bands are, so it keeps the old map's 1 mm at U = 25 mm. Z and θ are coarser because A/B's outcomes barely change along them.
- **Release height stops at 1 U and pitch at ±10°, and an edge still green there is marked `limit`.**
  The issue says to grow an edge "until it is red". On A/B the green zone still reached 2 U and ±15°, the largest values tried, on every slice (`runs/map-20261111T193029503482Z-ab-mean`: 4,734 drops, 169 s on 4 workers, 104 MB of traces). Growing those axes further only spends drops. The worst target box is 7.2 mm and 0.4°, so the limits are still far outside it. In X every edge closes on red.
- **The target box wins over a limit.**
  If a box is wider than a limit, the grid covers the box. The guardrail comes first.
- **An override is either a zoom or a change of grid settings, and both need a reason.**
  A zoom is an extra grid, so it cannot shrink a fitted slice inside the target box. Both kinds are listed in `overrides` in `map.json`.
- **A failing cell is "inside the green zone" if the zone lies on both sides of it along its row and its column, or along one of them when the other has no green at all.**
  That keeps holes and bands that cut across the zone, and leaves out a ragged capture edge (green above and below, but only on one side). A grid edge marked `limit` counts as green, because the zone runs on past it.
- **Every drop's contact trace is kept, in `drops.json.gz` with floats rounded to 4 decimals.**
  The issue asks for every trace. As plain JSON the first map's traces took 104 MB; rounded and compressed, the fitted map's take 1.8 MB (`runs/map-20261111T193806246752Z-ab-mean`).
- **Six worker processes by default.**
  The same 1,254-drop map took 48.8 s on 4 workers, 40.1 s on 6 and 37.8 s on 8 (`runs/map-20261111T193311241213Z-ab-mean`, `…193402487600Z…`, `…193451515332Z…`). The grids are identical for any count.
- **The fixed-grid comparison uses the same rows and cell sizes, with X spanning ±30 mm.**
  The old grid had no Z or θ axis, so the Z–θ slice counts as it is.
- **The map refuses a design that failed the quick check, unless the caller says otherwise.**
  The issue says the map runs only for designs that pass. The command line has `--even-if-check-fails` for looking at a baseline.

## #49 Jam analysis inside the green zone

Numbers are from A/B V0's mean-box analysis, `runs/map-20261111T200204588290Z-ab-mean/jam_analysis.json` (sim: simulated, uncalibrated contact; mechanism: predicted, quasi-static 2D). They were measured on macOS arm64. Contact details differ between platforms: on the Linux CI runner the seated brick's most loaded point carried 7.4% of the weight, and the hand-picked edge jam below came out as a 3D effect.

- **A "seed" is a small seeded shift of the pose: up to 5% of a map cell on each axis.**
  The sim gives the same result for the same pose, so re-running a pose unchanged tests nothing. A shift that small asks whether the failure survives noise, without moving off a thin band.
- **A cell is repeatable if it fails at least two thirds of the seeds at some friction coefficient.**
  A design has to seat at every friction, so a failure that is reliable at one of them is real. A/B's one repeatable cell fails 2 of 3 seeds at μ 0.3 and none at 0.2, 0.4 or 0.5, so an overall rate (17%) would have hidden it.
- **The 5% force threshold applies to a site, after merging.**
  The issue's step 1 puts it on each contact. A seated A/B brick touches at 193 points, and the most loaded one carries 3.0% of its weight (`seated_reference`), so a per-point threshold would leave a seated face with no contacts at all.
- **Contacts are flattened to X–Z before they are merged, and the Y share is measured on the merged sites.**
  A/B's faces lean across Y (its V gutter), so every contact on them has a Y force, and mirror-image contacts cancel. Measured raw, a clean seat has 22% of its force along Y, more than the real jam (15%). Measured on merged sites, the seat has 1%.
- **"A large share" along Y is more than a quarter.**
  A/B's in-plane jam at its +X capture edge has 10% on macOS arm64 (the pose of test `test_an_ab_jam_at_the_capture_edge_is_reduced_and_its_faces_named`), and its 2D reduction is sound. A quarter leaves room above that.
- **A brick resting out of plane is also a 3D effect: more than 1 mm in Y, or rolled or yawed more than 2°.**
  The issue only names the force share. A/B's repeatable jam ends rolled 5.5° and 2.2 mm off its plane with a Y share of only 15%, so the share alone would have sent a clearly 3D jam into the 2D analysis.
- **A leaning face gets more friction in plane: `mu_scale`.**
  Two mirror-image contacts press harder than their in-plane resultant shows. The holding-set test scales each site's friction by the summed normal force over its in-plane part (1.00 to 1.07 on a seated A/B brick).
- **Among holding sets of the same size, the one the sim loads most is reported,** with a count of the alternatives.
  The smallest set is not always unique, and the sim's forces are the best hint about which one is acting.
- **`needs_friction` separates a friction jam from a stable rest.**
  If the set's normal forces alone balance gravity, steeper faces or less friction will not free the brick; the geometry has to change. A wrong valley is the usual case.
- **A 3D-effect band still lists its named contact sites.**
  The reduction stops, as the issue says, but the critic still needs to see what touches what.
- **Face names are built from the geometry:** the part, corner or face, its angle and which way it faces, whether it is a guide face, and its end points in the section frame.
  The family interface has no names for faces, and the names have to work for a brick the design agent has just invented.
- **`jam_analysis.json` is written into the map's run directory and never overwrites one.**
  The issue asks for it "beside the map". A second analysis of the same map needs a new map run.
- **Capture limits are left to #56.**
  This issue covers the failures inside the green zone. What stops capture at the zone's edge needs the same reduction on the first failing cell past each edge.

## #56 Capture-limit analysis

Numbers are from `runs/map-20261111T201408241278Z-ab-mean/jam_analysis.json`, A/B V0 on the mean box, measured on macOS arm64 (sim: simulated, uncalibrated contact; mechanism: predicted, quasi-static 2D).

- **A limit is taken in the row through the aim, from the green band that holds the aim.**
  That is the row the target box is centred on. A stray green cell further out does not move the limit.
- **Only the X edges are analysed.**
  X is the measured error and the axis the zone is too narrow on. In release height and pitch A/B's zone runs past the map's limits, so there is no edge to explain.
- **A capture limit is not re-run with seeds.**
  The edge is by definition where the outcome changes, so a small shift of the pose would flip it and say nothing. It is dropped once at each friction instead. On A/B all eight limits give the same outcome at μ 0.2, 0.3, 0.4 and 0.5.
- **If the aim itself fails, there is one entry, at the aim.**
  There is then no band to have edges.
- **The X–Z and X–θ slices both report their limits, even where they nearly coincide.**
  Their rows through the aim differ only in release height (5 mm against 3.1 mm on A/B's mean box). Reporting both keeps the rule simple, and it costs eight drops.

## #50 R10 grippable

The maintainer reviewed the R10 wording on 2026-11-11 and changed the mass sentence: the combined mass of the brick and the gripper must not be more than 35 g. The rest of the text in `docs/requirements.md` and `docs/requirements.yaml` is as the issue proposed it.

- **`pickup(p, part)` keeps its name and returns a tuple of `GripFeature(kind, x_mm, z_mm, size_mm, outline=None)`.**
  The issue asks for "a list of generic grip features (type, position, size)". `Bore` and `PickupFeatures` are gone. Keeping the field name avoids touching every family and the `Family` contract for no gain.
- **`kind` is free text, with one reserved meaning: `"bore"`.**
  A bore is a round hole straight through Y that the builders cut, as before. Every other kind is already in the family's geometry. A fixed list of kinds would stop the design agent from offering a feature nobody thought of, which is the point of dropping the fork.
- **A bore carries its hole diameter, not a tine diameter and a clearance.**
  Those two belong to a gripper. A/B's bores are still 2.6 mm (`fork_d + 2 * fork_clearance`), so its solid, mass and collision are unchanged.
- **The loop's R10 rules are `R10.grippable` (features − 1) and `R10.within_payload` (35 g − brick mass − gripper allowance).**
  They state the first two sentences of the wording as margins. The contract also fails a family with no grip feature.
- **The gripper counts as 5 g until it is designed (`RuleSettings.gripper_allowance`).**
  R10 limits the brick and the gripper together, but the gripper comes after the brick (#24). The 5 g is a guess, not a measurement: the fork model in `engine/sim/fork.py` gives 3.3 g (pyramid), 4.1 g (A/B) and 4.6 g (wedge) at each family's defaults (predicted from its PLA box model, computed in this session, not weighed), rounded up. #24 replaces it with the real gripper's mass.
- **R9 is still the tighter mass rule.**
  R9 caps a brick at 25 g, which leaves 10 g of the payload for the gripper. So `R10.within_payload` can only fail if the allowance is set above 10 g. It is kept as its own margin because R10 states the limit.
- **The fork checks moved to `rules.fork_margins`, with the tine diameter as an argument.**
  `R10.hangs_stable` and `R10.tines_straddle_com` keep their formulas and still match the aerial-assembly reference for A/B. Nothing in the loop calls them.
- **The contract no longer asks whether a straight 2 mm tine clears each opening.**
  That check assumed the fork. It lives on in `engine/predictor/pickup.py` (`geometry`), which the pickup trial uses.
- **A feature with no outline is checked against the brick's bounding extent, not its outline.**
  A lip sits on the outline's edge, so "inside the outline" would reject it. The extent check still catches a feature placed off the brick.
- **A/B's own `R10.fork_fits` stays in its `extra_rules`.**
  It only says that A/B found room for its two bores, which are its grip features.

## #61 Objective Z

The maintainer set the definition on 2026-11-12: for each target box, Z = (S − J) / N over every drop of the full sim map inside the box, across all slices and both courses; seated +1, jammed −1, fell and wrong valley 0; Z = 1 passes. Z replaces the box scale in the report, the loop's stop rule, the acceptance rule (#21) and the end tune. The choices below are where the definition left something open.

Numbers are for A/B V0 on macOS arm64 (simulated, uncalibrated contact), each from the run directory named with it.

- **Map limits accepted (maintainer, 2026-11-12):** 1 U of release height and ±10° of pitch, as merged in #55.
- **R10's 5 g gripper allowance stays (maintainer, 2026-11-12),** marked in `docs/requirements.md` as an estimate until #24.
- **One map covers all three target boxes.** Z is counted per box, and the map's grid only promises to cover the box it was run for. So `sim_map(..., cover=...)` widens the guardrail to every box the scorer counts, and the scorer passes the mean, p95 and worst boxes. The slices still cross at the run's target's aim, so a held coordinate (the X–θ slice's release height) is the target box's centre. A report refuses a box the map did not cover, because Z would miss drops.
- **Every drop counts, duplicates included.** The X–Z and Z–θ slices share their cells at zero offset and zero pitch. The definition says every drop, so both count. On A/B's mean box that is 2 of 89 drops per course.
- **Zoom drops do not count.** A zoom is an override at a finer step; counting it would let a caller weight Z.
- **Pitch: only the zero row is inside a box.** Map cells are 2° apart and the boxes are ±0.2–0.4°, so each box holds the zero-pitch row of the X–θ and Z–θ slices. The cell sizes are #48's and were not changed here.
- **The report lives beside the map.** `report.json` (schema 4) is written into the map's run directory, as the jam analysis is. It holds Z per target with S, J, N, fell, wrong valley and other. The pickup report (`--tasks pickup`), the predictor, the cross-check and the box scale are gone from the report. The box search, the pickup trial and the predictor validation stay in the code with their tests.
- **The tune and the acceptance rule get Z without the full map.** A drop depends only on its pose, so dropping only the map's cells inside the boxes (`zscore.ZScore`) gives the map's Z exactly (test `test_the_direct_z_matches_the_full_maps_z`). On A/B that is 622 drops for the three boxes, against 2,000 to 3,000 for a fitted map.
- **The tune refuses a candidate that lowers Z on any other target box** below the untuned design's (`lowers_other`, a penalty worse than any score), so it can never be the result. This reverses the #14 entry "The tune raises the target box only, and can lower another".
- **Penalties sit above 1,** because Z can be negative: −Z lies in [−1, 1], so lowering another box is 1.5, breaking a rule 2.0 and failing to build 3.0.
- **Held-out Z.** "Different seeds" is read as different poses: each in-box cell is shifted by a seeded amount, up to half a cell or the box's half-width if that is smaller (pitch), clipped to the box, and dropped at friction 0.2 and at 0.5. The seed is the run seed + 1. Without the shift, a new seed would change nothing, because the map's cells have no seed.
- **A/B V0's Z,** `runs/map-20261112T202420460668Z-ab-mean/report.json` (quick check seed 0): mean +0.848 (S 154, J 3, wrong valley 21, N 178), p95 +0.336 (S 206, J 56, wrong valley 184, N 446), worst +0.114 (S 206, J 135, fell 2, wrong valley 279, N 622). Check 7.6 s, map 65.5 s, total 74.4 s.
- **A/B V0's end tune on Z found nothing better,** `runs/tune-20261112T202915149550Z-ab-mean/` (seed 0, default settings): Z on the mean box stayed +0.848 in 269.3 s of search; 19 candidates, 7 scored, 7 broke a rule, and 5 were refused for lowering Z on p95 or worst (for example p95 0.336 to 0.323) while holding the mean at +0.848. The U step that raised the old box scale (25 to 26.4 mm) lowered Z on the mean box (+0.843). Each of the first probes took about 70 s, scored serially in six processes side by side; later candidates took about 28 s on six workers.
- **R11 is checked by the sim alone** in `docs/requirements.md` and `docs/requirements.yaml` (`checks: [sim]`), since the predictor is no longer part of the score.

## #16 Design rules corpus

- **The PDFs are gone from the repo; `citations.md` holds a citation and a link for each source.** The repo is public, and the issue asks for links rather than PDFs. The papers stay in git history. Links were checked by web search on 2026-11-12: a DOI where one was found, otherwise the authors', publisher's or a library's record. Whitney 1982 has no confirmed DOI, so it links to a library record.
- **Two files, parsed in code.** `design_rules.md` holds the rules (`## DR<n>.` with Mechanism, In a design, Cites and Evidence lines). `citations.md` holds the sources (`## <key>` with Citation, Link and Read lines). `brixzle.rules` parses both, and a test checks that every rule cites a listed source and every source has an https link and is used.
- **Every rule says what its evidence is:** "paper" (stated in a source read in this repo), "principle" (standard mechanics the source sets out, not checked against its text here) or "user observation". A test keeps a rule from being labelled "paper" when all its sources are unread. The labels follow the "Read" notes from #10.
- **The maintainer's rod-lengthening finding is DR10, labelled a user observation.** It is not in any paper (stated 2026-11-06).
- **Whitney, Gustavson & Hennessey 1983 is not cited.** The maintainer dropped it on 2026-11-06. It is listed under "Removed from the folder, not cited", with `AIM-759.pdf`, whose title was never confirmed.
- **Robotic-construction papers are context only (DR11).** They motivate R5 and R11; the rule says not to copy their parts. This follows CLAUDE.md.

## #17 Intake

- **A command first, the page later.** The maintainer said a command-line intake that writes the same `intake.json` is enough to unblock the loop (2026-11-12). `python -m brixzle.intake` asks at a terminal, and takes `--resolve ID=CHOICE` otherwise. The page stays planned under this issue's scope.
- **One Claude call sorts the extras, with a structured answer and no tools.** Sorting needs judgement, so the design agent's model does it, through the same runner as the agents. With no extras, no call is made.
- **Four answers to a conflict or an unclear item:** keep the base requirement, use the extra, drop the extra, or clarify it in the person's words. A clarification needs its text. Nothing else is accepted.
- **The runner lands here, with its first user.** `agents/runner.py` is shared with the design agent (#18) and the critic (#19). It holds the credential logic, the spend ledger and the tool guard, so they are written and tested once.
- **The Agent SDK is an optional extra (`agents`).** Only real runs need it. The tests use a scripted runner, CI does not download the SDK (about 300 MB, as it bundles Claude Code), and no test can reach the API.
- **Credentials: an API key, else the `ant` profile.** The maintainer logged in with the `ant` CLI. Claude Code does not read that profile itself, so the runner passes the profile's short-lived access token to it as `ANTHROPIC_AUTH_TOKEN`, with the OAuth beta header. The token is never printed or written. Claude Code reports the credential it used. A call fails on anything but an API credential, so spend cannot land on a claude.ai subscription that the ledger does not track.
- **A call whose cost the SDK does not report counts as its whole budget** in the ledger, so an unknown cost errs toward stopping early.
- **`fixed.U_mm`** records a voxel pitch fixed at intake (R2), which the end tune then leaves alone.

## #18 Design agent

- **The runtime model is Claude Sonnet 5.5 (`claude-sonnet-5-5`), set once in `brixzle/loop/config.py` (`MODEL`).** The maintainer chose it on 2026-11-12. It replaces the earlier brief's Opus default.
- **Agent-written families live in the run directory, not in `src/`.** Each attempt gets a package with a unique module name, `rsi_<run>_iNN_aK`, imported with its root on `sys.path`. Worker processes started with spawn inherit `sys.path`, so the sim imports it too. Test `test_a_family_loaded_by_path_can_be_dropped_in_worker_processes` drops one in two workers. Writing into `src/` would mix generated code into the package and the registry.
- **The agent's tools are Read, Glob, Grep, Write, Edit and `check_family`.** It gets no shell. Writes are allowed only inside its package. Reads are allowed only in the repo's `docs/` and `src/`, the run directory and the concept images' folder.
- **`check_family` runs in a separate process with a 240 s limit.** A family's code runs when it is imported, so a hang or a crash must not take the loop down. The loop runs the same check again after the agent stops, and only a package that passes goes to the quick check.
- **A design note, `design_note.json`, comes with every package.** It holds the idea, the change from the parent, the geometry type and, for a `Solid3D` family, which feature could not be prismatic and why (the decision on #18). The design log records it.
- **One design call is capped at $1.50 and 40 turns.** Those are the loop's defaults and can be changed in its config.
- **The wiring check (one real call, 2026-11-12) found two plumbing faults, both fixed here.** It cost $0.0255 (2 turns, Sonnet 5.5; `runs/api-spend-session-20261112.jsonl`), and the API accepted the `ant` profile's token.
  - **The tool guard was never asked.** The Agent SDK warned that a tool in `allowed_tools` is approved before `can_use_tool` is consulted, and read-only tools never ask at all. The guard now runs as a PreToolUse hook, which sees every tool call. `test_every_tool_call_goes_through_the_guard_as_a_pre_tool_use_hook` covers the decision. The hook itself first runs for real in the smoke run, because the one wiring call allowed for this agent was spent.
  - **Claude Code reports `apiKeySource: "none"` when it authenticates with `ANTHROPIC_AUTH_TOKEN`.** It printed that this source "takes precedence over your claude.ai login". The runner therefore accepts "none" only when an auth token is in effect. Without a token, "none" would mean a claude.ai login, which the ledger does not track, and is still refused.

## #19 Critic agent

- **The critic has no tools; its inputs are in the prompt.** Z per target, the fitted map's grids as text, the jam analysis summary (`jam_analysis.summary`), the design log and the family's `family.py`. One structured answer keeps the call small and cheap: a capped call ($0.40 by default), at most 4 turns. Its contact traces are already reduced by the jam analysis, so the critic does not need to read them raw.
- **The brief is validated in code.** Each cluster must cite at least one rule id that exists in `design_rules.md`, and give a failure, a diagnosis, a change, a scope (`reshape` or `new_family`) and an expected effect. A redesign needs at least one cluster. A malformed brief is refused, and the loop logs the error instead of passing it on.
- **The critic optimises Z on the target and is told not to lower it on the other boxes,** to match the end tune (#61).
- **The design log, not the held-out check, is its memory.** The held-out results never reach its prompt (#21 tests this).
- **The wiring check (one real call, 2026-11-12) found the tool guard blocking Claude Code's own `StructuredOutput` tool,** which is how a structured answer is returned. The model wrote a sensible one-cluster brief twice, the PreToolUse hook refused it both times, and the call stopped at its 3-turn cap with an error. The guard now always allows `StructuredOutput` (test `test_the_sdks_own_structured_output_tool_is_never_blocked`), and the cap is 4 turns. The SDK raised instead of reporting a cost, so the ledger charged the call's whole budget of $0.20 (`runs/api-spend-session-20261112.jsonl`). From the session's token counts (about 9.0k cache-write, 16.4k cache-read and 1.4k output tokens on Sonnet 5.5), the real cost was nearer $0.04. That figure is an estimate, not a reported cost. The fixed path first runs for real in the smoke run, because the one wiring call allowed for this agent was spent.

## #20 Design log

- **One JSON line per attempt, in the loop's run directory** (`design_log.jsonl`), appended and never rewritten. A run that stops part-way keeps every attempt it made.
- **Every attempt is logged, not only scored ones.** The decisions are `failed_contract`, `failed_quick_check`, `kept`, `rejected` and `error`. The 2026-11-11 comment asks for quick-check failures, so the design agent does not repeat a design that failed in seconds.
- **Grid overrides are logged with their reasons,** from `map.json`'s `overrides` (the 2026-11-11 comment).
- **The agents read a short text version (`DesignLog.text`)**: the decision and reason, the design note's idea and change, Z per target, quick-check counts, contract problems, and overrides. It is a few lines per attempt, so the prompt stays small as the log grows.
- **Held-out results are kept in the log but never shown to the agents.** `for_agents` and `text` drop them. The acceptance rule (#21) needs them, and the critic must not see them.
- **Non-finite numbers are refused,** as everywhere else that writes JSON.

## #15 Report renders

The maintainer added `RSI_RESULTS/` to this issue on 2026-11-12 (comment on #15).

- **Wrong valley gets its own colour, purple.** The figure style is aerial-assembly's drop grid: seated green, jammed orange, fell red. That figure had no wrong valley, but on A/B it is the most common failure (wrong valley 279 of 622 drops in the worst box), so folding it into red would hide what the critic most needs.
- **The jam bands are outlined, and the target box is drawn dashed.** A box thinner than one map cell in pitch (±0.2° against 2° cells) is drawn one cell tall so it can be seen.
- **The jam map is drawn from map.json alone.** It does not need the 2 MB of traces in `drops.json.gz`, so the render takes a second or two.
- **`summary.md` includes held-out Z.** It is for people. The critic reads the design log, never `RSI_RESULTS/`, so it still never sees held-out results.
- **matplotlib is a dependency.** Renders run in every loop iteration, and the tests draw them.
- **`RSI_RESULTS/` is git-ignored,** like `runs/`. Figures for the repo go through #25.

## #70 Seats in the contract and the drop trial

Found by the first smoke run of #21. The design agent copied the dummy `wedge` as its template, and every design seated 0 of 9 in the quick check (`runs/check-20261112T213715471022Z-zigzag_chevron-mean/`; simulated, uncalibrated contact).

- **Cause: the contract and the drop trial used different seats.** The contract placed course 0 at `Placement(0, 0)` (centre U). The drop trial uses `Placement(0, 1)` (centre 2U) on a 4-voxel base. A/B's base repeats every voxel, so it fit both. The wedge's repeats every two voxels, and it was written to the contract's convention, so in the sim every brick landed a voxel off (wrong valley, error 25 mm = U).
- **The contract now uses the drop trial's placements,** not the other way round. Voxel 1 leaves base on both sides of the brick for drops that land off-centre; voxel 0 would put the brick at the base's left end.
- **The wedge's base now puts its grooves at even multiples of U.** It seats at the aim on both courses (`tests/test_wedge_seats.py`), and 40 of 40 in the quick check on the mean box (seed 0; simulated, uncalibrated contact). It is still a contract dummy, not a design.
- **`check_family` drops the brick once at the aim on each course** and reports the outcome, the rest error and the tilt (`aim_drops`). The prompt tells the agent to make both seat before anything else. Each drop takes about a second, so a brick that cannot sit in its own seat is caught in the agent's loop, not after a quick check and a new call.
- **The aim drops are reported, not required for `ok`.** The quick check stays the gate, and a design that seats at the aim but nowhere else still has to pass it.

## #21 Orchestrator

The maintainer set the loop's order, acceptance rule and stop rule on 2026-11-12: intake, design agent, quick check (back to the design agent on a fail), full sim map, jam analysis, Z, critic, and back to the design agent. A redesign replaces the best only if Z on the target improves and a held-out check (the same target, different seeds, μ 0.2 and 0.5) does not get worse. The critic never sees the held-out results. Stop at Z ≥ 1, no improvement for a set number of iterations, or a spent budget, then run the end tune.

- **The first scored design becomes the best.** There is nothing to compare it with. Its held-out Z is computed and kept as the baseline for the next one.
- **"Improves" means strictly higher Z on the target box. "Not worse" means neither held-out Z (μ 0.2, μ 0.5) is below the current best's.** Held-out Z is `zscore.HeldOutZ` with seed + 1 (#61).
- **Held-out "worse" has a noise band (#110, maintainer, 2026-11-13).** Held-out Z counts as worse only when it is lower than the best's by more than one standard error of the best's Z for its N (`zscore.z_band`). In `ab4iter2-20261114-mean` iteration 4 was rejected on two drops of 356 at μ 0.2 (277 against 279 seated, 31 jams each; `runs/loop/ab4iter2-20261114-mean/state.json`): −0.006 against a band of 0.033, so it would now be kept (`tests/test_orchestrator.py::test_iteration_4_of_ab4iter2_would_now_be_kept`). The lower-rung rule and the overhang rule stay strict.
- **Up to 3 design attempts per iteration.** A package that fails the contract or the rules goes back with the check's output. A design that fails the quick check goes back with up to 9 of its failing drops (pose, outcome, where it came to rest). If all three fail, the iteration ends with no scored design and counts as one with no improvement.
- **Patience is 2 iterations with no kept design, and the default cap is 6 iterations.** The 30-minute wall-clock budget (CLAUDE.md) is checked before each iteration. One A/B-sized iteration costs about 95 s of sim (check 7.6 s, map 65.5 s, jam analysis 12 s, held-out about 10 s) plus the agents.
- **The API budget stops the loop before it could be passed.** An iteration starts only if the ledger can cover one more design call and one critic call ($1.50 + $0.40 by default). Each call is also capped by the SDK and charged in full if it fails.
- **The critic is not called when it cannot matter:** when Z is already 1, or on the last allowed iteration.
- **An SDK or API error in an agent call is logged and survived.** A failed design call is a failed attempt (`error`). A failed critic call leaves the next design without a brief. The wiring checks (#18, #19) showed both kinds of failure happen.
- **The end tune runs on the best design whatever stopped the loop,** with U fixed if intake fixed it (R2). It is the end tune from #14 on Z (#61).
- **State is saved after every iteration (`state.json`), and `--resume` carries on.** An interrupted iteration runs again in a new folder (`iter-NN-2`), so no run directory is reused.
- **One run, one target box.** The three target runs are three invocations with `--target mean`, `p95` and `max`.
- **Smoke runs (real API, 2026-11-12; zigzag concept `runs/intake-20261112T211711302350Z/`, mean target, at most 2 iterations, the session ledger `runs/api-spend-session-20261112.jsonl` capped at $5).**
  - **Run 1** (`runs/loop/smoke-20261112-mean/`) was stopped by hand during iteration 1. The design agent copied the dummy `wedge`, which never seated in the sim (#70). Two design calls ($0.0738 and $0.0917) and a third that was killed (about $0.098, estimated from its transcript; it was charged to the ledger by hand). A Claude Code process survived the kill, so the loop now turns SIGTERM into an interrupt that unwinds the SDK.
  - **Run 2** (`runs/loop/smoke2-20261112-mean/`, after #70) passed in one iteration. The design agent wrote `zigzag_chevron` in one call ($0.0848, 8 turns). It seated 40 of 40 in the quick check and scored Z mean +1.000 (178 drops), p95 +0.901 (fell 44) and worst +0.646 (fell 220), with held-out Z +1.000 at μ 0.2 and 0.5 (simulated, uncalibrated contact). The loop stopped on Z = 1 without calling the critic. The end tune found nothing better (`runs/tune-20261112T220148160314Z-zigzag_chevron-mean/`). Run time was 1.0 min; renders are in `RSI_RESULTS/smoke2-20261112-mean/`.
  - **What the smoke run does not show:** design skill. The design is the dummy wedge with a 45° groove and wider bores, adapted rather than taken from the concept sketch, although the prompt says the examples are not designs to copy. The critic's real call was not exercised (Z was already 1).

## #73 No dummy example for the design agent

The maintainer decided on 2026-11-12 to remove the dummy `wedge` from the design agent's examples. In #21's smoke runs the agent copied it as its brick both times.

- **A/B is the only example family the agent is shown,** and its prompt says not to copy A/B's shape.
- **The agent's copy of `family-interface.md` drops the three sentences that name the dummies** (`design.interface_for_agent`). The doc itself is unchanged, because people still need to know the dummies exist.
- **The agent can no longer read the dummy families.** Its read roots are now the docs, the engine, the rules, the family interface and its shared modules, and A/B, not the whole of `src/`. Without this, Glob would find the wedge again.

## #74 Orthographic views of each design

The maintainer decided on 2026-11-12 that, for now, each iteration reports the jamming graph and a render of the latest design as three orthographic views. The report keeps Z per target (schema 4). The pickup report, box scale and predictor cross-check stay out.

- **The views are front (X–Z, looking along +Y), side (Y–Z, from +X) and top (X–Y, looking down),** one row per part, to scale. Each title gives the view's size in mm.
- **They are drawn from the printed solid's mesh,** with its bores and windows, not from the 2D section. Each view keeps the faces that face the viewer and draws them farthest first, so nearer surfaces cover farther ones. Faces are shaded by a light set off the view axis, so faces at different angles read differently.
- **`module.png` replaces its section-and-3D render** with these views. The file name is kept, so the orchestrator and `summary.md` are unchanged.

## #77 Drop videos and STL in the results

The maintainer asked on 2026-11-12 for five random drop videos per iteration, with their positions marked, and the STL of the design.

- **The five drops are picked from the full map's own drops** (the fitted grids, not zooms), with a seed of run seed × 1000 + iteration. A run is then repeatable, and two iterations do not show the same cells. Any outcome can be picked; the user asked for a random pick, not a selection of failures.
- **Each pick is dropped again with recording on, not replayed.** The map keeps contact traces, not frames, and a drop depends only on its pose. The summary gives the re-run's outcome if it ever differs from the map's.
- **Recording is at 240 frames per second of sim time, played at 30 fps (8 times slower), with the last frame held 0.75 s.** At the trial's old 60 fps a drop that settles in 0.27 s was 16 frames, too short to see. `DropRig` gained a `record_fps` setting for this. On the dummy wedge, a video is 65 frames and 2.9 s.
- **The camera looks along +Y at the X–Z profile, the plane the map is drawn in,** pulled back so the falling brick stays in frame. The caption gives the drop number, slice, course, X, release height, pitch and outcome, and the label.
- **Videos are MP4, written through the ffmpeg binary.** Without ffmpeg, a GIF is written instead (Pillow), so no new Python dependency is needed. The renderer is aerial-assembly's (`brixzle/src/brixzle/render.py` @ a649663), adapted.
- **A drop that cannot be rendered keeps its pick with the error,** and the loop carries on. A headless machine without a GL context gets no videos rather than a failed run. Its test is skipped there.
- **The STL is the printed solid** (with bores) from the builders, one file per part, in mm.
- **`videos` in the loop's config (default 5; `--videos 0` turns them off).** They add the re-drops and the rendering to each iteration's time; see the PR for measurements.

## #79 Large concept images

Found on 2026-11-13, running the loop from the maintainer's three concept images (`runs/loop/ab-concept-20261113-mean/`). One image is an 18.7 MB phone photo (5712 x 4284).

- **Cause.** The design agent read the photo, Claude Code shrank it, and the `Read` result still came back as a 1,150,367-byte message (line 39 of the call's session transcript). The Agent SDK's default message buffer is 1,048,576 bytes, so both attempts died with `CLIJSONDecodeError`.
- **The SDK's buffer is now 16 MB** (`runner.MAX_BUFFER_BYTES`), so no single image result can break a call.
- **Intake keeps a downscaled copy of any image over 1600 px** (`intake.copy_image`, Pillow, longer edge 1600). The copy goes to the run folder and is what the agent reads. `intake.json` records `downscaled`, the original and new sizes, and the **original's** SHA-256. A file Pillow cannot open, or one already small enough, is copied unchanged. Pillow is now a declared dependency (matplotlib already needed it).
- **A design call that fails twice in a row with the same error is not tried a third time.** The two failures were charged their whole budgets ($3.00) for about $0.09 of real use, and a third identical call would have done the same. The iteration ends with no design and says why. Two different errors still get another attempt.
- **The ledger was corrected, not rewritten.** The two failed calls were charged $1.50 each (a failed call is charged its whole budget, the conservative rule from #18). Their session transcripts show about $0.058 and $0.034 at Sonnet 5.5 list prices, so two correction rows of −$1.40 re-charge each at $0.10 (rounded up). The original rows stay, so the total goes from $3.887 to $1.087. The charge-in-full rule for a failed call is unchanged.
- **A Claude Code child can outlive a call the loop records as failed** (the second attempt's transcript ran 14 s past its ledger row). After a stop, check for leftover `claude` processes; the first two smoke-run stops left one each time.

## Capture features that vary along Y (issue #105)

The maintainer chose option b on 2026-11-13: `Solid3D` is a normal choice for capture features, with no reason to give, and the interlock may stay prismatic. Sim results here are simulated, uncalibrated contact.

- **`families/capture.py`.** `with_capture_features(section, extrusion, features)` makes the `Solid3D` from a prismatic interlock and convex features, with exact collision (no CoACD), so the key-point check sees real faces and nothing is decomposed. `ring_cells.kit_from_cell` builds its ring kit from the interlock's cell, and takes an optional ring base for a family whose base carries features that reach past its depth.
- **The contract samples a `Solid3D` at five depths**, on the solid's own slices (the centre, a quarter and 45 % of its Y extent each side), not only y = 0. A collision that leaves out a Y feature is now caught (`tests/test_capture_features.py`). The existing `pyramid` contract tests still pass.
- **The jam analysis reports the sim only for a family that varies along Y** (`sim_only`, `rest_pose`): no 2D reduction, no named faces, no mechanism.
- **A/B's Y capture is about ±8 mm, not ±4.** `sim_map.y_capture` reads only the X = 0 column of the X-Y slice, and A/B has a jam stripe there at |y| = 6–8 mm; the columns at X = ±4 mm seat to ±8 (`runs/map-20261114T002030501064Z-ab-mean`). It jams at |y| = 10–12 (on the gutter's edge) and falls past D / 2. A/B's V gutter is already a Y guide, made with `Extrusion` bands.
- **The fixture (`tests/fixtures/yfunnel`)** has a V across Y outside a narrow core: Y capture ±10 mm on both courses by the same metric, against A/B's ±4; map 48.0 s against A/B's 75.6 s (`runs/map-20261114T013741540525Z-yfunnel-mean`). Three earlier versions jammed, which is what the design notes in `docs/family-interface.md` come from: skirts below the brick rolled it 13°, rails with a flat bottom rolled it 8.6°, and wings with no X ridges held every Y-offset drop 3 mm off in X. A V that keeps the X interlock is a shear of the section, so it is also expressible as `Prismatic` bands. Its ring seated 7 of 16 and collapsed at the closer (`runs/ring-20261114T013819974881Z-yfunnel`).

## The cheap screen (issue #108)

Simulated, uncalibrated contact; `runs/screen-compare-20261113.json` (quick check 40 X drops + 20 X-Y disc drops, seed 0, mean box; 8–10 s per design):

| design | Z mean (map) | screen |
|---|---|---|
| ab4iter2 iteration 4 | +0.573 | +0.700 |
| ab4iter2 iteration 1 | +0.539 | +0.650 |
| ab4iter2 iteration 3 | +0.537 | +0.767 |
| A/B | +0.506 | +0.683 |
| ab4iter2 iteration 2 | +0.472 | +0.650 |
| yfunnel fixture | −0.169 | −0.054 |

- **The screen does not rank close designs as the map does.** Its best is iteration 3, the map's is iteration 4 (Spearman 0.64 over the six). The five A/B variants lie within 0.1 of each other in Z; the screen's standard error at N = 60 is about 0.08, and the map's own noise band at N = 356 is about 0.03 (#110). It does put the yfunnel fixture far below them.
- **So it only drops clear losers** (issue #108's "do not screen on it yet"): more than two standard errors of the difference below the best. Of the rest, up to `screen_max_maps` (3) are mapped by rank. With these six it would have mapped iterations 3, 4 and A/B and dropped yfunnel.

## Explore rounds (issue #106)

The maintainer chose three concepts per explore round (2026-11-13).

- **Why.** In `ab4iter2-20261114-mean` every design was a 14–18 line subclass of A/B's parameters. `loop/novelty.py` measures them against A/B's section: they differ by 0 %, 1.4 %, 0 % and 2.7 % of its area (iterations 1–4). An explore design must differ by at least 20 % (`near_copy_share`), or vary along Y.
- **Principles, not designs.** `rules/capture_principles.md` holds six principles (CP1–CP6), each citing the design rules. The calls take untried ones first. CP5 and the note in CP1 come from #105's findings: Y capture is at most about D / 2 on the course below, and a Y guide must keep the X interlock across it.
- **Parallel calls.** The design calls of a round run side by side in threads. The spend ledger now holds each call's budget while it is in flight, so calls side by side cannot pass the cap together. The round makes as many concepts as the budget left can pay for, with a critic call left over.
- **Held-out only for the winner.** Each concept that the screen maps gets the gate, the map and the jam analysis; only the round's best by Z on the target gets the held-out check, the acceptance rule, the ring, the renders and the critic. That saves about 35 s per other concept.
- **Stall.** `stall_iterations` (2) iterations in a row with |ΔZ| no more than the band of the best's Z (#110), with no explore round among them, make the next iteration an explore round. So does a brief whose cluster has `scope: new_family`. An iteration that scored nothing counts as a stall.
- **A package name reused under another root is imported from that root** (`check_family.load_family`). The explore tests reuse module names across tests and got the first test's module back.
- **First real explore round** (`runs/loop/explore1-20261114-mean`, `RSI_RESULTS/explore1-20261114-mean`; Sonnet, `--max-iterations 1 --no-tune`). All three concepts were A/B variants and were refused as near copies after their calls: CP1 2 % (its note: "a small parametric variant, not a new tooth profile"), CP2 16 % (one key per brick instead of one per voxel: arguably a real change of mechanism), CP3 13 %. Design calls took 199 s side by side (the longest call: 31 turns), spent $0.713 and the critic $0.071; only one call used the probe. So the check now tells the agent inside its call (`check_family --reference`). The 20 % threshold stays: one round is too few to retune it on, but CP2 suggests a real concept can be smaller than 20 % in area.

## Capture first and repairs (issue #109)

The maintainer chose up to two repair attempts (2026-11-13).

- **Ring failures are provisional, not rejected.** #89 rejected a design that would be kept but closed no ring (`failed_ring`). Now it is provisional and repaired, with the ring's failure in the repair call. A resumed run from before #109 keeps the old path.
- **Repairs skip the critic.** The repair's task is the failing builds, so a brief would only compete with it, and the call is saved.
- **The end tune re-checks the gate and the ring.** In `ab4iter2-20261114-mean` the tune took Z mean +0.537 to +0.596 with neither checked (`runs/tune-20261114T004530116358Z-rsi_ab4iter2_20261114_mean_i03_a2-mean`). The extra stages cost about one gate and one ring: 25 s and 5–14 s in that run (`RSI_RESULTS/ab4iter2-20261114-mean/iter-0*/summary.md`).

## The concept step (issue #111)

The maintainer chose `claude-opus-5-5` for explore calls and repairs of a new concept; reshapes and the critic stay on `claude-sonnet-5-5` (2026-11-13). Sim results are simulated, uncalibrated contact.

- **Sonnet arm** (`runs/loop/concept-sonnet-20261114-mean`, same intake and seed as `ab4iter2`, `--concept-model claude-sonnet-5-5 --max-iterations 1 --no-tune`): $1.017 (3 design calls $0.242, $0.289, $0.414, 18–20 turns, 107–198 s; the critic $0.072). All three listed three concepts and probed. CP1 failed the quick check (28 of 37), CP2 ended its call with the contract failing, CP3 passed the screen. The run then crashed on CP3's map (`KeyError: 'seed'`: `screen_round` did not pass the full quick check on; fixed, with a test, and a concept whose map raises is now an error that does not end the round). CP3 mapped offline: Z mean +0.593, p95 +0.177, max +0.072, Y capture ±4.16 mm (`runs/map-20261114T034140825661Z-rsi_concept_sonnet_20261114_mean_i01_c3-mean`, 85.3 s), against A/B's +0.506, +0.139, +0.045. Its gate, held-out and ring were not run. It is still an A/B-style sawtooth (U 26, H0 20, a steeper tooth lean).
- **Opus arm**: not run on its own, to keep the batch under $10. The final run (all nine issues merged, same intake and seed) starts with exactly this round on Opus and is the comparison.

## Calls side by side keep their own budget (issue #123)

The first run with all nine overhaul issues (`runs/loop/overhaul-20261114-mean`, 2026-11-14) lost its first explore round: the three Opus design calls each stopped at `Reached maximum budget ($0.418)`. #106's in-flight holds made `remaining()` subtract every call's hold, and the runner gave each call `remaining()` as its SDK cap after its own reserve. Now the cap is the call's own budget (its hold already keeps the calls under the run's cap together). The ledger charged each stopped call its whole $1.50, its rule for a call whose cost the SDK does not report, so it shows $4.58 for that run where about 3 × $0.418 + $0.082 ≈ $1.34 was spent. A call the SDK stops at its budget is now charged the amount the SDK reports.

## Persistent sessions on Opus (issue #125)

The maintainer chose the Agent SDK with the API key and Opus for every role (2026-11-15). First real run: `sessions-20261115-mean` (`runs/loop/sessions-20261115-mean/`, results `RSI_RESULTS/sessions-20261115-mean/`, `--budget-usd 8`). Simulated, uncalibrated contact.

- **A new brick that captures far better than A/B, but does not build yet.** The explore round's CP1 concept (an open V funnel on top, leaning pegs below, a deep V across Y) scored Z mean +0.848, p95 +0.343, max +0.181, against A/B's +0.506, +0.139, +0.045. It failed the structure gate and its ring jammed at the closer (7 of 16), so it became provisional (#109). CP3 also beat A/B (+0.654) and failed its gate; CP2 failed the quick check.
- **The repair failed and overran the clock.** Three repair attempts, each an Opus design call of $1.04–1.26 and 329–377 s, failed the gate, the quick check and the gate. The iteration took 1092 s and the run 41.9 min; it stopped on the budget ($7.38 of $8). The loop checks the clock only before an iteration.
- **Per message:** the Opus critic cost $0.24 (Sonnet's was about $0.08); explore calls $1.05 at 19 turns against $1.30–1.38 at 22–27 before (`concept-track-20261115-mean`).
- **A bug in this issue's first version, fixed before merging:** a session's context was measured as the message's usage summed over its turns (1.57 million tokens for one 19-turn message), so the concept's session was replaced before its first repair, which then started without its memory. Context is now the last turn's input.

## Session costs are running totals (issue #131)

A correction to #125. The SDK reports a session's cost as its running total, not per message, and the budget given at connect caps the whole session. #125's 3-message Haiku test ($0.0021, $0.0028, $0.0030) was misread as per message. Found in `long-20261116-mean`: the design session's messages showed $1.124, $1.373 and $1.424 at 22, 5 and 1 turns; its third message stopped after one turn without writing `family.py`, because the session had used $1.42 of its $1.50.

- `ClaudeSession` records each message's increment, and a session's SDK budget is one message's budget × `session_messages`. The ledger still holds one message's budget per message and the run's cap; the CLI no longer stops a single message at its own budget.
- **True spend** of the three runs with sessions (ledger in brackets): `sessions-20261115-mean` $5.25 ($7.38), `clock-repair-20261115-mean` $3.99 ($4.18), `long-20261116-mean` $3.28 ($5.77).
- Repair iterations no longer count against patience: `long-20261116-mean` stopped on patience after its two (starved) repairs, at 21.3 min of its 60.
- `long-20261116-mean`'s explore round found the best capture so far, the V-plate brick CP3: Z +0.939 / +0.466 / +0.287 against A/B's +0.506 / +0.139 / +0.045 (simulated, uncalibrated contact). It failed the structure gate and the ring (the closer K2 jammed, 7 of 16).

## A build collapses only when a brick leaves its seat or falls (issue #135)

The maintainer chose this on 2026-11-16, after lab builds of long overhangs that droop but hold. Before, a build also "collapsed" when any placed brick moved more than 2 mm in one stage or the cumulative sag passed half a course; in the sim cantilevers sag a few millimetres per step (soft, uncalibrated contacts), so standing builds failed. Now a placed brick must stay seated on its supporter, judged against the supporter's actual pose with the seat tolerances, and no brick may touch the floor; sag and stage motion are reported (`off_seat`, `sag_mm`, `max_sag_mm`). The same rule in the ring build.

Re-runs (simulated, uncalibrated contact; ideal placement, one build each):

- A/B staircase overhang, the drop aimed at the brick below (`track_supporter`): 10 steps, sag 41.5 mm (before: "collapse" at step 6 on sag 8.2 mm alone). The maintainer's back-first corbel (a brick behind before each reaching-out brick): reaches voxel 9, 18 of 24 stable, sag 25.2 mm.
- Aimed at the ideal lattice, as the gate aims, A/B still jams at step 5 in both builds: on a sagging cantilever that aim misses the seat. That aim, not the collapse rule, now limits the gate's overhang.
- Gate re-runs: A/B passes, overhang 5 (`runs/gate-20261116T020315496492Z-ab`); the `hold-20261116-mean` CP2 brick: tower 5/5, wall 5/5, overhang 6, bridge 0/5 on a real collapse (`runs/gate-20261116T020325713203Z-rsi_hold_20261116_mean_i01_c2`).

## The gate aims at the brick below and builds the overhang back-first (issue #137)

The maintainer agreed on 2026-11-16. Assumption, recorded: the drone places relative to the brick it builds on, from a measured pose (`GateSettings.aim_at_supporter`, which can be switched off). The overhang is built as in the maintainer's lab: in each course a back brick first, then the reaching-out brick (`structures.corbel`, `overhang_build = "corbel"`); `overhang_n` counts the reaching-out bricks seated from course 0 up. Simulated, uncalibrated contact; 5 seeded builds each:

- A/B: passes; overhang **9** (was 5), bridge 5/5 (was 3/5), wall 3/5 (was 4/5), tower 5/5 (`runs/gate-20261116T023830551790Z-ab`). The gate took 59.0 s, against about 27 s before: the corbel places 24 bricks.
- `hold-20261116-mean` CP2: overhang 6, tower and wall 5/5, bridge 0/5 on a real collapse (`runs/gate-20261116T023845399697Z-rsi_hold_20261116_mean_i01_c2`).
- Under the gate's conditions the back-first order cut sag by about 40 % (A/B 41.5 → 25.2 mm, CP2 16.9 → 10.2 mm) but did not add reach; aiming at the brick below took A/B from reach 4 to 9.
- **A/B's bridge is borderline in the sim.** Its brick `b1_5` ends 0.7 to 1.2 mm off its seat against the 1 mm seat tolerance, so numerical noise decides it, as #98 found. With each drop aimed at the brick below it passed 5/5 on macOS arm64 but 1 of 3 on Linux x86_64 CI; with friction moved by ±5 × 10⁻⁵ it completed 12 of 15 builds, the jams all at −5 × 10⁻⁵. Aiming a brick on two supporters at the mean of their implied seats did not change that (12 of 15), so it was left out. The tests check the gate's verdict against its builds rather than requiring A/B's bridge to pass.

## Per-message limits in a session (issue #139)

In `gate2-20261116-mean` (`--budget-usd 15 --max-minutes 60`; simulated, uncalibrated contact) the three Opus explore calls ran 55, 50 and 54 turns, about 20 min and $2.39, $3.45 and $4.24 each, past the 40-turn `design_max_turns`: the SDK's limits apply per session, and #131 gave a session the budget of all its messages. The clock check then estimated a design attempt at 20.5 min, and the provisional CP2 brick (Z +0.761 / +0.345 / +0.217 against A/B's +0.506 / +0.139 / +0.045; tower and wall 5/5, bridge 2/5, overhang 5) got no repair. The run took 40.3 min and $10.29. Now a session interrupts a message past its turns (25) or 600 s, and the design prompt states the budget.

## Counting turns, and a wrap-up at the limit (issue #141)

`limits-20261116-mean` (stopped): #139 counted every `AssistantMessage` event as a turn; one turn can be several events. All three explore calls were interrupted at "25 turns" when the SDK reported 17, 17 and 15, before writing `design_note.json`, and were refused as `no_concepts` ($3.76). Turns are now distinct message ids, and at the limit the design call gets a short wrap-up (save the note, keep the passing package, stop). The run's ledger shows $5.51; $1.50 of it is a reshape call stopped at 0 turns by the run's stop, charged its whole budget by the rule for a call with no reported cost.


## Allround: capture won by a brick that cannot be built with (issue #164)

`fable_allround` had the best capture Z on the wide boxes: +0.955 / +0.984 / +0.687 on its own map, at 24.65 g (`RSI_RESULTS/fable_allround-20261117-opus`). The loop's objective rewarded only that. It reached it with a 58 mm pitch and wings to 28 mm across the wall, and that size costs everything else a build needs (`runs/objective-20261120T180941Z`, simulated, uncalibrated contact):

- **Grip.** No top-down stock-jaw grasp passes the strict rule (within 2 mm of the centre of mass, 30 % fingertip coverage). #153's relaxed grasp holds its 2 mm wing tips and shifts 1.45 mm and 0.80° over a 100 mm lift, against #153's bar of 1 mm and 1°.
- **Size.** It is 115.7 mm long and releases from 62.4 mm (A/B: 49.7 and 22.9 mm). The SO-101 reaches a 9-step overhang with it (A/B 11, twinhook4 12), and bridge(3) needs a 30 mm riser.
- **Arm build.** 0 of 7 overhang bricks seated in `runs/arm-build-20261120T141937Z`, from the maintainer's reading of its log. The run was killed before it wrote its report.
- **Error-tolerant overhang.** Its wide pitch does help here: the median noisy corbel reaches 3 steps out to 3 mm of placement error, against 2 mm for twinhook4 and gentle. A/B, at 4 mm, is still better.

Under the objective proposed in #164 (hard constraints on grip, length ≤ 70 mm, release ≤ 30 mm, arm overhang ≥ 11 and bridge riser ≤ 10 mm, then a Pareto order on Z, error-tolerant overhang, Z at μ 0.8 and overhang steps), allround breaks five constraints and is not kept. A/B, twinhook4 and gentle are all feasible, and none dominates another.

**Lesson:** an objective of capture alone is won by growing the brick. Grip, size and release height have to be terms, or constraints, from the start.

## Gentle's half-supported seat: what jams it, and candidate rules (issue #178)

All simulated, uncalibrated contact unless marked predicted. Runs: `runs/diag-gentle-edge-20261122/` (edge maps, contacts, sweeps, tune) and `runs/rsi/gentle-edge-20261122/` (one loop iteration).

**What jams it.** On its +x bare edge gentle seats only from -2 to 0 mm in X and within +-2 mm in Y (edge-map Z -0.38, 60 of 87 jam); A/B's same edge is +0.40. Two mechanisms (`gentle_plus_bare.json`):

- About +1 mm in X: the supporter's +x horn props the falling brick's centre-band body beside the pocket that should take it (contact normal 44 deg from vertical) while the brick's -x tooth bears on the supporter's slot wall (72 deg). A two-point wedge (DR2), at rest 2.7 mm high and 4 deg tilted.
- About 3 mm in X or Y: the brick tips about 16 deg toward the free side and its body is caught under the supporter's horn (contact normal pointing down).

**What parameters can do.** A one-at-a-time sweep of nine parameters (`sweep1.json`, 47 values, about 10 min) found only the hook lean (23 -> 18 deg: +x -0.38 -> -0.08); below 18 deg it levels off (`lean_low.json`). A joint Py-BOBYQA tune of eight parameters on the edge map (`tune-edge/tune.json`, 13 candidates, 11 min) found nothing beyond noise. The 18 deg lean breaks R4's hook depth; the loop's first fix (tip chamfer 0.4 mm) restored it: `gentle_lean18_ch04` keeps capture, improves both edges and the error-tolerant overhang (mean median steps 3.33 against 3.0), and costs friction margin (+0.83 against +0.93 at mu 0.8) and one gate overhang step (9 against 10). It is in the run's archive as a trade-off, not a replacement for gentle.

**Rule added:** DR12 (a lower hook lean shrinks the undercut).

**Candidate rules, not added** (one family, one seed each; to add once a design built on them confirms them):

1. On a half-supported seat, the hold-down undercut on the free side also traps a brick that tips toward the free side. Keep the undercut only where the seated hook needs it, and the body above it clear of a 16 deg tip.
2. The body beside a horn's pocket is a landing face: about 1 mm of X error gives a two-point wedge, so the pocket needs a lead-in at least as wide as the expected error.
3. On gentle a lower lean helped both bare edges, unlike the opposing centre-of-mass trade-off between the edges in #145's allround campaign; that trade-off is not general across families.

## The all-placement campaigns: rules and method (issue #184)

Two loop campaigns aimed at one brick that handles every placement (`runs/rsi/all-placement-20261122`, Claude roles, six iterations; `runs/rsi/all-placement-codex-20261122`, Codex roles, four iterations), simulated, uncalibrated contact. Best so far: `gentle_inboard_sill` (full-seat Z +0.978, Z at mu 0.8 +0.91, noisy corbel six steps to 2 mm, bare edges -0.13 / +0.60). Five local trims in the first campaign plateaued near 0 on the +x edge.

**Rules added:** DR13 (keep the centre of mass over the supported side) and DR14 (stop the pitch before the first load-bearing contact).

**Method:**

- **Check seated controls when you add a guide.** The guide tongue intercepted an approach the sill had seated; reworking it into a cheek moved the load to an adjacent tooth.
- **An edge-seat gain must carry through.** The corner rocker made the +x edge positive (+0.15) but lost full-seat Z (+0.922) and stayed at one step at 4 mm. Judge a change on both bare edges, the full seat and the noisy builds together, as the archive does.


## Z on four quarters: the stack and overhangs 1, 2 and 3 (issue #222)

The maintainer chose this on 2026-11-27, after campaigns 1 and 2 under `green_mm` (#208) produced no design above 3.75 mm.

- **The score is Z = ¼ Z_stack + ¼ Z_overhang1 + ¼ Z_overhang2 + ¼ Z_overhang3**, each (S − J) / N over the placement's grid cells within 16 mm of the aim, by cell area: the first loop's Z (#61) on the placements the short-term goal needs. If one brick stacks, many do, and an overhang of 3 needs each of its three reaching bricks to seat.
- **Why not the green zone.** One repeatable failing cell ends it, so every design scored 1.25–3.75 mm and the designer had no gradient. It was the minimum over six placements, and the bare edges (bridge arms, not the short-term goal) set it. Z rewards each cell that seats.
- **Overhang n is the reaching brick only.** Course n's reach (`Placement(n, n)`) is dropped onto an ideally built back-first corbel with course n's back brick (`Placement(n, n − 2)`) in place. The back brick and the bare edges stay as diagnostics (`--placements`). Overhang 3 needed a new layout, `plus_cantilever3`; one ideal drop of `fable_allround` on it seats (`tests/test_quarter_z.py`, simulated, uncalibrated contact).
- **16 mm disc.** Z16 is the floor and the old mean box; Z28 and Z40 break ties within 0.02. The early stop still refines every outcome change inside 16 mm.
- **Noisy builds are for finalists.** They cost about a minute per design and the single-brick drops carry their signal; `settings.run_builds` turns them on. The ideal MVP gate (stack 3, overhang 3) stays a hard constraint.
- **The screen** before the grid uses the same four placements: 40 seeded random drops within 16 mm, 10 each, at least 32 seated (the #47 rule). A brick that cannot seat one placement fails it.
- **Archive.** Bands on Z (below 0, 0–0.5, 0.5–0.8, 0.8–0.95, 0.95+); a design scored before #222 has no Z and is refused until rescored, never guessed.

**Calibration (#222, 2026-11-27; simulated, uncalibrated contact).** Screen seed 0 (`runs/quarterz-20261127-233337-screen`) and the default grid (`runs/quarterz-20261127-233337-<family>`), cold drop cache, 14 workers:

| design | screen | Z16 | full | overhang 1 | overhang 2 | overhang 3 | Z28 | grid (s) |
|---|---|---|---|---|---|---|---|---|
| ab | fail (1 of 10) | −0.26 | +0.08 | −0.35 | −0.29 | −0.47 | −0.18 | 158 |
| fable_allround | fail (3 of 12) | −0.33 | +0.92 | −0.70 | −0.74 | −0.78 | −0.14 | 478 |
| fable_twinhook4 | fail (3 of 12) | +0.17 | +0.91 | −0.07 | −0.08 | −0.09 | −0.01 | 174 |
| fable_gentle | fail (3 of 12) | −0.28 | +0.83 | −0.62 | −0.64 | −0.71 | −0.16 | 352 |

All three Fable designs stack (full Z 0.83–0.92) and none holds an overhang, matching the bench drops of a printed `allround` (stacking works, overhang fails). None passes the screen, so in verify none would reach the grid. The grid is slower than #208's: every outcome change inside 16 mm is refined now, including jammed against fell (they differ in Z), and the overhang 3 scene has eight bricks. A design that passes the screen seats most of the disc and has fewer changes to refine.

## The Agent SDK loop, the #164 goal and the held goal removed (issue #204)

The maintainer approved on 2026-11-28, after #223 showed CI at 25 minutes and more than half the test time spent on scrapped features. Tag `pre-debloat-2026-11-28` (`1f731c6`) keeps everything removed here.

- **Removed:** `loop/` (orchestrator, design log, lessons, rest pictures, config), `agents/` (runner, design, critic, wiring), `intake/`, the SDK loop's scoring steps (`engine/tune.py`, `report.py`, `screen.py`, `probe.py`), `search/` (it ran through `tools evaluate`), `tools evaluate`, `lessons/`, two scripts (`compare_eval`, `objective_baselines`), the `claude-agent-sdk` extra, and their tests.
- **Moved, unchanged:** `check_family` to `tools/`, `render` and `videos` to `tools/`, `novelty` to `director/`.
- **The director has one goal.** `verify.measure` (the #164 and held measurements), the Pareto archive and the #164 settings went with `tools evaluate`; `init` refuses any other `stage`, and a goal change may change only the goal's text (no radius setting is tightenable yet).
- The engine code of held placement, the pickup sim, the SO-101 arm, the fitted sim map and the extra families goes in the next strip issue.

## The paused engine features and the non-reference families removed (issue #227)

The maintainer approved on 2026-11-28 (the third part of the debloat, after #224 and #204). Tag `pre-debloat-2026-11-28` (`1f731c6`) keeps everything removed here.

- **SO-101 arm:** `engine/sim/arm.py`, `grasp.py`, `pickplace.py`, the 17 MB model in `data/so101/`, the arm scripts, and the grip, size and reach terms of the #164 objective.
- **Held placement (stage B):** `engine/sim/held.py`, `engine/heldmap.py`, `tools heldmap`, `docs/held-placement.md`, and the prop-guard and drone models (`engine/sim/guards.py`, `drone.py`), which only the held mission used. The drone's payload limit stays in `engine/gripper_spec.py`.
- **Pickup sim (R12):** `engine/sim/pickup.py`, `fork.py`, `funnel.py`, `engine/pickup_check.py`, `engine/predictor/pickup.py`, and the pickup task in `box_search`. `family.pickup()` and `GripFeature` stay: R10's magnet target is checked through them.
- **The first loop's scoring:** the fitted sim map (`engine/sim_map.py`) and the map half of the jam analysis (capture limits, `analyse`), Z over target boxes and held-out Z (`zscore.py` keeps `counts`, `z_band`, `inside`, `drop_pose`, `_sample`), the box-based quick check (`quick_check.py` keeps the quarter screen), `engine/validate.py`, `engine/bounce.py`, and `tools slices`, `mapdiff` and `friction`. `tools sweep` stays: it works on a grid run's drops.
- **Families:** the registry keeps `ab`, `fable_allround`, `fable_twinhook4` and `fable_gentle` (and the `twinhook` base). `fable_feather`, `fable_reach`, `fable_wide`, `fable_gentle_longhook`, `fable_gentle_tpuhook` and `prim` are removed; the dummy families `wedge` and `pyramid` moved to `tests/fixtures/`.
- **Behaviour unchanged** (simulated, uncalibrated contact): `gridscore ab` gives Z −0.2597 with the same quarters and rings as `runs/quarterz-20261127-233337-ab` (`runs/strip227-20261128-021519-ab`), and the ab screen at seed 0 the same line.

## Strict R2, D10 as a rule, R9 at 40 g and R10 deferred (issue #220)

Campaign 2 (`runs/rsi/radius-scratch-2`) did worse than the twinhook line, and two of the causes were in the rules. The maintainer added the mass and gripper decisions on 2026-11-29.

- **R2, strict.** A seated brick's collision and soft pieces stay inside its two cells, 2U × D in x and y, within 0.5 mm for mesh and chamfer rounding (`contract._check_footprint`, the check `footprint`). In z a brick may reach into the course below. Every campaign-2 design overran along x, by 2.33 to 3.64 U (`runs/footprint220-20261130-000502/footprint.json`), and so did two of campaign 1's: camsole by 1.9 mm along x and crosslide by 13.5 mm across y. The four references stay inside.
- **allround's cell depth covers its wings** (`WingedTwinHook.lattice`: D = body depth + 2 × wing = 56 mm). The geometry is unchanged, and so is the sim: its quarter screen at seed 0 repeats drop for drop (`runs/screen220-20261130-000614`, against `runs/quarterz-20261127-233337-screen`, simulated, uncalibrated contact). The test fixture `yfunnel` gets the same correction.
- **D10 is a hard rule** (`R11.capture_x` = U/2 − 16 mm, `R11.capture_y` = D/2 − 16 mm, design rule DR25). A release farther off than U/2 lands in the next seat and one farther than D/2 falls, so a smaller cell cannot reach Z = 1. ab (U = D = 25 mm) and twinhook4 (D = 30 mm) break it and stay as references only; gentle sits on the line (D/2 = 16 mm).
- **Design rules DR21 to DR25.** The twinhook line's general choices are rewritten without its anatomy, with campaign 2's diagnoses as the confirming runs: DR21 holds a half-supported brick down (highcrown, endfold, yawsaddle), DR22 engages retention after y has centred (loomrail), DR23 lets the guides set the seat while retention walls stand clear (edgekeel, switchlip), DR24 ends a retention guide along the insertion stroke (principle), and DR25 is the capture bound.
- **R9: a brick weighs at most 40 g** (was 25 g; maintainer, 2026-11-29). The aerial-assembly comparison in `tests/test_ab_family.py` still runs at the 25 g of its reference.
- **R10 is deferred** until a brick works: the gripper is designed for it afterwards (maintainer, 2026-11-29). `check_family` still reports R10's margins and verify still reports the magnet target, but neither counts as broken (`requirements.deferred_ids`, `check_family.broken_margins`), and the contract no longer requires a grip feature. Marking R10 active again in `docs/requirements.yaml` restores all three.
- **The design library** (`runs/library/`, git-ignored) is re-indexed by Z (#222). The four references are filed with their #222 grids (`runs/quarterz-20261127-233337-*`), and the cards that break R2 or D10 say so. The campaign designs have no Z yet.

## Best-of-5 rounds (issue #221)

Campaign 2 tried six new families and refined none: forced exploration counted every failing design as a stall, so the only one above zero (loomrail) was never revised. The maintainer replaced the director's explore-or-refine choice with a fixed round structure (2026-11-29/30):

- **Rounds:** 5 candidates; round 1 is 5 new designs, later rounds the champion and 4 new. The designers work in parallel.
- **Entry bar:** a new design is reworked until it passes the rules and the MVP gate, up to 5 attempts. The designer writes down what it deduces from each refusal.
- **Ranking:** passing the 32/40 screen first; passers by grid Z; the rest by screen Z. The winner gets 3 one-change revisions, and the champion is the best of the winner and its revisions.
- **Stop:** Z = 1 on the grid, 12 iterations (an iteration is a design that passed the screen), or 6 rounds.
- **Seeds:** allround may take a round-1 slot (`seeds`).
- **Holes found in review, 2026-11-30.** The winner and every revision are always gridded, because the critic needs maps and revisions would otherwise be compared on the screen's 40 fixed points. The screen judges all 40 drops, because an early stop leaves about 12, too few to rank by (three references tied at 3 of 12, `runs/quarterz-20261127-233337-screen`). The director writes a distinct brief per new design, and since `near_copy` calls every Solid3D design new, a 3D overlap (voxel IoU) is reported in the round report, not enforced. Designers run with 2 workers (`BRIXZLE_WORKERS`) and no full grid, so five at once don't compete with the driver's grids. The verifier audits only the winner and the revisions, since rankings use only measured numbers. A champion that first passes the screen is flagged in the report and the run continues.
- **One step sequence** (#205): `/rsi-loop` starts `drive.py` and reports; it runs no step itself.
- **Time (estimated** from campaign 2's medians, `runs/rsi/radius-scratch-2/timeline.jsonl`): about 80 to 95 min a round, 8 to 9.5 h for 6 rounds.

## The noisy builds and the r90 search removed (issue #235)

The maintainer, 2026-11-30: only the stack and the overhangs matter for now, and Z measures both (#222). The noisy builds (a tower and a back-first corbel built at 16 mm of error, with each failure replayed; #210) had been off since #222 and ran only for finalists. They were removed before the round loop's smoke run, together with `engine/objective.py`, the noisy corbel they used. Also removed: the r90 radius search (#206), out of verify since #208. `engine/radius.py` keeps the placements (`PLACEMENTS`, `QUARTERS`), `LABEL` and `_ideal_cfg`. The MVP gate (an ideal stack of 3 and overhang of 3) is not a noisy build, and stays. An old run's noisy-build settings are ignored when it is read.

## The drop zone: aim at the centre, free drop, x, y and height to 40 mm, 5° of tilt and yaw (issue #239)

The maintainer, 2026-11-30: "the goal is to drop". The drone flies toward a drop zone, aims at its centre and lets go; it may be off by up to 4 cm in x, y or z, or tilted, and the brick has to correct it.

- **No aim bias, no held release.** The score and the MVP gate aim at the centre (`radius._ideal_cfg`, `GateSettings.aim_bias` 0). `ErrorModel.aim_bias` keeps A/B's 3 mm default: A/B was designed for that biased aim (the old R5), so its regression, gate and structure tests pin it. `GridSettings.held` is gone. R5 is retired, and DR20 moved to `src/brixzle/rules/retired_rules.md`.
- **The drop zone.** x and y up to 40 mm (the score counts 16 mm), 5 to 40 mm above the seat, a tilt of up to 5° in pitch and roll together, and a yaw of up to 5°. The tilt and yaw bounds are guesses, about 3 times the measured hover worst (0.35° and 1.7°, `src/brixzle/data/hover-exp3-r2.json`), for the kick of a release.
- **The screen** samples all six dimensions (one Latin hypercube). **The grid** maps two releases, the nominal one (11.2 mm, level) and the worst corner as a key point (40 mm, pitched 5° so the reaching end drops, DR14, and yawed 5°). `z` is their mean; `z_nominal` and `z_corner` are kept. A full grid over height and tilt would multiply the sim time; one corner keeps a design near the 30-minute target.
- **Rules text fixed, no rule changed in substance:** "target box" became the drop-zone error (DR6–DR9), DR7 lost the bias, DR14 is written for a free drop, DR13 for overhangs 1–3, DR18 waits for the gripper, and the intro names all three readers.
- **Considered and dropped** (probes in this session): an R6 check on every sloped face in 3D refused none of the new designs and all four references; a general R13 wall check found every current design at 1.2 mm or more.
- Every Z changes with this score: the references and the best campaign designs are re-gridded before the next campaign.

## Scores tagged by rules, the nominal/corner split reported, a quick corner check (issue #242)

- Library cards and `designs.jsonl` lines carry the score they were measured under: `239` (the drop zone's two maps) or `222` (one map, a 3 mm aim, a level 11.2 mm release). `INDEX.md` lists the #239 entries first and the #222 ones apart, as not comparable: before this, slidefold_heel's 0.689 under #222 sat above heelkeeper's −0.322 under #239.
- The round report shows each grid Z with its nominal and corner parts (verify's summary had dropped them).
- In `runs/rsi/smoke239-20261130-151320` a revision's designer took 38.8 min (against 4.0 min in `smoke221`), reading the engine's source and writing its own corner traces. The designer now has `quick_check --corner` (five key points per quarter from the worst corner, about 50 s at 2 workers) and is told not to read the engine.

## R10: grippable required, the gripper's details suggested (issue #240)

The maintainer, 2026-11-30: the brick does need to be grippable, but the details may be better as a suggestion. R10 is active again, deferred since #220. At least one grip feature is hard (the contract and `R10.grippable`). The magnet target (`gripper_spec.target_check`) and the 35 g payload (`R10.within_payload`, in `check_family.ADVISORY`) are reported and never broken, so a 40 g brick (R9) is not refused on payload. Verify no longer adds a `gripper_interface` violation.

## New designs may build on the twin-hook joint (issue #245)

The maintainer, 2026-11-30: the twinhook designs failed as a whole, but the twin-hook joint was a good design. Under the drop-zone score it stacks well (stack Z 0.98 for allround, 0.71 for twinhook4), and its reaching brick is what fails (overhangs −0.1 to −0.73; `runs/dz239-*`, simulated, uncalibrated contact). The designer, director and goal text no longer push new designs away from the line: a design may keep the joint (`families/twinhook/base.py`) and fix the reach, and the director decides how many briefs use it. Resubmitting twinhook4, gentle or allround unchanged is not allowed, and library entries are still never a parent.
