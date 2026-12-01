# Architecture

The director loop (#165) and the evaluation engine it measures with. The Agent SDK loop, its agents, the intake and the orchestrator were removed in #204 (tag `pre-debloat-2026-11-28` has them).

## The error-radius goal (#206)

Since #206 a new director run (`python -m brixzle.director init`, `director.drive`) defaults to this goal; the `held` and #164 goals remain for old runs (`settings.stage`). The gripper and the landing pad are designed by hand outside the loop; the loop designs bricks only.

- **Score** (`engine/gridscore.py`, #222; the grid since #208): **Z = ¼ Z_stack + ¼ Z_overhang1 + ¼ Z_overhang2 + ¼ Z_overhang3**, each Z = (S - J) / N over that placement's grid cells whose centre lies within 16 mm (`GridSettings.z_ring_mm`) of the drop zone's centre, by cell area, and averaged over two maps, the nominal release and the worst corner (#239, below): seated +1, jammed -1, wrong valley and fell 0. The four placements are `radius.QUARTERS`: the full seat (`full`, stacking) and the reaching brick of a back-first corbel's courses 1, 2 and 3 (`corbel_reach`, `corbel_reach2`, `corbel_reach3`; trials layouts `plus_anchored`, `plus_cantilever`, `plus_cantilever3`), each dropped with every brick below it, and its course's back brick, ideally placed. The result carries `z`, `z_quarters` and `z_rings` (the same mean over the 16, 28 and 40 mm discs). `green_mm`, the largest disc radius about the aim inside which every release seats on every gridded placement, is kept as a diagnostic; the bare edges and the corbel's back brick can still be gridded with `--placements`. Drops on an X-Y grid out to 40 mm: 7.5 mm coarse cells, then any coarse cell touching a different outcome splits into its 3 x 3 fine cells (2.5 mm) around its own centre, so its drop is reused and every drop lies on one 2.5 mm lattice; this repeats until nothing is left to split. Plains of one outcome stay coarse. Once a placement fails within 16 mm, cells past its nearest failure are refined only if they reach inside the 16 mm disc Z is counted over (early stop, #222). The zone ends at the near edge of the nearest failing cell. The nearest failure is rerun at friction 0.2-0.5 with 3 seeded shifts; if it does not repeat (jam_analysis's rule) it is tolerated as solver noise, even if its neighbours failed too, and the search continues with the next nearest until one repeats (maintainer, 2026-11-26; #218 widened it from lone cells). Z = (S - J) / N per ring (16, 28, 40 mm, by cell area). All placements share one `DropPool` with a worker per core and the drop cache. On A/B under #208's six placements and held release (`runs/grid208-20261126-090821-ab-all`, 14 workers, simulated, uncalibrated contact): 1023 drops (362 from the cache) in 44.9 s, of which coarse 26.1 s, refinement 2.4 s and jam analysis 12.1 s; the green zone is 3.75 mm (corbel reach and both bare edges) and 6.25 mm (full seat). `python -m brixzle.engine.gridscore <family>` runs it alone and writes `grid.json`, `jams.json`, `drops.json.gz` (for `tools contacts`) and `map-<placement>.png`.
- **Jam analysis on the grid** (`gridscore.analyse_jams`, reusing `engine/jam_analysis.py`, #49): per placement, the failing fine cells within two fine cells of the green zone's edge (the nearest six) are rerun at each friction with seeded shifts, the repeatable ones are grouped into bands of touching cells, and each band's representative drop is reduced to its contact sites, named on both bodies, with the holding set and the mechanism. The frames now handle the bare-edge and corbel layouts (`trials.edge_layout`, with the base shifted v0 voxels). A brick resting out of plane is a "3D effect": the 2D holding-set reduction stops, but its sites are still named.
- **3D contacts (#214):** for a family that varies along Y, the jam analysis cannot reduce contacts to an X-Z slice, so `jam_analysis.contact_sites_3d` reports the touching contacts at rest instead: per body touched, points within 2 mm merged into a site, its position in the falling brick's own frame, its mean normal and its share of the weight. They are in `jams.json` (`contacts_3d`), the grid's jam summary and the build-failure replays.
- **The design library (#215):** `runs/library/` (git-ignored, shared by every worktree through the `runs/` link) holds one folder per design measured: its `family.py` (and the shared base a thin subclass needs), `card.md` (the idea, Z, Z and green zone per placement, strengths and weaknesses with numbers, the jam bands with their named contacts, the critic's diagnosis and the archive's verdict), `scores.json`, the maps, `jams.json`, three orthographic views and the STL. `INDEX.md` lists them all, best Z first (#222; an entry scored before #222 has no Z and is listed last until it is rescored). `decide` adds each iteration when it records it (`director/library.add_iteration`); `python -m brixzle.director.library add <spec> --grid <dir>` adds a registry family or any grid run. The roles read it; no entry is ever a parent, so a campaign starts with no parent, knowing everything tried so far; a new design may still build on the twin-hook joint (#245).
- **The whole corbel (#210):** two more grid placements (since #222 the second reach is in the score, the back brick a diagnostic, and the third reach `corbel_reach3` was added) cover the corbel past its first reach: `corbel_back`, a back brick from course 2 up, landing across the back brick below and the reach that cantilevers past it (`trials` layout `back_cantilever`), and `corbel_reach2`, the second reach (`plus_cantilever`). The noisy builds of #210 (a tower and a corbel built at 16 mm of error, with each failure replayed) were removed in #235. The band archive breaks a green-zone tie on the second-weakest placement's green zone (`second_mm`). On A/B (`runs/grid210-20261126-104850-ab`, simulated, uncalibrated contact): the second reach is now the weakest placement at 1.77 mm, the back brick 6.25 mm; six placements took 117.8 s with a cold cache while a campaign shared the 14 cores. Adding the layout changed the drop cache's geometry key, so earlier cached drops miss once.
- **r90** (`radius_search`, #206) left verify in #208: random disc samples miss jam pockets, and the ring Z values carry its seat-rate signal. It was removed in #235; `engine/radius.py` holds only the placements.
- **The drop zone (#239):** the drone flies to a drop zone, aims at its centre and drops. The release may be off by up to 40 mm in x and y, 5 to 40 mm above the seat, tilted up to 5° and yawed up to 5° (`radius.CLEAR_MIN_MM`, `HEIGHT_MAX_MM`, `TILT_MAX_DEG`, `YAW_MAX_DEG`; the tilt and yaw bounds are guesses, about 3 times the measured hover worst). The screen samples all of it at random (`quick_check.quarter_poses`, one Latin hypercube over six dimensions). The grid maps two releases (`GridSettings.maps`, `radius.release`): the nominal one and the worst corner (40 mm high, pitched 5° so the reaching end drops, yawed 5°), each a full X-Y map (the jam analysis runs on the nominal map; on the corner's too with `GridSettings.corner_jams`, about 80 s more on allround); `z` is their mean, with `z_nominal` and `z_corner` kept (`gridscore.combine_maps`), and the corner's files are `map-<placement>-corner.png`, `drops-corner.json.gz` and, with `corner_jams`, `jams-corner.json`. On allround each map costs about 4–5 min uncached (its reaching drops take 2–5 s each; corner map with a warm cache: noise check 30 s, jam analysis 80 s, `GS._grid_one`, simulated, uncalibrated contact). The score and the MVP gate aim at the centre (`radius._ideal_cfg`, `GateSettings.aim_bias` 0); `ErrorModel.aim_bias` keeps A/B's 3 mm default for the ported tools and their tests. The held release left the score (`GridSettings.held` is gone). A designer checks the corner quickly with `quick_check --corner` (#242): each quarter at five key points (the aim and ±8 mm) from the worst corner, about 50 s on allround at the 2-worker cap (`runs/check-20261201T002015892921Z-fable_allround-corner`). Library cards and `designs.jsonl` lines are tagged by the score they were measured under (`rules`: `239`, or `222` for the earlier one-map score at a 3 mm aim), and `INDEX.md` lists them apart, since the two are not comparable (#242).
- **Hover and drop (#218, superseded by the drop zone):** the score and the MVP gate released every brick in a free drop from 11.2 mm, the top of the drone's hover wobble (`GridSettings.z_frac` 1.0). The held release's descent speed, stop threshold and dwell were guesses, and the reaching placements turned on them: for `allround`, a 0.05 s versus a 0.5 s dwell moved plus_bare from 24.0 to 7.3 mm and corbel_reach from 3.75 to 8.8 mm (`runs/grid210-20261126-111949-fable_allround`, `runs/dwell-20261126-121511`). With a free drop, `allround` keeps 23.8 mm on the full seat and 23.3 mm on the corbel back brick, but its bare edges and corbel reaches fall to 1.25 mm (`runs/freedrop-20261126-122146`, simulated, uncalibrated contact). On the bench a printed `allround` dropped onto a full seat seats almost always (maintainer, 2026-11-26); reaching bricks have not been drop-tested yet.
- **Held release** (`trials.TrialConfig.held`, the #206 default; out of the score since #239, the code kept for the structure tools): the gripper holds the brick's attitude and lowers it at no more than 0.1 m/s until it stops sinking, then lets go; sideways, contacts steer it, as a compliant mount would. It was the default for the score, the noisy builds and the MVP gate until #218. The yaw that shears the magnet off is not simulated (design rule DR18). On A/B at 8 mm (8 drops each, simulated, uncalibrated contact) the bare edges and the corbel reach seated 3/8, 3/8 and 2/8 by free drop and 5/8, 7/8 and 4/8 held; the full seat 8/8 both ways.
- **Verify** (`director/verify.measure_radius`), cheapest first, each part saved so a cut-off step resumes: the family check (the contract, with the strict R2 footprint, and the rule margins, with D10's `R11.capture_x` and `R11.capture_y`, #220) at least one grip feature (R10, #240), and the gripper interface (`engine/gripper_spec.py`, guesses until the bench tests; reported, not enforced: a suggestion); the MVP gate (`structure_gate.MVP`: a stack of 3 and a back-first overhang of at least 3, ideal placement, free drop); the quarter screen (`quick_check.quarter_screen`, #222: 40 seeded random free drops over the drop zone, #239 (x and y within 16 mm, 5 to 40 mm high, up to 5° of tilt and yaw), 10 per quarter interleaved, at least 32 seated; since #221 all 40 are judged, with no early stop, so its Z ranks a round's candidates; a design that fails it gets the violation `screen`); the grid score on the four quarters at the nominal release and the worst corner (#239), with its jam analysis and maps in `measured/grid/`, for a design that passed the screen, a round's winner and every revision (`until="grid"`, whatever the screen said). The noisy builds that once followed were removed in #235. `until` (`check`, `gate`, `screen`, `grid`) names the last stage to run, and a finished stage is never re-run. Each stage's wall-clock is in `measured.stage_seconds`.
- **Archive by Z band** (`director/archive.BandArchive`, #222): the best design in each band of Z (below 0, 0-0.5, 0.5-0.8, 0.8-0.95, 0.95+). Within a band Z16 decides; a difference under 0.02 (`Z_TIE`, about one fine cell's share of the 16 mm disc) is a tie, broken by Z28, then Z40, then each placement's green zone weakest first (leximin, #214, ties within 1.25 mm). A record without Z (scored before #222) is refused for a rescore. A new idea competes in its own band. Before #222 the bands were green-zone bands (below 16, 16-22, 22-28, 28-34, 34+ mm) and overhang and stack from the noisy builds broke ties.
- **Rounds** (`director/rounds.py`, #221): the director's forced exploration (`explore_every`, `stall_explore`, `decide.explore_due`) is gone. Each round is 5 candidates (round 1: 5 new designs, or fewer with `seeds`; later: the champion and 4 new), ranked by the best measurement two designs share (passing the screen first; two gridded designs by `archive.better`; otherwise screen Z over all 40 drops, then more seated, then fewer jams). The winner gets 3 one-change revisions, and the champion is the best of the winner and its revisions. The run stops at Z = 1 on the grid, after 12 iterations (designs that passed the screen) or after 6 rounds.
- **The record of designs tried** (`decide.log_design`): when the director decides on an iteration, its design, score, violations, the archive's verdict and the critic's `Mechanism:` line are appended to `<run>/designs.jsonl` and to the shared, git-ignored `runs/designs.jsonl`, which later runs' directors read. Each line names the rules it was judged under (`"rules": "206"`).

## The self-steering loop

Issue #165, in rounds since #221. The twinhook line beat the SDK loop because the maintainer steered between rounds: they kept each step to one change and had every claim rerun (`docs/november-16-2026-concise.md`). Campaign 2 (`runs/rsi/radius-scratch-2`) showed what forced exploration does instead: six new families and none refined. The round loop fixes both: new ideas come in a fixed number per round, and the best one is always refined.

    uv run python -m brixzle.director.drive --run runs/rsi/<name> --new "<goal>" [--settings JSON] [--checkpoints 2,4] [--minutes M]
    /rsi-loop runs/rsi/<name> --new "<goal>"      # Claude Code: starts the same driver detached and reports each round

**One step sequence** (#205). `director/drive.py` is the loop: every deterministic step is the CLI (`python -m brixzle.director`), every role a `codex exec` call with its instructions from `.claude/agents/rsi-<role>.md`. `/rsi-loop` runs no step itself.

**A round** (`Driver._round`, saved in `round-RR.json` as it goes, so a stopped run resumes where it was):

1. **Briefs:** the director writes `round-RR/briefs.json`, one brief per new design, each naming a different `mechanism` (`rounds.brief_problems` refuses a wrong count or a repeat; the director gets the reason once).
2. **Designs, in parallel:** each new design has its own `iter-NN/` (brief `kind: "new"`). Its designer runs with `BRIXZLE_WORKERS` = 2 (`role_env`; every pool in the engine reads the cap through `brixzle.workers.cpu_limit`), then `check` and `verify --until gate`. A refusal goes back to the designer with its reason (and the stderr tail of a crash), up to `attempts` times; each refused attempt's files move to `iter-NN/refused-K/`, a name only the driver uses (#237). A design refused every time is dropped. A seed (`kind: "seed"`) is a registry family measured as it is.
3. **Screens,** one design at a time: `verify --until screen`, all 40 drops. A design that passed the screen is gridded.
4. **Ranking and the winner:** `rounds.rank`; the winner is gridded if it is not yet, and reviewed (the verifier and the critic, in parallel).
5. **Revisions,** one after another: the director writes the revision's `iter-NN/decision.json` (one change of 1 to 3 units, `rounds.revision_problems`) from the best so far; the designer makes it (same attempt bar, `check` freezing everything else); `verify --until grid`; the review. A revision that never passes uses up its turn.
6. **The champion** is `rounds.champion(winner, revisions)`. The round's `report.md` lists every design's screen and grid Z, the winner, the revisions, the champion, the runner-up, the 3D overlap of the candidates (`novelty.overlaps`, voxel IoU, reported only: `near_copy` calls every Solid3D design new) and the times, and flags a champion that passes the screen for the first time. `guard` runs at the end of every round.

| Role | Reads | Writes |
|---|---|---|
| director | `goal.json`, `STATE.md`, the round reports, the library, the champion's or parent's files | `round-RR/briefs.json` or `iter-NN/decision.json`, and `STATE.md` |
| designer | `iter-NN/brief.json`, the parent's `family.py`, the library, the tools | `iter-NN/<module>/`, `design_note.md`, `claim.json` |
| verifier | the note, `verified.json`, cited runs (the winner and the revisions) | `audit.md` |
| critic | `verified.json`, the grid's maps and `jams.json`, and the tools' contacts (gridded designs) | `diagnosis.md` |

**Deterministic steps** (`python -m brixzle.director`, `src/brixzle/director/`): `init` (the run and the lock), `check` (the one-change check; a seed passes unchanged), `verify --until gate|screen|grid` (the measurement in stages, the claim compared once gridded, a gridded design offered to the archive), `log` (the design's line in `designs.jsonl` and its library card), `overlap`, `approve` (a checkpointed round), `status`, `guard` and `finish`. A candidate folder that holds two packages is reported as a reason (`CandidateError`), never a traceback.

**Bounds**, enforced by code:

- **Writes only inside the run.** While `.rsi-loop-active` (the lock) exists, a PreToolUse hook (`.claude/settings.json` for Claude Code, `.codex/hooks.json` for Codex, both running `director/guard.py`) refuses any write outside the run directory. That covers `docs/requirements.md`, `rules/`, the scorer, the sim, the caches, `.claude/` and the lock. It also refuses a Bash command that writes outside the run, and reads of the lock's `deny_read` paths. Under Codex (codex-cli 0.171.0, measured 2026-11-28, `runs/codexhook-20261128-030559/`), the hook is loaded from the run's parent folders inside a trusted project, shell commands arrive as `Bash` and edits as `apply_patch`, whose every path must be inside the run (#231). Without a lock, the hook does nothing.
- **The tracked tree must not change.** `guard` runs after every round and ends the run on any change.
- **One change per revision.** `check` compares the revision's module with its parent's, definition by definition, and refuses any change outside `may_change`.
- **Verified before acted on.** Rankings and champions use only the numbers `verify` measured; the designer's numbers are compared once its design is gridded, and the verifier audits the winner's and each revision's prose.
- **Budgets.** `max_rounds` and `max_iterations` (settings) and an optional wall clock (`--minutes`).
- **Human checkpoints are optional.** Rounds given by `--checkpoints` wait for `approve`, whose note goes to the director's briefs.

The band archive (`director/archive.BandArchive`) stays as a record of the best gridded design per Z band; it no longer chooses parents.

## Tools for the mechanical steps

Issue #163. The hand-run twinhook line spent LLM turns on steps that are mechanical: re-dropping failing poses, reading rest contacts, splitting Z by slice, comparing two maps, sweeping one parameter, and running the stages by hand-written script. `python -m brixzle.tools <tool>` does each one deterministically. Each tool writes `runs/<tool>-<UTC>-<family>/result.json` and prints a short JSON summary for an agent to read.

| Tool | Does | Sim |
|---|---|---|
| `redrop` | Chosen drops of a grid run (`drops.json.gz`, by outcome, placement, a seeded sample), at a friction | yes, cached |
| `edgemap` | Fixed drop grids for both half-supported edges and the first two reaching corbel seats (#172) | yes, cached |
| `contacts` | The same, with each drop's rest pose and its contacts grouped by the pair touching | yes, cached |
| `sweep` | One parameter over a list of values, on a grid run's drops; a value the family refuses is reported | yes, cached |
| `diffdesign` | Changed parameters and fingerprint items between two designs (#162) | no |
| `gate`, `ring` | The stages alone | yes, cached |

A family is a registry name or `<root>:<module>`.

**Half-supported seats (#172).** `edgemap` measures both bare edges on the same 87 poses and the anchored and cantilevered positive-X corbel seats on 13 poses each. The bare map resolves offsets near the aim at its nominal height, with sparse outer cells and lower and higher release heights. Each row keeps the layout, error about aim, signed world-space release displacement and exact input sample. Tipped jams count toward J. To diagnose an edge, use `contacts <family> --map <edgemap-run> --edge-case <layout> --outcomes jammed`. The intended push target is the lower of the two bare-edge Z values. Keep the sequential noisy corbel and the structure gate as build evidence.

The earlier allround campaign shifted the centre of mass toward opposite sides to help the two edges individually. That trade-off is family-specific (`runs/opus/campaign-log.md`). Treat a change that improves one edge as a hypothesis until the other edge has been measured as well.


**The drop cache** (`engine/drop_cache.py`). A drop depends only on what the rigs build and on its pose. So `DropPool` reads a drop that was already simulated for the same key and stores new ones, when `BRIXZLE_DROP_CACHE` is set (the tools set it). The key covers:

- the sim geometry: each part's collision pieces, mass, centre of mass and inertia, the lattice, the release lift, both rigs' seats, and their bases;
- the source of `engine/sim/`, `families/builders.py` and `engine/box_search.py`;
- the trial config;
- the job: course, pose and options.

Names and parameter values are not in the key. Two designs that build the same scene share drops, for example the #162 port and refactor.

Gate and ring results are kept whole, by the family's fingerprint without parameter values, bounds or rule margins, together with the engine's code. A result read back is marked `cached_from`.

Unset, as in the loop and the tests, every drop is simulated. A cached result is an earlier sim result (simulated, uncalibrated contact), not a new one.

## Evaluation engine (no LLM)

The score is the grid (see [The error-radius goal](#the-error-radius-goal-206)): free drops on an X-Y grid per placement, Z within 16 mm averaged over the stack and overhangs 1-3 (#222), with the quarter screen before it (`engine/quick_check.py`). Placement only (R11): pickup is the landing pad's job (R12, not planned), and the pickup trial was removed in #227.

1. **Analytic predictor.** It is not part of the score (issue #61). The jam analysis uses its stability tests to explain jams. It takes a 2D section of the brick in X, Z and θ. For each pose, it steps through
   - find the first contact (configuration-space geometry);
   - decide slide or stick, from the friction cone;
   - find the next contact;
   - at two or more contacts, run a jam test, which asks whether friction can hold the part still.

   It repeats this across μ ≈ 0.2–0.5 in seconds. Issue #11 checked it against the sim ([`predictor-validation.md`](predictor-validation.md); the check's code, `engine/validate.py`, was removed in #227 and is in the tag `pre-debloat-2026-11-28`).
2. **Sim.** MuJoCo drops (`engine/sim/trials.DropRig`) in parallel worker processes (`box_search.DropPool`), with the drop cache. The older bisection on a box's scale (`box_search.box_search`) is kept; the fitted sim map and Z over target boxes of the first loop were removed in #227.

### Jam analysis

`engine/jam_analysis.py` takes the grid's failing cells nearest each placement's aim (`gridscore.jam_candidates`) and tells the critic which are real and what holds the brick. The failure type (jammed, wrong valley, fell) comes from the sim. The mechanism comes from the predictor's stability tests, applied to the sim's contacts.

A family that varies along Y (any `Solid3D`, issue #105) gets steps 1 and 2 as usual, but step 3 stops at the sim: each band reports the failure type, the rest pose (`rest_pose`), the contact count and the share of force along Y, with no sites, no holding set and no mechanism (`sim_only`). A 2D reduction of one XZ slice does not describe such a brick, and the summary says so.

1. **Repeatable or one-off.** Each cell is re-run with 3 seeds at each friction coefficient (0.2, 0.3, 0.4, 0.5). A seed shifts the pose by up to 5% of a fine grid cell. A cell is repeatable if it fails at least two thirds of the seeds at some friction; otherwise it is a one-off (solver noise).
2. **Bands.** Repeatable cells that touch, on one placement, form a band.
3. **Contacts.** The drop nearest each band's centre is run again, and its contacts at rest are reduced:
   - keep the contacts between the brick and what it rests on that still touch;
   - flatten them to the X–Z plane and merge points that lie together into sites. A flat patch becomes its two end points, the rule the predictor uses. A site must carry more than 5% of the brick's weight;
   - if the brick rests out of plane (more than 1 mm in Y, or rolled or yawed more than 2°), or more than a quarter of the sites' force is along Y, the band is a **3D effect** and the reduction stops;
   - otherwise find the smallest set of sites whose friction can balance gravity, with the predictor's weak-stability test at the sim's friction. MuJoCo's own split of the load is not trusted;
   - name each contact: which face or corner of the falling brick touches which face or corner below, with the predictor's stick margin and the Whitney (1982) wedging test.
4. **Reading the result:**
   - one contact: stuck on a face too shallow for its friction (R6);
   - two contacts: both sticking (Balkcom & Trinkle 2002), and wedged if they push from opposite sides with the line between them inside both friction cones (Whitney 1982);
   - three or more: reported as found;
   - a set that holds without friction is a stable rest away from the seat, not a friction jam.


**Output:** `jams.json` beside the grid (`gridscore.analyse_jams`). Sim results are labelled "simulated, uncalibrated contact" and the mechanism "predicted, quasi-static 2D".

### How the gate builds (#137)

Every gate build aims each drop at its supporter's measured pose (`GateSettings.aim_at_supporter`, default on; the drone is assumed to place relative to the brick it builds on), and the overhang is built back-first, as the maintainer's lab builds: in course k a back brick at voxel k − 2, then the reaching-out brick at voxel k (`structures.corbel`, placed in that order). `overhang_n` is the number of reaching-out bricks seated from course 0 up (the majority over repeats). `overhang_build = "staircase"` and `aim_at_supporter = False` give the old gate. A/B's gate overhang went from 5 to 9 and its bridge from 3/5 to 5/5; the gate takes about 60 s for A/B, against about 27 s before.

### Ring build

Issue #89. `engine/sim/ring_build.py` builds the ring a family's `RingKit` plans (see `docs/family-interface.md`), course by course, with the scene's bodies from `builders.ring_bodies` and the kit's base as static pieces. Each brick is released `release_lift_mm` above its seat, judged against its seat carried on the brick below, and the build stops at the first brick that does not seat or at a collapse (#81's test). A family with no kit gives `no_ring_kit`. `engine/ring_cells.py` ports aerial-assembly's ring (turn piece, corner straight, closer, the column check and the assembly order) as `kit_from_cell`. Output: `runs/ring-<UTC>-<family>/ring.json`, labelled "simulated, uncalibrated contact". `python -m brixzle.engine.sim.ring_build --family ab --courses 2`.

### Structure builds

Issue #81. `engine/structures.py` and `engine/sim/assemble.py` port aerial-assembly's trial structures and its sequential assembly trial to the family interface.

- **Structures** (`structures.py`):
  - `tower(height)`: a stack bond.
  - `overhang(n, direction)`: one brick per course, stepping one voxel past a two-voxel base.
  - `wall(width, height)`: a running bond.
  - `bridge(arm_courses)`: two corbelled arms closed by a key brick.

  Each lists its bricks as `Placement`s and its anchored bases as voxel ranges. They are laid out for a two-voxel brick; `structure_for` raises `ValueError` for any other `span_voxels`.
- **Order** (`assembly_order`): supporters first, lowest course first, and a brick only when its nominal approach is clear of the bricks already placed. The approach is a vertical drop, then the final stroke of length `release_lift_mm` along `insertion_axis`. The check uses the brick's section outline at its seat, which must be upright or turned 180° about Z.
- **Assembly** (`assemble`): each brick is released above its seat, with the error model's sample, and judged against its seat on its actual supporter. The build stops at the first brick that does not seat, or at a collapse: a placed brick leaves its seat on its supporter (judged against the supporter's actual pose), or a brick touches the floor (#135; before, a placed brick moving more than 2 mm in one stage or sag beyond half a course also counted). Sag and stage motion are reported, not judged. It returns the status, the bricks placed and stable, the largest sag, each stage and the wall-clock.
- **Repeats** (`repeat_builds`, `repeat_structures`): a structure is judged on 5 seeded builds, each brick's release moved by a seeded offset of up to 0.05 mm in X and Y, and passes when most complete. An ideal drop onto a symmetric seat can tip either way on numerical noise (issue #98: A/B's bridge flipped between 7 of 7 and 3 of 7 when friction moved by 5e-5), so one deterministic build is not a reliable verdict. The repeats run in parallel processes.
- **Push** (`push_test`): an ideal build, then a ramped sideways force on the top brick until it moves (R3).
- **Output:** `runs/builds-<UTC>-<family>-<structure>/builds.json` (every repeat) or, for one build, `runs/build-…/build.json`, with the family, parameters, seeds and config, labelled "simulated, uncalibrated contact". `python -m brixzle.engine.sim.assemble <structure> --family <name> --ideal` runs the repeats (`--repeats 1` builds once, without jitter).

Only ideal placement is reported so far.

## Files

| Path | Written by | Read by |
|---|---|---|
| `docs/requirements.md`, `requirements.yaml` | people | the roles |
| `src/brixzle/rules/design_rules.md`, `src/brixzle/rules/citations.md` | people, with Claude's help | designer and critic |
| `src/brixzle/data/error-*.json` | copied from aerial-assembly | evaluation engine |
| `src/brixzle/families/<name>/` | people (the reference designs) | evaluation engine; a run's designs live in `runs/rsi/<run>/iter-NN/` |
| `runs/rsi/<run>/iter-NN/` | the director loop's roles and steps | the next roles, and the design library |

## Open questions

- The drop zone's height range (5 to 40 mm) is the maintainer's; its tilt and yaw bounds (5° each) are guesses, about 3 times the measured hover worst. Bench drops should measure the release's real tilt and yaw (#239).
- The analytic predictor is quasi-static and 2D. Issue #11 checked it against the sim on the A/B baseline; [`predictor-validation.md`](predictor-validation.md) says where it can be trusted (seated or not and the capture edge, yes; the failure class, no).

## Future work

- **Design the gripper for the chosen brick (issue #24).** The gripper is designed after the loop has settled on a brick, not together with it. It can be any non-actuated type (a fork, a hook or something else), and it uses the brick's grip features (R10, issue #50). The pickup trial, the pickup predictor and the checks against today's fork are kept in the code for that step.
