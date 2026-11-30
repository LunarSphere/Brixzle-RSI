# The first error-radius campaign (#206)

How to start the first campaign of the error-radius goal from scratch, on Codex roles, from a clean worktree.
All results it produces are simulated, uncalibrated contact.

## Setup (once)

From your main checkout, make a worktree of `main` that shares the existing `runs/` folder (the drop cache, earlier
runs and `runs/designs.jsonl` live there):

```sh
cd ~/Repos/Brixzle-RSI
git fetch origin
git worktree add ../Brixzle-RSI-206 origin/main
cd ../Brixzle-RSI-206
ln -s ../Brixzle-RSI/runs runs
uv sync
codex --version     # the roles run on Codex: it must be on PATH and signed in
```

The loop refuses to start if another loop's lock (`.rsi-loop-active`) is in this checkout, and ends the run if a
tracked file changes, so keep this worktree clean while it runs.

## The design library

Every measured design gets a card in `runs/library/` (#215). `decide` adds each iteration on its own. To add a registry family, score it with the grid (Z on the four quarters, #222), then file it:

```sh
uv run python -m brixzle.engine.gridscore fable_allround --out runs/grid-<stamp>-fable_allround
uv run python -m brixzle.director.library add fable_allround --grid runs/grid-<stamp>-fable_allround
```

`python -m brixzle.director.library add-run runs/rsi/<name>` files every measured iteration of an earlier run.

## Start

The loop runs in rounds (#221). Nothing is a parent at the start: round 1 is five new designs, and `seeds` may put
a registry family in one of its slots, measured as it is.

```sh
uv run python -m brixzle.director.drive --run runs/rsi/radius-scratch-4 \
  --new "$(cat docs/campaign-206-goal.txt)" --settings '{"seeds": ["fable_allround"]}'
```

The settings and their defaults (`director/rounds.DEFAULTS`): `candidates` 5, `revisions` 3, `attempts` 5,
`max_rounds` 6, `max_iterations` 12 (an iteration is a design that passed the screen), `seeds` [],
`designer_workers` 2. `--checkpoints 2,4` stops before those rounds until
`python -m brixzle.director approve --run <run> --round N [--note "..."]`; `--minutes M` is a wall-clock safety limit.

Resume a stopped run with the same command without `--new` and `--settings`:

```sh
uv run python -m brixzle.director.drive --run runs/rsi/radius-scratch-4
```

From Claude Code, `/rsi-loop runs/rsi/radius-scratch-4 --new "..."` starts the same driver detached and reports each round.

## What to expect

- **One round, estimated.** The smoke run of 2 candidates and 1 revision took 33.6 min
  (`runs/rsi/smoke221-20261130-083755`: designers in parallel 15.6 min, screens 35 s each, the winner's grid and
  review 4 min, the revision 10 min), and campaign 3's round-1 designers took 14.4 min for five. Since #239 a grid maps
  two releases, about twice the time (allround about 9 min uncached). So a round of 5 candidates and 3 revisions is
  about 75 to 95 min, and six rounds 7.5 to 9.5 h. Every step's wall-clock is in `timeline.jsonl`, and each
  round's in `round-RR.json`.
- Each round writes `round-RR/report.md`: every candidate's screen and grid Z, the winner, the revisions, the
  champion and the runner-up, the 3D overlap (voxel IoU, reported only) and the times. It flags a champion that
  passes the screen for the first time; the run goes on.
- Each gridded design's maps are in `iter-NN/measured/grid/map-<placement>.png` (the worst corner's in `map-<placement>-corner.png`) and its jam analysis, on the nominal map, in `jams.json`. The round report shows each grid Z with its nominal and corner parts.
- `python -m brixzle.director status --run <run>` prints the budget: rounds, iterations and minutes.

## Known limits

- The gripper values (`src/brixzle/engine/gripper_spec.py`) are guesses until the bench tests.
- The yaw that releases the magnet is not simulated; design rule DR18 asks for seats that resist it once the gripper is chosen (R10).
- The release is a free drop over the drop zone (#239): up to 40 mm off in x and y, 5 to 40 mm above the seat, up to 5° of tilt and 5° of yaw, the last two guesses. The screen samples it at random; the grid maps the nominal release and the worst corner.
- Joint gaps of at least 0.2 mm are a design rule (DR19), not a check.
