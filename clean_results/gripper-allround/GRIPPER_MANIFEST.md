# Gripper manifest (#249)

Everything this attempt created or changed, so it can be scrapped completely.

- Issue: https://github.com/LunarSphere/Brixzle-RSI/issues/249
- Branch: `249-passive-gripper`, from `origin/main` @ 2d9a8d6 (pushed, with a draft PR)
- Worktree: `/Users/kevius/Repos/Brixzle-RSI-249`

## Scrap commands

```sh
cd /Users/kevius/Repos/Brixzle-RSI
gh pr close 249-passive-gripper                      # the draft PR
git worktree remove --force ../Brixzle-RSI-249       # also deletes its .venv and runs/
git branch -D 249-passive-gripper
git push origin --delete 249-passive-gripper
gh issue close 249 --reason "not planned"
rm -rf /tmp/dl-249 /tmp/sec249.py /tmp/probe249.py /tmp/goal.txt
rm -rf /private/tmp/claude-501/s/517708728953/scratchpad
rm -f ~/.claude/projects/-Users-kevius-Repos-Brixzle-RSI/9c8f9e9d-d5f9-4718-844c-853d5a449b60/tool-results/webfetch-1796278047465-m7kiks.pdf
rm -f ~/.claude/projects/-Users-kevius-Repos-Brixzle-RSI/9c8f9e9d-d5f9-4718-844c-853d5a449b60/tool-results/webfetch-1796278064912-kk8xi1.pdf
```

`main` was never changed, so there is nothing to revert.

## Tracked files, all in `clean_results/gripper-allround/`

| Path | What |
|---|---|
| `REPORT.md`, `BENCH_PLAN.md`, `GRIPPER_MANIFEST.md` | The report, the bench plan and this file |
| `design.py` | The gripper: parameters, CAD, masses, checks |
| `station.py` | The pickup station: parameters, CAD, checks |
| `sim.py` | MuJoCo pickup, carrying and placement |
| `evaluate.py` | Seeded evaluation, writes to `runs/` |
| `figures.py` | Writes the parts, the board template and the figures |
| `test_gripper.py` | 19 tests |
| `gripper-and-base.3mf` | Bambu Studio project, four plates |
| `stls/gripper/`, `stls/base/` | 4 and 5 parts, lying as printed |
| `make_3mf.py`, `bambu-x2d-settings.json` | Writes the two above; the X2D profile exported by Bambu Studio |
| `gripper/` | 4 parts, STL and STEP |
| `station/` | 5 parts, STL and STEP, and `board-template.svg` (only needed without the printed base) |
| `assembly.png`, `mechanism.png`, `sequence.png` | Figures |
| `ASSEMBLY.md`, `SHOPPING_LIST.md` | Build steps and parts to buy |
| `assembly-guide.png`, `assembly_guide.py` | Labelled assembly drawing and its script |
| `gripper-demo.mp4`, `make_video.py` | Slow-motion MuJoCo video of the arms closing and opening, and its script (about 6 MB; not committed) |
| `results/final-seed5000.json`, `results/final-seed5000-code.diff` | Copy of the final evaluation, and the uncommitted code it ran with |
| `results/final-seed3000.json` | The evaluation before the see-saws changed |
| `ref/` | Crazyflie meshes copied from aerial-assembly @ fc4f724, with `SOURCE.md` |

## Files edited outside that directory

None.

## Git-ignored outputs

In the worktree, deleted with it: `.venv/`, `__pycache__/`, `.pytest_cache/`, and in `runs/`:

- `gripper-20261203-1/`: section and debug pictures
- `gripper-<UTC>-v1` to `-v8b`, `-w0`, `-w1`: tuning runs. **Pickup scores before `w0` used a test that was too lenient.**
- `gripper-<UTC>-final`: several folders. `gripper-20261203T225346Z-final` is the cited one; `gripper-<UTC>-search` holds the wider-search test; `gripper-20261203T210938Z-final` is the one before the see-saws changed; I stopped the others after design changes.

Outside the worktree (see the scrap commands): scratch scripts and logs in the session's scratchpad and `/tmp`, and two copies of the datasheet saved by the fetch tool.

## Dependencies installed

Nothing new: `uv run` put the repo's locked packages into the worktree's `.venv`.

## External downloads

- `/tmp/dl-249/template.kicad_pcb` from github.com/bitcraze/crazyflie2-exp-template-electronics
- Crazyflie 2.1 Brushless datasheet Rev 3 (PDF, twice)
