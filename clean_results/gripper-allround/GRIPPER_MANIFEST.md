# Gripper manifest (#249)

Everything this attempt created or changed, so it can be scrapped completely.

- Issue: https://github.com/LunarSphere/Brixzle-RSI/issues/249
- Branch: `249-passive-gripper`, from `origin/main` @ 2d9a8d6
- Worktree: `/Users/kevius/Repos/Brixzle-RSI-249`

## Scrap commands

```sh
cd /Users/kevius/Repos/Brixzle-RSI
git worktree remove --force ../Brixzle-RSI-249
git branch -D 249-passive-gripper
git push origin --delete 249-passive-gripper   # only if it was pushed
gh issue close 249 --reason "not planned"
# plus every git-ignored output listed below (rm -rf)
```

## Log

| Step | What | Path | Tracked? |
|---|---|---|---|
| 1 | Filed issue #249 | GitHub | n/a |
| 2 | Created worktree and branch | `../Brixzle-RSI-249`, `249-passive-gripper` | n/a |
| 3 | This manifest | `clean_results/gripper-allround/GRIPPER_MANIFEST.md` | yes |

## Files edited outside `clean_results/gripper-allround/`

None yet.

## Git-ignored outputs

All inside the worktree, so `git worktree remove --force` deletes them:

- `.venv/` (made by `uv run`)
- `runs/gripper-20261203-1/allround_sections.png` (sections of the tracked STL)

Outside the worktree (scratch; `rm -rf` them):

- `/tmp/dl-249/`, `/tmp/sec249.py`, `/tmp/probe249.py`, `/tmp/goal.txt`
- `~/.claude/projects/-Users-kevius-Repos-Brixzle-RSI/*/tool-results/webfetch-17962780*.pdf` (two datasheet copies saved by the fetch tool)

## Dependencies installed

Nothing new: `uv run` installed the repo's locked packages into the worktree's `.venv`.

## External downloads

- `/tmp/dl-249/template.kicad_pcb` from github.com/bitcraze/crazyflie2-exp-template-electronics (deck header: 2 rows 22.0 mm apart, 10 pins, 2 mm pitch)
- Crazyflie 2.1 Brushless datasheet Rev 3 (PDF, twice, by the fetch tool)
