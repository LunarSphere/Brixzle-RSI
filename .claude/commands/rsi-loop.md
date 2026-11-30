---
description: Run the self-steering brick-design loop (#165, rounds since #221) through drive.py, and report each round
argument-hint: <run dir> [--new "<goal>"] [--settings '<json>'] [--checkpoints 2,4] [--minutes M]
---

You start or resume Brixzle-RSI's round loop (issues #165 and #221) and report on it. The loop itself is
`python -m brixzle.director.drive`: every step and every role call (Codex) is there, so you never run a role
or a step yourself (#205: one step sequence).

**Arguments:** $ARGUMENTS

1. Read `CLAUDE.md` and `docs/architecture.md`, section "The self-steering loop".
2. **Start or resume it detached**, so it outlives a 10-minute command (a round takes about 75–95 min, estimated in `docs/campaign-206.md`):
   - new: `nohup uv run python -m brixzle.director.drive --run <run> --new "<goal>" [--settings '<json>'] [--checkpoints ...] [--minutes M] > <run>.drive.log 2>&1 &`
   - resume (no `--new`, no `--settings`): the same command without them. A finished stage is never re-run.
   Never start a second driver on the same run: check `ps` for one first.
3. **Report each round** as `<run>/round-RR/report.md` appears: its table (screen and grid Z per design), the
   winner, the revisions, the champion and the runner-up, the times, and the flag when a champion first passes
   the screen. Use `uv run python -m brixzle.director status --run <run>` for the budget. Quote numbers only from
   those files.
4. **When the driver stops** (its log's last line, or `<run>/summary.json`): report the reason. A checkpoint stop
   names the command that approves the round (`python -m brixzle.director approve --run <run> --round N --note "..."`);
   ask the maintainer before approving, then resume as in step 2.

Never edit the run's files. Results are "simulated, uncalibrated contact".
