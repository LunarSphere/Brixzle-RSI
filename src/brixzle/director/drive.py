"""The self-steering loop driven from Python, with each role a Codex CLI call (#182).

    uv run python -m brixzle.director.drive --run runs/rsi/<name> --new "<goal>" [--settings JSON]
        [--checkpoints 2,4] [--minutes M] [--roles roles.json]
    uv run python -m brixzle.director.drive --run runs/rsi/<name>          # resume

The loop's one step sequence (#205), in rounds since #221 (``director/rounds.py``: best of 5, then 3
revisions of the winner, repeated; ``Driver._round``). ``/rsi-loop`` starts this driver and reports. The
deterministic steps are this package's CLI (``python -m brixzle.director``), and each AI role
(designer, verifier, critic, director) is ``codex exec`` with its own model and reasoning effort
(``load_roles``). A role's instructions are its ``.claude/agents/rsi-<role>.md``.

**Bounds.** A role's writable folder is the run (``-C <run>``, plus the shared ``runs/`` the tools
write to and uv's cache), so the checkout (requirements, rules, scorer, code) is read-only to it; the
drop, stage and matplotlib caches are pointed into the run (``role_env``). The post-iteration
``guard`` still checks the checkout. Approvals go to Codex's automatic review (``--approve-for-me``):
the account's managed requirements forbid ``approval_policy = never``, and exec mode cannot ask a
person. The sandbox is never bypassed.

Every role call is logged to ``<iter-NN or round-RR>/<role>.jsonl`` with its final message, and every
step's wall-clock goes to ``timeline.jsonl``.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

ROLE_DEFAULTS = {
    "designer": {"model": "gpt-6.2-astra", "effort": "high"},
    "director": {"model": "gpt-6.2-astra", "effort": "high"},
    "critic": {"model": "gpt-6.2-astra", "effort": "medium"},
    "verifier": {"model": "gpt-6.2-sol", "effort": "medium"},
}
EFFORTS = ("minimal", "low", "medium", "high", "xhigh")
UV_CACHE = Path.home() / ".cache" / "uv"
ROLE_TIMEOUT_S = 3600
OUTPUTS = {"designer": "a package <module>/ with family.py and __init__.py, design_note.md and claim.json",
           "verifier": "audit.md", "critic": "diagnosis.md",
           "director": "decision.json, and the run's STATE.md rewritten in full"}  # briefs.json for a round's briefs


def check_roles(roles):
    for name, cfg in roles.items():
        if name not in ROLE_DEFAULTS:
            raise ValueError(f"unknown role {name!r}")
        if not cfg.get("model") or cfg.get("effort") not in EFFORTS:
            raise ValueError(f"role {name}: needs a model and an effort in {EFFORTS}, got {cfg}")
    return roles


def load_roles(path=None):
    """The roles' models and efforts: the defaults, overridden by a JSON file {role: {model, effort}}."""
    roles = {k: dict(v) for k, v in ROLE_DEFAULTS.items()}
    if path is not None:
        for k, v in json.loads(Path(path).read_text()).items():
            roles.setdefault(k, {}).update(v)
    return check_roles(roles)


def role_instructions(checkout, role):
    text = (Path(checkout) / ".claude" / "agents" / f"rsi-{role}.md").read_text()
    return text.split("---", 2)[2].strip() if text.startswith("---") else text.strip()


def role_prompt(checkout, role, run, where, refusal=None, task=None, extra=None):
    """The prompt for one role call. ``where`` is the folder it works in (``iter-NN`` or ``round-RR``, or
    an iteration number); ``task`` picks the director's job in the round loop (#221): ``briefs`` (the
    round's new designs) or ``revision`` (one change to the current best); ``extra`` adds lines."""
    run, checkout = Path(run), Path(checkout)
    d = run / (where if isinstance(where, str) else f"iter-{int(where):02d}")
    if role == "director" and task == "briefs":
        inputs = (f"The run: {run}/ (goal.json, STATE.md, round-*/report.md, designs.jsonl) and the design library "
                  f"(runs/library/INDEX.md and its cards). Write {d}/briefs.json, "
                  '{"briefs": [{"mechanism": ..., "brief": ...}, ...]}, one brief per new design, each a different '
                  f"capture mechanism, and rewrite {run}/STATE.md.")
        output = "briefs.json, and the run's STATE.md rewritten in full"
    elif role == "director" and task == "revision":
        inputs = (f'Write {d}/decision.json, {{"brief": ..., "may_change": [...], "evidence": [...]}}: one change '
                  "(1 to 3 units) to the design named below, aimed at its weakest quarter, resting on its diagnosis "
                  f"and a design rule; rewrite {run}/STATE.md.")
        output = "decision.json, and the run's STATE.md rewritten in full"
    else:
        inputs = {
            "designer": f"Your brief: {d}/brief.json. Write in {d}/.",
            "verifier": f"The iteration: {d}/ (design_note.md, verified.json). Write {d}/audit.md.",
            "critic": f"The iteration: {d}/ (verified.json, measured/grid/). Write {d}/diagnosis.md.",
            "director": f"The run: {run}/. Write {d}/decision.json and rewrite {run}/STATE.md.",
        }[role]
        output = OUTPUTS[role]
    out = [role_instructions(checkout, role), "",
           "## How this run works",
           f"- You run non-interactively (Codex exec). The run directory is {run}; the repository checkout is {checkout}, "
           "and it is read-only to you: write only inside the run directory.",
           f"- Run the repo's commands from the checkout, without syncing it: `cd {checkout} && uv run --no-sync python -m ...`.",
           "  Each command may take minutes; wait for it. Never start one in the background.",
           f"- {inputs}",
           *[f"- {line}" for line in (extra or [])],
           f"- When you are done, your files must exist: {output}. Reply with a short summary of what you wrote."]
    if refusal:
        out += ["", "## Your last attempt was refused", refusal]
        if role == "designer":
            out.append("Write in your design_note.md what you deduce from this refusal and what you change because of it.")
    return "\n".join(out)


def role_env(run, workers=None):
    """The environment of a role and of the CLI steps: caches pointed into the run, and for a designer
    (``workers``) the cap on the worker processes its probes may start (#221)."""
    run = Path(run)
    env = dict(os.environ)
    env.update(BRIXZLE_DROP_CACHE=str(run / "drops.sqlite"), BRIXZLE_STAGE_CACHE=str(run / "stage-cache"),
               MPLCONFIGDIR=str(run / "mplcache"))
    if workers is not None:
        env["BRIXZLE_WORKERS"] = str(int(workers))
    return env


def codex_command(cfg, workdir, add_dirs, out_file, prompt):
    cmd = ["codex", "exec", "--approve-for-me", "-m", cfg["model"], "-c", f'model_reasoning_effort="{cfg["effort"]}"',
           "--skip-git-repo-check", "-C", str(workdir)]
    for a in add_dirs:
        cmd += ["--add-dir", str(a)]
    return cmd + ["--json", "-o", str(out_file), prompt]


def now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


class Driver:
    """Runs the round loop (#221; ``director/rounds.py`` has its rules). ``call_cli(args) -> (returncode,
    json)`` runs ``python -m brixzle.director``; ``call_role(role, where, prompt, workers) -> returncode``
    runs one role in ``<run>/<where>``; ``budget() -> status['budget']``.

    Each round is saved in ``round-RR.json`` as it goes (its candidates, records, winner, revisions,
    champion, times), and every step is idempotent (a measured stage is never re-run), so a stopped
    run resumes with the same command."""

    def __init__(self, run, checkout, call_cli=None, call_role=None, budget=None, roles=None):
        self.run_dir, self.checkout = Path(run), Path(checkout)
        self.roles = roles or load_roles()
        self.call_cli = call_cli or self._cli
        self.call_role = call_role or self._role
        self.budget = budget or (lambda: self.call_cli(["status", "--run", str(self.run_dir)])[1].get("budget", {}))
        self.reason = ""
        self._lock = threading.Lock()

    # --- the real calls ---

    def _cli(self, args):
        p = subprocess.run([sys.executable, "-m", "brixzle.director", *args], cwd=self.checkout, capture_output=True,
                           text=True, env=role_env(self.run_dir))
        try:
            out = json.loads(p.stdout[p.stdout.index("{"):]) if "{" in p.stdout else {}
        except ValueError:
            out = {"stdout": p.stdout[-2000:]}
        if p.returncode != 0:  # a refusal keeps its stderr, so a crash's reason reaches the designer (#221)
            out["stderr"] = p.stderr[-2000:]
        return p.returncode, out

    def _role(self, role, where, prompt, workers=None):
        d = self.run_dir / where
        d.mkdir(parents=True, exist_ok=True)
        runs = self.run_dir.resolve().parents[1]  # <runs>/rsi/<name> -> <runs>, where the tools write
        cmd = codex_command(self.roles[role], self.run_dir.resolve(), [runs, UV_CACHE], d / f"{role}-final.md", prompt)
        with open(d / f"{role}.jsonl", "a") as log:
            p = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=role_env(self.run_dir, workers),
                               timeout=ROLE_TIMEOUT_S)
        return p.returncode

    # --- steps ---

    def _timed(self, step, where, fn):
        t0 = time.time()
        try:
            return fn()
        finally:
            row = {"step": step, "where": where, "end": now(), "seconds": round(time.time() - t0, 1), "driver": "codex",
                   **({"model": self.roles[step]["model"], "effort": self.roles[step]["effort"]}
                      if step in self.roles else {})}
            with self._lock, open(self.run_dir / "timeline.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")

    def _role_step(self, role, where, refusal=None, task=None, extra=None, workers=None):
        prompt = role_prompt(self.checkout, role, self.run_dir, where, refusal, task, extra)
        return self._timed(role, where, lambda: self.call_role(role, where, prompt, workers))

    def _cli_step(self, step, n=None, *more):
        args = [step, "--run", str(self.run_dir)] + (["--iter", str(n)] if n is not None else []) + list(more)
        return self._timed(step, f"iter-{n:02d}" if n is not None else None, lambda: self.call_cli(args))

    # --- state ---

    def _goal(self):
        return json.loads((self.run_dir / "goal.json").read_text())

    def _settings(self):
        from brixzle.director import rounds as RD
        return {**RD.DEFAULTS, **(self._goal().get("settings") or {})}

    def _round_path(self, r):
        return self.run_dir / f"round-{r:02d}.json"

    def _load_round(self, r):
        p = self._round_path(r)
        return json.loads(p.read_text()) if p.exists() else {"round": r, "status": "started", "candidates": [],
                                                             "records": {}, "revisions": [], "seconds": {}}

    def _save_round(self, state):
        with self._lock:
            self._round_path(state["round"]).write_text(json.dumps(state, indent=1, default=str) + "\n")

    def _next_iter(self):
        with self._lock:
            taken = [int(p.name[5:]) for p in self.run_dir.glob("iter-*") if p.name[5:].isdigit()]
            n = max(taken, default=0) + 1
            (self.run_dir / f"iter-{n:02d}").mkdir()
            return n

    def _write_brief(self, n, **brief):
        goal = self._goal()
        d = self.run_dir / f"iter-{n:02d}"
        d.mkdir(exist_ok=True)
        (d / "brief.json").write_text(json.dumps({"iteration": n, "goal": goal["text"], "settings": goal["settings"],
                                                  "time": now(), **brief}, indent=1) + "\n")

    def _all_records(self):
        out = {}
        for p in sorted(self.run_dir.glob("round-*.json")):
            for k, v in (json.loads(p.read_text()).get("records") or {}).items():
                out[int(k)] = v
        return list(out.values())

    def _rounds_done(self):
        return sum(1 for p in self.run_dir.glob("round-*.json") if json.loads(p.read_text()).get("status") == "done")

    # --- one design ---

    def _design(self, n, attempts, workers):
        """The designer reworks iteration ``n`` until the rules and the MVP gate pass: True, or False
        after ``attempts`` refusals. Each refused attempt's files move to ``refused-K/`` (#237)."""
        refusal = None
        for k in range(1, attempts + 1):
            self._role_step("designer", f"iter-{n:02d}", refusal, workers=workers)
            rc, out = self._cli_step("check", n)
            if rc == 0:
                rc, out = self._cli_step("verify", n, "--until", "gate")
                why = out.get("refusal") or ("" if rc == 0 else out.get("reason") or "")
            else:
                why = out.get("reason") or "the check refused it"
                if out.get("changed") is not None or out.get("outside") is not None:
                    why += f" (changed {out.get('changed')}, outside the brief {out.get('outside')})"
            if not why:
                return True
            if out.get("stderr"):
                why += f"\nstderr (last lines):\n{out['stderr'][-800:]}"
            refusal = f"Attempt {k} of {attempts} was refused:\n{why}"
            self._set_aside(n, k, refusal)
        return False

    def _set_aside(self, n, k, refusal):
        d = self.run_dir / f"iter-{n:02d}"
        # refused-K/ is the driver's own name (#237): designers may keep drafts in attempt-*/, and an
        # existing refused-K/ (a resumed run) is never merged into
        a, j = d / f"refused-{k}", 1
        while a.exists():
            j += 1
            a = d / f"refused-{k}-{j}"
        a.mkdir()
        for name in ("measured", "verified.json", "change.json"):
            if (d / name).exists():
                shutil.move(str(d / name), str(a / name))
        (a / "refusal.md").write_text(refusal + "\n")

    def _measure(self, n, until):
        from brixzle.director import rounds as RD
        rc, out = self._cli_step("verify", n, "--until", until)
        return RD.record(n, out)

    def _review(self, n):
        """The critic and the verifier on a gridded design, in parallel; then its line in the record."""
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(lambda r: self._role_step(r, f"iter-{n:02d}"), ("verifier", "critic")))
        self._cli_step("log", n)

    # --- the loop ---

    def run(self):
        from brixzle.director import rounds as RD

        s = self._settings()
        goal = self._goal()
        while True:
            r = self._rounds_done() + 1
            why = RD.stop_reason(self._all_records(), r - 1, s)
            if why:
                return self._finish(why)
            if self.budget().get("exhausted"):
                return self._finish("the wall clock is spent")
            if r in (goal.get("human_checkpoints") or []) and not (self.run_dir / f"round-{r:02d}" / "approved.json").exists():
                return self._finish(f"checkpoint before round {r}: approve it with "
                                    f"`python -m brixzle.director approve --run {self.run_dir} --round {r}`")
            stop = self._round(r, s)
            if stop:
                return self._finish(stop)

    def _round(self, r, s):
        from brixzle.director import rounds as RD

        state = self._load_round(r)
        t0 = time.time()
        prev = json.loads(self._round_path(r - 1).read_text()) if r > 1 else None
        carried = prev.get("champion") if prev else None
        state["carried"] = carried
        seeds = list(s.get("seeds") or []) if r == 1 else []
        new = s["candidates"] - (1 if carried is not None else 0) - len(seeds)
        approved = self.run_dir / f"round-{r:02d}" / "approved.json"
        note = json.loads(approved.read_text()).get("note") if approved.exists() else ""

        # 1. the director's briefs for the new designs
        if new > 0 and not state.get("briefs"):
            where = f"round-{r:02d}"
            (self.run_dir / where).mkdir(exist_ok=True)
            extra = [f"Round {r}: write exactly {new} briefs."]
            if carried is not None:
                extra.append(f"The champion, which competes again: {self.run_dir}/iter-{carried:02d}/ (diagnosis.md).")
            if note:
                extra.append(f"The maintainer's note for this round: {note}")
            path = self.run_dir / where / "briefs.json"
            why = None
            for _ in range(2):
                self._role_step("director", where, why, task="briefs", extra=extra)
                why = RD.brief_problems(path, new)
                if not why:
                    break
            if why:
                return f"the director's briefs for round {r} were refused twice: {why}"
            state["briefs"] = json.loads(path.read_text())["briefs"]
            self._save_round(state)

        # 2. the candidates: seeds as they are, new designs in parallel
        if not state["candidates"]:
            seed_ids, new_ids = [], []
            for seed in seeds:
                n = self._next_iter()
                self._write_brief(n, round=r, kind="seed", seed=seed, parent="", brief=f"the seed {seed}, measured as is",
                                  may_change=[])
                seed_ids.append(n)
            for b in state.get("briefs") or []:
                n = self._next_iter()
                self._write_brief(n, round=r, kind="new", mechanism=b["mechanism"], parent="", brief=b["brief"],
                                  may_change=["new_family"])
                new_ids.append(n)
            state.update(candidates=([carried] if carried is not None else []) + seed_ids + new_ids, new=new_ids,
                         seeds=seed_ids, designed=[], dropped=[])
            self._save_round(state)
        t = time.time()
        todo = [n for n in state["new"] if n not in state["designed"] and n not in state["dropped"]]

        def design(n):
            ok = self._design(n, s["attempts"], s["designer_workers"])
            with self._lock:
                state["designed" if ok else "dropped"].append(n)
            self._save_round(state)

        with ThreadPoolExecutor(max(1, len(todo))) as ex:
            list(ex.map(design, todo))
        state["seconds"]["designers"] = round(time.time() - t, 1)

        # 3. the screens, one at a time (all 40 drops)
        t = time.time()
        for n in state["candidates"]:
            if str(n) in state["records"] or n in state["dropped"]:
                continue
            if n == carried:
                state["records"][str(n)] = prev["records"][str(n)]
                continue
            state["records"][str(n)] = self._measure(n, "screen")
            self._save_round(state)
        # a design that passed the screen is ranked by its grid
        for n in state["candidates"]:
            rec = state["records"].get(str(n))
            if rec and rec["screen_passed"] and not rec["gridded"]:
                state["records"][str(n)] = self._measure(n, "grid")
                self._save_round(state)
        state["seconds"]["screens"] = round(time.time() - t, 1)
        cands = [state["records"][str(n)] for n in state["candidates"] if str(n) in state["records"]]
        if not cands:
            state.update(status="done", winner=None, champion=carried, ranking=[])
            self._finish_round(state, t0)
            return ""
        ranked = RD.rank(cands)
        state["ranking"] = [c["iteration"] for c in ranked]
        winner = ranked[0]
        state["winner"] = winner["iteration"]

        # 4. the winner: gridded and reviewed
        t = time.time()
        if not winner["gridded"]:
            winner = state["records"][str(winner["iteration"])] = self._measure(winner["iteration"], "grid")
        if not (self.run_dir / f"iter-{winner['iteration']:02d}" / "diagnosis.md").exists():
            self._review(winner["iteration"])
        state["seconds"]["winner"] = round(time.time() - t, 1)
        self._save_round(state)

        # 5. the revisions, one after another, each from the best so far
        best = winner
        t = time.time()
        while len(state["revisions"]) < s["revisions"]:
            n = self._next_iter()
            state["revisions"].append(n)
            self._save_round(state)
            parent = self.run_dir / f"iter-{best['iteration']:02d}"
            extra = [f"The design to revise: {parent}/ (verified.json, diagnosis.md, audit.md); its spec is {best['spec']}.",
                     f"This is revision {len(state['revisions'])} of {s['revisions']} in round {r}."]
            dpath = self.run_dir / f"iter-{n:02d}" / "decision.json"
            why = None
            for _ in range(2):
                self._role_step("director", f"iter-{n:02d}", why, task="revision", extra=extra)
                try:
                    decision = json.loads(dpath.read_text())
                    why = RD.revision_problems(decision)
                except (OSError, ValueError) as e:
                    why = f"cannot read {dpath}: {e}"
                if not why:
                    break
            if why:
                continue  # this revision is used up; the champion is unchanged
            self._write_brief(n, round=r, kind="revision", parent=best["spec"], action="fix", brief=decision["brief"],
                              may_change=decision["may_change"], evidence=decision.get("evidence") or [])
            if not self._design(n, s["attempts"], s["designer_workers"]):
                continue
            rec = state["records"][str(n)] = self._measure(n, "grid")
            self._review(n)
            best = RD.champion(best, [rec])
            self._save_round(state)
        state["seconds"]["revisions"] = round(time.time() - t, 1)

        # 6. the champion
        state["champion"] = best["iteration"]
        earlier = [json.loads(p.read_text()) for p in sorted(self.run_dir.glob("round-*.json")) if p != self._round_path(r)]
        passed_before = any((e.get("records") or {}).get(str(e.get("champion")), {}).get("screen_passed") for e in earlier)
        state["first_pass"] = bool(best["screen_passed"]) and not passed_before
        state["status"] = "done"
        self._finish_round(state, t0)
        rc, out = self._cli_step("guard")
        if rc != 0:
            return f"tracked files changed: {out.get('tracked_changes')}"
        return ""

    def _finish_round(self, state, t0):
        from brixzle.director import rounds as RD

        r = state["round"]
        ids = [n for n in state["candidates"] if str(n) in state["records"]]
        overlap = None
        if len(ids) > 1:
            rc, out = self._cli_step("overlap", None, "--iters", ",".join(map(str, ids)),
                                     "--out", str(self.run_dir / f"round-{r:02d}" / "overlap.json"))
            if rc == 0:
                overlap = [((a, b), v) for a, b, v in out.get("pairs", [])]
        for n in ids:
            if n != state.get("carried"):
                self._cli_step("log", n)
        state["seconds"]["round"] = round(time.time() - t0, 1)
        self._save_round(state)
        d = self.run_dir / f"round-{r:02d}"
        d.mkdir(exist_ok=True)
        (d / "report.md").write_text(RD.report_md(state, list(state["records"].values()), overlap))

    def _finish(self, reason):
        self.reason = reason
        self._timed("finish", None, lambda: self.call_cli(["finish", "--run", str(self.run_dir), "--reason", reason]))
        return reason


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m brixzle.director.drive")
    ap.add_argument("--run", required=True)
    ap.add_argument("--new", help="the goal: start a new run")
    ap.add_argument("--settings", help="goal settings for a new run: a JSON object, or a path to one (#221), e.g. "
                                       '\'{"candidates": 5, "revisions": 3, "max_rounds": 6, "seeds": ["fable_allround"]}\'')
    ap.add_argument("--checkpoints", default="", help="rounds to stop before, until approved: 2,4")
    ap.add_argument("--minutes", type=float, default=None, help="a wall-clock safety limit (default: none; the round "
                                                                "and iteration caps end the run)")
    ap.add_argument("--roles", help="JSON {role: {model, effort}} overriding the defaults")
    ap.add_argument("--checkout", default=".")
    a = ap.parse_args(argv)
    checkout = Path(a.checkout).resolve()
    if a.new:
        from brixzle.director import run as RN
        settings = None
        if a.settings:
            p = Path(a.settings)
            settings = json.loads(p.read_text() if p.exists() else a.settings)
        RN.init_run(Path(a.run), a.new, "none", repo=checkout, settings=settings,
                    budget={"wall_clock_min": a.minutes}, human_checkpoints=[int(c) for c in a.checkpoints.split(",") if c])
    elif a.settings:
        raise SystemExit("--settings is for a new run (with --new); a resumed run keeps its goal.json")
    d = Driver(Path(a.run).resolve(), checkout, roles=load_roles(a.roles))
    reason = d.run()
    print(json.dumps({"run": str(a.run), "reason": reason}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
