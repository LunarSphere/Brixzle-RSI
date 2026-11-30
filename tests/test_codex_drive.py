"""The loop driven from Python with Codex roles (#182): no Claude, the same steps and bounds."""
import json
from pathlib import Path
import re
import subprocess
import threading
import time

import pytest

from brixzle.director import drive as DR

ROOT = Path(__file__).resolve().parents[1]


def test_each_role_has_a_model_and_an_effort_and_the_file_overrides_them(tmp_path):
    roles = DR.load_roles()
    assert roles["designer"] == {"model": "gpt-6.2-astra", "effort": "high"}
    assert set(roles) == {"designer", "verifier", "critic", "director"}
    f = tmp_path / "roles.json"
    f.write_text(json.dumps({"verifier": {"model": "gpt-6.2-astra", "effort": "low"}}))
    assert DR.load_roles(f)["verifier"] == {"model": "gpt-6.2-astra", "effort": "low"}
    with pytest.raises(ValueError):
        DR.load_roles(tmp_path / "nope.json") if False else DR.check_roles({"designer": {"model": "m", "effort": "huge"}})


def test_the_instructions_come_from_the_role_files():
    text = DR.role_instructions(ROOT, "designer")
    assert text.startswith("You are the **designer**") and "---" not in text.splitlines()[0]


def test_the_codex_command_keeps_the_sandbox_and_the_checkout_read_only(tmp_path):
    run = tmp_path / "runs" / "rsi" / "r"
    cmd = DR.codex_command({"model": "gpt-6.2-astra", "effort": "high"}, workdir=run, add_dirs=[tmp_path / "runs"],
                           out_file=run / "o.txt", prompt="p")
    assert cmd[:3] == ["codex", "exec", "--approve-for-me"]
    assert "-m" in cmd and cmd[cmd.index("-m") + 1] == "gpt-6.2-astra"
    assert 'model_reasoning_effort="high"' in cmd and cmd[cmd.index("-C") + 1] == str(run)
    assert not any("bypass" in c or c == "--sandbox" for c in cmd)
    env = DR.role_env(run)
    assert env["BRIXZLE_DROP_CACHE"].startswith(str(run)) and env["BRIXZLE_STAGE_CACHE"].startswith(str(run))
    assert env["MPLCONFIGDIR"].startswith(str(run))


def test_a_prompt_names_the_role_its_inputs_and_what_it_may_write(tmp_path):
    p = DR.role_prompt(ROOT, "designer", run=tmp_path / "r", where=2, refusal="changed outside the brief")
    assert "iter-02/brief.json" in p and "uv run --no-sync" in p and "changed outside the brief" in p
    assert "You are the **designer**" in p and "what you deduce from this refusal" in p
    b = DR.role_prompt(ROOT, "director", run=tmp_path / "r", where="round-01", task="briefs", extra=["write exactly 5 briefs."])
    assert "round-01/briefs.json" in b and "different capture mechanism" in b and "exactly 5" in b
    v = DR.role_prompt(ROOT, "director", run=tmp_path / "r", where="iter-07", task="revision")
    assert "iter-07/decision.json" in v and "1 to 3 units" in v


# --- the round loop (#221), with scripted roles ---


class Fake:
    """A scripted director CLI and codex. ``screen``/``grid``: {iteration: (passed, screen Z)} and
    {iteration: grid Z}; ``refuse``: {iteration: attempts refused at the gate}; ``slow``: seconds per
    designer call."""

    def __init__(self, run, screen=None, grid=None, refuse=None, slow=0.0):
        self.run, self.calls = Path(run), []
        self.screen, self.grid, self.refuse, self.slow = screen or {}, grid or {}, dict(refuse or {}), slow
        self.lock = threading.Lock()
        self.prompts = []

    def _log(self, *call):
        with self.lock:
            self.calls.append(call)

    def cli(self, args):
        step = args[0]
        n = int(args[args.index("--iter") + 1]) if "--iter" in args else None
        until = args[args.index("--until") + 1] if "--until" in args else None
        self._log("cli", step, n, until)
        if step == "verify":
            if until == "gate":
                with self.lock:
                    left = self.refuse.get(n, 0)
                    self.refuse[n] = left - 1
                return (1, {"refusal": "- MVP gate failed: overhang 1 of the 3 needed"}) if left > 0 else (0, {"refusal": ""})
            passed, sz = self.screen.get(n, (False, -0.3))
            z = self.grid.get(n, sz) if until == "grid" else sz
            return 0, {"spec": f"{self.run}/iter-{n:02d}:d{n}", "screen_passed": passed, "screen_z": sz,
                       "screen": {"seated": 30 if passed else 10, "outcomes": {"jammed": 3}},
                       "gridded": until == "grid", "z": z, "z_rings": {"16": z, "28": z, "40": z} if until == "grid" else {},
                       "violations": [] if passed else ["screen"], "refusal": ""}
        if step == "overlap":
            return 0, {"pairs": []}
        return 0, {"ok": True}

    def role(self, role, where, prompt, workers=None):
        self._log("role", role, where, workers)
        self.prompts.append((role, where, prompt))
        d = self.run / where
        d.mkdir(parents=True, exist_ok=True)
        if role == "director" and where.startswith("round-"):
            k = int(re.search(r"write exactly (\d+) briefs", prompt).group(1))
            (d / "briefs.json").write_text(json.dumps({"briefs": [{"mechanism": f"idea {j}", "brief": "b"} for j in range(k)]}))
        elif role == "director":
            (d / "decision.json").write_text(json.dumps({"brief": "one change", "may_change": ["param:lip"]}))
        elif role == "designer":
            time.sleep(self.slow)
            (d / f"d{where[5:]}").mkdir(exist_ok=True)
        elif role == "critic":
            (d / "diagnosis.md").write_text("Mechanism: x\n")
        return 0


@pytest.fixture
def repo(tmp_path):
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    (tmp_path / "README.md").write_text("x\n")
    (tmp_path / ".gitignore").write_text("runs/\n.rsi-loop-active\n")
    subprocess.run(["git", "-C", str(tmp_path), "add", "-A"], check=True)
    subprocess.run(["git", "-C", str(tmp_path), "-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", "init"],
                   check=True)
    return tmp_path


def _driver(repo, settings=None, checkpoints=(), minutes_left=True, **fake):
    from brixzle.director import run as RN

    run = RN.init_run(repo / "runs" / "rsi" / "r", "a goal", "none", repo=repo,
                      settings={"max_rounds": 1, **(settings or {})}, human_checkpoints=checkpoints)
    f = Fake(run, **fake)
    d = DR.Driver(run, checkout=ROOT, call_cli=f.cli, call_role=f.role, budget=lambda: {"exhausted": not minutes_left})
    return d, f


def _steps(f):
    return [c[1] for c in f.calls]


def test_one_round_runs_every_step_in_order(repo):
    d, f = _driver(repo, screen={3: (False, 0.2)})
    d.run()
    st = _steps(f)
    assert st[0] == "director" and st.count("designer") == 5 + 3  # 5 new designs and 3 revisions
    verifies = [(c[2], c[3]) for c in f.calls if c[1] == "verify"]
    assert [u for _, u in verifies[:10]] == ["gate"] * 5 + ["screen"] * 5  # every gate before any screen
    state = json.loads((d.run_dir / "round-01.json").read_text())
    assert state["candidates"] == [1, 2, 3, 4, 5] and state["winner"] == 3 and len(state["revisions"]) == 3
    assert state["status"] == "done" and (d.run_dir / "round-01" / "report.md").exists()
    grids = [c[2] for c in f.calls if c[1] == "verify" and c[3] == "grid"]
    assert grids == [3, 6, 7, 8]  # the winner and every revision are gridded
    assert st.count("critic") == 4 and st.count("verifier") == 4  # reviewed: the winner and its revisions
    assert st[-2:] == ["guard", "finish"] and "1 rounds" in d.reason


def test_designers_run_in_parallel_with_the_workers_cap(repo):
    d, f = _driver(repo, settings={"revisions": 0}, slow=0.4)
    t = time.time()
    d.run()
    assert time.time() - t < 5 * 0.4  # five designers at once, not one after another
    assert {c[3] for c in f.calls if c[1] == "designer"} == {2}


def test_a_refused_design_is_reworked_and_dropped_after_its_attempts(repo):
    d, f = _driver(repo, settings={"revisions": 0, "attempts": 3}, refuse={2: 1, 4: 9})
    d.run()
    designs = [c[2] for c in f.calls if c[1] == "designer"]
    assert designs.count("iter-02") == 2 and designs.count("iter-04") == 3
    state = json.loads((d.run_dir / "round-01.json").read_text())
    assert state["dropped"] == [4] and "4" not in state["records"]
    assert "overhang 1" in (d.run_dir / "iter-02" / "refused-1" / "refusal.md").read_text()


def test_a_refusal_never_mixes_with_a_designers_own_attempt_folder(repo):
    """#237: a designer kept drafts in attempt-1/; the refused attempt goes to refused-1/ beside it."""
    d, _ = _driver(repo)
    it = d.run_dir / "iter-01"
    (it / "attempt-1" / "heelabut").mkdir(parents=True)
    (it / "attempt-1" / "heelabut" / "family.py").write_text("draft\n")
    (it / "verified.json").write_text("{}\n")
    d._set_aside(1, 1, "refused")
    assert sorted(p.name for p in (it / "attempt-1").iterdir()) == ["heelabut"]
    assert (it / "refused-1" / "verified.json").exists() and (it / "refused-1" / "refusal.md").exists()


def test_a_refusal_folder_that_exists_is_never_merged_into(repo):
    """A resumed run that refuses attempt 1 again keeps the first refusal whole."""
    d, _ = _driver(repo)
    it = d.run_dir / "iter-01"
    (it / "refused-1").mkdir(parents=True)
    (it / "refused-1" / "refusal.md").write_text("first\n")
    d._set_aside(1, 1, "second")
    assert (it / "refused-1" / "refusal.md").read_text() == "first\n"
    assert (it / "refused-1-2" / "refusal.md").read_text() == "second\n"


def test_the_champion_competes_in_the_next_round_with_four_new_designs(repo):
    d, f = _driver(repo, settings={"max_rounds": 2, "revisions": 1}, screen={2: (False, 0.4)}, grid={2: 0.3, 6: 0.5})
    d.run()
    one = json.loads((d.run_dir / "round-01.json").read_text())
    two = json.loads((d.run_dir / "round-02.json").read_text())
    assert one["winner"] == 2 and one["revisions"] == [6] and one["champion"] == 6
    assert two["candidates"][0] == 6 and len(two["candidates"]) == 5 and two["carried"] == 6


def test_the_run_stops_at_z_1(repo):
    d, f = _driver(repo, settings={"max_rounds": 6, "revisions": 1}, screen={1: (True, 0.9)}, grid={1: 1.0})
    d.run()
    assert "Z = 1" in d.reason and not (d.run_dir / "round-02.json").exists()


def test_a_seed_is_measured_but_never_designed(repo):
    d, f = _driver(repo, settings={"revisions": 0, "seeds": ["fable_allround"]})
    d.run()
    brief = json.loads((d.run_dir / "iter-01" / "brief.json").read_text())
    assert brief["kind"] == "seed" and brief["seed"] == "fable_allround"
    assert "iter-01" not in [c[2] for c in f.calls if c[1] == "designer"]
    assert [c[2] for c in f.calls if c[1] == "designer"].count("iter-02") == 1  # four new designs beside it


def test_a_checkpointed_round_waits_for_approval(repo):
    from brixzle.director.__main__ import main

    d, f = _driver(repo, settings={"revisions": 0}, checkpoints=[1])
    d.run()
    assert "checkpoint before round 1" in d.reason and "designer" not in _steps(f)
    assert main(["approve", "--run", str(d.run_dir), "--round", "1", "--note", "try a deeper lip"]) == 0
    d.run()
    assert _steps(f).count("designer") == 5
    briefs_prompt = next(p for role, where, p in f.prompts if role == "director" and where == "round-01")
    assert "try a deeper lip" in briefs_prompt


def test_an_exhausted_wall_clock_stops_before_designing(repo):
    d, f = _driver(repo, minutes_left=False)
    d.run()
    assert "designer" not in _steps(f) and "wall clock" in d.reason


def test_tracked_changes_end_the_run(repo):
    d, f = _driver(repo, settings={"max_rounds": 3, "revisions": 0})
    orig = f.cli
    f.cli = lambda args: (1, {"tracked_changes": ["docs/requirements.md"]}) if args[0] == "guard" else orig(args)
    d.call_cli = f.cli
    d.run()
    assert "tracked" in d.reason and not (d.run_dir / "round-02.json").exists()


def test_the_stage_cache_follows_its_environment_variable(tmp_path, monkeypatch):
    from brixzle.tools import core as TC
    monkeypatch.delenv("BRIXZLE_STAGE_CACHE", raising=False)
    assert TC.stage_cache_dir() == TC.STAGE_CACHE
    monkeypatch.setenv("BRIXZLE_STAGE_CACHE", str(tmp_path / "sc"))
    assert TC.stage_cache_dir() == tmp_path / "sc"
