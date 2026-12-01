"""Issue #245: new designs may build on the twin-hook joint, which stacks well, and fix its reach."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _read(rel):
    return (ROOT / rel).read_text()


def test_the_designer_may_build_on_the_twin_hook_joint():
    text = _read(".claude/agents/rsi-designer.md")
    assert "different from the twinhook line" not in text
    assert "src/brixzle/families/twinhook/base.py" in text and "unchanged" in text


def test_the_director_may_brief_a_design_on_the_joint():
    assert "twin-hook joint" in _read(".claude/agents/rsi-director.md")


def test_the_goal_and_the_notes_no_longer_push_away_from_the_line():
    assert "from scratch" not in _read("docs/campaign-206-goal.txt")
    assert "twin-hook joint" in _read("docs/campaign-206-goal.txt")
    assert "should not be pulled back" not in _read("src/brixzle/rules/twinhook_notes.md")
