"""Issue #240: a brick must be grippable (at least one grip feature); the gripper's details (the
magnet target, the 35 g payload) are suggestions, reported and never counted as broken."""
from pathlib import Path

from brixzle.requirements import deferred_ids
from brixzle.tools import check_family as CF

ROOT = Path(__file__).resolve().parents[1]


def test_r10_is_active_again():
    assert "R10" not in deferred_ids()


def test_only_the_grip_feature_is_hard_and_the_payload_is_advisory():
    margins = {"R10.grippable": -1.0, "R10.within_payload": -13.3, "R9.mass_max": 1.0}
    assert CF.broken_margins(margins) == ["R10.grippable"]
    assert CF.broken_margins({"R10.grippable": 0.0, "R10.within_payload": -5.0}) == []
    assert "R10.within_payload" in CF.ADVISORY


def test_a_missing_magnet_target_is_reported_not_a_violation():
    src = (ROOT / "src/brixzle/director/verify.py").read_text()
    assert 'violations.append("gripper_interface")' not in src


def test_the_requirements_and_the_designer_say_grippable_with_suggested_details():
    req = (ROOT / "docs/requirements.md").read_text()
    assert "at least one grip feature" in req and "suggest" in req.lower()
    designer = (ROOT / ".claude/agents/rsi-designer.md").read_text()
    assert "at least one grip feature" in designer and "The gripper is deferred" not in designer
