"""The cues every task shares (helpers/standard_cues.py): one go cue, one reward cue, one wrong-choice cue.

This is the CI check that makes it a requirement: every task YAML in sinthlab_bringup/config, including one
added later, must carry the standard tones and colours, and a task with choices the wrong-choice tone.

    python3 -m pytest sinthlab_bringup/test/test_standard_cues.py
"""
from pathlib import Path

import pytest

from sinthlab_bringup.helpers import live_params, standard_cues as sc
from testkit import task_params

ROOT = Path(__file__).resolve().parents[2]

CONFIG = ROOT / "sinthlab_bringup" / "config"


flat = task_params             # a YAML's settings, flat


TASK_YAMLS = sorted(p for p in CONFIG.glob("*.yaml") if sc.is_task(flat(p)))


def test_there_are_task_yamls_to_check():
    names = {p.name for p in TASK_YAMLS}
    assert {"colour_rule.yaml", "n_choice.yaml", "forage.yaml", "maze_gen.yaml", "free_move.yaml"} <= names
    others = {p.name for p in CONFIG.glob("*.yaml")} - names        # the controllers and the CLIK postures
    assert others and all(n.startswith(("clik_nullspace", "iiwa7_hardware")) for n in others), others


def test_a_task_without_a_go_tone_fails():
    f = {k: v for k, v in _good(False).items() if not k.startswith("audio_cue_play")}
    assert sc.cue_problems(f) == ["audio_cue_play is missing"]


@pytest.mark.parametrize("path", TASK_YAMLS, ids=lambda p: p.name)
def test_every_task_uses_the_standard_cues(path):
    """A new or changed task YAML fails here until its cues are the standard ones."""
    assert sc.cue_problems(flat(path)) == []


def test_every_dashboard_task_records_the_force_sensor():
    """Zach (2026-12-05): every task records the apple's force sensor, installed or not yet."""
    experiments = pytest.importorskip("experiments")
    for e in experiments.EXPERIMENTS:
        assert flat(CONFIG / e.params_yaml).get("end_effector.fsr_rate_hz", 0) > 0, e.key


def test_every_dashboard_task_has_the_standard_cues():
    """Every task on the dashboard runs a YAML that the check above covers (none without a go tone)."""
    experiments = pytest.importorskip("experiments")
    for e in experiments.EXPERIMENTS:
        assert CONFIG / e.params_yaml in TASK_YAMLS, e.key


@pytest.mark.parametrize("name, choices", [
    ("colour_rule.yaml", True), ("n_choice.yaml", True), ("move_free.yaml", True),
    ("move_horizontal.yaml", True), ("move_rails.yaml", True),
    ("forage.yaml", False), ("maze_gen.yaml", False), ("free_move.yaml", False),
])
def test_the_tasks_with_choices_have_the_wrong_choice_tone(name, choices):
    f = flat(CONFIG / name)
    assert sc.has_choices(f) is choices
    assert ("audio_cue_wrong.frequency_hz" in f) is choices


def _good(choices=True):
    f = {"audio_cue_play.frequency_hz": 1500, "audio_cue_play.duration_ms": 800,
         "audio_cue_reward.frequency_hz": 800, "audio_cue_reward.duration_ms": 800,
         "ring_cue.colours.go": [0, 255, 0, 0], "ring_cue.colours.reward": [0, 0, 0, 255],
         "quiet_gate.flash_colour": [255, 200, 0, 0], "ring_cue.off_at": "move"}
    if choices:
        f.update({"centre_out.enabled": True,
                  "audio_cue_wrong.frequency_hz": 400, "audio_cue_wrong.duration_ms": 800})
    return f


def test_the_check_names_what_departs():
    assert sc.cue_problems(_good()) == [] and sc.cue_problems(_good(False)) == []
    assert sc.cue_problems({"nullspace_desired_configuration": [0] * 7}) == []   # not a task's: nothing to check
    cases = [
        ({"audio_cue_play.duration_ms": 1500}, "audio_cue_play.duration_ms"),
        ({"audio_cue_reward.frequency_hz": 1800}, "audio_cue_reward.frequency_hz"),
        ({"audio_cue_wrong.frequency_hz": 300}, "audio_cue_wrong.frequency_hz"),
        ({"audio_cue_snap.frequency_hz": 2000, "audio_cue_snap.duration_ms": 500}, "audio_cue_snap"),
        ({"ring_cue.colours.reward": [0, 0, 255, 0]}, "ring_cue.colours.reward"),
        ({"ring_cue.colours.go": [255, 0, 0, 0]}, "ring_cue.colours.go"),
        ({"quiet_gate.flash_colour": [255, 0, 0, 0]}, "quiet_gate.flash_colour"),
        ({"ring_cue.off_at": "go"}, "ring_cue.off_at"),
    ]
    for change, named in cases:
        problems = sc.cue_problems({**_good(), **change})
        assert len(problems) == 1 and problems[0].startswith(named), (change, problems)
    missing = {k: v for k, v in _good().items() if not k.startswith("audio_cue_wrong")}
    assert sc.cue_problems(missing) == [
        "audio_cue_wrong is missing (a task with choices plays the wrong-choice tone)"]
    no_off_at = {k: v for k, v in _good().items() if k != "ring_cue.off_at"}
    assert sc.cue_problems(no_off_at)[0].startswith("ring_cue.off_at is None")
    forage = {**no_off_at, "forage.n_zones": 1}                     # Foraging: its ring shows the warm cue
    assert sc.cue_problems(forage) == []
    assert sc.cue_problems({**forage, "ring_cue.off_at": "move"})[0].startswith("ring_cue.off_at: Foraging")
    extra = {**_good(False), "audio_cue_wrong.frequency_hz": 400, "audio_cue_wrong.duration_ms": 800}
    assert len(sc.cue_problems(extra)) == 1 and sc.cue_problems(extra)[0].startswith("audio_cue_wrong: only")


def test_the_outcome_tone():
    assert sc.outcome_tone("reach", True) == "reward"
    assert sc.outcome_tone("choice", True) == "reward"
    assert sc.outcome_tone("goal", True) == "reward"
    assert sc.outcome_tone("reach_wrong", False) == "wrong"          # Cued Reaches, Colour Rule, the free reach
    assert sc.outcome_tone("choice_unrewarded", False) == "wrong"    # N-Choice: a ray that did not pay
    for silent in ("response_timeout", "probe_end", "forage_done", "session_end", "early_touch"):
        assert sc.outcome_tone(silent, False) is None
    assert sc.outcome_tone("reach", False) is None                   # reward pulse off: no reward, no tone


def test_the_standard_tones_are_not_settings():
    """Neither live nor editable before Start: a saved per-monkey edit cannot make one task's tone differ."""
    for name in ("audio_cue_play.frequency_hz", "audio_cue_reward.duration_ms", "audio_cue_wrong.frequency_hz"):
        assert sc.is_standard(name)
        for task in live_params.LIVE_PARAMS:
            assert not live_params.is_live(task, name), (task, name)
        assert live_params.check_value(name, sc.standard_value(name)) is None
        assert "standard cue" in live_params.check_value(name, sc.standard_value(name) + 100)
    assert live_params.is_live("n_choice", "audio_cue.enabled")       # muting every tone stays live
    assert not sc.is_standard("audio_cue.enabled")
    for name, colour in (("ring_cue.colours.go", sc.GREEN), ("ring_cue.colours.reward", sc.WHITE)):
        assert live_params.check_value(name, colour) is None
        assert "standard cue" in live_params.check_value(name, [255, 0, 0, 0])
    assert not sc.is_standard("ring_cue.colours.rule_red")             # the Colour Rule's cues stay settings
    assert live_params.check_value("ring_cue.colours.rule_red", [200, 0, 0, 0]) is None


def test_the_dashboard_shows_the_cues_read_only():
    experiments = pytest.importorskip("experiments")
    params = pytest.importorskip("params")
    p = params.ExperimentParams(experiments.BY_KEY["n_choice"])
    rows = {r["name"]: r for r in p.describe()}
    assert rows["audio_cue_wrong.frequency_hz"]["hidden"] and rows["audio_cue_play.duration_ms"]["hidden"]
    assert not rows["audio_cue.enabled"]["hidden"]
    fixed = params.read_fixed_config(experiments.BY_KEY["n_choice"], p)
    cues = next(s for s in fixed if s["title"].startswith("Cues"))
    assert {r["name"]: r["value"] for r in cues["rows"]} == {
        **{f"{block}.{leaf}": v for block, tone in sc.TONES.items() for leaf, v in tone.items()},
        "ring_cue.colours.go": sc.GREEN, "ring_cue.colours.reward": sc.WHITE, "quiet_gate.flash_colour": sc.YELLOW,
        "ring_cue.off_at": "move"}
    assert rows["ring_cue.colours.reward"]["hidden"] and rows["ring_cue.colours.go"]["hidden"]
    with pytest.raises(ValueError, match="standard cue"):
        p.set_edit("audio_cue_reward.frequency_hz", 1800)
