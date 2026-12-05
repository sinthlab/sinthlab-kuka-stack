"""settings_check.py: one list of settings checks, run at Start, on an edit for the next run and on a live change."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import experiments as ex  # noqa: E402
import settings_check as sc  # noqa: E402
from params import ExperimentParams  # noqa: E402
from test_live_edits import dashboard  # noqa: E402,F401  (fixture)

TOO_MANY_ZONES = {"forage.n_zones": 6, "forage.zone_radius_m": 0.05}     # test_forage: these do not fit


def values(key):
    return ExperimentParams(ex.BY_KEY[key]).current()


def test_every_shipped_task_passes_every_check():
    for e in ex.EXPERIMENTS:
        for when in sc.EVERYWHERE:
            assert sc.problems(e.key, values(e.key), when, "M1") == [], (e.key, when)


def test_a_check_left_out_somewhere_says_why():
    names = [c.name for c in sc.CHECKS]
    assert len(names) == len(set(names))
    for c in sc.CHECKS:
        assert c.when and set(c.when) <= set(sc.EVERYWHERE), c.name
        if set(c.when) != set(sc.EVERYWHERE):
            assert c.why_not, f"{c.name}: say why it does not run at {set(sc.EVERYWHERE) - set(c.when)}"


def test_the_server_runs_the_list_and_no_check_of_its_own():
    """The three places used to keep three lists, and they disagreed (Foraging was only checked at Start)."""
    src = (ROOT / "experiment_ctrl_gui" / "server.py").read_text()
    assert src.count("settings_check.problem(") == 3
    for direct in ("params_problem(", "floor_problem(", "choice_geometry_problem("):
        assert direct not in src, direct


def test_foraging_zones_that_do_not_fit_are_refused_at_start_and_on_an_edit():
    v = values("forage")
    bad = {**v, **TOO_MANY_ZONES}
    assert "do not fit" in sc.problem("forage", bad, sc.START, "M1")
    assert "do not fit" in sc.problem("forage", bad, sc.EDIT, "M1", before=v)
    assert sc.problem("forage", v, sc.EDIT, "M1", before=v) is None


def test_an_edit_is_refused_only_for_a_problem_it_makes():
    """A problem already there (a profile saved since, say) is left for Start: it never blocks an unrelated edit."""
    v = values("forage")
    bad = {**v, **TOO_MANY_ZONES}
    unrelated = {**bad, "reward_pulse.pulse_ms": 400}
    assert sc.problem("forage", unrelated, sc.EDIT, "M1", before=bad) is None
    assert sc.problem("forage", unrelated, sc.LIVE, "M1", before=bad) is None
    assert "do not fit" in sc.problem("forage", unrelated, sc.START, "M1")
    worse = {**bad, "forage.zone_radius_m": 0.06}                    # a different reason: the edit made it
    assert sc.problem("forage", worse, sc.EDIT, "M1", before=bad) is not None


def test_start_says_what_to_do():
    v = values("free_move")
    bad = {**v, "smartpad.stiffness_profile": "Uniform 3"}
    reason = sc.problem("free_move", bad, sc.START)
    assert reason and reason.endswith("Change it on the Per-run tab")
    assert sc.problem("free_move", bad, sc.EDIT, before=v) is None     # chosen from the app's own lists
    with pytest.raises(ValueError, match="when must be"):
        sc.problem("free_move", v, "later")


def test_a_slow_check_runs_on_an_edit_only_after_its_own_settings(monkeypatch):
    calls = []
    floor = next(c for c in sc.CHECKS if c.name == "floor")
    monkeypatch.setattr(sc.kinematics, "floor_problem", lambda v: calls.append(1))
    v = values("move_rails")
    sc.problem("move_rails", {**v, "reward_pulse.pulse_ms": 400}, sc.EDIT, before=v)
    assert calls == []
    sc.problem("move_rails", {**v, "floor.height_m": 0.9}, sc.EDIT, before=v)
    assert calls and "floor." in floor.only_after
    calls.clear()
    sc.problem("move_rails", v, sc.START)
    assert calls == [1]


def test_the_dashboard_refuses_a_foraging_edit_that_does_not_fit(dashboard):  # noqa: F811
    app, post = dashboard()
    post("/api/subject", subject="M1")
    p = app.params["forage"]
    app.edit_params(p, "forage.zone_radius_m", 0.05)
    with pytest.raises(ValueError, match="do not fit"):
        app.edit_params(p, "forage.n_zones", 6)
    assert "forage.n_zones" not in p.edits                            # the refused edit is undone
    app.edit_params(p, "forage.n_zones", 2)                           # one that fits is taken
    assert p.edits["forage.n_zones"] == 2
