"""settings_check.py: one list of settings checks, run at Start, on an edit for the next run and on a live change."""
from pathlib import Path

import pytest

import experiments as ex
import settings_check as sc
from params import ExperimentParams

ROOT = Path(__file__).resolve().parents[2]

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


def test_a_check_already_failing_can_be_fixed_step_by_step():
    """Review 2026-12-06, B4: the problem's message names the zone count, so it changed with every step and each
    step toward a fit was refused (5 to 4 refused, 5 to 2 passed). Problems are compared by check name now."""
    v = values("forage")
    bad = {**v, **TOO_MANY_ZONES}
    fewer = {**bad, "forage.n_zones": 5}
    assert "do not fit" in sc.problem("forage", fewer, sc.START, "M1")              # still does not fit
    assert sc.problem("forage", fewer, sc.EDIT, "M1", before=bad) is None           # but the step is taken
    assert sc.problem("forage", {**bad, "forage.zone_radius_m": 0.06}, sc.EDIT, "M1", before=bad) is None
    assert sc.problem("forage", bad, sc.EDIT, "M1", before=v) is not None           # a new failure is refused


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


@pytest.mark.parametrize("key", ["move_horizontal", "move_vertical", "move_rails", "colour_rule", "move_free",
                                 "chained_reach"])
def test_a_map_with_two_directions_on_one_quarter_is_refused_on_the_edit_and_at_start(key):
    """ring_cue.quarter_of is per-run: right on the left's quarter passes each quarter's 0-3 limit, but the node
    would refuse to start (helpers/ring_map.py). The dashboard refuses it first."""
    good = values(key)
    bad = {**good, "ring_cue.quarter_of.right": good["ring_cue.quarter_of.left"]}
    reason = sc.problem(key, bad, sc.EDIT, "M1", before=good)
    assert reason and "own quarter" in reason
    assert "Per-run tab" in sc.problem(key, bad, sc.START, "M1")
    swapped = {**good, "ring_cue.quarter_of.up": good["ring_cue.quarter_of.down"],
               "ring_cue.quarter_of.down": good["ring_cue.quarter_of.up"]}
    assert sc.problem(key, swapped, sc.START, "M1") is None        # a remounted ring: each still has its own


def test_a_task_without_the_map_has_nothing_to_check():
    assert "ring_cue.quarter_of.up" not in values("forage")
    assert not [name for name, _ in sc.problems("forage", values("forage"), sc.START, "M1") if name == "ring map"]


def test_an_edit_that_fails_another_check_is_refused(monkeypatch):
    """Compared by check name: a check that already failed lets the edit through; one that starts failing does not."""
    monkeypatch.setattr(sc, "CHECKS", (
        sc.Check("a", lambda key, v, subject: f"a is {v['x']}" if v["x"] > 1 else None, sc.EVERYWHERE),
        sc.Check("b", lambda key, v, subject: "b fails" if v["y"] else None, sc.EVERYWHERE)))
    before = {"x": 5, "y": 0}
    assert sc.problem("t", {"x": 4, "y": 0}, sc.EDIT, before=before) is None          # a still fails: passes
    assert sc.problem("t", {"x": 4, "y": 1}, sc.LIVE, before=before) == "b fails"     # b is new: refused
    assert sc.problem("t", {"x": 4, "y": 0}, sc.START) == "a is 4"


def test_last_sessions_settings_fit_once_the_refused_one_is_tried_again(dashboard):  # noqa: F811
    """"Use last session's settings" sends the edits in the history's order (history.js wireHistory): 5 zones at the
    current 3 cm radius does not fit and is refused, the 2 cm radius is taken, and the zones, tried again after
    the rest, then fit. The toast counts what stays refused."""
    app, post = dashboard()
    post("/api/subject", subject="M1")
    p = app.params["forage"]
    last_session = [("forage.n_zones", 5), ("forage.zone_radius_m", 0.02)]
    refused = []
    for name, value in last_session:
        try:
            app.edit_params(p, name, value)
        except ValueError:
            refused.append((name, value))
    assert refused == [("forage.n_zones", 5)]
    for name, value in refused:                                       # the second pass
        app.edit_params(p, name, value)
    assert (p.current()["forage.n_zones"], p.current()["forage.zone_radius_m"]) == (5, 0.02)


def test_the_history_copy_retries_refused_edits_and_counts_them():
    js = (ROOT / "experiment_ctrl_gui" / "static" / "history.js").read_text()
    apply = js[js.index("const apply = async (pairs) =>"):js.index("const same = $(\"#hist-same\")")]
    assert "refused.push" in apply and "progress" in apply and "refused:" in apply
