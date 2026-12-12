"""helpers/tasks/: every dashboard task declared once, one file per task."""
import subprocess
import sys
from fnmatch import fnmatch
from pathlib import Path

import numpy as np

import experiments as ex
from params import ExperimentParams
from sinthlab_bringup.helpers import live_params, outcome_tables as ot, tasks

ROOT = Path(__file__).resolve().parents[2]


def task_params(key):
    return set(ExperimentParams(ex.BY_KEY[key]).defaults)


def test_the_declarations_are_consistent():
    assert tasks.problems() == []


def test_the_dashboard_runs_the_declared_tasks_in_their_order():
    assert [e.key for e in ex.EXPERIMENTS] == [t.key for t in tasks.TASKS]
    for t in tasks.TASKS:
        e = ex.BY_KEY[t.key]
        assert (e.label, e.summary, e.group, e.unit, e.card, e.variant) == (
            t.label, t.summary, t.group, t.unit, t.card, t.variant)
        assert (tuple(e.paradigms), e.paradigm_param, tuple(e.task_settings), tuple(e.hidden)) == (
            tuple(t.paradigms), t.paradigm_param, tuple(t.task_settings), tuple(t.hidden))
        assert e.params_yaml == t.params_yaml and (ROOT / "sinthlab_bringup" / "config" / t.params_yaml).exists()
        assert e.task == t.key


def test_a_task_names_only_settings_in_its_own_file():
    """No stale names: a live pattern, a front-page setting, a hidden one or the tabs' setting not in the task's
    YAML is a typo or a leftover."""
    for t in tasks.TASKS:
        have = task_params(t.key)
        for pattern in t.live:
            assert any(fnmatch(n, pattern) for n in have), (t.key, pattern)
        for name in t.task_settings + t.hidden + ((t.paradigm_param,) if t.paradigms else ()):
            assert name in have, (t.key, name)


def test_a_table_entry_names_a_setting_some_task_has():
    every = set().union(*(task_params(t.key) for t in tasks.TASKS))
    for m in tasks.MODULES:
        for table, entries in m.tables.items():
            for name in entries:
                assert any(fnmatch(n, name) for n in every), (m.name, table, name)


def test_a_task_is_live_in_its_own_settings_and_the_shared_ones():
    for t in tasks.TASKS:
        assert live_params.LIVE_PARAMS[t.key] == live_params.FREE_MOVE + list(t.live)
    owned = [p for m in tasks.MODULES for p in m.owns]
    for p in live_params.FREE_MOVE:                     # a task's own settings are declared in its file only
        assert not any(fnmatch(p, o) or fnmatch(o, p) for o in owned), p


def test_the_tables_merge_the_tasks_entries():
    for name, limits in tasks.LIMITS.items():
        assert live_params.LIMITS[name] == limits
    for name, choices in tasks.CHOICES.items():
        assert live_params.CHOICES[name] == choices
    for name, label in tasks.LABELS.items():
        assert ex.LABELS[name] == label
    assert live_params.PARADIGM_ONLY == tasks.PARADIGM_ONLY


def test_every_task_and_card_has_its_page():
    for key in [t.key for t in tasks.TASKS] + list(tasks.CARDS):
        assert (ROOT / "docs" / "tasks" / f"{tasks.docs_page(key)}.md").exists(), key


def test_a_task_check_runs_through_the_registry():
    v = ExperimentParams(ex.BY_KEY["forage"]).current()
    assert tasks.check("forage", v, "M1") is None
    assert "do not fit" in tasks.check("forage", {**v, "forage.n_zones": 6, "forage.zone_radius_m": 0.05}, "M1")
    assert tasks.check("free_move", v, "M1") is None                  # no check of its own


def test_problems_finds_a_bad_declaration(monkeypatch):
    t = tasks.BY_KEY["forage"]
    monkeypatch.setattr(tasks, "TASKS", tasks.TASKS + [t])
    assert "two tasks are named forage" in tasks.problems()
    m = tasks.MODULES[-1]
    monkeypatch.setattr(m, "owns", m.owns + ("centre_out.*",))
    assert any("both own centre_out.*" in p for p in tasks.problems())


def test_loading_the_declarations_loads_no_task_logic():
    """live_params loads them in the node at start-up, so the task logic (and its imports) stays out until a check
    runs."""
    code = ("import sys; import sinthlab_bringup.helpers.tasks; "
            "print(sorted(m for m in sys.modules if m.startswith('sinthlab_bringup.helpers.') "
            "and not m.startswith('sinthlab_bringup.helpers.tasks')))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                         cwd=ROOT / "sinthlab_bringup").stdout
    assert out.strip() == "[]"


# ---------------------------------------------------------------- what a trial marks, and the live view (3.4d)
def test_the_step_strip_and_the_validator_read_the_declarations():
    import validate_recording as vr                       # analysis/ (conftest puts it on the path below)
    for t in tasks.TASKS:
        assert ex.BY_KEY[t.key].steps == t.trial_steps
        assert t.key in vr.ADMITTANCE_TASKS
        assert set(t.outcomes) <= set(ot.OUTCOMES), t.key            # trials.csv knows how it ended
        assert set(t.outcomes) & set(t.steps), t.key                  # the strip shows the outcome
    app = (ROOT / "experiment_ctrl_gui" / "static" / "app.js").read_text()
    assert "STEPS." not in app                                        # no list of its own


def test_the_validator_checks_a_task_by_its_declaration():
    import validate_recording as vr
    events = ["trial_start", "at_start", "fixture_active", "target", "cue_go", "armed", "reach", "trial_end"]
    plan = {"free_reach": {"cue": "cued", "direction": "up"}}
    ok = vr.Report("ok")
    vr.check_admittance_events(ok, "move_free", events, plan)
    assert not ok.bad
    no_plan = vr.Report("no plan")
    vr.check_admittance_events(no_plan, "move_free", events, {"free_reach": {"cue": ""}})
    assert no_plan.bad
    wrong_end = vr.Report("a session end on a rail")
    vr.check_admittance_events(wrong_end, "move_horizontal", events[:3] + ["cue_go", "armed", "session_end",
                                                                           "trial_end"], {})
    assert wrong_end.bad


def test_the_validator_expects_the_track_columns_from_the_shape_the_run_used():
    import validate_recording as vr
    assert vr.expected_columns("maze_gen", {"params": {"free_move.rail_axis": "maze"}})[-2:] == vr.TRACK
    assert vr.expected_columns("chained_reach", {})[-2:] == vr.TRACK            # no parameters: the task's YAML
    assert vr.expected_columns("free_move", {"params": {"free_move.rail_axis": "none"}}) == vr.EXTRA["free_move"]
    assert vr.expected_columns("nonsense", {}) is None


def test_the_validator_expects_the_header_the_recorder_writes():
    """Every task, as shipped: the recorder's own header (its core columns, the admittance's, the force sensor's,
    which every task streams) is the one the validator expects, so a sound recording passes the schema check."""
    from types import SimpleNamespace

    import validate_recording as vr
    from sinthlab_bringup.actions import admittance_move, trial_recorder
    from sinthlab_bringup.helpers import end_effector
    from sinthlab_bringup.helpers import recording_schema as schema
    # One definition, imported by all of them (duplication backlog item 1): not equal copies, the same lists.
    assert vr.CORE is trial_recorder.CORE_HEADER is schema.CORE
    assert vr.FSR is end_effector.RECORD_HEADER is schema.FSR
    assert vr.TRACK is schema.TRACK and vr.EXTRA[tasks.TASKS[0].key] is schema.ADMITTANCE
    for t in tasks.TASKS:
        params = dict(ExperimentParams(ex.BY_KEY[t.key]).defaults)
        assert params["end_effector.fsr_rate_hz"] > 0, t.key
        admittance = SimpleNamespace(_shape=params["free_move.rail_axis"])
        written = (trial_recorder.CORE_HEADER + admittance_move.AdmittanceMoveAction.record_extra_header(admittance)
                   + end_effector.RECORD_HEADER)
        meta = {"params": params}
        assert vr.CORE + vr.expected_columns(t.key, meta) + vr.sensor_columns(meta, written) == written, t.key


def test_the_validator_expects_the_force_sensor_columns_only_from_a_run_that_streamed_it():
    import validate_recording as vr
    assert vr.sensor_columns({"params": {"end_effector.fsr_rate_hz": 100}}) == vr.FSR
    assert vr.sensor_columns({"params": {"end_effector.fsr_rate_hz": 0}}, vr.CORE + vr.FSR) == []
    # A sidecar without the parameter (a recording from before the sensor): by what the file holds.
    assert vr.sensor_columns({"params": {}}, vr.CORE + ["disp_m"]) == []
    assert vr.sensor_columns({}, vr.CORE + ["disp_m"] + vr.FSR) == vr.FSR
    assert vr.sensor_columns(None) == []


def test_every_task_names_a_drawing_the_live_view_has():
    import live_view
    assert set(live_view.DRAWINGS) == set(tasks.LIVE_VIEWS)
    for t in tasks.TASKS:
        shapes = []
        live_view.draw(t.live_view, ExperimentParams(ex.BY_KEY[t.key]).current(), np.zeros(3), shapes.append)
        assert t.key == "free_move" or shapes, t.key                  # Free Move's open space has no bounds drawn
