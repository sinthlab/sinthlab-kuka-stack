"""helpers/tasks/: every dashboard task declared once, one file per task."""
import subprocess
import sys
from fnmatch import fnmatch
from pathlib import Path

import experiments as ex
from params import ExperimentParams
from sinthlab_bringup.helpers import live_params, tasks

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
