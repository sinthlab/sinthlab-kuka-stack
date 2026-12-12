"""helpers/run_stats.py: a run's numbers, defined once, for sessions.csv, the end-of-run summary and the Run view."""
import csv
from pathlib import Path

import pytest

import run_summary
from sinthlab_bringup.helpers import outcome_tables as ot, run_stats as rs, tasks
from sinthlab_bringup.helpers.tasks.base import Average

ROOT = Path(__file__).resolve().parents[2]

T0 = 1_795_400_000.0


def row(i, outcome, experiment="move_horizontal", **kw):
    """A trials.csv row (strings), 10 s per trial."""
    r = {"run": "r", "experiment": experiment, "trial": i, "subject": "M1", "t_start": T0 + 10 * i,
         "t_end": T0 + 10 * i + 8, "outcome": outcome, "paradigm": "", "n_rewards": int(outcome == "reach"),
         "reward_ms": 0, "git_sha": "x",
         "outcome_latency_s": {"reach": 2.0, "reach_wrong": 2.0, "response_timeout": 10.0}.get(outcome, "")}
    r.update(kw)
    return {k: str(v) for k, v in r.items()}


def worked_example():
    """The run in the PR: Either end, then Cued, one choice with wrong ends and misses; 2 aborted and a Stop."""
    rows, i = [], 0
    for paradigm, outcome, first in ([("either", "reach", 1)] * 10 + [("cued", "reach", 1)] * 7
                                     + [("cued", "reach_wrong", 0)] * 3 + [("cued", "response_timeout", "")] * 4
                                     + [("cued", "safety_trip", ""), ("cued", "go_cue_failed", ""),
                                        ("cued", "stop_requested", "")]):
        i += 1
        rows.append(row(i, outcome, paradigm=paradigm, first_correct=first,
                        chosen_end="left" if outcome.startswith("reach") else ""))
    return rows


def test_the_worked_example_agrees_everywhere():
    rows = worked_example()
    n = rs.numbers(rows, "move_horizontal")
    assert (n["trials"], n["stops"], n["aborted"], n["completed"], n["counted"]) == (26, 1, 2, 20, 24)
    assert (n["correct"]["n"], n["correct"]["of"]) == (7, 10)        # the cued trials, by the first end
    assert n["latency_s"] == 2.0                                      # completed trials only: no time-outs
    s = ot.summarize("r", rows, {}, {})
    assert (s["n_monkey_trials"], s["pct_completed"], s["n_scored"], s["pct_right"], s["median_latency_s"]) == \
        (26, 83.3, 10, 70.0, 2.0)
    sm = run_summary.summarize(rows, "move_horizontal")
    assert "completed 20/24 (83%)" in sm["notes"] and "correct 7/10 (70%)" in sm["notes"]
    assert "aborted 2" in sm["notes"]
    live = rs.numbers(rows, "move_horizontal", live=True)
    assert (live["correct"]["n"], live["correct"]["of"], live["correct"]["label"]) == (7, 10, "Correct · last 20")
    assert live["latency_s"] == 2.0


def test_aborted_trials_are_counted_apart_not_against_completed():
    rows = [row(1, "reach"), row(2, "safety_trip"), row(3, "go_cue_failed"), row(4, "response_timeout")]
    n = rs.numbers(rows, "move_horizontal")
    assert (n["completed"], n["counted"], n["aborted"], n["trials"]) == (1, 2, 2, 4)
    assert ot.summarize("r", rows, {}, {})["pct_completed"] == 50.0


@pytest.mark.parametrize("key", [t.key for t in tasks.TASKS])
def test_sessions_csv_the_summary_and_a_short_run_live_say_the_same(key):
    """Every task: the three places give the same numbers (a run shorter than every live window)."""
    rows = [row(1, "reach", key, paradigm="cued", correct=1, first_correct=1, chose_best=1, choice="a",
                rewarded=1, goal=1, all_found=1, corner=1),
            row(2, "reach_wrong", key, paradigm="retry", correct=0, first_correct=0, chose_best=0, choice="b",
                rewarded=0, goal=0, all_found=0, corner=1),
            row(3, "response_timeout", key), row(4, "stop_requested", key)]
    whole, live = rs.numbers(rows, key), rs.numbers(rows, key, live=True)
    s = ot.summarize("r", rows, {}, {})
    sm = run_summary.summarize(rows, key)
    assert (s["n_monkey_trials"], s["n_completed"]) == (whole["trials"], whole["completed"]) == \
        (sm["trials"], sm["completed"]) == (live["trials"], live["completed"]) == (3, 2)
    c = whole["correct"]
    assert (s["n_scored"], s["pct_right"]) == ((c["of"], round(100 * c["n"] / c["of"], 1)) if c else ("", ""))
    if live["correct"]:
        assert (live["correct"]["n"], live["correct"]["of"]) == (c["n"], c["of"])
    for label, value, hint in live["details"]:                  # the same number, over a window it fills
        base = label.split(" · last ")[0]
        same = [d for d in whole["details"] if d[0] == base]
        if same and isinstance(value, dict):
            assert value == same[0][1], (key, label)


def test_live_windows_take_the_last_trials_each_number_counts():
    rows = ([row(i, "reach", paradigm="cued", first_correct=0, chosen_end="right") for i in range(1, 11)]
            + [row(i, "reach", paradigm="cued", first_correct=1, chosen_end="left") for i in range(11, 31)])
    whole, live = rs.numbers(rows, "move_horizontal"), rs.numbers(rows, "move_horizontal", live=True)
    assert (whole["correct"]["n"], whole["correct"]["of"]) == (20, 30)
    assert (live["correct"]["n"], live["correct"]["of"]) == (20, 20)
    assert live["details"] == [["Left reaches · last 20", {"n": 20, "of": 20},
                                "Side bias: reaches that went to this end, of all reaches"]]
    assert (live["rewarded"]["n"], live["rewarded"]["of"]) == (20, 20)
    assert live["by_third"] is None and whole["by_third"] is not None


def test_only_tabs_where_he_can_be_wrong_are_scored():
    either = [row(i, "reach", paradigm="either", first_correct=1) for i in range(1, 5)]
    assert rs.numbers(either, "move_horizontal")["correct"] is None
    free = [row(1, "reach", "move_free", paradigm="either", correct=1),
            row(2, "reach_wrong", "move_free", paradigm="cued", correct=0)]
    c = rs.numbers(free, "move_free")["correct"]
    assert (c["n"], c["of"]) == (0, 1)
    chain = [row(1, "reach", "chained_reach", paradigm="felt_l", correct=1),
             row(2, "reach_wrong", "chained_reach", paradigm="felt_t", correct=0)]
    c = rs.numbers(chain, "chained_reach")["correct"]
    assert (c["n"], c["of"], c["label"]) == (0, 1, "Goal")


def test_every_number_reads_a_column_the_task_writes():
    for t in tasks.TASKS:
        have = set(ot.COMMON) | set(ot.tables_for(t.key).trial_columns)
        for stat in t.stats:
            if isinstance(stat, Average):
                assert stat.value in have, (t.key, stat.key)
        keys = [s.key for s in t.stats]
        assert len(keys) == len(set(keys)), t.key
        assert all(s.label or s.column for s in t.stats), t.key        # shown somewhere, or kept in sessions.csv
        assert not set(rs.session_columns(t.key, own_only=True)) & set(ot.SESSION_COMMON), t.key


def test_complete_is_success_plus_a_wrong_end():
    assert set(rs.COMPLETE) == set(ot.SUCCESS) | {"reach_wrong"}


def test_the_run_view_computes_no_number_of_its_own():
    """run_view.js lays out what the server sends (d.live, d.summary); it used to keep a third copy of the numbers."""
    js = (ROOT / "experiment_ctrl_gui" / "static" / "run_view.js").read_text()
    monitor = js[js.index("function renderMonitor()"):js.index("const monitorTiles")]
    for computed in ("first_correct", "chose_best", "n_movements", ".slice(-", "median(", "reduce("):
        assert computed not in monitor, computed


def test_a_rebuild_drops_the_old_columns(tmp_path):
    path = tmp_path / "sessions.csv"
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["run", "date", "start", "n_trials", "success_pct", "pct_correct"])
        w.writeheader()
        w.writerow({"run": "a", "date": "2026-12-01", "start": "10:00", "n_trials": 5, "success_pct": 80,
                    "pct_correct": 60})
        w.writerow({"run": "gone", "date": "2026-11-01", "start": "10:00", "n_trials": 3, "success_pct": 50})
    new = ot.summarize("a", [row(1, "reach", paradigm="cued", first_correct=1)], {}, {})
    ot.upsert_session(new, path)
    with path.open(newline="") as f:
        header = next(csv.reader(f))
    assert "pct_correct" not in header                                # empty in every row now
    assert "success_pct" in header and "n_trials" in header          # kept: a run whose recordings are gone
    assert header[:len(ot.SESSION_COMMON)] == list(ot.SESSION_COMMON)


def test_docs_name_the_new_columns():
    readme = (ROOT / "README.md").read_text()
    for col in rs.SESSION_NUMBERS:
        if col.startswith("pct_") or col in ("n_stops", "n_probes", "n_aborted", "median_latency_s"):
            assert f"`{col}`" in readme, col


@pytest.mark.parametrize("key", ["free_move", "reach_map"])
@pytest.mark.parametrize("ended", ["stop_requested", "paused"])
def test_a_session_ended_by_stop_or_pause_counts_in_a_session_task(key, ended):
    """Zach, 2026-12-07: with session_sec 0 a session only ever ends by Stop (or Pause), so it is his session and
    completed, and its movements and rewards count in the summary, sessions.csv and the Run view. A Stop before the
    session's go cue stays the operator's."""
    moved = dict(t_go=T0 + 3, n_rewards=4, n_movements=6, n_long_moves=4, max_length_m=0.21)
    rows = [row(1, ended, key, **moved), row(2, "stop_requested", key, n_rewards=0, n_movements=0)]   # no go cue
    n = rs.numbers(rows, key)
    assert (n["trials"], n["stops"], n["completed"], n["counted"], n["rewards"]) == (1, 2, 1, 1, 4)
    assert dict((d[0], d[1]) for d in n["details"]) == {"Long moves": {"n": 4, "of": 6}, "Longest move": "21 cm"}
    s = ot.summarize("r", rows, {}, {})
    assert (s["n_monkey_trials"], s["n_completed"], s["pct_completed"], s["n_stops"]) == (1, 1, 100.0, 2)
    assert (s["n_movements"], s["n_long_moves"], s["longest_move_m"]) == (6, 4, 0.21)
    sm = run_summary.summarize(rows, key)
    assert "completed 1/1 (100%)" in sm["notes"] and "long moves 4/6 (67%)" in sm["notes"]
    live = rs.numbers(rows, key, live=True)
    assert (live["rewarded"]["n"], live["rewarded"]["of"]) == (1, 1)
    assert ["Long moves", {"n": 4, "of": 6}, "Rewarded movements, of all movements"] in live["details"]


def test_a_trial_task_still_leaves_stop_and_pause_out():
    rows = [row(1, "reach", t_go=T0 + 3), row(2, "stop_requested", t_go=T0 + 13, n_rewards=1)]
    n = rs.numbers(rows, "move_horizontal")
    assert (n["trials"], n["stops"], n["completed"], n["rewards"]) == (1, 1, 1, 1)
