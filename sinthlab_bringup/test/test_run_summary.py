"""The Run view's end-of-run summary (experiment_ctrl_gui/run_summary.py): the whole run, for the notes.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import run_summary as rs  # noqa: E402

T0 = 1_795_400_000.0


def row(i, outcome, **kw):
    """A trials.csv row as the CSV reader gives it (strings), 10 s per trial."""
    r = {"trial": i, "subject": "M1", "t_start": T0 + 10 * i, "t_end": T0 + 10 * i + 8, "outcome": outcome,
         "outcome_latency_s": 1.5 if outcome not in ("response_timeout", "stop_requested") else ""}
    r.update(kw)
    return {k: str(v) for k, v in r.items()}


def reach(i, mode, first_correct, end="left"):
    out = "reach" if first_correct or mode == "retry" else "reach_wrong"
    return row(i, out, paradigm=mode, chosen_end=end, correct=int(out == "reach"), first_correct=int(first_correct))


def details(s):
    """The task's own numbers as the notes write them."""
    return {x[0]: rs._text(x[1]) for x in s["details"]}


CO_LABELS = {"either": "Either end", "restricted": "Restricted cued", "retry": "Cued, can correct",
             "cued": "Cued, one choice"}


def test_whole_run_completed_and_correct_on_a_cued_rail():
    rows = ([reach(i, "cued", i % 4 != 0) for i in range(1, 13)]          # 12 reaches, 3 wrong (4, 8, 12)
            + [row(13, "response_timeout", paradigm="cued"), row(14, "early_touch", paradigm="cued"),
               row(15, "stop_requested", paradigm="cued")])
    s = rs.summarize(rows, "move_horizontal", "Cued Reaches · Horizontal", CO_LABELS)
    assert (s["trials"], s["stops"], s["completed"]) == (14, 1, 12)      # Stop is the operator's: left out
    assert s["correct"]["label"] == "Correct" and (s["correct"]["n"], s["correct"]["of"]) == (9, 12)
    assert s["modes"] == ["Cued, one choice"]
    assert ["Left reaches", {"n": 12, "of": 12}, "Side bias: reaches that went to this end, of all reaches"] in s["details"]
    assert "left reaches 12/12 (100%)" in s["notes"]
    line = " · ".join(s["notes"])
    assert line.startswith("Cued Reaches · Horizontal (Cued, one choice) · M1 · ")
    for part in ("14 trials", "completed 12/14 (86%)", "correct 9/12 (75%)", "no response 1", "early touch 1",
                 "wrong end 3", "1 stopped or paused", "median time to outcome 1.5 s"):
        assert part in s["notes"], part


def test_only_cued_trials_are_scored_and_retry_scores_the_first_end():
    rows = ([reach(i, "either", True, end="right") for i in range(1, 5)]
            + [reach(5, "retry", False), reach(6, "retry", True), reach(7, "restricted", True)])
    s = rs.summarize(rows, "move_horizontal", "", CO_LABELS)
    assert s["completed"] == 7
    assert (s["correct"]["n"], s["correct"]["of"]) == (1, 2)             # retry: the first end, not the final one
    assert s["modes"] == ["Either end", "Cued, can correct", "Restricted cued"]


def test_no_correct_without_a_right_answer():
    rows = [reach(i, "either", True) for i in range(1, 5)]
    assert rs.summarize(rows, "move_horizontal")["correct"] is None      # either end: nothing to get wrong
    pluck = [row(1, "snap"), row(2, "timeout"), row(3, "snap")]
    s = rs.summarize(pluck, "apple_pluck", "Apple Pluck")
    assert (s["trials"], s["completed"], s["correct"]) == (3, 2, None)
    assert "no response 1" in s["notes"]


def test_by_third_shows_him_slowing_down():
    rows = ([reach(i, "cued", True) for i in range(1, 9)] + [reach(i, "cued", i % 2 == 0) for i in range(9, 17)]
            + [row(i, "response_timeout", paradigm="cued") for i in range(17, 25)])
    s = rs.summarize(rows, "move_vertical", "", CO_LABELS)
    assert s["by_third"]["completed"] == [100, 100, 0]
    assert s["by_third"]["correct"] == [100, 50, None]                  # nothing completed in the last third
    assert "completed by third 100/100/0%" in s["notes"]
    assert rs.summarize(rows[:11], "move_vertical")["by_third"] is None   # too few trials to split


def test_rails_side_bias_per_rail():
    rows = [row(1, "reach", rail="horizontal", chosen_end="left", paradigm="either"),
            row(2, "reach", rail="horizontal", chosen_end="right", paradigm="either"),
            row(3, "reach", rail="vertical", chosen_end="up", paradigm="either")]
    d = details(rs.summarize(rows, "move_rails"))
    assert d == {"Left reaches · horizontal": "1/2 (50%)", "Up reaches · vertical": "1/1 (100%)"}


def test_colour_rule_n_choice_and_free_reach():
    cr = [row(1, "reach", correct=1, block=1), row(2, "reach_wrong", correct=0, block=1),
          row(3, "reach", correct=1, block=2, reversal=1), row(4, "response_timeout", block=2)]
    s = rs.summarize(cr, "colour_rule", "Color Rule", {"y": "Rail", "frontal": "No rail"})
    assert (s["completed"], s["correct"]["n"], s["correct"]["of"]) == (3, 2, 3)
    assert details(s) == {"Reversals": "1", "Choices to criterion": "2"}

    nc = [row(1, "choice", choice="a", rewarded=1, chose_best=1), row(2, "choice_unrewarded", choice="b", rewarded=0, chose_best=0),
          row(3, "choice", choice="b", rewarded=1, chose_best=1)]
    s = rs.summarize(nc, "n_choice")
    assert s["completed"] == 3 and s["correct"]["label"] == "Chose best" and (s["correct"]["n"], s["correct"]["of"]) == (2, 3)
    assert details(s) == {"Rewarded": "2/3 (67%)", "Switched": "1/2 (50%)"}
    assert "chose best 2/3 (67%)" in s["notes"]

    fr = [row(1, "reach", paradigm="cued", correct=1, perturbed="", grip_s=0.4),
          row(2, "reach_wrong", paradigm="cued", correct=0, perturbed=1, grip_s=0.6),
          row(3, "reach", paradigm="cued", correct=1, perturbed=1, grip_s=0.5)]
    s = rs.summarize(fr, "move_free", "Cued Reaches · Free", {"either": "Any direction", "cued": "Cued"})
    assert (s["correct"]["n"], s["correct"]["of"]) == (2, 3)
    assert details(s) == {"Correct · standard": "1/1 (100%)", "Correct · perturbed": "1/2 (50%)",
                                                   "Grip time": "0.5 s"}


def test_foraging_probes_are_not_trials_to_complete():
    rows = [row(1, "forage_done", all_found=1, n_found=3, n_zones=3, t_all_s=20),
            row(2, "response_timeout", all_found=0, n_found=1, n_zones=3),
            row(3, "probe_end", probe=1)]
    s = rs.summarize(rows, "forage", "Foraging", {"frontal": "Plane", "none": "3-D"})
    assert (s["trials"], s["completed"], s["correct"]) == (2, 1, None)
    assert details(s)["Zones found"] == "4/6 (67%)"


@pytest.mark.parametrize("n, switched", [(0, "–"), (1, "–"), (2, "1/1 (100%)"), (4, "2/3 (67%)")])
def test_n_choice_switches_need_two_choices(n, switched):
    """Switched counts changes between consecutive choices: none to count before the second choice."""
    picks = ["a", "b", "b", "c"][:n]
    rows = [row(1, "response_timeout")] + [row(i + 2, "choice", choice=c, rewarded=1, chose_best=1)
                                           for i, c in enumerate(picks)]
    s = rs.summarize(rows, "n_choice", "N-Choice")
    d = dict((x[0], x[1]) for x in s["details"])
    assert rs._text(d["Switched"]) == switched
    assert all(x["of"] >= 0 for x in d.values() if isinstance(x, dict))
    notes = [note for note in s["notes"] if note.startswith("switched")]
    assert notes == ([] if n < 2 else [f"switched {switched}"])


def test_foraging_probes_cut_short_by_the_search_limit_stay_out_of_performance():
    """An older probe that ended response_timeout (probe = 1), and one known only by its probe_end outcome,
    count neither as trials to complete nor as misses, in the whole run or its thirds."""
    rows = [row(i, "forage_done", all_found=1, n_found=2, n_zones=2, t_all_s=10, probe=0) for i in range(1, 15)]
    rows[2] = row(3, "response_timeout", all_found="", n_found=0, n_zones=2, probe=1)     # cut short, flagged
    rows[9] = row(10, "probe_end")                                                       # no probe column
    rows[13] = row(14, "response_timeout", all_found=0, n_found=1, n_zones=2, probe=0)    # a real miss
    s = rs.summarize(rows, "forage", "Foraging", {"frontal": "Plane"})
    assert (s["trials"], s["completed"], s["probes"]) == (12, 11, 2)
    assert s["by_third"]["completed"] == [100, 100, 75]
    assert "no response 1" in s["notes"] and "12 trials and 2 probes" in s["notes"]
    assert details(s)["Zones found"] == "23/24 (96%)"
    assert rows[2]["outcome"] == "response_timeout"                                      # the record as it was


def test_a_probe_that_aborts_still_counts_as_aborted():
    """The go cue and the safety stop can end a trial after it was chosen as a probe."""
    rows = [row(1, "forage_done", all_found=1, n_found=2, n_zones=2, t_all_s=10, probe=0),
            row(2, "go_cue_failed", probe=1), row(3, "safety_trip", probe=1), row(4, "safety_trip", probe=0)]
    s = rs.summarize(rows, "forage", "Foraging", {"frontal": "Plane"})
    assert (s["trials"], s["probes"]) == (2, 2)
    assert "aborted 3" in s["notes"]


def test_empty_and_only_stopped():
    assert rs.summarize([], "maze") is None
    s = rs.summarize([row(1, "stop_requested")], "maze", "Maze")
    assert (s["trials"], s["completed"], s["stops"]) == (0, 0, 1)
    assert "completed –" in s["notes"]
