"""The words the dashboard shows for a trial, served at GET /api/trial_text: the step strip's labels, the status card's
phase text, and how each outcome is coloured and named in the Run view's outcome strip. static/status.js and
static/run_view.js only lay them out.

Built against the task declarations (helpers/tasks: each task's steps and outcomes) and run_stats (which outcomes are
the operator's, which are aborted, which complete a trial), so the strip and the run's numbers cannot disagree, and a
step or outcome with no words here fails test_trial_text.py instead of showing a raw token. No ROS.
"""
from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sinthlab_bringup"))
from sinthlab_bringup.helpers import outcome_tables, run_stats, standard_cues  # noqa: E402

# The step strip: each step a task marks (TaskSpec.trial_steps), as the strip names it.
STEP_LABEL: Dict[str, str] = {
    "trial_start": "start", "at_start": "at start", "cue_go": "go cue", "armed": "armed",
    "recover_start": "park", "trial_end": "end", "fixture_active": "fixture",
    "goal": "goal / timeout", "snatch_wait": "hold", "snatch": "to park",
    "session_end": "session ended", "reach": "reach", "choice": "choice",
    "grip": "grip", "zone": "zone", "forage_done": "all found", "maze_branch": "dead end", "corner": "corner",
}
# Phases that are not steps of their own: the step the strip highlights for them.
STEP_OF: Dict[str, str] = {
    "safety_trip": "goal", "reach_wrong": "reach", "cue_off": "armed", "maze_route": "armed",
    "dead_end": "maze_branch", "choice_unrewarded": "choice", "early_touch": "trial_end", "response_timeout": "trial_end",
}

# The status card's Phase. None: a token that is never shown as the phase (the event list has it).
PHASE_TEXT: Dict[str, Optional[str]] = {
    "starting": "Starting", "trial_start": "At park, before moving to start", "at_start": "Quiet window",
    "cue_preview": "Showing cue preview", "cue_visual_ack": "Cue lit. Waiting for the go tone",
    "cue_visual_off": "Go cue", "cue_audio_start": "Go cue", "cue_go": "Go cue", "armed": "Waiting for movement",
    "recover_start": "Moving to park", "trial_end": "Trial ended",
    "parking": "Moving slowly to park",
    "park_mismatch": "First move refused",
    "fixture_active": "Fixture active. Quiet window",
    "goal": "Goal reached",
    "go_cue_failed": "Go cue not confirmed. Press Stop to end the run",
    "safety_trip": "Safety abort. Moving to park",
    "early_touch": "Early touch. Trial unrewarded. Parking before the penalty wait",
    "response_timeout": "Response timed out. Trial unrewarded. Moving to park",
    "stopped": "Stopped. Holding at park", "cue_audio_end": None,
    "park_now": "Park now. Ending the trial and moving to park",
    "arm_lost": "ROS lost the arm. Launch ending: choose Move to park on the SmartPad",
    "paused": "Pausing. Ending the trial and moving to park", "paused_held": "Paused at park. Press Resume to continue",
    # The pre-task calibration (tare_calibration): at Start, before the monkey is in.
    "tare_calibration": "Calibrating at the start pose. Keep clear of the apple",
    "paused_calibrated": "Calibrated. Bring the monkey in, then press Resume",
    "paused_calibration_failed": "Calibration failed. Keep clear of the apple, then press Resume to retry",
    # Calibrate (tare.js): the standalone calibration, saved or not, then the launch ends.
    "tare_saved": "Calibration saved. Ending the launch", "tare_not_saved": "Calibration not saved (see the log). Press Stop",
    # The quiet window's guard (actions/quiet_gate.py) has no valid robot state: the window waits for it.
    "quiet_state_wait": "No valid robot state. Quiet window waiting (check FRI); Stop or Pause ends the trial",
    "quiet_state_ok": "Robot state back. Quiet window",
    "session_end": "Session ended",
    "stop_requested": "Stop requested. Ending trial and moving to park",
    # The snatch: the hold after the outcome cue, then the arm leaves whether or not he lets go.
    "snatch_wait": "Outcome cue. The arm leaves in a moment", "snatch": "Moving to park (snatch)",
    # ring_cue.off_at move: the go cue's light stays on until he starts moving.
    "cue_off": "Moving. Go cue off",
    "closed_end": None,      # the one-direction trial's closed half of the rail, marked just before `target`
    "cue_colour": None, "reversal": None,   # the Color Rule's cue and reversal marks, just before `target`
}
_RAIL = {"session_end": "Session ended", "target": "Go cue lit", "armed": "Waiting for a reach",
         "reach": "End reached and rewarded", "reach_wrong": "Wrong end. No reward. Parking",
         "wrong_end": "Wrong end. Waiting for the cued end"}
# Where a phase means something different in one task.
PHASE_TEXT_BY_TASK: Dict[str, Dict[str, Optional[str]]] = {
    "free_move": {"armed": "Free movement within the workspace", "session_end": "Session ended",
                  # Long moves (long_move.reward each_move): each movement is reported as it starts and ends.
                  "move_start": "Moving", "move_end": "Free movement within the workspace",
                  "long_move": "Long movement rewarded"},
    "move_vertical": dict(_RAIL), "move_rails": dict(_RAIL), "move_horizontal": dict(_RAIL),
    "n_choice": {"armed": "Waiting for a choice", "choice": "Choice rewarded", "choice_unrewarded": "Choice unrewarded"},
    "colour_rule": {"target": "Color cue lit", "armed": "Waiting for a choice",
                    "reach": "Correct choice rewarded", "reach_wrong": "Incorrect choice. No reward"},
    "forage": {"armed": "Searching", "warm_on": "Searching (warm-zone cue on)", "warm_off": "Searching",
               "zone_enter": "Searching", "zone_revisit": "Searching (an emptied zone)",
               "zone": "Zone found and rewarded. Searching", "probe": "Probe trial",
               "forage_done": "Every zone found", "probe_end": "Probe over", "response_timeout": "Time up"},
    "move_free": {"target": "Cue lit", "armed": "Waiting for a reach", "grip": "Reaching", "jump": "Apple jumped",
                  "jump_end": "Waiting for a reach", "jump_skipped": None, "bump": "Bump", "bump_end": "Reaching",
                  "reach": "Reach rewarded", "reach_wrong": "Reach outside the target. No reward"},
    "chained_reach": {"target": "First cue lit", "armed": "Waiting for the first leg",
                      "corner": "At the corner. Second cue lit", "wrong_end": "Wrong arm. Waiting for the cued arm",
                      "reach": "Goal reached and rewarded", "reach_wrong": "Wrong way. No reward"},
    "reach_map": {"armed": "Mapping reach in the frontal plane", "session_end": "Session ended",
                  "move_start": "Moving", "move_end": "Mapping reach in the frontal plane",
                  "long_move": "Long movement rewarded", "new_best": "New longest reach in this direction rewarded"},
    "maze_gen": {"armed": "In the maze", "maze_branch": "In a dead end", "dead_end": "At the end of a dead end",
                 "maze_route": "In the maze", "goal": "Goal reached and rewarded", "response_timeout": "Time up"},
}

# The outcome strip: one colour (style.css .o-<class>) per kind of ending, named in the legend in this order.
OUTCOME_LABEL: Dict[str, str] = {
    "success": "Correct / done", "unrewarded": "Chose, not paid", "wrong": "Wrong direction", "none": "No response",
    "early": "Early touch", "abort": "Aborted", "stop": "Stopped or paused",
}
OUTCOME_HINT: Dict[str, str] = {
    "success": "A response that completes the trial: the cued end, the goal, a choice that paid, every zone, the session",
    "unrewarded": "A choice that was not paid (N-Choice)",
    "wrong": "A reach to a wrong end or the wrong way",
    "none": "No response in time, or a Foraging probe",
    "early": "The apple moved before the go cue",
    "abort": "Go cue not confirmed, a safety trip, or the SmartPad's settings not this task's",
    "stop": "Ended by Stop or Pause",
}


def outcome_class(outcome: str) -> str:
    """The strip's class for a trial that ended with `outcome` (run_stats' groups)."""
    if outcome in run_stats.OPERATOR:
        return "stop"
    if outcome in run_stats.ABORTED:
        return "abort"
    if outcome == "early_touch":
        return "early"
    if outcome in standard_cues.WRONG_CHOICES:
        return "unrewarded" if outcome == "choice_unrewarded" else "wrong"
    if outcome in run_stats.COMPLETE:
        return "success"
    return "none"            # no response in time, a probe; an unknown outcome too


def served() -> dict:
    return {"steps": STEP_LABEL, "step_of": STEP_OF, "phases": PHASE_TEXT, "phases_by_task": PHASE_TEXT_BY_TASK,
            "outcome_class": {o: outcome_class(o) for o in outcome_tables.OUTCOMES},
            "outcome_label": OUTCOME_LABEL, "outcome_hint": OUTCOME_HINT}
