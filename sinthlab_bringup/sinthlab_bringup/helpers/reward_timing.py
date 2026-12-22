"""How long a reward lasts, against the time to the next go cue: the dashboard's warning beside the pulses.

A reward of several pulses goes on while the arm parks and the next trial starts: nothing holds that trial back until
the last pulse is done, except where the rewards are queued (Foraging, and Free Move and the Reach Map when movements
are rewarded: `queued`). So a long burst can run into the next go cue. `warning` says so, for a task and its settings; it refuses nothing.

From the reward to the next go cue (orchestrators/free_move_orchestrator.py, a paid outcome):

    hold (force_release.snatch_after_sec) -> park, at move_to_park.early_touch_speed_scale -> move_to_park.hold_sec
    -> move to the start -> quiet_window_sec -> the go cue's light

The moves' times are computed as Ruckig plans them (rest to rest, the slowest joint). It is an estimate: the reach ends
away from the start pose, and the controller switches and the arm's lag behind the command are left out. No ROS here;
tested in test/test_reward_timing.py.
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Sequence

from sinthlab_bringup.helpers import tasks

MARGIN_SEC = 1.5            # warn when the last pulse ends less than this before the next go cue [s]
V_CAP_DEG_S = 90.0          # the moves' joint speed cap after scaling (actions/_move_action_base.py _V_CAP)


def burst_sec(values: Dict[str, object]) -> float:
    """From the first pulse's opening to the last one's closing [s]."""
    count = max(1, int(values.get("reward_pulse.count", 1)))
    return (count * float(values["reward_pulse.pulse_ms"])
            + (count - 1) * float(values.get("reward_pulse.gap_ms", 300))) / 1000.0


def joint_sec(dist: float, v: float, a: float, j: float) -> float:
    """The shortest rest-to-rest time over `dist` with speed, acceleration and jerk at most v, a, j."""
    def ramp(peak):         # from rest to the speed `peak`
        return 2.0 * math.sqrt(peak / j) if peak * j < a * a else peak / a + a / j
    dist = abs(dist)
    if dist == 0.0:
        return 0.0
    if v * ramp(v) <= dist:                     # reaches v: the two ramps cover v * ramp(v), the rest at v
        return 2.0 * ramp(v) + (dist - v * ramp(v)) / v
    low, high = 0.0, v                          # too short for v: the peak speed whose two ramps cover it
    for _ in range(60):
        mid = (low + high) / 2.0
        low, high = (mid, high) if mid * ramp(mid) < dist else (low, mid)
    return 2.0 * ramp(high)


def move_sec(values: Dict[str, object], move: str, start: Sequence[float], end: Sequence[float], scale: float) -> float:
    """How long the joint move `move` (move_to_park, move_to_start) takes between two poses [deg] at `scale`."""
    a = float(values[f"{move}.move_to_pos_a_max"]) * scale ** 2
    j = float(values[f"{move}.move_to_pos_j_max"]) * scale ** 3
    return max(joint_sec(math.radians(q1 - q0), math.radians(min(v * scale, V_CAP_DEG_S)), a, j)
               for q0, q1, v in zip(start, end, values[f"{move}.move_to_pos_v_max"]))


def queued(key: str, values: Dict[str, object]) -> bool:
    """Whether the rewards wait for each other, and the next trial for the last of them: what the task's runner says
    (reward_events, sequenced). Free Move and the Reach Map queue only the rewards for movements."""
    return tasks.BY_KEY[key].queued_rewards or str(values.get("long_move.reward", "session")) != "session"


def next_go_sec(key: str, values: Dict[str, object]) -> Optional[float]:
    """About how long from a reward to the next go cue [s]; None where a reward cannot run into one: the rewards are
    queued, or the session runs until Stop."""
    task = tasks.BY_KEY[key]
    if queued(key, values) or (task.unit == "session" and float(values.get("session_sec", 0.0)) <= 0.0):
        return None
    start, park = values["move_to_start.target_joint_position"], values["move_to_park.target_joint_position"]
    return (float(values["force_release.snatch_after_sec"])
            + move_sec(values, "move_to_park", start, park, float(values["move_to_park.early_touch_speed_scale"]))
            + float(values["move_to_park.hold_sec"])
            + move_sec(values, "move_to_start", park, start, float(values["move_to_start.speed_scale"]))
            + float(values["quiet_window_sec"]))


def warning(key: str, values: Dict[str, object]) -> str:
    """What to say beside the reward's pulses when its last pulse ends near or after the next go cue, else ""."""
    go = next_go_sec(key, values)
    if go is None:
        return ""
    burst = burst_sec(values)
    if burst <= go - MARGIN_SEC:
        return ""
    what = "would still be going at" if burst >= go else "ends close to"
    return (f"Long reward: it {what} the next go cue. Counted from the first pulse, the last one ends at {burst:.1f} s "
            f"and the next go cue comes at about {go:.1f} s.")
