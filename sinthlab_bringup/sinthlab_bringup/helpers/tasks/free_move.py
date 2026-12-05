"""Free Move: move freely in the workspace, rewarded at the session's end or for each long movement
(actions/long_move.py). The handling stage, and where the monkey's feel is tuned."""
from sinthlab_bringup.helpers.tasks.base import TaskSpec

TASKS = [
    TaskSpec(
        key="free_move", label="Free Move", group="handling", unit="session", docs="free-move",
        summary="Move freely within the workspace. Reward the session or individual movements.",
        # The reward: the session's end, or each long movement (long_move.reward, live: switchable mid-run).
        paradigms=(("session", "Session"), ("each_move", "Long moves")), paradigm_param="long_move.reward",
        task_settings=("session_sec", "long_move.min_m", "long_move.min_straightness", "long_move.min_gap_sec"),
        live=("long_move.*",),
    ),
]

# The long-movement reward (actions/long_move.py), also the Reach Map's.
OWNS = ("long_move.*",)

LABELS = {
    "long_move.min_m": "Shortest rewarded move [m]",
    "long_move.min_straightness": "Min straightness (0 = off)",
    "long_move.min_gap_sec": "Min time between rewards [s]",
    "long_move.reward": "Reward mode (tab)",
}

LIMITS = {
    "long_move.min_m": (0.02, 0.40),
    "long_move.min_straightness": (0.0, 1.0),
    "long_move.min_gap_sec": (0.0, 30.0),
    "long_move.start_speed_mps": (0.01, 0.3),
    "long_move.stop_speed_mps": (0.005, 0.3),
    "long_move.stop_sec": (0.05, 2.0),
    "long_move.confirm_m": (0.005, 0.1),
}

CHOICES = {
    "long_move.reward": ["session", "each_move", "new_best"],  # actions/long_move.MODES (new_best: the Reach Map only)
}

STEPS = {
    "long_move.min_m": 0.01,
}

# long_move.reward is the tab: the long-move settings act only when movements are rewarded.
PARADIGM_ONLY = {
    "long_move.*": ("each_move", "new_best"),
}
