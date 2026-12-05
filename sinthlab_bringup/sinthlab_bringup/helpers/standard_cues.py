"""The cues every task shares: one go cue, one reward cue, one wrong-choice cue, one early-touch cue.

A monkey moves between tasks over training (Cued Reaches, Colour Rule, N-Choice, the maze, ...). Each cue
must mean the same thing in all of them, so its sound and its light are the same in every task:

    go            the 1500 Hz tone (800 ms) and the ring green (it goes out at the go, or later with
                  ring_cue.off_at)
    reward        the 800 Hz tone (800 ms) and the whole ring white, solid, with every reward that is given:
                  until the arm leaves at a free-move trial's end, else for REWARD_FLASH_SEC (a reward
                  mid-session, Navin's tasks). Every task sends the ring's pattern itself (reward_ring_path),
                  never the board's saved cue pattern
    wrong choice  the 400 Hz tone (800 ms) and the ring dark: a choice was made and it was not paid
                  (a wrong reach, a wrong end in the Colour Rule, an N-Choice ray that did not pay)
    early touch   the 220 Hz tone (800 ms) and the ring flashing yellow (quiet_gate.flash_colour; how many
                  flashes and how long, quiet_gate.flashes and flash_sec, stay task settings)

A task YAML carries the tones as `audio_cue_play` (go), `audio_cue_reward` and, for a task with choices,
`audio_cue_wrong`, and no other `audio_cue_<name>` tone. The values, and the go, reward and early-touch
colours, must equal the ones here: CI checks every task YAML in sinthlab_bringup/config
(test/test_standard_cues.py), and the dashboard shows them read-only (Fixed), refuses an edit of them and
drops a value saved for a monkey. To change a standard cue, change it here and in every YAML in one commit.

A time-out, a probe's end, a session's end without pay: no tone (the ring goes dark). Pure Python, no ROS.
"""
from __future__ import annotations

from typing import Dict, List, Optional

GO_TONE = {"frequency_hz": 1500, "duration_ms": 800}
REWARD_TONE = {"frequency_hz": 800, "duration_ms": 800}
WRONG_TONE = {"frequency_hz": 400, "duration_ms": 800}
EARLY_TOUCH_TONE = {"frequency_hz": 220, "duration_ms": 800}

# The YAML block of each tone a task may have.
TONES = {"audio_cue_play": GO_TONE, "audio_cue_reward": REWARD_TONE, "audio_cue_wrong": WRONG_TONE}

GREEN = [0, 255, 0, 0]
WHITE = [0, 0, 0, 255]
YELLOW = [255, 200, 0, 0]
EARLY_TOUCH_COLOUR = "quiet_gate.flash_colour"     # how many flashes and how long stay task settings
# Where a task sets the go cue's and the reward cue's colour: the free-move tasks' ring_cue, and the
# visual_cue sites of Apple Pluck, Restricted Plane and the fixed maze.
GO_COLOURS = ("ring_cue.colours.go", "visual_cue.colours.play")
REWARD_COLOURS = ("ring_cue.colours.reward", "visual_cue.colours.reward", "visual_cue.colours.snap",
                  "visual_cue.colours.goal")

# A reward that does not end the trial with the arm held (a long move, a Foraging zone, Apple Pluck's and
# Restricted Plane's snap, a maze fork or goal): the white ring shows this long, then goes dark.
REWARD_FLASH_SEC = 1.0


def reward_ring_path(colour) -> str:
    """The board request for the reward ring: the whole ring solid in `colour` (r, g, b, w), the request
    RingStateCue.reward() sends."""
    c = ",".join(str(int(v)) for v in list(colour) + [0] * (4 - len(colour)))
    return "/segments?factor=4&colors=" + ".".join([c] * 4)


# Outcomes that are a choice the monkey made and that was not paid.
WRONG_CHOICES = ("reach_wrong", "choice_unrewarded")

# A task has choices when its YAML has one of these blocks (the free-move node builds the matching monitor).
CHOICE_BLOCKS = ("centre_out", "n_choice", "free_reach", "chain")


def outcome_tone(outcome: str, paid: bool) -> Optional[str]:
    """The tone a trial's outcome plays: "reward" when the reward is given, "wrong" for a choice that is not
    paid, else None (a time-out, a probe, a session end that pays nothing)."""
    if paid:
        return "reward"
    if outcome in WRONG_CHOICES:
        return "wrong"
    return None


def is_standard(name: str) -> bool:
    """A standard cue's parameter -- a tone's frequency or length (`audio_cue_reward.frequency_hz`), the go,
    reward or early-touch colour (`ring_cue.colours.reward`): fixed, the same in every task, not a setting."""
    return standard_value(name) is not None


def standard_value(name: str):
    """The standard value of a standard cue's parameter (see is_standard), else None."""
    if name in GO_COLOURS:
        return GREEN
    if name in REWARD_COLOURS:
        return WHITE
    if name == EARLY_TOUCH_COLOUR:
        return YELLOW
    block, _, leaf = name.rpartition(".")
    return TONES.get(block, {}).get(leaf)


def has_choices(flat: Dict[str, object]) -> bool:
    """Whether a task (its parameters as dotted names) has choices, so needs the wrong-choice tone."""
    return any(name.split(".", 1)[0] in CHOICE_BLOCKS for name in flat)


def is_task(flat: Dict[str, object]) -> bool:
    """Whether parameters (dotted names) are a task's: any cue, reward or quiet-window setting. The controller
    and CLIK posture YAMLs have none."""
    return any(name.startswith(("audio_cue", "visual_cue.", "ring_cue.", "reward_pulse.", "quiet_gate."))
               or name == "quiet_window_sec" for name in flat)


def cue_problems(flat: Dict[str, object]) -> List[str]:
    """What in one task's parameters (dotted names -> values) departs from the standard cues; empty if
    nothing, or if they are not a task's (is_task)."""
    if not is_task(flat):
        return []
    out: List[str] = []
    choices = has_choices(flat)
    tones = {name.split(".", 1)[0] for name in flat if name.startswith("audio_cue_")}
    for block in sorted(tones - set(TONES)):
        out.append(f"{block}: a task has only the go, reward and wrong-choice tones "
                   f"({', '.join(TONES)}), so every tone means the same in every task")
    needed = ["audio_cue_play", "audio_cue_reward"] + (["audio_cue_wrong"] if choices else [])
    for block in needed:
        if block not in tones:
            out.append(f"{block} is missing" + (" (a task with choices plays the wrong-choice tone)"
                                                if block == "audio_cue_wrong" else ""))
    if "audio_cue_wrong" in tones and not choices:
        out.append("audio_cue_wrong: only a task with choices (a centre_out, n_choice or free_reach block) "
                   "has the wrong-choice tone")
    for block in sorted(tones & set(TONES)):
        for leaf, want in TONES[block].items():
            got = flat.get(f"{block}.{leaf}")
            if got != want:
                out.append(f"{block}.{leaf} is {got!r}; every task uses {want} (helpers/standard_cues.py)")
    go = [n for n in GO_COLOURS if n in flat]
    reward = [n for n in REWARD_COLOURS if n in flat]
    if not go:
        out.append(f"no go-cue colour (one of {', '.join(GO_COLOURS)})")
    if not reward:
        out.append(f"no reward-cue colour (one of {', '.join(REWARD_COLOURS)})")
    for name in go:
        if list(flat[name]) != GREEN:
            out.append(f"{name} is {flat[name]}; the go cue is green {GREEN} in every task")
    for name in reward:
        if list(flat[name]) != WHITE:
            out.append(f"{name} is {flat[name]}; the reward cue is white {WHITE} in every task")
    if EARLY_TOUCH_COLOUR not in flat:
        out.append(f"no early-touch colour ({EARLY_TOUCH_COLOUR})")
    elif list(flat[EARLY_TOUCH_COLOUR]) != YELLOW:
        out.append(f"{EARLY_TOUCH_COLOUR} is {flat[EARLY_TOUCH_COLOUR]}; the early-touch cue is yellow {YELLOW} "
                   "in every task")
    return out
