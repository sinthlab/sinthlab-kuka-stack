"""The cues every task shares (helpers/standard_cues.py): one go cue, one reward cue, one wrong-choice cue.

This is the CI check that makes it a requirement: every task YAML in sinthlab_bringup/config, including one
added later, must carry the standard tones and colours, and a task with choices the wrong-choice tone.

    python3 -m pytest sinthlab_bringup/test/test_standard_cues.py
"""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

from sinthlab_bringup.helpers import live_params, standard_cues as sc  # noqa: E402

CONFIG = ROOT / "sinthlab_bringup" / "config"


def flat(path):
    doc = yaml.safe_load(path.read_text())
    root = next(b["ros__parameters"] for b in doc.values() if isinstance(b, dict) and "ros__parameters" in b)

    def walk(d, prefix=""):
        for k, v in d.items():
            if isinstance(v, dict):
                yield from walk(v, f"{prefix}{k}.")
            else:
                yield f"{prefix}{k}", v
    return dict(walk(root))


TASK_YAMLS = sorted(p for p in CONFIG.glob("*.yaml") if sc.is_task(flat(p)))


def test_there_are_task_yamls_to_check():
    names = {p.name for p in TASK_YAMLS}
    assert {"colour_rule.yaml", "n_choice.yaml", "apple_pluck_impedance.yaml", "maze_params.yaml"} <= names
    others = {p.name for p in CONFIG.glob("*.yaml")} - names        # the controllers and the CLIK postures
    assert others and all(n.startswith(("clik_nullspace", "iiwa7_hardware")) for n in others), others


def test_a_task_without_a_go_tone_fails():
    f = {k: v for k, v in _good(False).items() if not k.startswith("audio_cue_play")}
    assert sc.cue_problems(f) == ["audio_cue_play is missing"]


@pytest.mark.parametrize("path", TASK_YAMLS, ids=lambda p: p.name)
def test_every_task_uses_the_standard_cues(path):
    """A new or changed task YAML fails here until its cues are the standard ones."""
    assert sc.cue_problems(flat(path)) == []


def test_every_dashboard_task_has_the_standard_cues():
    """Every task on the dashboard runs a YAML that the check above covers (none without a go tone)."""
    experiments = pytest.importorskip("experiments")
    for e in experiments.EXPERIMENTS:
        assert CONFIG / e.params_yaml in TASK_YAMLS, e.key


@pytest.mark.parametrize("name, choices", [
    ("colour_rule.yaml", True), ("n_choice.yaml", True), ("pretrain_move_free.yaml", True),
    ("pretrain_move_horizontal.yaml", True), ("pretrain_move_rails.yaml", True),
    ("forage.yaml", False), ("maze_gen.yaml", False), ("pretrain_free_move.yaml", False),
    ("apple_pluck_impedance.yaml", False),
])
def test_the_tasks_with_choices_have_the_wrong_choice_tone(name, choices):
    f = flat(CONFIG / name)
    assert sc.has_choices(f) is choices
    assert ("audio_cue_wrong.frequency_hz" in f) is choices


def _good(choices=True):
    f = {"audio_cue_play.frequency_hz": 1500, "audio_cue_play.duration_ms": 800,
         "audio_cue_reward.frequency_hz": 800, "audio_cue_reward.duration_ms": 800,
         "ring_cue.colours.go": [0, 255, 0, 0], "ring_cue.colours.reward": [0, 0, 0, 255],
         "quiet_gate.flash_colour": [255, 200, 0, 0]}
    if choices:
        f.update({"centre_out.enabled": True,
                  "audio_cue_wrong.frequency_hz": 400, "audio_cue_wrong.duration_ms": 800})
    return f


def test_the_check_names_what_departs():
    assert sc.cue_problems(_good()) == [] and sc.cue_problems(_good(False)) == []
    assert sc.cue_problems({"nullspace_desired_configuration": [0] * 7}) == []   # not a task's: nothing to check
    cases = [
        ({"audio_cue_play.duration_ms": 1500}, "audio_cue_play.duration_ms"),
        ({"audio_cue_reward.frequency_hz": 1800}, "audio_cue_reward.frequency_hz"),
        ({"audio_cue_wrong.frequency_hz": 300}, "audio_cue_wrong.frequency_hz"),
        ({"audio_cue_snap.frequency_hz": 2000, "audio_cue_snap.duration_ms": 500}, "audio_cue_snap"),
        ({"ring_cue.colours.reward": [0, 0, 255, 0]}, "ring_cue.colours.reward"),
        ({"ring_cue.colours.go": [255, 0, 0, 0]}, "ring_cue.colours.go"),
        ({"quiet_gate.flash_colour": [255, 0, 0, 0]}, "quiet_gate.flash_colour"),
    ]
    for change, named in cases:
        problems = sc.cue_problems({**_good(), **change})
        assert len(problems) == 1 and problems[0].startswith(named), (change, problems)
    missing = {k: v for k, v in _good().items() if not k.startswith("audio_cue_wrong")}
    assert sc.cue_problems(missing) == [
        "audio_cue_wrong is missing (a task with choices plays the wrong-choice tone)"]
    extra = {**_good(False), "audio_cue_wrong.frequency_hz": 400, "audio_cue_wrong.duration_ms": 800}
    assert len(sc.cue_problems(extra)) == 1 and sc.cue_problems(extra)[0].startswith("audio_cue_wrong: only")


def test_navins_visual_cue_sites_count_as_the_go_and_reward_colours():
    f = {**_good(False), "visual_cue.colours.play": [0, 255, 0, 0], "visual_cue.colours.snap": [0, 0, 0, 255],
         "visual_cue.colours.timeout": [0, 0, 0, 0]}
    del f["ring_cue.colours.go"], f["ring_cue.colours.reward"]
    assert sc.cue_problems(f) == []
    f["visual_cue.colours.goal"] = [255, 255, 255, 0]
    assert sc.cue_problems(f)[0].startswith("visual_cue.colours.goal")


def test_the_outcome_tone():
    assert sc.outcome_tone("reach", True) == "reward"
    assert sc.outcome_tone("choice", True) == "reward"
    assert sc.outcome_tone("goal", True) == "reward"
    assert sc.outcome_tone("reach_wrong", False) == "wrong"          # Cued Reaches, Colour Rule, the free reach
    assert sc.outcome_tone("choice_unrewarded", False) == "wrong"    # N-Choice: a ray that did not pay
    for silent in ("response_timeout", "probe_end", "forage_done", "session_end", "early_touch"):
        assert sc.outcome_tone(silent, False) is None
    assert sc.outcome_tone("reach", False) is None                   # reward pulse off: no reward, no tone


def test_the_standard_tones_are_not_settings():
    """Neither live nor editable before Start: a saved per-monkey edit cannot make one task's tone differ."""
    for name in ("audio_cue_play.frequency_hz", "audio_cue_reward.duration_ms", "audio_cue_wrong.frequency_hz"):
        assert sc.is_standard(name)
        for task in live_params.LIVE_PARAMS:
            assert not live_params.is_live(task, name), (task, name)
        assert live_params.check_value(name, sc.standard_value(name)) is None
        assert "standard cue" in live_params.check_value(name, sc.standard_value(name) + 100)
    assert live_params.is_live("n_choice", "audio_cue.enabled")       # muting every tone stays live
    assert not sc.is_standard("audio_cue.enabled")
    for name, colour in (("ring_cue.colours.go", sc.GREEN), ("ring_cue.colours.reward", sc.WHITE),
                         ("visual_cue.colours.snap", sc.WHITE)):
        assert live_params.check_value(name, colour) is None
        assert "standard cue" in live_params.check_value(name, [255, 0, 0, 0])
    assert not sc.is_standard("ring_cue.colours.rule_red")             # the Colour Rule's cues stay settings
    assert live_params.check_value("ring_cue.colours.rule_red", [200, 0, 0, 0]) is None


def test_the_dashboard_shows_the_cues_read_only():
    experiments = pytest.importorskip("experiments")
    params = pytest.importorskip("params")
    p = params.ExperimentParams(experiments.BY_KEY["n_choice"])
    rows = {r["name"]: r for r in p.describe()}
    assert rows["audio_cue_wrong.frequency_hz"]["hidden"] and rows["audio_cue_play.duration_ms"]["hidden"]
    assert not rows["audio_cue.enabled"]["hidden"]
    fixed = params.read_fixed_config(experiments.BY_KEY["n_choice"], p)
    cues = next(s for s in fixed if s["title"].startswith("Cues"))
    assert {r["name"]: r["value"] for r in cues["rows"]} == {
        **{f"{block}.{leaf}": v for block, tone in sc.TONES.items() for leaf, v in tone.items()},
        "ring_cue.colours.go": sc.GREEN, "ring_cue.colours.reward": sc.WHITE, "quiet_gate.flash_colour": sc.YELLOW}
    assert rows["ring_cue.colours.reward"]["hidden"] and rows["ring_cue.colours.go"]["hidden"]
    with pytest.raises(ValueError, match="standard cue"):
        p.set_edit("audio_cue_reward.frequency_hz", 1800)


def _orchestrator(monkeypatch, name):
    """An orchestrator's class with every action and the experiment control substituted (no ROS)."""
    import importlib.util
    from unittest.mock import MagicMock
    import test_centre_out_monitor  # noqa: F401  (stands in for rclpy)
    import sinthlab_bringup.actions as actions_pkg
    for f in Path(actions_pkg.__file__).parent.glob("*.py"):
        monkeypatch.setitem(sys.modules, f"sinthlab_bringup.actions.{f.stem}", MagicMock())
    monkeypatch.setitem(sys.modules, "sinthlab_bringup.helpers.experiment_control", MagicMock())
    path = ROOT / f"sinthlab_bringup/orchestrators/{name}_orchestrator.py"
    spec = importlib.util.spec_from_file_location(f"{name}_cue_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return next(v for k, v in vars(module).items() if k.endswith("OrchestratorNode"))


@pytest.mark.parametrize("paid", [True, False])
def test_navins_tasks_play_the_reward_cue_only_with_the_juice(monkeypatch, paid):
    """Apple Pluck's and Restricted Plane's snap, the fixed maze's checkpoints and goal: the reward tone and the
    white ring only when the reward is given (reward_pulse.enabled, reward_pulse.maze_checkpoints)."""
    from unittest.mock import Mock
    for name in ("apple_pluck", "restricted_plane"):
        cls = _orchestrator(monkeypatch, name)
        node = Mock(_snatch_sec=0.5)
        node.control.pays.side_effect = lambda token: paid and token == "snap"
        node.monitor.current_disp.return_value = 0.1
        cls.on_monitor_snap(node)
        assert node.audio_cue_snap.start.call_count == node.visual_cue_snap.show_reward.call_count == int(paid), name
        node.visual_cue_snap.start.assert_not_called()           # never the board's saved pattern
    cls = _orchestrator(monkeypatch, "maze")
    node = Mock(_trial_ending=False)
    node.control.pays.side_effect = lambda token: paid and token in ("checkpoint", "goal")
    cls.on_checkpoint_reward(node, 0)
    assert node.reward_cue.start.call_count == node.reward_cue_visual.show_reward.call_count == int(paid)
    cls._end_trial(node, "goal")
    assert node.reward_cue.start.call_count == 2 * int(paid)
    assert node.goal_cue_visual.show_reward.call_count == int(paid)
    node.reward_cue_visual.start.assert_not_called(), node.goal_cue_visual.start.assert_not_called()
    node._trial_ending = False
    cls._end_trial(node, "response_timeout")                 # a time-out: no tone, ever
    assert node.reward_cue.start.call_count == 2 * int(paid)


class _Timer:
    def __init__(self, fn):
        self.fn, self.cancelled = fn, False

    def cancel(self):
        self.cancelled = True


def test_the_reward_ring_is_the_same_whole_white_ring_in_every_task():
    """Navin's tasks send the reward ring themselves (VisualCue.show_reward), the request the free-move tasks'
    RingStateCue.reward() sends, then turn it off after REWARD_FLASH_SEC unless the ring has moved on."""
    import test_centre_out_monitor as stubs
    from sinthlab_bringup.actions.ring_state_cue import RingStateCue
    from sinthlab_bringup.actions.visual_cue import VisualCue

    class Sender:
        def __init__(self):
            self.sent = []

        def show(self, path, label):
            self.sent.append((path, label))

        def fire(self, label, colour):
            self.sent.append(("CUE", label))

    class Node(stubs.FakeNode):
        def create_timer(self, period, fn):
            self.timers.append((period, _Timer(fn)))
            return self.timers[-1][1]

        def destroy_timer(self, timer):
            pass

    sender = Sender()
    VisualCue._senders, VisualCue._brightness = {"serial": sender}, None
    try:
        node = Node({"visual_cue.enabled": True, "visual_cue.trigger": "serial",
                     "visual_cue.colours.snap": sc.WHITE, "visual_cue.colours.play": sc.GREEN,
                     "ring_cue.colours.reward": sc.WHITE, "ring_cue.colours.go": sc.GREEN,
                     "ring_cue.quarters": [0, 1, 2, 3]})
        snap, go = VisualCue(node, label="snap", on_complete=None), VisualCue(node, label="play", on_complete=None)
        snap.show_reward()
        assert sender.sent == [(RingStateCue(node).path_for("reward", [0, 1, 2, 3]), "snap")]
        assert sender.sent[0][0] == sc.reward_ring_path(sc.WHITE)
        (period, timer), = node.timers
        assert period == sc.REWARD_FLASH_SEC == 1.0
        timer.fn()
        assert timer.cancelled and sender.sent[-1] == ("/off", "snap_off")          # one shot, then dark
        snap.show_reward()                                       # a reward, then the ring moves on before 1 s
        go.preview("go_on")
        node.timers[-1][1].fn()
        assert sender.sent[-1][1] == "go_on"                     # the green go cue stays
        # Whatever else shows on the ring within the second stays too: a ring state, the early-touch flashes.
        from sinthlab_bringup.actions.go_cue import GoCue
        flashes = GoCue.__new__(GoCue)
        flashes._node, flashes._flash_path, flashes._flash = node, "/segments?factor=1&colors=255,200,0,0", []
        for show in (lambda: RingStateCue(node).show("go"),
                     lambda: (flashes._flash.append((0.0, True)), flashes._step_flash())):
            snap.show_reward()
            show()
            shown = sender.sent[-1]
            node.timers[-1][1].fn()
            assert sender.sent[-1] == shown and shown[0] != "/off", shown
    finally:
        VisualCue._senders, VisualCue._brightness = {}, None
