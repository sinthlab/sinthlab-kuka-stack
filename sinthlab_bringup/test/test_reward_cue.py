"""The reward cue is the same in every task: the whole ring white, a colour no cue uses
(actions/ring_state_cue.py).

    python3 -m pytest sinthlab_bringup/test
"""
from pathlib import Path

import yaml

import experiments
import testkit as kit
from sinthlab_bringup.actions.ring_state_cue import RingStateCue

ROOT = Path(__file__).resolve().parents[2]

CONFIG = ROOT / "sinthlab_bringup" / "config"
WHITE = [0, 0, 0, 255]

FREE_MOVE = [e.params_yaml[:-len(".yaml")] for e in experiments.EXPERIMENTS]      # every task


params = kit.ros_params


def test_every_free_move_task_has_the_white_reward_and_no_cue_is_white():
    for name in FREE_MOVE:
        colours = params(name)["ring_cue"]["colours"]
        assert colours["reward"] == WHITE and "reached" not in colours, name
        assert all(c != WHITE for k, c in colours.items() if k != "reward"), name


def test_the_reward_cue_is_the_whole_ring():
    p = params("colour_rule")
    flat = {"visual_cue.enabled": True, "ring_cue.lit": ["left", "right"], "ring_cue.led0_deg": 135.0,
            "ring_cue.clockwise": True, "ring_cue.arc_deg": 90.0}
    flat.update({f"ring_cue.colours.{k}": v for k, v in p["ring_cue"]["colours"].items()})
    node = kit.FakeNode(flat)
    ring = RingStateCue(node)
    assert ring.path_for("reward", ["all"]) == "/arcs?arcs=0,60,0,0,0,255"
    node.params["ring_cue.led0_deg"] = 7.5                  # the ring turned: the whole ring is still all of it
    ring.reload()
    assert ring.path_for("reward", ["all"]) == "/arcs?arcs=0,60,0,0,0,255"


# ---------------------------------------------------------------- the ring's brightness, a task setting
def test_brightness_is_sent_once_per_change():
    from sinthlab_bringup.actions.visual_cue import VisualCue
    from sinthlab_bringup.helpers import live_params

    class Sender:
        def __init__(self):
            self.sent = []

        def set_brightness(self, v):
            self.sent.append(v)

    sender = Sender()
    VisualCue._senders, VisualCue._brightness = {"serial": sender}, None
    node = kit.FakeNode({"visual_cue.enabled": True, "visual_cue.trigger": "serial", "visual_cue.brightness": 0.1})
    VisualCue.apply_brightness(node)
    VisualCue.apply_brightness(node)                     # many cue sites, one send
    node.params["visual_cue.brightness"] = 0.05
    VisualCue.apply_brightness(node)
    node.params["visual_cue.brightness"] = 0.0           # 0 = leave the board's own
    VisualCue.apply_brightness(node)
    assert sender.sent == [0.1, 0.05]
    VisualCue._senders, VisualCue._brightness = {}, None
    for name in FREE_MOVE:
        assert params(name)["visual_cue"]["brightness"] == 0.02, name
    assert live_params.is_live("move_free", "visual_cue.brightness") and live_params.is_live("maze_gen", "visual_cue.brightness")
    assert live_params.check_value("visual_cue.brightness", 0.5) is not None      # past the power note's 0.3


def test_every_colour_is_at_full_value_so_brightness_alone_sets_how_bright():
    for f in sorted(CONFIG.glob("*.yaml")):
        p = yaml.safe_load(f.read_text()).get("/**", {}).get("ros__parameters", {})
        for block in ("ring_cue", "visual_cue"):
            for name, c in ((p.get(block) or {}).get("colours") or {}).items():
                assert not any(c) or max(c) == 255, (f.name, block, name, c)    # dark, or full value
