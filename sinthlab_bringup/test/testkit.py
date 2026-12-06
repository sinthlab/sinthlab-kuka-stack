"""What the tests share. conftest.py imports it first, so its ROS stand-ins are in place before any test module.

    stub(name, **attrs)        a minimal module where the real one is missing (a laptop has no ROS)
    CONFIG, ros_params(name)   a task YAML's ros__parameters, nested as in the file
    task_params(name)          ...flat: "free_move.rail_axis" -> value, as the node and the dashboard see them
    flat(d)                    nested -> flat names
    FakeNode(params)           what an action asks of a ROS node: parameters, a log, timers, subscriptions
    FakeArm, horizontal(), run_to()  a centre-out monitor on a fake rail
    Rig(monkeypatch, params)   the real AdmittanceMoveAction, built from a task's parameters, with the arm, the
                               hand and the clock simulated: tick() feeds it one robot state
"""
from __future__ import annotations

import importlib
import sys
import types
from pathlib import Path
from types import SimpleNamespace
from typing import Callable, Dict, Optional

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "sinthlab_bringup" / "config"


# ---------------------------------------------------------------- ROS stand-ins
def stub(name: str, **attrs) -> None:
    """Install a minimal module `name` (with attrs) if it cannot be imported; leave a real one alone."""
    if name in sys.modules:
        return
    try:
        importlib.import_module(name)
        return
    except ImportError:
        pass
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod


for _name, _attrs in (("rclpy", {}), ("rclpy.node", dict(Node=object)), ("optas", {}),
                      ("geometry_msgs", {}), ("geometry_msgs.msg", dict(PoseStamped=object)),
                      ("lbr_fri_idl", {}), ("lbr_fri_idl.msg", dict(LBRState=object)),
                      ("rclpy.qos", dict(DurabilityPolicy=object, QoSProfile=object, ReliabilityPolicy=object)),
                      ("rcl_interfaces", {}), ("rcl_interfaces.msg", dict(SetParametersResult=object)),
                      ("std_msgs", {}), ("std_msgs.msg", dict(String=object)),
                      ("std_srvs", {}), ("std_srvs.srv", dict(Trigger=object))):
    stub(_name, **_attrs)


# ---------------------------------------------------------------- the task YAMLs
def flat(d: dict, prefix: str = "") -> Dict[str, object]:
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, f"{prefix}{k}."))
        else:
            out[f"{prefix}{k}"] = v
    return out


def ros_params(name) -> dict:
    """The ros__parameters of a YAML: a task's name (move_horizontal) or a path."""
    path = name if isinstance(name, Path) else CONFIG / (name if str(name).endswith(".yaml") else f"{name}.yaml")
    doc = yaml.safe_load(Path(path).read_text())
    return next(b["ros__parameters"] for b in doc.values() if isinstance(b, dict) and "ros__parameters" in b)


def task_params(name, **over) -> Dict[str, object]:
    return {**flat(ros_params(name)), **over}


# ---------------------------------------------------------------- a node
class Log:
    def __init__(self):
        self.lines = []          # (level, message)

    def _add(self, level, m, *a, **k):
        self.lines.append((level, m))

    def info(self, m, *a, **k):
        self._add("info", m)

    def warn(self, m, *a, **k):
        self._add("warn", m)

    warning = warn

    def error(self, m, *a, **k):
        self._add("error", m)

    def debug(self, m, *a, **k):
        self._add("debug", m)

    def text(self, level: Optional[str] = None) -> str:
        return "\n".join(m for lv, m in self.lines if level is None or lv == level)


class FakeNode:
    """Parameters (get_parameter(name).value), a log (node.log.lines), timers (node.timers: their callbacks),
    subscriptions (node.subs: topic -> callback) and publishers (node.published: what was sent)."""

    def __init__(self, params: Optional[dict] = None, **kw):
        self.params = {**(params or {}), **kw}
        self.log = Log()
        self.timers, self.subs, self.published = [], {}, []

    def has_parameter(self, n):
        return n in self.params

    def get_parameter(self, n):
        return SimpleNamespace(value=self.params[n])

    def get_logger(self):
        return self.log

    def get_namespace(self):
        return "/lbr"

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))

    def create_timer(self, period, fn):
        self.timers.append(fn)
        return SimpleNamespace(cancel=lambda: None)

    def create_subscription(self, msg_type, topic, cb, qos=None):
        self.subs[topic] = cb

    def create_publisher(self, msg_type, topic, qos=None):
        return SimpleNamespace(publish=self.published.append)


# ---------------------------------------------------------------- the centre-out monitor on a fake rail
class FakeArm:
    """The admittance as the monitor sees it: a rail and where the arm is along it."""

    def __init__(self, axis, ends):
        self.axis, self.ends, self.x = axis, ends, 0.0

    def rail_axis(self):
        return self.axis

    def rail_ends(self):
        return self.ends

    def rail_position(self):
        return self.x


def horizontal(**over):
    params = {"centre_out.enabled": True, "centre_out.target": "either",
              "centre_out.max_repeats": 3, "centre_out.end_tol_m": 0.02,
              "centre_out.quarter_left": 3, "centre_out.quarter_right": 1}
    params.update({"centre_out." + k: v for k, v in over.items()})
    node, arm = FakeNode(params), FakeArm("y", (-0.15, 0.15))
    return node, arm, _centre_out().CentreOutMonitor(node, arm)


def run_to(node, arm, mon, x):
    """Move the arm to x along the rail and tick the monitor; the outcome, or None."""
    got = []
    mon.start(lambda end, rewarded: got.append((end, rewarded)))
    arm.x = x
    for tick in node.timers:
        tick()
    return got[0] if got else None


def _centre_out():
    from sinthlab_bringup.actions import centre_out
    return centre_out


# ---------------------------------------------------------------- the admittance, run without ROS
class _AnyPose:
    """The posture checks need the real robot model: here every shape is taken as safe."""

    def __init__(self, *a, **k):
        pass

    def rail_problem(self, *a, **k):
        return None

    box_problem = directed_rail_problem = rail_problem


class _Pose:
    def __init__(self):
        self.header = SimpleNamespace(frame_id="", stamp=None)
        self.pose = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))


class Rig:
    """The real AdmittanceMoveAction from a task's parameters. The arm is a point (rig.arm, base frame [m]) that the
    forward kinematics report whatever the joints; tick() moves it toward the commanded equilibrium (first-order lag
    `lag`) unless told not to. The hand's force is rig.force [N, base frame], or hand(tau, q) when given (the real
    HandForce's job: then rig.torque is what the state carries). The clock is rig.t, `rate` ticks a second."""

    START = np.array([0.38, 0.01, 1.03])

    def __init__(self, monkeypatch, params: dict, *, rate: float = 100.0, lag: float = 0.04,
                 hand: Optional[Callable] = None) -> None:
        from sinthlab_bringup.actions import admittance_move as am
        self.t, self.rate, self.dt, self.lag = 100.0, rate, 1.0 / rate, lag
        self.arm, self.force, self.torque = self.START.copy(), np.zeros(3), [0.0] * 7
        monkeypatch.setattr(am, "time", SimpleNamespace(monotonic=lambda: self.t))
        model = SimpleNamespace(get_link_transform_function=lambda **kw: self._fk)
        monkeypatch.setattr(am, "optas", SimpleNamespace(RobotModel=lambda **kw: model))
        measure = hand or (lambda tau, q: self.force.copy())
        monkeypatch.setattr(am, "HandForce", lambda *a, **k: SimpleNamespace(measure=measure))
        monkeypatch.setattr(am, "StartGrid", _AnyPose)
        monkeypatch.setattr(am, "PoseStamped", _Pose)
        self.node = FakeNode(params)
        self.adm = am.AdmittanceMoveAction(self.node, param_prefix="free_move")
        self._on_state = next(iter(self.node.subs.values()))

    def _fk(self, q):
        T = np.eye(4)
        T[0:3, 3] = self.arm
        return T

    def state(self, **over):
        """A robot state: the joints (any: the forward kinematics report rig.arm) and rig.torque."""
        return SimpleNamespace(**{"measured_joint_position": [0.1] * 7, "commanded_joint_position": [0.0] * 7,
                                  "external_torque": list(self.torque), **over})

    def tick(self, follow: bool = True, msg=None) -> None:
        self.t += self.dt
        self._on_state(msg if msg is not None else self.state())
        if follow and self.adm._eq is not None:
            self.arm = self.arm + (self.adm._eq - self.arm) * min(1.0, self.dt / self.lag)

    def run(self, sec: float, follow: bool = True) -> None:
        for _ in range(int(sec * self.rate)):
            self.tick(follow)
