"""The admittance tick by tick: where it puts the equilibrium, for every rail shape, against a reference trace.

AdmittanceMoveAction is built from each task's YAML (the robot model, the hand-force estimate and the posture checks
are stand-ins, as in orchestrator_harness.py) and driven through its robot-state callback, 200 Hz, with one scripted
run that touches every part of its per-tick maths: the tare, a push that ramps up, readings with no torque, a let-go
(release, glide, settle), a drag faster than the equilibrium may go (trail, leash, speed and acceleration limits),
light wobbling forces (the hold and the light-force damping), a bump (push), a jump (displace), uneven ticks, and a
push down into the box and the floor.

Each tick's equilibrium (um from the start), the hand's force (mN) and the arm's smoothed velocity (mm/s) are
compared with test/golden/admittance/<config>.json: a digest of every tick, and every tenth tick in full to see
where a change starts. To regenerate after an intended change:

    SINTHLAB_UPDATE_GOLDEN=1 python3 -m pytest -q sinthlab_bringup/test/test_admittance_trace.py
"""
import hashlib
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import orchestrator_harness as h
from testkit import FakeNode
from sinthlab_bringup.actions import admittance_move as am
from sinthlab_bringup.helpers import chain_reach as cr, forage, maze_gen
from sinthlab_bringup.helpers.floor import reference_drop

GOLDEN = Path(__file__).resolve().parent / "golden" / "admittance"
DT = 0.005
TARE_F = np.array([1.2, -0.6, 2.5])           # the resting force the tare takes out [N]
ARM_TAU = 0.02                                 # the arm follows the equilibrium with this lag


def _unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


UP_RIGHT, DOWN_LEFT, DOWN = _unit([0.2, 1.0, 0.4]), _unit([0.3, -1.0, -0.5]), _unit([0.1, -0.3, -1.0])

# name -> (task, parameter overrides, setup after start() and before enable_motion())
CONFIGS = {
    "free_move": ("free_move", {}, None),
    "move_horizontal": ("move_horizontal", {}, lambda adm: adm.set_open_span((-0.15, 0.03))),
    "move_vertical": ("move_vertical", {}, None),
    "move_rails": ("move_rails", {}, None),
    "frontal": ("reach_map", {}, None),
    "n_choice": ("n_choice", {}, None),
    "n_choice.4": ("n_choice", {"free_move.ray_layout": "4"}, None),       # with the open junction
    "maze_gen": ("maze_gen", {}, None),
    "chain_felt": ("chained_reach", {}, lambda adm: adm.set_track(cr.track_for(cr.ChainPlan("right", "down"),
                                                                                cr.ChainSettings(mode="felt_t")))),
    "chain_free": ("chained_reach", {"chain.mode": "free"}, lambda adm: adm.set_track(None)),
    "forage_ellipsoid": ("forage", {"free_move.rail_axis": "none", "free_move.box.shape": "ellipse"}, None),
}


class Clock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t


def build(monkeypatch, name, extra=None):
    task, over, setup = CONFIGS[name]
    params = h.task_params(task, {**over, **(extra or {})})
    # The floor 3 cm below the start, so the last push meets it; under the maze's lowest row, which must clear it.
    below = 0.03 if task != "maze_gen" else float(params["maze.depth_m"]) + 0.005
    params["floor.height_m"] = float(h.START_XYZ[2] - below + reference_drop(h.TOOL_R, params["floor.reference"]))
    sim = SimpleNamespace(q0=np.radians(np.asarray(params["move_to_start.target_joint_position"], dtype=float)))
    sim.fk = lambda q: h.Sim.fk(sim, q)
    sim.fk_xyz = lambda q: h.Sim.fk_xyz(sim, q)
    clock = Clock()
    monkeypatch.setattr(am, "time", clock)
    monkeypatch.setattr(am, "optas", h.fake_optas(sim))
    monkeypatch.setattr(am, "HandForce", h.FakeHandForce)
    monkeypatch.setattr(am, "StartGrid", h.FakeStartGrid)
    monkeypatch.setattr(am, "PoseStamped", h.FakePose)
    for helper in (maze_gen, forage):
        monkeypatch.setattr(helper, "day_seed", lambda subject, date=None: 20261205)
    node = FakeNode(params)
    adm = am.AdmittanceMoveAction(node, param_prefix="free_move")
    return adm, node, clock, setup


def hand(t):
    """The scripted hand: (force [N] on top of the resting force, or None for a reading with no torque; the arm's
    own velocity [m/s] when the hand drags it, else None)."""
    if t < 0.30:
        return 0.3 * math.sin(40.0 * t) * np.array([1.0, 0.5, -0.2]), None
    if t < 1.10:
        if 0.600 <= t < 0.615:
            return None, None
        return min(1.0, (t - 0.30) / 0.2) * 10.0 * UP_RIGHT, None
    if t < 1.60:
        return np.zeros(3), None                                   # let go
    if t < 1.90:
        return 30.0 * DOWN_LEFT, 0.5 * DOWN_LEFT                    # a drag, faster than the equilibrium
    if t < 2.30:
        return (3.5 + 1.5 * math.sin(2 * math.pi * 3.0 * t)) * UP_RIGHT, None   # light and wobbling
    if t < 2.45:
        return np.zeros(3), None
    if t < 3.20:
        return 15.0 * DOWN, None                                   # into the box's floor and the floor
    return np.zeros(3), None


def run(monkeypatch, name, script=None, until=3.5, extra=None):
    """The scripted run (hand, with a bump at 2.0 s and a jump at 2.35 s), or `script` alone until `until`."""
    adm, node, clock, setup = build(monkeypatch, name, extra)
    q0 = h.Sim.q_of(SimpleNamespace(q0=np.radians(np.asarray(node.params["move_to_start.target_joint_position"],
                                                             dtype=float))), h.START_XYZ)
    arm = h.START_XYZ.copy()
    adm.start()
    on_state = next(iter(node.subs.values()))          # the robot-state callback
    if setup is not None:
        setup(adm)
    rows, stamp, moving = [], 0, False
    gaps = {round(2.50 / DT): 0.030, round(2.80 / DT): 0.070}     # uneven ticks: a late one, and one past the cap
    tick = 0
    while clock.t < until:
        tick += 1
        clock.t = round(clock.t + gaps.get(tick, DT), 6)
        t = clock.t
        if not moving and t >= 0.30:
            adm.enable_motion()
            moving = True
        if script is None and abs(t - 2.000) < 1e-9:
            assert adm.push(5.0 * np.array([0.0, -1.0, 0.0]), 0.15)
        if script is None and abs(t - 2.350) < 1e-9:
            assert adm.displace([0.0, -0.02, 0.01], 0.1)
        f, drag = (script or hand)(t)
        if drag is not None:
            arm = arm + drag * DT
        elif node.published:
            p = node.published[-1].pose.position
            eq = np.array([p.x, p.y, p.z])
            arm = arm + (1.0 - math.exp(-DT / ARM_TAU)) * (eq - arm)
        stamp += 1
        q = q0.copy()
        q[:3] = q0[:3] + (arm - h.START_XYZ)
        torque = [float("nan")] * 3 if f is None else list(TARE_F + f)
        on_state(SimpleNamespace(measured_joint_position=list(q), commanded_joint_position=list(q0),
                                      external_torque=torque + [0.0] * 4, time_stamp_sec=stamp // 1000,
                                      time_stamp_nano_sec=(stamp % 1000) * 1_000_000))
        p = node.published[-1].pose.position
        eq = np.array([p.x, p.y, p.z]) - h.START_XYZ
        row = [round(float(v) * 1e6) for v in eq] + [round(adm.hand_force_n() * 1000)]
        row += [round(float(v) * 1000) for v in adm.arm_velocity()]
        pos = adm.maze_position()
        row += [] if pos is None else [pos[0], round(pos[1] * 1e6)]
        rows.append(row)
    return rows, [m for _, m in node.log.lines]


def digest(rows):
    return hashlib.sha256(json.dumps(rows, separators=(",", ":")).encode()).hexdigest()


@pytest.mark.parametrize("name", list(CONFIGS))
def test_the_equilibrium_tick_by_tick(monkeypatch, name):
    rows, lines = run(monkeypatch, name)
    assert not [m for m in lines if "rror" in m]
    got = {"digest": digest(rows), "ticks": len(rows), "every_tenth": rows[::10]}
    path = GOLDEN / f"{name}.json"
    if os.environ.get("SINTHLAB_UPDATE_GOLDEN"):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(got, separators=(",", ":")).replace("],[", "],\n[") + "\n")
    want = json.loads(path.read_text())
    for i, (a, b) in enumerate(zip(got["every_tenth"], want["every_tenth"])):
        assert a == b, f"{name}: tick {i * 10} differs: {a} != {b}"
    assert got["ticks"] == want["ticks"] and got["digest"] == want["digest"], f"{name}: a tick between the tenths differs"


def test_the_script_moves_every_shape():
    """The reference traces are worth something only if the equilibrium moves, the hand is felt and the arm is
    dragged in each of them."""
    for name in CONFIGS:
        rows = json.loads((GOLDEN / f"{name}.json").read_text())["every_tenth"]
        eq = np.array([r[:3] for r in rows], dtype=float)
        assert np.ptp(eq, axis=0).max() > 5000, name                  # > 5 mm
        assert max(r[3] for r in rows) > 5000, name                   # > 5 N


def test_the_arm_s_speed_stays_measured_through_a_jump(monkeypatch):
    """A jump's ticks used to skip the arm's velocity: it froze for the jump, then the first tick after it took the
    whole jump for one tick's movement (here 653 mm/s against a real peak of 263)."""
    rows, _ = run(monkeypatch, "free_move")
    speed = np.array([np.linalg.norm(r[4:7]) for r in rows])
    during = speed[round(2.36 / DT):round(2.45 / DT)]
    after = speed[round(2.45 / DT):round(2.49 / DT)]
    assert during.max() > 150 and after.max() <= during.max()     # the ticks are 5 ms apart until 2.5 s


# ---------------------------------------------------------------- N-Choice: changing his mind in the open junction
RIGHT, UP = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])


def change_of_mind(t):
    """Out along the right rail, stopping inside the open junction (about 1 cm), then a push straight up."""
    if t < 0.30:
        return np.zeros(3), None
    if t < 0.38:
        return 8.0 * RIGHT, None
    if t < 0.80:
        return np.zeros(3), None
    return 8.0 * UP, None


@pytest.mark.parametrize("zone", [0.03, 0.0])
def test_a_change_of_mind_inside_the_open_junction(monkeypatch, zone):
    """With the open junction (free_move.ray_junction_m), he leaves along one rail, changes his mind within it
    and ends on another; without it, the same pushes leave him held to the first rail."""
    rows, lines = run(monkeypatch, "n_choice", script=change_of_mind, until=2.5,
                      extra={"free_move.ray_layout": "4", "free_move.ray_junction_m": zone})
    assert not [m for m in lines if "rror" in m]
    eq = np.array([r[:3] for r in rows], dtype=float) / 1e6              # from the start [m]
    turn = eq[round(0.80 / DT)]
    assert 0.004 < turn[1] < 0.015 and abs(turn[2]) < 1e-4               # out on the right rail, inside the junction
    end = eq[-1]
    if zone:
        assert abs(end[1]) < 1e-4 and end[2] == pytest.approx(0.07, abs=1e-4)   # at the up rail's end
        assert np.linalg.norm(eq[:, 1:], axis=1).max() <= 0.07 + 1e-6
    else:
        assert end[1] == pytest.approx(turn[1], abs=1e-4) and abs(end[2]) < 1e-4   # still on the right rail


@pytest.mark.parametrize("deg", [10, 20, 30, 40])
def test_a_steady_push_between_two_rails_ends_on_the_nearer_one(monkeypatch, deg):
    """Rig check 2026-12-15: the disc the junction was first held a push 20 deg or more off a rail at its edge."""
    push = 8.0 * (math.cos(math.radians(deg)) * RIGHT + math.sin(math.radians(deg)) * UP)
    rows, _ = run(monkeypatch, "n_choice", script=lambda t: (np.zeros(3) if t < 0.30 else push, None), until=3.0,
                  extra={"free_move.ray_layout": "4"})
    assert np.allclose(np.array(rows[-1][:3]) / 1e6, 0.07 * RIGHT, atol=1e-4)
