"""A joint move (to the start, to park) completes only once its whole trajectory has been streamed.

When a move completes it stops publishing, and the joint controller holds the last setpoint. On the rig (2026-12-14)
the park's joint_move_tolerance (0.15 rad) passed while Ruckig was still decelerating, so every park after a run
stopped 5-7 deg short on A4 (end effector 47-49 mm from the park), and the SmartPad app found the arm commanded off
its park. These tests run the real MoveToPositionJointSpace loop (_compute_move_to_pos, _completion_reached) with a
stand-in trajectory generator and a cabinet that follows the published setpoints one tick late.

    python3 -m pytest sinthlab_bringup/test/test_joint_move_finish.py
"""
from types import SimpleNamespace

import numpy as np

import testkit as kit
from sinthlab_bringup.actions import move_to_position_joint_space as mj

DT = 0.005
START = np.radians([0.0, 30.0, 0.0, 60.0, 0.0, 60.0, 0.0])
PARK = np.radians([-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7])


class Decelerating:
    """Ruckig's place: each update steps the position toward the target, slowing over the last 0.3 rad (as a
    deceleration does), and ends exactly on it."""

    def update(self, inp, out):
        q = np.asarray(inp.current_position, dtype=float)
        target = np.asarray(inp.target_position, dtype=float)
        gap = target - q
        far = float(np.max(np.abs(gap)))
        step = min(far, max(0.002, 0.02 * min(1.0, far / 0.3)))
        q = target.copy() if far <= step else q + gap * (step / far)
        out.new_position, out.new_velocity, out.new_acceleration = q.tolist(), [0.0] * 7, [0.0] * 7
        return 1 if np.array_equal(q, target) else 0


def move(tol=0.15, sag_m=0.0, timeout=None):
    """A park move from START, built without ROS. The cabinet's commanded pose is the setpoint published one tick
    earlier; the measured arm is that pose, its end effector `sag_m` lower."""
    m = object.__new__(mj.MoveToPositionJointSpace)
    m._node = kit.FakeNode({})
    m._dt, m._joint_pos_tol, m._debug_log_enabled = DT, tol, False
    m._joint_pos_target = PARK.copy()
    m._wait_for_physical_arrival, m._cartesian_tol = True, 0.05
    m._arrival_timeout, m._arrival_wait, m._next_stall_log = timeout, 0.0, 2.0
    m._fk_func = lambda q: np.block([[np.eye(3), np.asarray(q, dtype=float)[:3, None]], [np.zeros((1, 3)), 1.0]])
    m._trajectory_generation = Decelerating()
    m._trajectory_gen_in = SimpleNamespace(current_position=START.tolist(), target_position=PARK.tolist())
    m._trajectory_gen_out = SimpleNamespace()
    m._target_resolved, m._move_reported, m._setpoint_log = True, True, None
    m._ready, m._moving, m._shutdown_requested = True, True, False
    m._q_cmd_completion, m._q_meas_completion = START.copy(), START.copy()
    m.published, m.completed = [], 0
    m._publish_setpoint = lambda q: m.published.append(np.array(q, dtype=float))

    def done():
        m.completed += 1
    m._on_complete = done
    m.sag = np.array([0.0, 0.0, sag_m, 0, 0, 0, 0])
    return m


def run(m, ticks=2000):
    """Tick the move until it completes. Returns the cabinet's commanded errors seen before completion."""
    errs = []
    for _ in range(ticks):
        m._compute_move_to_pos()
        if m.completed:
            break
        if m.published:
            m._q_cmd_completion = m.published[-1]
            m._q_meas_completion = m.published[-1] - m.sag
        errs.append(float(np.max(np.abs(PARK - m._q_cmd_completion))))
    return errs


def test_a_park_completes_only_once_the_trajectory_ends_on_the_park():
    m = move()
    errs = run(m)
    assert m.completed == 1
    assert np.array_equal(m.published[-1], PARK)               # the controller holds the park itself
    # The old rule (tolerance alone) would have completed many ticks earlier, short of the park.
    early = next(i for i, e in enumerate(errs) if e <= 0.15)
    assert len(errs) - early > 20 and errs[early] > np.radians(5)
    assert any("reached target joints" in t for _, t in m._node.get_logger().lines)


def test_a_start_move_with_a_tight_tolerance_also_ends_exactly_on_its_target():
    m = move(tol=0.03)
    run(m)
    assert m.completed == 1 and np.array_equal(m.published[-1], PARK)


def test_streamed_but_not_physically_arrived_still_waits_then_times_out():
    m = move(sag_m=0.08, timeout=0.5)                          # the arm hangs 80 mm low: over the 50 mm tolerance
    run(m)
    assert m.completed == 1 and np.array_equal(m.published[-1], PARK)
    warns = [t for level, t in m._node.get_logger().lines if level == "warn"]
    assert any("did not physically arrive" in t for t in warns)


def test_a_move_already_at_its_target_completes_at_once():
    m = move()
    m._trajectory_gen_in.current_position = PARK.tolist()
    m._q_cmd_completion, m._q_meas_completion = PARK.copy(), PARK.copy()
    run(m, ticks=1)
    assert m.completed == 1 and m.published == []
