"""helpers/admittance_step.py: the admittance's per-tick maths, without ROS. The node driving it, every shape, tick by
tick: test_admittance_trace.py."""
import numpy as np
import pytest

from sinthlab_bringup.helpers import admittance_step as m, rail_shapes

A = np.array([0.6, 0.0, 1.25])           # the start
ANCHOR = np.eye(4)
ANCHOR[0:3, 3] = A


class NoFloor:
    @staticmethod
    def clamp_xyz(xyz, R):
        return xyz


def free_bound(shape=m.Free(), box=None):
    return lambda xyz, hint=None, commit=True: m.bound(xyz, shape, box, NoFloor, ANCHOR, hint, commit)


def run(step, forces, *, shape=m.Free(), box=None, dt=0.005, leash=0.05, arm_lag=0.02, push=None):
    """Ticks with these forces [N]; the arm follows the equilibrium with a lag. Returns the equilibria."""
    eq, arm, out = A.copy(), A.copy(), []
    for i, f in enumerate(forces):
        vp = push(i) if push else np.zeros(3)
        eq = step.tick(eq, arm, np.asarray(f, dtype=float), dt, i * dt, lambda: vp, shape=shape,
                       bound=free_bound(shape, box), rest_offset=np.zeros(3), leash=leash)
        arm = arm + min(1.0, dt / arm_lag) * (eq - arm)
        out.append(eq.copy())
    return np.array(out)


# ---------------------------------------------------------------- the shapes
def test_each_shape_keeps_the_part_of_a_force_that_counts():
    f = np.array([3.0, 4.0, 5.0])
    assert np.allclose(m.Free().force(f), f)
    assert np.allclose(m.Rail(np.eye(3)[1], -0.1, 0.1).force(f), [0, 4, 0])
    assert np.allclose(m.Plane().force(f), [0, 4, 5])
    assert np.allclose(m.Rays(rail_shapes.FRONTAL_NORMAL, rail_shapes.ray_dirs([0, 90]), 0.1).push_force(f), [0, 4, 5])


def test_a_rail_holds_a_point_on_it_within_its_open_part():
    rail = m.Rail(np.eye(3)[1], -0.15, 0.15)
    assert np.allclose(rail.onto(A + [0.02, 0.30, 0.01], A), A + [0, 0.15, 0])
    rail.open = (-0.15, 0.0)
    assert np.allclose(rail.onto(A + [0, 0.10, 0], A), A)


def test_the_rays_hold_a_point_on_the_nearest_ray():
    rays = m.Rays(rail_shapes.FRONTAL_NORMAL, rail_shapes.ray_dirs([0, 90]), 0.1)
    assert np.allclose(rays.onto(A + [0.03, 0.05, 0.01], A), A + [0, 0.05, 0])
    rays = m.Rays(rail_shapes.FRONTAL_NORMAL, rail_shapes.ray_dirs([0, 90, 180, 270]), 0.1, zone=0.03)
    assert np.allclose(rays.onto(A + [0.03, 0.006, 0.008], A), A + [0, 0.006, 0.008])   # free in the open junction


def test_the_ellipse_box_is_tighter_than_its_rectangle_at_the_corner():
    lo, hi = np.array([-0.05, -0.1, -0.1]), np.array([0.05, 0.1, 0.1])
    corner = A + [0.0, 0.1, 0.1]
    assert np.allclose(m.Box(lo, hi).clamp(corner, A), corner)
    d = m.Box(lo, hi, "ellipse", plane=True).clamp(corner, A) - A
    assert (d[1] / 0.1) ** 2 + (d[2] / 0.1) ** 2 == pytest.approx(1.0, abs=1e-6)


# ---------------------------------------------------------------- the feel
def test_feel_from_the_parameters_clamps_as_the_node_did():
    p = {"free_move.damping_ns_per_m": 0.0, "free_move.deadband_n": -1, "free_move.max_speed_mps": 0.3,
         "free_move.accel_limit_mps2": 2.0, "free_move.force_filter_tau_sec": 0.02, "free_move.trail_m": 0.004,
         "free_move.low_force_n": 6.0, "free_move.low_force_damping_ns_per_m": 0.5}
    f = m.feel_from(p.__getitem__)
    assert f.damping == 1.0 and f.deadband == 0.0 and f.low_damping == 1.0 and f.max_speed == 0.3


def test_light_forces_are_damped_more_down_to_the_threshold():
    f = m.Feel(damping=50.0, deadband=2.5, low_force=6.0, low_damping=100.0)
    assert f.damping_for(6.0) == 50.0 and f.damping_for(2.5) == 100.0 and f.damping_for(4.25) == 75.0


def test_the_threshold_ramps_from_rest_and_holds_a_moving_hand():
    s = m.Step(m.Feel(deadband=2.0))
    assert not np.any(s.threshold(np.array([1.9, 0, 0])))
    assert np.allclose(s.threshold(np.array([3.0, 0, 0])), [1.5, 0, 0])      # halfway up the ramp
    assert np.allclose(s.threshold(np.array([4.0, 0, 0])), [4.0, 0, 0])      # the whole force
    s.pushing = True
    assert np.allclose(s.threshold(np.array([1.2, 0, 0])), [1.2, 0, 0])      # a dip, while moving
    s.low_t = m.HOLD_SEC
    assert not np.any(s.threshold(np.array([1.2, 0, 0])))                    # held too long


# ---------------------------------------------------------------- the step
def test_a_steady_push_moves_the_equilibrium_at_force_over_damping():
    eq = run(m.Step(m.Feel(damping=50.0, deadband=2.0)), [[0, 5.0, 0]] * 200)
    v = (eq[-1, 1] - eq[-101, 1]) / (100 * 0.005)
    assert v == pytest.approx(5.0 / 50.0, rel=1e-6)
    assert np.allclose(eq[:, [0, 2]], A[[0, 2]])


def test_the_speed_cap_and_the_leash():
    eq = run(m.Step(m.Feel(damping=10.0, deadband=2.0, max_speed=0.2)), [[0, 50.0, 0]] * 200, leash=1.0)
    assert (eq[-1, 1] - eq[-101, 1]) / 0.5 == pytest.approx(0.2)
    eq = run(m.Step(m.Feel(damping=10.0, deadband=2.0)), [[0, 50.0, 0]] * 50, leash=0.01, arm_lag=1.0)
    arm_lags = eq[-1, 1] - A[1]
    assert arm_lags < 0.02                                   # held near the slow arm, not 5 m/s * 0.25 s ahead


def test_letting_go_glides_to_a_stop_and_holds():
    step = m.Step(m.Feel(damping=50.0, deadband=2.0))
    eq = run(step, [[0, 8.0, 0]] * 100 + [[0, 0, 0]] * 200)
    assert not step.pushing
    assert np.allclose(eq[-1], eq[-50], atol=1e-6)           # still
    assert abs(eq[-1, 1] - eq[99, 1]) < 0.002                # it stops on the arm, close to where it was let go


def test_a_bump_adds_its_velocity_on_top():
    step = m.Step(m.Feel(damping=50.0, deadband=2.0))
    vp = np.array([0.0, 0.1, 0.0])
    eq = run(step, [[0, 0, 0]] * 40, push=lambda i: vp if i < 20 else np.zeros(3))
    assert eq[19, 1] - A[1] == pytest.approx(20 * 0.005 * 0.1)


def test_after_a_jump_no_speed_is_carried():
    step = m.Step(m.Feel())
    step.v[:], step.f_filt[:], step.quiet, step.settle_until = 1.0, 1.0, 0.05, 9.0
    step.after_displacement()
    assert not np.any(step.v) and not np.any(step.f_filt) and step.quiet == 0.0 and step.settle_until == 0.0


# ---------------------------------------------------------------- the elastic (Spring)
def spring_run(step, forces, *, shape=m.Free(), dt=0.005, leash=0.05, arm_lag=0.02, centre=A, start=A):
    """run(), with the spring pulling toward `centre`, from `start`."""
    eq, arm, out = np.array(start, dtype=float), np.array(start, dtype=float), []
    for i, f in enumerate(forces):
        eq = step.tick(eq, arm, np.asarray(f, dtype=float), dt, i * dt, lambda: np.zeros(3), shape=shape,
                       bound=free_bound(shape), rest_offset=np.zeros(3), leash=leash, centre=centre)
        arm = arm + min(1.0, dt / arm_lag) * (eq - arm)
        out.append(eq.copy())
    return np.array(out)


def elastic(k=100.0, r=0.0, **feel):
    return m.Step(m.Feel(**{"damping": 50.0, "deadband": 2.0, **feel}), m.Spring(True, k, r))


def test_spring_from_the_parameters():
    p = {"free_move.spring.enabled": "true", "free_move.spring.stiffness_n_per_m": -5,
         "free_move.spring.return_speed_mps": 0.02}
    s = m.spring_from(p.__getitem__)
    assert s.enabled and s.stiffness == 0.0 and not s.on and s.return_speed == 0.02
    p["free_move.spring.stiffness_n_per_m"] = 150
    assert m.spring_from(p.__getitem__).on
    p["free_move.spring.enabled"] = False
    assert not m.spring_from(p.__getitem__).on
    # A hand-edited YAML or a ros2 param set past the dashboard's range is clamped to it.
    p.update({"free_move.spring.stiffness_n_per_m": 5000, "free_move.spring.return_speed_mps": 2.0})
    s = m.spring_from(p.__getitem__)
    assert s.stiffness == m.SPRING_MAX_N_PER_M and s.return_speed == m.SPRING_MAX_RETURN_MPS


def test_the_dashboard_s_range_is_the_node_s():
    from sinthlab_bringup.helpers import live_params
    assert live_params.LIMITS["free_move.spring.stiffness_n_per_m"] == (0.0, m.SPRING_MAX_N_PER_M)
    assert live_params.LIMITS["free_move.spring.return_speed_mps"] == (0.0, m.SPRING_MAX_RETURN_MPS)


def test_a_let_go_coasts_and_glides_before_the_spring_brings_it_back():
    """Until the let-go is confirmed (RELEASE_SEC) and the glide is over, the spring does not move the apple back:
    the first ticks after the let-go are those of the same push without a spring."""
    forces = [[0, 12.0, 0]] * 60 + [[0, 0, 0]] * 400
    plain = run(m.Step(m.Feel(damping=50.0, deadband=2.0)), forces)
    step = elastic(1.0, 0.05)                                  # too soft to tell during the push
    eq = spring_run(step, forces)
    n = round(m.RELEASE_SEC / 0.005)
    assert np.allclose(eq[60:60 + n, 1] - eq[59, 1], plain[60:60 + n, 1] - plain[59, 1], atol=2e-5)


def test_off_it_changes_nothing():
    forces = [[0, 8.0, 0]] * 100 + [[0, 0, 0]] * 100 + [[0, -6.0, 3.0]] * 100
    plain = run(m.Step(m.Feel(damping=50.0, deadband=2.0)), forces)
    for spring in (m.Spring(), m.Spring(False, 300.0, 0.05), m.Spring(True, 0.0, 0.05)):
        step = m.Step(m.Feel(damping=50.0, deadband=2.0), spring)
        assert np.array_equal(spring_run(step, forces), plain)
    assert np.array_equal(spring_run(elastic(), forces, centre=None), plain)     # no centre: before the go


def test_a_steady_push_holds_the_apple_where_k_x_balances_it():
    """v = (F - k x) / damping: 8 N against 100 N/m comes to rest 8 cm out, never beyond, and holding it there
    takes the whole 8 N, whatever the return speed."""
    for r in (0.0, 0.05):
        eq = spring_run(elastic(100.0, r), [[0, 8.0, 0]] * 2000)
        x = eq[:, 1] - A[1]
        assert x[-1] == pytest.approx(0.08, abs=5e-4)
        assert x.max() <= 0.08 + 1e-9 and np.all(np.diff(x) >= -1e-12)    # straight there, no overshoot
        assert np.allclose(eq[:, [0, 2]], A[[0, 2]])


def test_it_is_harder_the_farther_out():
    """The same push moves the apple more slowly the farther it is from the start."""
    step = elastic(100.0)
    eq = spring_run(step, [[0, 10.0, 0]] * 400)
    v = np.diff(eq[:, 1]) / 0.005
    near, far = v[20:40].mean(), v[300:320].mean()
    assert far < 0.5 * near
    assert step.f_spring[1] == pytest.approx(-100.0 * (eq[-1, 1] - A[1]), rel=1e-3)   # (last tick's x)


def test_return_speed_zero_the_apple_stays_where_he_lets_go():
    step = elastic(200.0, 0.0)
    eq = spring_run(step, [[0, 10.0, 0]] * 400 + [[0, 0, 0]] * 1000)
    let_go = eq[399, 1]
    assert not step.pushing
    assert np.allclose(eq[-1], eq[-300], atol=1e-9)                       # still
    assert abs(eq[-1, 1] - let_go) < 0.003                                # where it was let go (the glide only)
    assert eq[:, 1].max() <= let_go + 0.003                               # never pushed on, away from the start


def test_with_a_return_speed_it_goes_back_slowly_and_stops_at_the_start():
    r = 0.03
    step = elastic(200.0, r)
    eq = spring_run(step, [[0, 12.0, 0]] * 400 + [[0, 0, 0]] * 3000)
    out = eq[399:, 1] - A[1]
    assert out[0] > 0.04
    speed = -np.diff(out) / 0.005
    assert speed.max() <= r + 1e-9                                        # back no faster than the return speed
    assert out.min() >= -1e-12                                            # never past the start
    assert out[-1] == pytest.approx(0.0, abs=1e-6)                        # all the way back
    # Only ever back, but for the let-go's glide onto the arm (a fraction of a mm, as without the spring).
    assert out.max() <= out[0] + 1e-12
    assert np.all(np.diff(out[100:]) <= 1e-12)


def test_a_hand_holding_it_against_the_spring_holds_it_still_whatever_the_return_speed():
    """Rig, 2026-12-14: at return_speed 0.05 a hand holding the apple still against the spring felt it bounce back and
    forth. While the hand holds it (its force counts), the spring never moves it back faster than the hand does: 8 N
    out to 8 cm at 100 N/m, then a hold just under k x (7 N, then 3 N) leaves it where it is; only the let-go returns
    it, at most return_speed."""
    r = 0.05
    forces = [[0, 8.0, 0]] * 2000 + [[0, 7.0, 0]] * 600 + [[0, 3.0, 0]] * 600 + [[0, 0, 0]] * 3000
    eq = spring_run(elastic(100.0, r), forces)
    x = eq[:, 1] - A[1]
    held = x[2000:3200]
    assert x[1999] == pytest.approx(0.08, abs=5e-4)
    assert held.max() - held.min() < 1e-9                                  # still in the hand: no motion back, no bounce
    back = x[3200:]
    assert back[-1] == pytest.approx(0.0, abs=1e-6)                        # after the let-go, all the way back
    assert (-np.diff(back) / 0.005).max() <= r + 1e-9                      # at most the return speed


def test_a_hand_bringing_it_back_is_neither_slowed_nor_sped_up():
    """Pulled back toward the start faster than the return speed, the apple moves as the hand alone would move it."""
    pull = [[0, 10.0, 0]] * 300 + [[0, -9.0, 0]] * 60
    plain = m.Step(m.Feel(damping=50.0, deadband=2.0))
    spring = elastic(100.0, 0.02)
    e_plain = run(plain, [[0, 0, 0]] * 1 + [[0, -9.0, 0]] * 59)
    e_spring = spring_run(spring, pull)
    v_plain = np.diff(e_plain[:, 1])[-20:].mean() / 0.005
    v_spring = np.diff(e_spring[:, 1])[-20:].mean() / 0.005
    assert v_spring == pytest.approx(v_plain, rel=1e-6)


def test_on_a_rail_it_acts_along_the_rail():
    rail = m.Rail(np.eye(3)[2], -0.15, 0.15)
    eq = spring_run(elastic(100.0), [[3.0, 2.0, -6.0]] * 2000, shape=rail)
    assert eq[-1, 2] - A[2] == pytest.approx(-0.06, abs=5e-4)
    assert np.allclose(eq[:, :2], A[:2])


def test_a_jump_s_centre_is_where_it_pulls_back_to():
    centre = A + np.array([0.0, -0.03, 0.0])
    eq = spring_run(elastic(100.0, 0.05), [[0, 0, 0]] * 2000, start=A, centre=centre)
    assert np.allclose(eq[-1], centre, atol=1e-6)


def test_on_the_maze_it_pulls_back_along_the_path():
    from sinthlab_bringup.helpers import maze_gen
    maze = maze_gen.generate(maze_gen.MazeSettings(turns=2, forks=0, corner_radius_m=0.015), 7)
    track = maze_gen.MazeTrack(maze)
    shape = m.Track(rail_shapes.FRONTAL_NORMAL, track)
    route = maze.route_pts()
    # Push along the route's first leg, then round the corner, then let go: it comes back along the path.
    first = np.r_[0.0, route[5] - route[0]]
    first /= np.linalg.norm(first)
    step = elastic(100.0, 0.05)
    eq = spring_run(step, [first * 12.0] * 600, shape=shape)
    s_out = track.from_start()
    assert s_out > 0.02 and s_out == pytest.approx(track.s())
    assert step.f_spring @ np.r_[0.0, track.back()] == pytest.approx(100.0 * s_out, rel=1e-3)
    eq2 = spring_run(step, [[0, 0, 0]] * 3000, shape=shape, start=eq[-1])
    assert track.from_start() == pytest.approx(0.0, abs=1e-6)
    assert np.allclose(eq2[-1], A, atol=1e-6)


def test_a_dead_end_counts_from_the_start_through_its_junction():
    from sinthlab_bringup.helpers import maze_gen
    maze = maze_gen.generate(maze_gen.MazeSettings(turns=3, forks=1, corner_radius_m=0.015), 3)
    track = maze_gen.MazeTrack(maze)
    k = 1
    first = next(e for e in maze.edges if e.path == k and abs(e.s[0]) < 1e-9)
    on_route = [e for e in maze.edges if e.path == 0 and first.a in (e.a, e.b)]
    assert on_route
    junction = maze.node_xy[first.a]
    s_route = float(np.linalg.norm(maze.route_pts() - junction, axis=1).argmin())
    assert track.path_start_m[k] == pytest.approx(
        float(maze_gen._path_s(maze.route_pts())[int(s_route)]), abs=1e-6)
    assert track.path_start_m[0] == 0.0
