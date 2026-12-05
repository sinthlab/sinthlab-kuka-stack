"""The generated maze (helpers/maze_gen.py, actions/maze_monitor.py, free_move.rail_axis maze): the layout from a
few numbers, holding the arm to it, and the trial.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_centre_out_monitor as stubs  # noqa: E402  (ROS stand-ins)
from sinthlab_bringup.helpers import live_params as lp, maze_gen as mg, rail_shapes  # noqa: E402
from sinthlab_bringup.actions.admittance_move import AdmittanceMoveAction  # noqa: E402
from sinthlab_bringup.actions.maze_monitor import MazeMonitor  # noqa: E402

CONFIG = ROOT / "sinthlab_bringup" / "config" / "maze_gen.yaml"
CASES = [(t, f, r) for t in (0, 1, 2, 3, 4, 6) for f in (0, 1, 2, 3) for r in (0.0, 0.01, 0.015, 0.03)
         if not (r == 0.03 and t > 2) and f <= (t + 1) // 2 and not (r == 0.03 and f > 1)]


def flat(node, prefix=""):
    out = {}
    for k, v in node.items():
        if isinstance(v, dict):
            out.update(flat(v, prefix + k + "."))
        else:
            out[prefix + k] = v
    return out


PARAMS = flat(yaml.safe_load(CONFIG.read_text())["/**"]["ros__parameters"])


def maze(turns=3, forks=1, r=0.015, seed=7, **kw):
    return mg.generate(mg.MazeSettings(turns=turns, forks=forks, corner_radius_m=r, **kw), seed)


def route_pts(m):
    return m.route_pts()


def turn_deg(pts):
    d = np.diff(pts, axis=0)
    u = d / np.linalg.norm(d, axis=1)[:, None]
    return np.degrees(np.arccos(np.clip((u[:-1] * u[1:]).sum(axis=1), -1, 1)))


# ---------------------------------------------------------------- the layout
@pytest.mark.parametrize("turns,forks,r", CASES)
def test_every_maze_has_what_was_asked_and_stays_in_its_area(turns, forks, r):
    s = mg.MazeSettings(turns=turns, forks=forks, corner_radius_m=r)
    for seed in (1, 2, 3, 20261201042):
        m = mg.generate(s, seed)
        assert len(m.corners) == turns and len(m.branches) == forks
        assert m.node_kind.count("junction") == len({b.root for b in m.branches}) * (3 if r > 0 else 1)
        assert len(m.rooms) == (forks if r > 0 else 0)
        assert m.node_kind.count("dead_end") == forks
        pts = np.concatenate([e.pts for e in m.edges])
        assert pts[:, 0].min() >= -s.left_m - 1e-9 and pts[:, 0].max() <= s.right_m + 1e-9
        assert pts[:, 1].min() >= -s.depth_m - 1e-9 and pts[:, 1].max() <= 1e-9
        route = route_pts(m)
        assert np.allclose(route[0], 0.0) and np.all(np.diff(route[:, 1]) <= 1e-9)     # never up
        assert abs(m.route_len_m - float(np.sum(np.linalg.norm(np.diff(route, axis=0), axis=1)))) < 1e-9
        bends = turn_deg(route)
        if r >= 0.01:
            assert bends.max() < mg.SHARP_DEG                    # rounded: no sharp vertex anywhere on the route
        else:
            assert np.sum(bends > 45) == turns                   # sharp: one right angle per turn
        for b in m.branches:                                     # every fork is a T: down, then both ways sideways
            d_in = mg._dir(m.route_nodes[b.root - 1], m.route_nodes[b.root])
            d_out = mg._dir(m.route_nodes[b.root], m.route_nodes[b.root + 1])
            assert b.root in m.corners and d_in == "D" and b.direction == mg.OPP[d_out]
        for e in m.edges:
            if e.path > 0:                                       # a dead end never climbs either
                assert np.all(np.diff(e.pts[:, 1]) <= 1e-9)


@pytest.mark.parametrize("turns,forks,r", [(3, 2, 0.015), (6, 3, 0.01), (4, 2, 0.0), (2, 1, 0.03)])
def test_corridors_keep_their_distance_except_where_they_meet(turns, forks, r):
    """Two points of the maze closer than (cell - radius) must be near each other ALONG the maze: no two corridors
    touch or cross, so the only way from one to another is through a junction."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import shortest_path
    for seed in (3, 11, 29):
        m = maze(turns, forks, r, seed)
        cell = m.settings.cell_m
        pts, rows, cols, w = [], [], [], []
        index = {}

        def vid(p):
            key = (round(p[0], 6), round(p[1], 6))
            if key not in index:
                index[key] = len(pts)
                pts.append(p)
            return index[key]
        for e in m.edges:
            ids = [vid(p) for p in e.pts]
            for a, b in zip(ids[:-1], ids[1:]):
                d = float(np.linalg.norm(pts[a] - pts[b]))
                rows += [a, b]
                cols += [b, a]
                w += [d, d]
        n = len(pts)
        g = shortest_path(coo_matrix((w, (rows, cols)), shape=(n, n)).tocsr())
        P = np.array(pts)
        euclid = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=2)
        far_along = g > 2 * cell
        assert np.all(euclid[far_along] >= cell - r - 1e-6), (seed, float(euclid[far_along].min()))


def test_the_same_seed_gives_the_same_maze_and_today_is_per_monkey():
    a, b = maze(seed=42), maze(seed=42)
    assert a.record() == b.record()
    assert any(maze(seed=s).record()["route_cells"] != a.record()["route_cells"] for s in range(43, 50))
    values = {**PARAMS, "maze.seed": 0}
    assert mg.maze_for(values, "M1").seed == mg.day_seed("M1") != mg.day_seed("M2")
    assert mg.maze_for({**values, "maze.seed": 5}, "M1").seed == 5


def test_settings_that_cannot_make_a_maze_say_why():
    with pytest.raises(ValueError, match="smaller than maze.cell_m"):
        maze(r=0.04)
    with pytest.raises(ValueError, match="fewer turns"):
        maze(turns=8, forks=0)
    with pytest.raises(ValueError, match="every fork is a T"):
        maze(turns=2, forks=2)
    assert mg.params_problem(PARAMS) is None
    assert "fewer turns" in mg.params_problem({**PARAMS, "maze.turns": 8})
    assert mg.params_problem({"free_move.rail_axis": "rays"}) is None          # not a maze: nothing to check


def test_the_record_and_the_drawing():
    m = maze(turns=2, forks=1, seed=3)
    rec = m.record()
    assert rec["seed"] == 3 and rec["settings"]["turns"] == 2 and len(rec["branches"]) == 1
    assert rec["route_cells"][0] == [0, 0] and rec["goal"] == pytest.approx(list(m.node_xy[1]), abs=1e-4)
    d = m.drawing()
    assert {n["kind"] for n in d["nodes"]} == {"start", "goal", "junction", "dead_end"}
    assert sum(e["path"] == 0 for e in d["edges"]) == 4 and d["forks"] == 1     # in, the T's arc, out, its bar


# ---------------------------------------------------------------- holding the arm to it
def u_turn():
    """A route right, one cell down, then left: two corridors one cell apart."""
    for seed in range(1, 400):
        m = maze(turns=2, forks=0, r=0.015, seed=seed)
        cells = m.route_nodes
        if (cells[1][0] > 0 and cells[-1][1] == cells[-2][1] and cells[-1][0] < cells[-2][0]
                and m.corners and cells[m.corners[1]][1] == -1 and len(m.route_nodes) > 6):
            return m
    pytest.skip("no U-turn among the seeds tried")


def test_a_push_cannot_jump_the_arm_through_a_wall_onto_the_next_corridor():
    m = u_turn()
    t = mg.MazeTrack(m)
    cell = m.settings.cell_m
    t.project([0.01, 0.0])                                       # on the top corridor, near the start
    for _ in range(50):                                          # a hard push straight down, at the other corridor
        p = t.project([0.01, -cell], force=[0.0, -20.0])
    assert abs(p[1]) < 1e-9 and t.path() == 0 and t.s() < 0.05   # still on the top corridor
    p = t.project([-0.05, 0.0])                                  # back past the start: the wall at the start
    assert np.allclose(p, 0.0)


def fork_maze():
    for seed in range(1, 400):
        m = maze(turns=2, forks=1, r=0.015, seed=seed)
        j = next(i for i, k in enumerate(m.node_kind) if k == "junction")
        if not np.allclose(m.node_xy[j], 0.0):
            return m, j
    pytest.skip("no fork found")


def at_the_t(m, t=None):
    """A track walked down the route to the first T junction, held there. Returns (track, J, the dead end's side,
    the route's side)."""
    j = next(i for i, k in enumerate(m.node_kind) if k == "junction")
    J = m.node_xy[j]
    b = m.branches[0]
    t = t or mg.MazeTrack(m)
    route = route_pts(m)
    for a, c in zip(route[:-1], route[1:]):                     # along the route to the junction
        t.project(c, force=c - a)
        if np.allclose(c, J):
            break
    return t, J, np.array(mg.DIRS[b.direction], float), -np.array(mg.DIRS[b.direction], float)


@pytest.mark.parametrize("r", [0.0, 0.015, 0.03])
def test_a_fork_is_a_t_held_at_its_head_until_he_pushes_a_side(r):
    m = maze(turns=2, forks=1, r=r, seed=3)
    for side, want in (("dead", 1), ("route", 0)):
        t, J, dead, onward = at_the_t(m)
        q = J.copy()
        for _ in range(60):                                     # straight down into the head of the T: held
            q = t.project(q + [0.0, -0.003], force=[0.0, -6.0])
        assert np.linalg.norm(q - J) < 1e-9 and t.path() == 0
        push = dead if side == "dead" else onward
        for _ in range(30):                                     # then sideways, a little down too
            f = push * 6.0 + [0.0, -1.0]
            q = t.project(q + 0.003 * f / np.linalg.norm(f), force=f)
        assert t.path() == want and np.linalg.norm(q - J) > 0.01, (r, side)


def test_along_a_rail_and_at_a_junction_or_a_sharp_corner():
    m = maze(turns=1, forks=0, r=0.0, seed=4)
    t = mg.MazeTrack(m)
    t.project(m.edges[0].pts[3])
    assert not t.in_zone() and abs(float(np.linalg.norm(t.tangent())) - 1) < 1e-9
    corner = np.array(m.route_nodes[m.corners[0]], float) * m.settings.cell_m
    for k in range(4, len(m.edges[0].pts)):                     # walk along to it
        t.project(m.edges[0].pts[k])
        if np.linalg.norm(m.edges[0].pts[k] - corner) < 0.005:
            break
    assert t.in_zone()                                          # near the sharp corner: the whole push counts


# ---------------------------------------------------------------- the real admittance loop
def maze_run(monkeypatch, m, plan, force_n=6.0, sec=20.0, rate=100.0, sideways=None):
    """The admittance on maze `m`: a virtual hand pushes the apple with force_n toward a point 1.5 cm ahead along
    `plan` (a polyline of maze points, offsets from the start (a, b)) -- turning its push round the corners as a
    hand would. Returns (the arm's path as (a, b) offsets, the adm)."""
    from sinthlab_bringup.actions import admittance_move as am
    params = {**PARAMS}
    clock = SimpleNamespace(t=100.0)
    monkeypatch.setattr(am.time, "monotonic", lambda: clock.t)
    adm = AdmittanceMoveAction.__new__(AdmittanceMoveAction)
    adm._node, adm._p = stubs.FakeNode(params), "free_move."
    adm.reload()
    adm._leash, adm._tare_max = params["free_move.leash_m"], params["free_move.tare_max_n"]
    adm._rail, adm._shape, adm._rays, adm._box = None, "maze", None, None
    adm._plane_n = rail_shapes.FRONTAL_NORMAL
    adm._set_maze(m)
    adm._subject = ""
    adm._floor = type("NoFloor", (), {"clamp_xyz": staticmethod(lambda xyz, R: xyz)})()
    adm._tare, adm._tare_history, adm._tare_rec, adm._rest_offset = np.zeros(3), [], {}, np.zeros(3)
    adm._cal_tare = None
    adm._f_used, adm._debug = np.zeros(3), False
    adm._f_filt, adm._v, adm._v_arm, adm._f_hand = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
    start = np.array([0.38, 0.01, 1.03])
    arm = {"p": start.copy()}
    adm._fk = lambda q: (lambda T: (T.__setitem__((slice(0, 3), 3), arm["p"]), T)[1])(np.eye(4))
    hand = {"f": np.zeros(3)}
    adm._hand_force = lambda msg, q, T_: hand["f"]
    adm._publish = lambda eq: None
    msg = SimpleNamespace(measured_joint_position=[0.1] * 7, commanded_joint_position=[0.0] * 7)
    dt = 1.0 / rate
    adm.start()
    for _ in range(int(0.5 * rate)):                             # the quiet window
        clock.t += dt
        adm._on_state(msg)
    adm.enable_motion()
    plan = np.asarray(plan, float)
    i, path = 0, []
    for _ in range(int(sec * rate)):
        p2 = arm["p"][1:3] - start[1:3]
        path.append(p2.copy())
        lo = i
        i = lo + int(np.argmin(np.linalg.norm(plan[lo:lo + 40] - p2, axis=1)))
        aim = plan[min(len(plan) - 1, i + int(0.015 / mg.DS_M))]
        if np.linalg.norm(p2 - plan[-1]) < 0.004:
            break
        d = aim - p2
        f2 = force_n * d / max(float(np.linalg.norm(d)), 1e-9) if sideways is None else np.asarray(sideways, float)
        hand["f"] = np.array([0.0, f2[0], f2[1]])
        clock.t += dt
        adm._on_state(msg)
        arm["p"] = arm["p"] + (adm._eq - arm["p"]) * min(1.0, dt / 0.04)
    return np.array(path), adm


def dist_to_maze(m, pts):
    allp = np.concatenate([e.pts for e in m.edges])
    return np.array([float(np.min(np.linalg.norm(allp - p, axis=1))) for p in pts])


@pytest.mark.parametrize("r", [0.0, 0.01, 0.02, 0.03])
def test_a_hand_pushing_along_the_route_takes_the_arm_to_the_goal(monkeypatch, r):
    m = maze(turns=2, forks=0, r=r, seed=5)
    path, adm = maze_run(monkeypatch, m, route_pts(m))
    assert np.linalg.norm(path[-1] - m.node_xy[1]) < 0.006, (r, path[-1], m.node_xy[1])
    assert dist_to_maze(m, path).max() < 0.012                    # the arm never strays off the rails
    assert adm.maze_position() is not None and adm.maze_position()[0] == 0
    assert adm.record_extra_header()[-2:] == ["maze_path", "maze_s"]
    assert len(adm.record_extra(None)) == len(adm.record_extra_header())


def test_a_push_into_a_dead_end_follows_it_to_its_wall(monkeypatch):
    m, j = fork_maze()
    dead = m.dead_end_pts(1)
    route = route_pts(m)
    k = int(np.argmin(np.linalg.norm(route - m.node_xy[j], axis=1)))
    plan = np.concatenate([route[:k + 1], dead[1:], [dead[-1] + (dead[-1] - dead[-2]) * 10]])
    path, adm = maze_run(monkeypatch, m, plan, sec=12.0)
    assert np.linalg.norm(path[-1] - dead[-1]) < 0.006              # at the dead end's end, pushing on: held there
    assert adm._track.path() == 1


def test_leaning_on_a_wall_moves_nothing(monkeypatch):
    m = maze(turns=1, forks=0, r=0.015, seed=8)
    first = m.edges[0].pts[1] - m.edges[0].pts[0]
    across = np.array([-first[1], first[0]]) / np.linalg.norm(first) * 8.0     # 8 N square to the first leg
    path, _ = maze_run(monkeypatch, m, route_pts(m), sec=3.0, sideways=across)
    assert np.linalg.norm(path[-1]) < 0.002


# ---------------------------------------------------------------- the trial
class FakeAdm:
    def __init__(self, m):
        self.m, self.pos, self.off = m, (0, 0.0), np.zeros(3)

    def maze(self):
        return self.m

    def maze_summary(self):
        return "test"

    def maze_position(self):
        return self.pos

    def rest_offset_from_anchor(self):
        return self.off

    def maze_problem(self, over):
        try:
            s = mg.MazeSettings(**{**self.m.settings.__dict__, **{k.split(".", 1)[1]: v for k, v in over.items()}})
            mg.generate(s, s.seed or 1)
        except ValueError as exc:
            return f"maze: {exc}"
        return None


def test_the_monitor_marks_dead_ends_and_ends_the_trial_at_the_goal():
    m, _ = fork_maze()
    node, marks, goals = stubs.FakeNode(PARAMS), [], []
    adm = FakeAdm(m)
    mon = MazeMonitor(node, adm, lambda t, a: marks.append((t, a)))
    tick = node.timers[0]
    mon.start(lambda: goals.append(1))
    for pos in [(0, 0.02), (1, 0.01), (1, m.branch_len_m[0] - 0.001), (1, m.branch_len_m[0]), (0, 0.05),
                (0, m.route_len_m - 0.02)]:
        adm.pos = pos
        tick()
    assert marks == [("maze_branch", 1), ("dead_end", 1), ("maze_route", 1)] and not goals and mon.watching()
    adm.pos = (0, m.route_len_m - 0.005)
    tick()
    assert goals == [1] and not mon.watching()
    res = mon.result()
    assert res["goal"] and res["branches_entered"] == [1] and res["dead_ends_reached"] == [1]
    assert res["farthest_route_m"] == pytest.approx(m.route_len_m - 0.005, abs=1e-4)
    assert mon.check_live("maze.turns", 8, {}) and "fewer turns" in mon.check_live("maze.turns", 8, {})
    assert mon.check_live("maze.turns", 1, {}) is None and mon.check_live("quiet_window_sec", 9, {}) is None


# ---------------------------------------------------------------- the task's settings
def test_the_config_and_live_settings():
    assert PARAMS["experiment"] == "maze_gen" and PARAMS["free_move.rail_axis"] == "maze"
    assert "maze" in rail_shapes.SHAPES and "maze" in lp.choices_for("free_move.rail_axis")
    for name in mg.LAYOUT + ("maze.end_tol_m",):
        assert lp.is_live("maze_gen", name), name
        assert lp.check_value(name, PARAMS[name]) is None, name
    for name in mg.AREA:                                         # the posture is checked over it at start-up only
        assert not lp.is_live("maze_gen", name) and lp.check_value(name, PARAMS[name]) is None
    assert lp.is_live("maze_gen", "free_move.damping_ns_per_m") and not lp.is_live("maze_gen", "n_choice.p_max")
    s = mg.settings_from(PARAMS.__getitem__)
    assert s.depth_m <= 0.12 and mg.settings_problem(s) is None   # within the start's comfortable reach down


def test_the_floor_check_covers_the_maze_area():
    from sinthlab_bringup.helpers import floor
    fk = lambda q: np.array([[0, 0, 1, 0.38], [0, 1, 0, 0.01], [-1, 0, 0, 1.03], [0, 0, 0, 1.0]])   # tool along +X  # noqa: E731
    base = {k: v for k, v in PARAMS.items() if k != "move_to_park.target_joint_position"}
    assert floor.setup_problem(base, fk) is None
    problem = floor.setup_problem({**base, "floor.height_m": 0.95}, fk)
    assert problem and "maze's lowest row" in problem


def test_trial_and_session_columns():
    from sinthlab_bringup.helpers import outcome_tables as ot
    tab = ot.tables_for("maze_gen")
    m = maze(turns=2, forks=1, seed=3)

    def trial(goal, t, entered):
        res = {"goal": goal, "t_goal_s": t if goal else None, "branches_entered": entered,
               "dead_ends_reached": entered, "path_m": 0.3, "route_len_m": m.route_len_m, "farthest_route_m": 0.2}
        ev = [{"event": "armed", "t_wall": 1.0}] + ([{"event": "goal", "t_wall": 2.0}] if goal else
                                                    [{"event": "response_timeout", "t_wall": 2.0}])
        return ot.Trial({"maze": m.record(), "maze_result": res, "events": ev})
    rows = [tab.trial_fields(trial(True, 12.0, [1])), tab.trial_fields(trial(False, None, [1, 1])),
            tab.trial_fields(trial(True, 6.0, [])), tab.trial_fields(trial(True, 4.0, []))]
    assert set(rows[0]) == set(tab.trial_columns)
    assert rows[0]["goal"] == 1 and rows[1]["goal"] == 0 and rows[1]["t_goal_s"] == "" and rows[1]["dead_ends"] == "1 1"
    assert rows[0]["seed"] == 3 and rows[0]["forks"] == 1 and rows[0]["turns"] == 2
    as_csv = [{k: str(v) for k, v in r.items()} for r in rows]
    from sinthlab_bringup.helpers import run_stats
    s = run_stats.session_fields(as_csv, "maze_gen")
    assert set(run_stats.session_columns("maze_gen")) == set(s)
    assert s["n_searches"] == 4 and s["pct_goal"] == 75.0 and s["t_goal_first3_s"] == 6.0 and s["dead_ends_first3"] == 1.0 and s["dead_ends_last3"] == 0.67


def test_a_square_push_turns_at_a_sharp_t_and_resting_there_does_not():
    m = maze(turns=2, forks=1, r=0.0, seed=3)
    t, J, dead, _ = at_the_t(m)
    rng = np.random.default_rng(0)
    for _ in range(200):                                        # a hand resting there: reading noise, no push
        q = t.project(J + rng.normal(0, 0.0005, 2))
        assert t.path() == 0
    for _ in range(5):                                          # a push straight along the dead end, nothing else
        q = t.project(q + 0.003 * dead, force=dead * 6.0)
    assert t.path() == 1 and float(np.linalg.norm(q - J)) > 0.01


# ---------------------------------------------------------------- the head of a T, and its room
def test_a_rounded_t_has_a_bar_and_its_room_lies_between_rails_already_there():
    m = maze(turns=2, forks=1, r=0.015, seed=3, junction_room=True)
    room = m.rooms[0]
    bar = m.edges[room["edges"][1]]
    assert bar.path == 0 and abs(bar.pts[0][1] - bar.pts[-1][1]) < 1e-9          # straight, along the exits' row
    assert abs(float(np.linalg.norm(bar.pts[-1] - bar.pts[0])) - 2 * 0.015) < 1e-6
    assert dist_to_maze(m, room["poly"]).max() < 1e-9                             # every edge of it is a rail
    assert len(m.drawing()["rooms"]) == 1 and maze(turns=2, forks=1, r=0.015, seed=3).drawing()["rooms"] == []


def test_inside_the_room_the_apple_goes_where_it_is_pushed_and_the_marks_stay():
    m = maze(turns=2, forks=1, r=0.015, seed=3, junction_room=True)
    t, J, dead, onward = at_the_t(m)
    P = J + [0.0, -0.015]                                       # the grid point, the bar's middle
    for q in (J + [0.0, -0.005], P + [0.0, 0.002] + dead * 0.004, P + [0.0, 0.002] + onward * 0.004):
        assert np.allclose(t.project(q, force=[0.0, -6.0]), q) and t.in_room() and t.path() == 0
    p = t.project(J + [0.0, -0.03], force=[0.0, -6.0])                          # below the bar: held on it
    assert abs(p[1] - (J[1] - 0.015)) < 1e-9 and not t.in_room()
    q = p.copy()
    for _ in range(20):                                         # along the bar and out into the dead end
        q = t.project(q + dead * 0.003, force=dead * 6.0)
    assert t.path() == 1 and np.linalg.norm(q - J) > 0.02


@pytest.mark.parametrize("room", [False, True])
def test_back_out_of_a_dead_end_straight_along_the_bar_to_the_goal(monkeypatch, room):
    """The frustration on the rig: coming back out of a dead end meant going back up round its curve to the stem.
    Now he pushes straight on along the head of the T into the route."""
    m = maze(turns=2, forks=1, r=0.015, seed=3, junction_room=room)
    dead = next(e for e in m.edges if e.path == 1 and m.node_kind[e.b] == "dead_end")
    bar = m.edges[m.rooms[0]["edges"][1]]
    route = route_pts(m)
    k = int(np.argmin(np.linalg.norm(route - bar.pts[-1], axis=1)))
    plan = np.concatenate([dead.pts[::-1], bar.pts[1:], route[k + 1:]])
    t = mg.MazeTrack(m)                                         # start the arm at the dead end's end
    for a, c in zip(np.concatenate([route[:int(np.argmin(np.linalg.norm(route - dead.pts[0], axis=1))) + 1],
                                    next(e for e in m.edges if e.path == 1 and e.b != dead.b).pts[1:],
                                    dead.pts[1:]])[:-1],
                    np.concatenate([route[1:int(np.argmin(np.linalg.norm(route - dead.pts[0], axis=1))) + 1],
                                    next(e for e in m.edges if e.path == 1 and e.b != dead.b).pts[1:],
                                    dead.pts[1:]])):
        t.project(c, force=c - a)
    assert t.path() == 1
    top = float(m.rooms[0]["poly"][:, 1].max())
    highest = -1.0
    for a, c in zip(plan[:-1], plan[1:]):                       # straight back and on: never up round the curve
        q = t.project(c, force=(c - a) * 1000)
        highest = max(highest, float(q[1]))
    assert t.path() == 0 and np.linalg.norm(q - m.node_xy[1]) < 1e-6
    assert highest < top - 0.01


@pytest.mark.parametrize("room", [False, True])
def test_with_or_without_the_room_a_hand_takes_either_branch(monkeypatch, room):
    for want in (1, 0):
        m = maze(turns=2, forks=1, r=0.015, seed=3, junction_room=room)
        route = route_pts(m)
        dead = m.dead_end_pts(1)
        k = int(np.argmin(np.linalg.norm(route - dead[0], axis=1)))
        plan = np.concatenate([route[:k + 1], dead[1:], [dead[-1] + (dead[-1] - dead[-2]) * 10]]) if want else route
        path, adm = maze_run(monkeypatch, m, plan, sec=15.0)
        end = dead[-1] if want else m.node_xy[1]
        assert np.linalg.norm(path[-1] - end) < 0.006 and adm._track.path() == want, (room, want)
        assert dist_to_maze(m, path).max() < 0.012 + (0.015 if room else 0.0)


def test_the_monitor_reads_the_edge_the_arm_is_held_to(monkeypatch):
    m, _ = fork_maze()
    path, adm = maze_run(monkeypatch, m, route_pts(m), sec=0.6)
    p, s = adm.maze_position()
    assert p == adm._track.path() and abs(s - adm._track.s()) < 0.03
