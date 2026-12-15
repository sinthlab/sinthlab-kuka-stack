"""Shapes the free-move admittance holds the arm to (helpers/rail_shapes.py), and the admittance's clamp
to them (actions/admittance_move.py).

    python3 -m pytest sinthlab_bringup/test
"""

import numpy as np
import pytest


from sinthlab_bringup.helpers import rail_shapes as rs
import testkit as kit

ASTERISK = [0, 45, 90, 135, 180, 225, 270, 315]


def test_frontal_directions():
    assert np.allclose(rs.frontal_dir(0), [0, 1, 0])        # right = +Y
    assert np.allclose(rs.frontal_dir(90), [0, 0, 1])       # up = +Z
    assert rs.direction_name(225) == "down-left" and rs.direction_name(30) == "30deg"


def test_rays_too_close_are_refused():
    with pytest.raises(ValueError):
        rs.ray_dirs([0, 5])
    with pytest.raises(ValueError):
        rs.ray_dirs([0])


def test_on_plane_drops_toward_and_away():
    assert np.allclose(rs.on_plane([0.05, 0.02, -0.03]), [0, 0.02, -0.03])


def test_a_push_slides_along_the_nearest_ray_and_stays_on_it():
    d = rs.ray_dirs(ASTERISK)
    p, i, t = rs.on_rays([0, 0.03, 0.005], d, 0.07)          # mostly right
    assert ASTERISK[i] == 0 and t == pytest.approx(0.03) and np.allclose(p, [0, 0.03, 0])
    p, i, t = rs.on_rays([0, 0.05, 0.02], d, 0.07)           # out on the right ray, pushed up a little
    assert ASTERISK[i] == 0                                 # still the right ray
    p, i, t = rs.on_rays(0.2 * rs.frontal_dir(135), d, 0.07)  # far up-left: clamped to the ray's end
    assert ASTERISK[i] == 135 and t == pytest.approx(0.07)


def test_the_start_is_on_every_ray():
    p, i, t = rs.on_rays([0, 0, 0], rs.ray_dirs(ASTERISK), 0.07)
    assert t == 0 and np.allclose(p, 0)


# ---------------------------------------------------------------- the open junction (free_move.ray_junction_m)
CROSS = rs.ray_dirs([0, 90, 180, 270])
OPEN = 0.03
LAYOUTS = [(n, r) for n in rs.LAYOUT_COUNTS if n > 2 for r in (False, True)]


def test_inside_the_open_junction_the_point_is_free():
    p, i, t = rs.on_rays([0, 0.010, 0.006], CROSS, 0.07, zone=OPEN)         # between right and up
    assert np.allclose(p, [0, 0.010, 0.006]) and i == 0 and t == pytest.approx(0.010)
    p, _, _ = rs.on_rays([0, 0.010, 0.006], CROSS, 0.07)                    # with none: on the right rail
    assert np.allclose(p, [0, 0.010, 0])


def test_past_the_open_junction_the_point_is_held_to_its_rail():
    p, i, t = rs.on_rays([0, 0.04, 0.02], CROSS, 0.07, zone=OPEN)
    assert np.allclose(p, [0, 0.04, 0]) and i == 0 and t == pytest.approx(0.04)
    p, i, t = rs.on_rays([0, 0.2, 0], CROSS, 0.07, zone=OPEN)               # past the end: the rail's end
    assert np.allclose(p, [0, 0.07, 0]) and t == pytest.approx(0.07)


def test_four_choices_have_the_arcs_of_the_maze():
    """The junction's edge between two rails of the cross is the arc the maze rounds a corner with (maze_gen._arc),
    corner_radius_m = ray_junction_m: coming down the up rail and turning right."""
    from sinthlab_bringup.helpers import maze_gen
    for y, z in maze_gen._arc((0.0, 0.0), "D", "R", OPEN):
        p, _, _ = rs.on_rays([0, y + 1e-4, z + 1e-4], CROSS, 0.07, zone=OPEN)     # just outside: back onto the arc
        assert np.linalg.norm(p[1:] - [y, z]) < 1.5e-4
        assert np.linalg.norm(p[1:] - [OPEN, OPEN]) == pytest.approx(OPEN, abs=1e-6)


@pytest.mark.parametrize("n,rotated", LAYOUTS)
def test_the_point_is_held_to_the_nearest_part_of_the_junction_and_the_rails(n, rotated):
    """Against a brute-force search of the outline and the rails, in every layout."""
    dirs = rs.ray_dirs(rs.layout_degs(n, rotated))
    edge = rs.junction_outline(dirs, OPEN, steps=400)
    shape = np.concatenate([edge] + [d * np.linspace(0, 0.07, 1401)[:, None] for d in dirs])
    rng = np.random.default_rng(n)
    free = 0
    for q in rng.uniform(-0.05, 0.05, (300, 2)):
        q = np.array([0.0, *q])
        p, i, t = rs.on_rays(q, dirs, 0.07, zone=OPEN)
        free += bool(np.allclose(p, q))
        if not np.allclose(p, q):
            assert np.linalg.norm(p - q) == pytest.approx(np.linalg.norm(shape - q, axis=1).min(), abs=1e-4)
        assert np.allclose(rs.on_rays(p, dirs, 0.07, zone=OPEN)[0], p, atol=1e-9)        # held there
        assert t == pytest.approx(float(dirs[i] @ p), abs=1e-9)
    assert free > 5


@pytest.mark.parametrize("n,rotated", LAYOUTS)
def test_every_push_off_the_middle_leads_onto_a_rail_without_a_corner(n, rotated):
    """Zach, rig check 2026-12-15: "a bit jagged when getting onto a rail". With the disc this was first, a steady push
    20 deg off a rail was held at its edge for good and a smaller one turned a right angle onto the rail. Round the
    arcs every steady push ends at a rail's end, and joins the rail along it."""
    degs = rs.layout_degs(n, rotated)
    dirs, half = rs.ray_dirs(degs), 180.0 / n
    for off in np.linspace(-0.9, 0.9, 7) * half:
        push = rs.frontal_dir(degs[0] + off)
        path = [np.zeros(3)]
        for _ in range(4000):
            path.append(rs.on_rays(path[-1] + 1e-4 * push, dirs, 0.07, zone=OPEN)[0])
        path = np.array(path)
        assert np.allclose(path[-1], dirs[0] * 0.07), off                        # the rail he pushed nearest to
        side = np.linalg.norm(path - np.outer(path @ dirs[0], dirs[0]), axis=1)    # how far off the rail
        joins = np.nonzero((side[:-1] > 1e-6) & (side[1:] <= 1e-6))[0]
        for k in joins:
            step = path[k + 1] - path[k]
            assert np.degrees(np.arccos(min(1.0, step @ dirs[0] / np.linalg.norm(step)))) < 10, off


def test_two_choices_stay_one_straight_rail():
    two = rs.ray_dirs([0, 180])
    p, _, _ = rs.on_rays([0, 0.01, 0.01], two, 0.07, zone=OPEN)
    assert np.allclose(p, [0, 0.01, 0]) and len(rs.junction_outline(two, OPEN)) == 0


@pytest.mark.parametrize("n,rotated", LAYOUTS)
def test_the_open_junction_never_reaches_past_the_rails(n, rotated):
    """So the floor check on the lowest rail's end covers it, however low that is."""
    dirs = rs.ray_dirs(rs.layout_degs(n, rotated))
    edge = rs.junction_outline(dirs, 0.05)
    assert np.linalg.norm(edge, axis=1).max() <= 0.05 + 1e-9
    assert edge[:, 2].min() >= 0.07 * dirs[:, 2].min() - 1e-9


def test_the_open_junction_setting_reads_as_none_when_absent():
    assert rs.junction_m({}.__getitem__) == 0.0
    assert rs.junction_m({"free_move.ray_junction_m": 0.02}.__getitem__) == 0.02


def _admittance(monkeypatch, task, **over):
    """The real admittance from a task's YAML, held at its start."""
    return kit.Rig(monkeypatch, kit.task_params(task, **over)).hold()


def test_admittance_clamps_to_the_frontal_plane(monkeypatch):
    adm = _admittance(monkeypatch, "reach_map")
    a = adm._anchor[0:3, 3]
    assert np.allclose(adm._on_rail(a + [0.04, 0.1, -0.05]), a + [0, 0.1, -0.05])


def test_admittance_clamps_to_the_asterisk(monkeypatch):
    adm = _admittance(monkeypatch, "n_choice", **{"free_move.ray_layout": "8", "free_move.ray_length_m": 0.07})
    a = adm._anchor[0:3, 3]
    out = adm._on_rail(a + [0.03, 0.0, -0.2])                # down, too far, and toward the monkey
    assert np.allclose(out, a + [0, 0, -0.07])
    assert adm.rays() == (ASTERISK, 0.07)


# ---------------------------------------------------------------- the orientation (free_move.ray_rotated)
def test_rotating_turns_the_layout_by_half_a_step():
    assert rs.layout_degs(2, True) == [90, 270]                      # vertical
    assert rs.layout_degs(3) == [270, 30, 150]                       # a Y
    assert rs.layout_degs(3, True) == [330, 90, 210]                 # an upside-down Y
    assert rs.layout_degs(4, True) == [45, 135, 225, 315]            # an X
    assert [rs.direction_name(a) for a in rs.layout_degs(4, True)] == ["up-right", "up-left", "down-left", "down-right"]
    assert rs.layout_degs(4, "false") == rs.layout_degs(4) and rs.layout_degs(4, "true") == rs.layout_degs(4, True)


@pytest.mark.parametrize("n", rs.LAYOUT_COUNTS)
@pytest.mark.parametrize("rotated", [False, True])
def test_every_layout_stays_mirror_symmetric_left_to_right(n, rotated):
    degs = rs.layout_degs(n, rotated)
    mirrored = sorted(round((180 - a) % 360, 6) for a in degs)
    assert mirrored == sorted(degs)
    assert not set(degs) & set(rs.layout_degs(n, not rotated))       # every rail moves
    assert len({rs.direction_name(a) for a in degs}) == n             # names stay distinct (they key the choices)


def test_the_admittance_holds_the_orientation_chosen(monkeypatch):
    adm = _admittance(monkeypatch, "n_choice", **{"free_move.ray_layout": "2", "free_move.ray_rotated": True})
    a = adm._anchor[0:3, 3]
    assert adm.rays() == ([90, 270], 0.07)
    assert np.allclose(adm._on_rail(a + [0, 0, 0.2]), a + [0, 0, 0.07])     # straight up: the up rail's end


# ---------------------------------------------------------------- the floor check before the asterisk starts
def test_floor_check_covers_the_asterisks_lowest_end():
    from sinthlab_bringup.helpers import floor

    def fk(q):                                             # stand-in: the reference point at 1.00 m
        T = np.eye(4)
        T[2, 3] = 1.0 - floor.reference_drop(np.eye(3), "apple_bottom")
        return T

    params = {"floor.height_m": 0.88, "floor.reference": "apple_bottom", "floor.trip_margin_m": 0.03,
              "move_to_start.target_joint_position": [0, 0, 0, 0, 0, 0, 0],
              "free_move.rail_axis": "rays", "free_move.ray_layout": "8", "free_move.ray_length_m": 0.07}
    assert floor.setup_problem(params, fk) is None                         # lowest end at 0.93 m
    params["free_move.ray_length_m"] = 0.2
    problem = floor.setup_problem(params, fk)                              # ...at 0.80 m: below the floor
    assert problem and "the lowest rail's end" in problem
    params["free_move.ray_layout"] = "2"                                    # left / right: nothing goes down
    assert floor.setup_problem(params, fk) is None
    params["free_move.ray_rotated"] = True                                  # up / down (per run): checked when chosen
    assert "the lowest rail's end" in floor.setup_problem(params, fk)


def test_no_rail_is_the_frontal_plane_inside_the_box(monkeypatch):
    box = dict(zip((f"free_move.box.{a}_{e}_m" for e in ("min", "max") for a in "xyz"),
                   (-0.05, -0.18, -0.12, 0.03, 0.18, 0.01)))                       # Navin's standard box
    adm = _admittance(monkeypatch, "reach_map", **{"free_move.box.preset": "custom", **box})
    a = adm._anchor[0:3, 3]
    out = adm._bound(a + [0.02, 0.25, 0.06])          # toward him, too far right, too far up
    assert np.allclose(out, a + [0.0, 0.18, 0.01])    # in the plane, held at the box's right and top faces


def test_the_asterisk_has_no_box(monkeypatch):
    adm = _admittance(monkeypatch, "n_choice", **{"free_move.ray_layout": "8", "free_move.ray_length_m": 0.07})
    a = adm._anchor[0:3, 3]
    assert np.allclose(adm._bound(a + [0, 0, 0.2]), a + [0, 0, 0.07])


# ---------------------------------------------------------------- every rail reachable before the asterisk runs
class FakeGrid:
    """StartGrid directed rail check stand-in: anything higher than `up_limit` above the start is out of reach."""
    def __init__(self, up_limit):
        self.up_limit, self.asked = up_limit, {}

    def directed_rail_problem(self, start, direction, lo, hi):
        self.asked[tuple(direction)] = (lo, hi)
        return "out of reach" if direction[2] * hi > self.up_limit else None


def test_rays_problem_checks_each_full_segment():
    g = FakeGrid(up_limit=1.0)
    assert rs.rays_problem(g, [0] * 7, rs.layout_degs(4), 0.07) is None
    assert len(g.asked) == 4
    assert set(g.asked.values()) == {(0.0, 0.07)}
    problem = rs.rays_problem(FakeGrid(up_limit=0.05), [0] * 7, rs.layout_degs(4), 0.07)
    assert problem == "up: out of reach"
    assert rs.rays_problem(FakeGrid(up_limit=0.05), [0] * 7, rs.layout_degs(2), 0.07) is None   # left / right only


def test_dashboard_check_refuses_an_unreachable_asterisk():
    from sinthlab_bringup.helpers import floor

    def fk(q):
        T = np.eye(4)
        T[2, 3] = 1.0 - floor.reference_drop(np.eye(3), "apple_bottom")
        return T

    params = {"floor.height_m": 0.88, "floor.reference": "apple_bottom", "floor.trip_margin_m": 0.03,
              "move_to_start.target_joint_position": [0] * 7, "free_move.rail_axis": "rays",
              "free_move.ray_layout": "3", "free_move.ray_length_m": 0.07}
    problem = floor.setup_problem(params, fk, FakeGrid(up_limit=0.02))      # 3 = down, 30 deg, 150 deg: up 3.5 cm
    assert problem and problem.startswith("The N-choice asterisk is not safe") and "30deg" in problem
    assert floor.setup_problem(params, fk, FakeGrid(up_limit=0.05)) is None
    params["free_move.ray_rotated"] = True                                  # an upside-down Y: a rail straight up
    problem = floor.setup_problem(params, fk, FakeGrid(up_limit=0.05))
    assert problem and "up: out of reach" in problem and "free_move.ray_rotated" in problem
    assert floor.setup_problem(params, fk, FakeGrid(up_limit=0.08)) is None


# ---------------------------------------------------------------- shape_problem: one posture check, node and dashboard
class AskedGrid:
    """Records what it is asked; `bad` names the call that answers a problem."""

    def __init__(self, bad=None):
        self.asked, self.bad = [], bad

    def _answer(self, what):
        self.asked.append(what)
        return "out of reach" if what[0] == self.bad else None

    def rail_problem(self, start, axis, lo, hi):
        return self._answer(("rail", axis, lo, hi))

    def box_problem(self, start, lo, hi):
        return self._answer(("box", list(np.round(lo, 3)), list(np.round(hi, 3))))

    def directed_rail_problem(self, start, direction, lo, hi):
        return self._answer(("ray", rs.direction_name(np.degrees(np.arctan2(direction[2], direction[1]))), round(float(hi), 4)))


BOX = {"free_move.box.preset": "custom", "free_move.box.x_min_m": -0.01, "free_move.box.x_max_m": 0.01,
       "free_move.box.y_min_m": -0.1, "free_move.box.y_max_m": 0.1, "free_move.box.z_min_m": -0.05,
       "free_move.box.z_max_m": 0.0}


@pytest.mark.parametrize("params,asked", [
    ({"free_move.rail_axis": "y", "free_move.rail_min_m": -0.15, "free_move.rail_max_m": 0.15}, [("rail", "y", -0.15, 0.15)]),
    ({"free_move.rail_axis": "switch", "rails.left_m": 0.1, "rails.right_m": 0.12, "rails.down_m": 0.05, "rails.up_m": 0.04},
     [("rail", "y", -0.1, 0.12), ("rail", "z", -0.05, 0.04)]),
    ({"free_move.rail_axis": "chain", **BOX}, [("box", [-0.01, -0.1, -0.05], [0.01, 0.1, 0.0])]),
    ({"free_move.rail_axis": "rays", "free_move.ray_layout": "2", "free_move.ray_length_m": 0.07},
     [("ray", "right", 0.07), ("ray", "left", 0.07)]),
    ({"free_move.rail_axis": "rays", "free_move.ray_layout": "2", "free_move.ray_rotated": True,
      "free_move.ray_length_m": 0.07}, [("ray", "up", 0.07), ("ray", "down", 0.07)]),    # only the orientation chosen
    ({"free_move.rail_axis": "rays", "free_move.ray_layout": "2", "free_move.ray_length_m": 0.07,
      "free_move.ray_junction_m": 0.03}, [("ray", "right", 0.07), ("ray", "left", 0.07)]),   # no junction to open
    ({"free_move.rail_axis": "rays", "free_move.ray_layout": "4", "free_move.ray_length_m": 0.07,
      "free_move.ray_junction_m": 0.03},                      # and the open junction, half way between the rails
     [("ray", d, 0.07) for d in ("right", "up", "left", "down")]
     + [("ray", d, 0.0124) for d in ("up-right", "up-left", "down-left", "down-right")]),
    ({"free_move.rail_axis": "maze", "maze.left_m": 0.02, "maze.right_m": 0.1, "maze.depth_m": 0.08},
     [("box", [0.0, -0.02, -0.08], [0.0, 0.1, 0.0])]),
])
def test_shape_problem_checks_the_whole_shape(params, asked):
    grid = AskedGrid()
    assert rs.shape_problem(params.__getitem__, grid, [0] * 7) is None
    assert grid.asked == asked


def test_shape_problem_says_what_to_change():
    p = {"free_move.rail_axis": "switch", "rails.left_m": 0.1, "rails.right_m": 0.12, "rails.down_m": 0.05,
         "rails.up_m": 0.04}
    grid = AskedGrid(bad="rail")
    assert rs.shape_problem(p.__getitem__, grid, [0] * 7) == ("The horizontal rail is not safe at this start pose: "
                                                              "out of reach. Shorten it (rails.left_m / rails.right_m).")
    assert "Pick a smaller one" in rs.shape_problem({"free_move.rail_axis": "frontal", **BOX}.__getitem__,
                                                    AskedGrid(bad="box"), [0] * 7)


def test_the_node_and_the_dashboard_run_the_same_posture_check():
    from pathlib import Path
    root = Path(__file__).resolve().parents[1] / "sinthlab_bringup"
    for f in ("actions/admittance_move.py", "helpers/floor.py"):
        src = (root / f).read_text()
        assert "shape_problem(" in src, f
        assert ".rail_problem(" not in src and ".box_problem(" not in src and "rays_problem(" not in src, f
