"""The generated maze (helpers/maze_gen.py): push the apple along felt rails to the goal, a new maze each day, one
reward at the goal. On the free-move node, from the maze start."""
from sinthlab_bringup.helpers.tasks.base import TaskSpec


def _check(values, subject):
    from sinthlab_bringup.helpers import maze_gen
    return maze_gen.params_problem(values, subject)    # the layout must make a maze and fit the area


TASKS = [
    TaskSpec(
        key="maze_gen", label="Maze", group="routes", docs="maze",
        summary="Push the apple along felt rails to the goal. A new maze each day, one reward.",
        task_settings=("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.junction_room", "maze.seed",
                       "maze.cell_m", "maze.branch_cells", "maze.end_tol_m"),
        # The layout (helpers/maze_gen.LAYOUT) and the goal tolerance are live: a change that cannot make a maze is
        # refused with the reason (actions/maze_monitor.py). The area (maze.left_m / right_m / depth_m) is per-run:
        # the arm's posture is checked over it at start-up.
        live=("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "maze.branch_cells", "maze.seed",
              "maze.end_tol_m", "maze.junction_room"),
        check=_check,
    ),
]

OWNS = ("maze.*",)

LABELS = {
    "maze.turns": "Turns on the route",
    "maze.forks": "Forks (T junctions)",
    "maze.junction_room": "Room at the head of each T",
    "maze.corner_radius_m": "Corner radius [m] (0 = sharp)",
    "maze.seed": "Maze (0 = today's)",
    "maze.cell_m": "Grid cell [m]",
    "maze.branch_cells": "Longest dead end [cells]",
    "maze.end_tol_m": "Goal tolerance [m]",
    "maze.left_m": "Area, left [m]",
    "maze.right_m": "Area, right [m]",
    "maze.depth_m": "Area, depth [m]",
}

# Whether the layout fits the area is checked in helpers/maze_gen.py.
LIMITS = {
    "maze.turns": (0, 8),
    "maze.forks": (0, 6),
    "maze.corner_radius_m": (0.0, 0.05),
    "maze.cell_m": (0.02, 0.08),
    "maze.branch_cells": (1, 4),
    "maze.seed": (0, 999999999999),
    "maze.end_tol_m": (0.003, 0.03),
    "maze.left_m": (0.0, 0.25),
    "maze.right_m": (0.0, 0.25),
    "maze.depth_m": (0.02, 0.15),
}

STEPS = {
    "maze.turns": 1,
    "maze.forks": 1,
    "maze.corner_radius_m": 0.005,
}
