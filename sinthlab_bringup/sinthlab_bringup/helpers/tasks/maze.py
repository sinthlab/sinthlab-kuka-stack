"""The generated maze (helpers/maze_gen.py): push the apple along felt rails to the goal, a new maze each day, one
reward at the goal. On the free-move node, from the maze start."""
from sinthlab_bringup.helpers.tasks.base import Average, ELASTIC, Fraction, TaskSpec, Total, scored, yes


def _check(values, subject):
    from sinthlab_bringup.helpers import maze_gen
    return maze_gen.params_problem(values, subject)    # the layout must make a maze and fit the area


TASKS = [
    TaskSpec(
        key="maze_gen", label="Maze", group="routes", docs="maze",
        summary="Push the apple along felt rails to the goal. A new maze each day, one reward.",
        task_settings=("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.junction_room", "maze.seed",
                       "maze.cell_m", "maze.branch_cells", "maze.end_tol_m") + ELASTIC,
        # The layout (helpers/maze_gen.LAYOUT) and the goal tolerance are live: a change that cannot make a maze is
        # refused with the reason (actions/maze_monitor.py). The area (maze.left_m / right_m / depth_m) is per-run:
        # the arm's posture is checked over it at start-up.
        live=("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "maze.branch_cells", "maze.seed",
              "maze.end_tol_m", "maze.junction_room"),
        check=_check,
        outcomes=("goal",), steps=("maze_branch", "goal"), plan="maze", plan_fields=("route_cells", "seed"),
        live_view="maze",
        # A search: a trial that got going (goal 0 or 1; not an early touch or an abort).
        stats=(
            Average("t_goal_first3", "Time to goal · first 3", "Median, from the go cue to the goal", "t_goal_s",
                    counted=yes("goal"), take=3, column="t_goal_first3_s", digits=2),
            Average("t_goal_last3", "Time to goal · last 3", "Median, from the go cue to the goal", "t_goal_s",
                    counted=yes("goal"), take=-3, column="t_goal_last3_s", digits=2),
            Average("dead_ends_first3", "Dead ends · first 3", "Mean dead ends entered per search", "n_dead_ends",
                    counted=scored("goal"), how="mean", unit="", take=3, column="dead_ends_first3", digits=2),
            Average("dead_ends_last3", "Dead ends · last 3", "Mean dead ends entered per search", "n_dead_ends",
                    counted=scored("goal"), how="mean", unit="", take=-3, column="dead_ends_last3", digits=2),
            Average("t_goal", "Time to goal", "Median, from the go cue to the goal", "t_goal_s", counted=yes("goal"),
                    live=10, summary=False),
            Average("dead_ends", "Dead ends", "Mean dead ends entered per search", "n_dead_ends",
                    counted=scored("goal"), how="mean", unit="", live=10, summary=False),
            Fraction("goal", "", "searches that reached the goal", scored("goal"), yes("goal"), column="pct_goal",
                     live=0, summary=False),
            Total("n_searches", "", "trials with a search (not early touches or aborts)",
                  lambda rows: sum(scored("goal")(r) for r in rows), column="n_searches"),
            Total("seed", "", "the maze's seed (first trial)",
                  lambda rows: next((r.get("seed") for r in rows if r.get("seed")), ""), column="seed"),
        ),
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
