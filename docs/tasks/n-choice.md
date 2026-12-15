# N-Choice

Reward probability drops for the chosen rail and recovers for the others.

**Status:** Built. In `main` with tests and demo mode; not yet run on the rig (2026-12-04).

## At a glance

- **What it measures:** choosing among several directions whose payoffs change with his own choices. Each direction pays with a probability that falls each time he takes it and recovers while he leaves it alone. Nothing on the ring or in the tones says which direction is best; only his rewards tell him.
- **One trial:** after the go cue he pushes the apple out along one rail of an asterisk, in the plane facing him, to its end. One choice per trial.
- **Juice:** the chosen direction pays with its current probability. A paid choice gets the reward pulse and the reward cue (the 800 Hz reward tone and the whole ring white); an unpaid one gets the wrong-choice cue (the 400 Hz tone, the ring dark).
- **Variants:** the number of rails, 2 to 8 (**Number of choices**, a Task setting on the front page), chosen per run and always evenly spaced. Start with 2 and add choices over sessions. `free_move.ray_rotated` turns the whole asterisk by half a step (2 vertical, 3 an upside-down Y, 4 an X), also per run.
- **Where it sits:** under Choices in the task menu. He should already handle the arm in Free Move and make reaches along a rail (Cued Reaches, Horizontal or Vertical).
- **Arm:** the free-move node at Move Vertical's start (5 cm below the maze start), held to the asterisk. SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile the dashboard offers for this task, and checked before every go cue), damping 0.7, elbow 30, park elbow positive. The feel comes from the monkey's profile (see [Free Move](free-move.md)).
- **Watch out:** the probabilities change only with choices, never with time, and they carry over from trial to trial for the whole run. A **Stop** and a new **Start** begin again from `n_choice.start`. The arm never waits for him to let go: 0.5 s after every outcome it takes the apple back to park.

## The trial

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec`, then moves to the start pose, the centre of the asterisk.
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (guarded; see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch cue (the 220 Hz tone, yellow flashes), no juice, the arm parks quickly, and a penalty wait follows.
3. **The go cue.** The whole ring lights green (`cue_preview`), then the go tone (1500 Hz, 800 ms) plays (`cue_go`); the green stays lit until the arm has moved 1 cm (`cue_off`; `ring_cue.off_at: move`, as in every task but Foraging). The cue is the same on every trial and points nowhere. Every direction's probability, as it stands before the choice, goes into the trial's sidecar. The response clock starts at `armed`.
4. **The choice.** He pushes the apple along a rail. With 3 or more choices the **junction** at the start is open, like the head of a T in the maze: it reaches `free_move.ray_junction_m` (3 cm) out along each rail, and its sides are curves that lead from each rail to the next. Inside it the apple moves freely in the plane, so he can head out toward one rail and change his mind toward another without coming back exactly to the start; a push against a side slides round it onto a rail. Past the junction the apple is held to the rail it is on, and a sideways push only slides it back toward the start. Nothing moves toward or away from him. Reaching within `n_choice.end_tol_m` (1.5 cm) of a rail's end is the choice. That direction pays with its current probability:
   - **paid:** `choice` with the direction. The reward pulse and the reward cue: the reward tone (800 Hz, 800 ms) and the whole ring white until the arm leaves.
   - **not paid:** `choice_unrewarded` with the direction. The wrong-choice cue: the 400 Hz tone (800 ms); the ring stays dark.
5. **The update.** The chosen direction depletes, p → p − `deplete` × (p − `p_min`); every other direction recovers, p → p + `recover` × (`p_max` − p). So a direction he keeps choosing gets worse, and one he leaves alone gets better again.
6. **The snatch and park.** The arm holds where it is for `force_release.snatch_after_sec` (0.5 s; event `snatch_wait`), then leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`), taking the apple from his hand whether or not he still holds it (`snatch`). The ring goes dark as it leaves; after a paid choice the reward tone plays on.
7. **No choice** within `response_timeout_sec` (30 s) ends the trial as `response_timeout`, in silence, with the ring dark; the arm holds 0.5 s and snatches, as after a choice (see the root README, [The response time-out](../../README.md#the-response-time-out--no-response-no-reward)). The probabilities do not change.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `choice` | He reaches a rail's end and that direction's draw pays | Yes | Reward tone (800 Hz); whole ring white until the arm leaves | Success |
| `choice_unrewarded` | He reaches a rail's end and the draw does not pay | No | Wrong-choice tone (400 Hz); ring dark; the hold and the snatch; then `wrong_timeout_sec` at park (0 s by default) | Success (a completed choice; `rewarded` is 0) |
| `response_timeout` | No rail end within `response_timeout_sec` | No | Silent; ring dark | Failure |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz); yellow flashes | Failure |
| `safety_trip`, `smartpad_mismatch`, `go_cue_failed`, `stop_requested`, `paused`, `arm_lost` | A safety limit, the wrong SmartPad profile, an unconfirmed go cue, **Stop**, **Pause** or [the arm lost](../../README.md#arm-lost) | No | | Aborted |

Both kinds of choice count as success in `trials.csv`: the task has no wrong answer, only better and worse directions. Whether a choice paid is the `rewarded` column; whether it was a best direction is `chose_best`.

Every tone lasts 800 ms, and the cues are the same in every task (root README, [The cues](../../README.md#the-cues-the-same-in-every-task)). After a choice or a time-out the arm holds 0.5 s, then snatches the apple back to park; after an early touch or an abort it parks at once.

## Variants

| Number of choices | Rails | Directions (as recorded) |
|---|---|---|
| **2** (default) | 2 | `right`, `left` |
| **3** | 3, starting straight down | `down`, `30deg`, `150deg` |
| **4** | 4, the cross | `right`, `up`, `left`, `down` |
| **5**, **6**, **7** | 5 and 7 start straight down, 6 at right | a compass name where a rail falls on one, else the angle (`60deg`; 0 = right, 90 = up) |
| **8** | 8, every compass direction | `right`, `up-right`, `up`, `up-left`, `left`, `down-left`, `down`, `down-right` |

**Number of choices** is `free_move.ray_layout`, per-run: chosen before **Start**. The rails are always 360/n degrees apart, so no two choices are closer than any others, and mirror-symmetric left to right. Every rail is `free_move.ray_length_m` long (0.07 m), also per-run.

**Orientation.** `free_move.ray_rotated` (**Rotated half a step** on the Task pane, off by default) turns every rail by 180/n degrees, which keeps the left-right mirror symmetry:

| Rails | Not rotated | Rotated (directions as recorded) |
|---|---|---|
| 2 | horizontal: `right`, `left` | vertical: `up`, `down` |
| 3 | a Y: `down`, `30deg`, `150deg` | an upside-down Y: `330deg`, `up`, `210deg` |
| 4 | a +: `right`, `up`, `left`, `down` | an X: `up-right`, `up-left`, `down-left`, `down-right` |
| 5-8 | as above | half a step round (8 rotated: `22deg`, `68deg`, ...; the names round to the degree) |

It is per-run, like the number of choices: set it before **Start**; to change it, **Stop** and start again.

Work up from 2 choices over sessions. Each layout is checked, in the orientation chosen, against the arm's posture from the start pose, on the dashboard and at start-up (below). So a layout that does not fit one way may still run the other way (for example 3 rails with too little room straight up: the Y fits, the upside-down Y, which has a rail straight up, does not).

## Settings to know

**Before the first session**

- The monkey's profile sets the feel, the pacing and the reward. Tune the feel in Free Move and save it to the profile first.
- `free_move.ray_junction_m` (**Open junction, along each rail**, per-run, 0.03 m; 0 = none): how far out along each rail the open junction reaches, the same for every number of choices. Each side is the arc tangent to two neighbouring rails at that distance, so between the rails the junction is narrower: at 3 cm, it reaches 0.8 cm from the start with 3 choices, 1.2 cm with 4 and 2.0 cm with 8. Larger makes a change of mind easier but leaves less of each rail where he is held to it. It must end before a choice can count (it plus `n_choice.end_tol_m` must be less than the rail length). The posture check covers it, and it never goes lower than the lowest rail's end. With 2 choices it does nothing: they are one straight rail, and he changes his mind by pushing back along it.
- `free_move.ray_length_m` (per-run, 0.07 m): how far he pushes for a choice. The dashboard notes when it is past the monkey's profile reach in any rail's direction, and refuses a layout whose rails the arm cannot reach safely, or whose lowest end would take the apple below the floor.
- `n_choice.start`: `full` (every direction at `p_max`) or `random` (each between `p_min` and `p_max`). It is read once, at **Start**: it shows as live, but changing it during a run has no effect until the next run.

**Between sessions, as he learns**

- **Number of choices**: one more once he samples every direction and his choices follow the rewards.
- `n_choice.deplete` and `n_choice.recover`: how fast a direction wears out and comes back. A larger `deplete` makes staying on one direction cost more; a smaller `recover` makes a left direction take longer to come back.
- **Elastic** (`free_move.spring.enabled`, `stiffness_n_per_m`, off): harder to push the farther the apple is from the start, along the ray; see [The elastic](free-move.md#the-elastic).

**Live, during a run**

- All the `n_choice.*` settings apply from the next trial. The probabilities are kept, clipped to a new `p_min`-`p_max` range. A change that would put `p_min` above `p_max` is refused with the reason, by the dashboard and by the node, checked against the values in force and any change already waiting for the next trial (`p_max` 0.2, then `p_min` 0.7: the second is refused). A set of both bounds that would invert the range is refused as a whole. Saved live edits that invert it cannot start a run: **Start** refuses them with the reason, and selecting the monkey warns; change or reset them under **All settings**.
- `force_release.snatch_after_sec` (0.5 s): how long the arm holds after the outcome before it takes the apple back to park. The 0.8 s reward tone plays on as the arm leaves.

The number of choices, the orientation (**Rotated half a step**), the open junction and the rail length are not live.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move (handling, feel tuned and saved to the profile), then reaches along a rail in Cued Reaches. N-Choice starts where Move Vertical does, so rails can go up as well as down.
2. **First sessions, 2 choices,** with the defaults (`full` start, `deplete` 0.3, `recover` 0.1).
3. **More choices,** one at a time, once he takes every direction and switches after unpaid choices. Follow `reward_rate`, `pct_right` (chose best), `pct_switch` and `choice_counts` in `sessions.csv` across days.

If he keeps to one direction whatever it pays, `choice_counts` shows it; a larger `deplete` or a lower `p_min` makes that direction pay less, sooner. With the defaults, taking the directions in a fixed order always picks a best direction (see Open questions), so read `pct_right` together with the order of his choices.

## Before the first session

Do these without a monkey, from `kuka test`:

- [ ] With N-Choice selected on the dashboard, the SmartPad app's dialog shows **Park pose** "Elbow positive", and the app puts the arm at that park. At **Start** the log says "First move: the arm is on this task's side of the elbow", and the first move is short. The **Per-run** tab's stiffness list offers only the Z-lock profile.
- [ ] With 2 choices and 4, Start passes the start-up posture check: the log lists the directions and the rail length, and no "not safe at this start pose" error. Then with 8, for the diagonal rails.
- [ ] Pushing out along each rail: the junction at the start is smooth, with no snag when committing to a rail, and once out on a rail a sideways push only slides it back toward the start.
- [ ] The open junction (**4** choices, `free_move.ray_junction_m` 0.03): push about 2 cm out toward one rail, then toward a neighbouring one: the apple follows the curve into the other rail without a return to the start. A push between two rails slides round the curve onto the nearer one, with no catch or corner where it joins the rail. The Arm view's dashed outline shows the junction. Past 3 cm out, a sideways push does not leave the rail. With 0, the old feel: a change of mind needs the start itself.
- [ ] Reaching each rail's end registers the choice with the right direction in the log. A paid choice plays the reward tone (800 Hz) and lights the white ring; an unpaid one plays the low wrong-choice tone (400 Hz) with the ring dark. Every tone lasts 800 ms.
- [ ] After a paid choice, an unpaid one and a time-out, the arm holds 0.5 s, then parks at the quick-retreat speed, whether or not the apple is held.
- [ ] During a run, set **Highest reward probability** to 0.2, then **Lowest reward probability** to 0.7 before the next trial: the second is refused with the reason, and the next trial starts normally.
- [ ] The Arm view draws the asterisk with each end marked, and the arm follows it. In the front view each end is labelled with its reward probability now (`p 0.90`): up to the choice, the same as `p_values` in `trials.csv` for that trial; at the choice, the chosen end's label drops and the others rise, to the next trial's values. Nothing changes on the ring or the screen the monkey sees.
- [ ] With **2 choices** and **Rotated half a step** ticked before **Start**: Start passes the posture check, the log lists the rails at 90 and 270 deg, the Arm view draws them vertical, and a push up or down reaches an end and logs `up` / `down`. With **4**, the same gives the X, each diagonal end reachable with no snag at the junction. Then `trials.csv` has `rotated` 1 for those trials.
- [ ] With a monkey's profile selected, Start uses it: the run file header names the profile version, and the recording folder has `subject_profile.yaml`.

## Running a session

- **Before Start**, the SmartPad app must be running: start it once per session, with N-Choice selected on the dashboard (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). If it holds the other park (the elbow-negative park, chosen by hand on the SmartPad), **Start** waits for **Use** on the SmartPad, which moves the arm to this task's park (elbow positive) high over the base; then the run starts by itself. If the dashboard shows **First move refused** anyway (an older app, or one the dashboard cannot hear), nothing moves: press **Stop**, restart the app with N-Choice selected, then **Start** again.
- **Before Start**, with the chair empty: **Calibrate** in the top bar's Set-up step measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Run pane** shows **Options** (the number of rails) and **Chose best · last 20**, with the shared tiles. In the session summary, **Switched** shows "–" until there are two choices.
- **The Arm view** (front) labels each rail's end with its reward probability now, so you can see the bandit move: the labels change at each choice. It is for the operator only: nothing reaches the monkey.
- **Pause**, not **Stop**, for a break: the probabilities survive a Pause, and a reward already earned finishes while the arm parks. **Stop** cancels every reward pulse not yet sent. A **Stop** and a new **Start** begin again from `n_choice.start`.

No problems recorded yet; this task has not been run on the rig.

## Data

**Events:** `choice` or `choice_unrewarded`, each with the direction chosen (named as under Variants), or `response_timeout`; then `snatch_wait` (with the hold in seconds) and `snatch` as the arm leaves.

**Sidecar:** each trial has an `n_choice` block, written before the choice: `p` (every direction's probability), `best` (the direction or directions with the highest) and `choices` (choices so far in the run).

**Orientation:** `rotated` in `trials.csv` says per trial whether the rails were turned (`free_move.ray_rotated`); `sessions.csv` has the setting too. It is per-run, so it is the same for every trial of a run.

**Learning measures:** per trial, `choice`, `rewarded`, `p_chosen`, `best`, `chose_best` and `p_values`; per session, `reward_rate`, `pct_right`, `pct_switch` and `choice_counts`. The columns are listed in the reference below. Every trial's probabilities are recorded so that learning models can be fitted to the choices.

## Code

- [`helpers/bandit_schedule.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/bandit_schedule.py): the probabilities, the draw, depletion and recovery (no ROS; tested in [`test_n_choice.py`](../../sinthlab_bringup/test/test_n_choice.py)).
- [`helpers/rail_shapes.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/rail_shapes.py): the asterisk's layout, the rail a push follows, the posture check along each rail, and the direction names (tested in [`test_rail_shapes.py`](../../sinthlab_bringup/test/test_rail_shapes.py) and `test_n_choice.py`).
- [`actions/n_choice.py`](../../sinthlab_bringup/sinthlab_bringup/actions/n_choice.py): watches for a rail's end and reports the choice; its `check_live` refuses a `p_min` above `p_max`.
- [`helpers/live_params.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/live_params.py): `_RANGES` holds the `p_min`-`p_max` pair, checked by the dashboard and the node (tested in `test_n_choice.py` and [`test_live_edits.py`](../../sinthlab_bringup/test/test_live_edits.py)).
- [`helpers/standard_cues.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the reward and wrong-choice cues, the same in every task.
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): holds the arm to the asterisk, and refuses at start-up a layout the arm cannot reach.
- [`helpers/floor.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/floor.py): the dashboard's check of the layout and of the lowest rail's end against the floor.
- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the trial.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `NChoiceTables`: the table columns.

## Open questions and history

- 2026-12-14 (Zach, rig check of #69: "It's a bit hard to change your mind on these"): the open junction, `free_move.ray_junction_m`, inside which the apple moves freely in the plane. It was first a disc of 1.5 cm. On the rig (2026-12-15) Zach found that "a bit jagged when getting onto a rail" and asked for the maze's smooth curves instead: the disc's edge met each rail at a right angle, and held a push 20 deg or more off a rail. It is now bounded by arcs tangent to the rails, 3 cm out along each. Before either, the apple was held to a rail from the moment it left the start, so a change of mind meant coming back exactly to the start.
- 2026-12-11 (Zach, 2026-12-07): the go cue stays lit until the reach starts, in every task but Foraging (`ring_cue.off_at: move`, now a standard cue: fixed, and checked by CI in every task YAML), so a monkey who looked away still sees it and green comes to mean go. It used to go dark at the go tone here.
- 2026-12-14 (Zach, after the 2026-12-14 rig check of the orientation): the Arm view labels each end with its reward probability now. The node reports the bandit's probabilities in its status (`reward_p`): up to the choice the sidecar's `n_choice.p`, from the choice on the next trial's. Operator only.
- 2026-12-11 (Zach's 2026-12-07 rig check, follow-up 4): `free_move.ray_rotated`, one setting that turns the asterisk by 180/n degrees (2 horizontal or vertical, 3 a Y or an upside-down Y, 4 a + or an X). Per run (Zach, 2026-12-13, chosen over a live setting that would have had Start check both orientations): Start checks only the orientation chosen.
- 2026-12-11 (Zach): every success pays; `reward_pulse.enabled` is gone from every task. This settles the open question of what a paid draw should show with the pulse off (no cue at all, while an unpaid one still played the wrong-choice tone).
- 2026-12-05 (Zach): the apple's force sensor is recorded in every task (`end_effector.fsr_rate_hz` 100), ready for when it is installed.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 ([#28](https://github.com/sinthlab/sinthlab-kuka-stack/pull/28)): `p_min` <= `p_max` is checked against changes waiting for the next trial, by the dashboard and by the node, and a set that inverts the range is refused as a whole. **Start** refuses saved edits that invert it, with the reason, and selecting the monkey warns. With fewer than two choices, the session summary's **Switched** shows "–".
- 2026-12-04 ([#25](https://github.com/sinthlab/sinthlab-kuka-stack/pull/25)): the arm no longer waits for him to let go. After every outcome, a time-out included, it holds `force_release.snatch_after_sec` (0.5 s), then parks at the quick-retreat speed (events `snatch_wait`, `snatch`, which replace `release_wait`, `released`). `force_release.snatch` is gone (Zach, after a rig test).
- 2026-12-04 ([#37](https://github.com/sinthlab/sinthlab-kuka-stack/pull/37)): the cues are the same in every task. A paid choice plays the reward tone (800 Hz), an unpaid one the new wrong-choice tone (400 Hz); before, both played the same 800 Hz confirmation tone. Every tone lasts 800 ms; the go tone was 500 ms (Zach).
- 2026-12-04 ([#34](https://github.com/sinthlab/sinthlab-kuka-stack/pull/34)): **Stop** cancels every reward pulse not yet sent; **Pause** lets an earned reward finish (Zach, 2026-12-03). `trials.csv` has the new common columns `reward_bursts` and `reward_gap_ms`.
- 2026-12-04 ([#39](https://github.com/sinthlab/sinthlab-kuka-stack/pull/39)): the SmartPad app hands over at this task's own park (elbow positive), set in a sixth dialog, **Park pose**. A first move from the other side, or near a straight elbow, is refused (**First move refused**).
- 2026-12-04 ([#32](https://github.com/sinthlab/sinthlab-kuka-stack/pull/32)): the dashboard offers, sends and starts only the Z-lock profile for this task, the one the trial guard requires.
- 2026-12-03: page written.
- 2026-11-25: changes shared by every free-move task: the quiet window starts at 0.5 s, with an optional staircase; an early touch gets a quick retreat and yellow flashes; the resting force is calibrated at Start, before the monkey is in.
- 2026-11-24: one reward cue in every task, the whole ring white.
- 2026-11-23: built (Zach chose an asterisk over a fan of rails in the lower half, starting at Move Vertical's start so rails can go up). The same day: the number of choices became the card's tabs, 2 to 8, always evenly spaced, to work up from 2 over sessions (Zach expects no more than 4 or 5); and a layout the arm cannot reach is refused at start-up and on the dashboard.
- Open: with the defaults, the probabilities depend only on the order of his choices, and taking the directions in a fixed order (left, right, left, ...) always picks a best direction (checked by simulation for 2, 3 and 4 choices from a `full` start). Is `pct_right` then a measure of tracking, or should the schedule differ between directions or carry some noise?
- Open: recovery is applied after each choice, not each trial (a time-out or early touch changes nothing); `n_choice.recover`'s help and dashboard label now say so (#36). Should a missed trial let the directions recover too?

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `n_choice`

| | |
|---|---|
| Dashboard | Choices › N-Choice |
| Parameter file | [`n_choice.yaml`](../../sinthlab_bringup/config/n_choice.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=n_choice` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 55 live, 68 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Number of choices | `free_move.ray_layout` | `"2"` | `2` · `3` · `4` · `5` · `6` · `7` · `8` | Per-run | how many choices (Number of choices, a Task setting), 2-8, evenly spaced: even numbers start at right, odd ones straight down (helpers/rail_shapes.layout_degs). Quoted: a string. Per-run |
| Highest reward probability | `n_choice.p_max` | `0.9` | 0 – 1 | Live | the highest reward probability a direction recovers to |
| Lowest reward probability | `n_choice.p_min` | `0.1` | 0 – 1 | Live | the lowest it depletes to |
| Depletion per choice | `n_choice.deplete` | `0.3` | 0 – 1 | Live | 0-1: how much of the way to p_min the chosen direction falls, per choice |
| Recovery per choice | `n_choice.recover` | `0.1` | 0 – 1 | Live | 0-1: how much of the way to p_max every other direction rises, per choice (a time-out or early touch changes nothing) |
| Initial reward probabilities | `n_choice.start` | `"full"` | `full` · `random` | Live | full = every direction starts at p_max \| random = each starts between p_min and p_max (read at the run's start) |
| End tolerance [m] | `n_choice.end_tol_m` | `0.015` | 0.005 – 0.03 | Live | this close to a rail's end counts as choosing it [m] |
| Rotated half a step (2 vertical, 3 upside-down Y, 4 X) | `free_move.ray_rotated` | `false` |  | Per-run | turn every rail by half a step, 180/n deg: 2 vertical, 3 an upside-down Y, 4 an X (helpers/rail_shapes.layout_degs). Per-run |
| Rail length [m] | `free_move.ray_length_m` | `0.07` | 0.02 – 0.15 | Per-run | every rail's length from the start [m]: the lowest end keeps the apple bottom at 0.90 m. Per-run |
| Open junction, along each rail [m] | `free_move.ray_junction_m` | `0.03` | 0 – 0.05 | Per-run | how far out along each rail the open junction reaches [m]: inside it the hand moves freely in the plane and its curved sides lead onto the rails, so he can switch rails without coming back exactly to the start; beyond it he is held to one rail. 0 = none; no effect with 2 choices (one straight rail). Per-run |
| Elastic: harder farther from the start | `free_move.spring.enabled` | `false` |  | Live | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| Elastic stiffness [N/m] | `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| Elastic return speed [m/s] | `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | Live | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go *Shown while `free_move.spring.enabled` is on.* |

#### From the monkey's profile

These come from the selected monkey's profile, which overrides the YAML default shown here. The `test` subject uses the YAML.

| Profile field | Sets | YAML default | When |
|---|---|---|---|
| Damping (`feel.damping_ns_per_m`) | `free_move.damping_ns_per_m` | `50.0` | Live |
| Force threshold (`feel.deadband_n`) | `free_move.deadband_n` | `2.5` | Live |
| Top speed (`feel.max_speed_mps`) | `free_move.max_speed_mps` | `0.35` | Live |
| Acceleration limit (`feel.accel_limit_mps2`) | `free_move.accel_limit_mps2` | `4.0` | Live |
| Light-push range (`feel.low_force_n`) | `free_move.low_force_n` | `10.0` | Live |
| Light-push damping (`feel.low_force_damping_ns_per_m`) | `free_move.low_force_damping_ns_per_m` | `100.0` | Live |
| Quiet window (`pacing.quiet_window_sec`) | `quiet_window_sec` | `0.5` | Live |
| Guard the quiet window (`pacing.quiet_gate_enabled`) | `quiet_gate.enabled` | `true` | Live |
| Guard: movement (`pacing.quiet_move_m`) | `quiet_gate.move_m` | `0.03` | Live |
| Guard: force (`pacing.quiet_force_n`) | `quiet_gate.force_n` | `5.0` | Live |
| Guard: time-out (`pacing.quiet_penalty_sec`) | `quiet_gate.penalty_sec` | `5.0` | Live |
| Time to respond (`pacing.response_timeout_sec`) | `response_timeout_sec` | `30.0` | Live |
| Valve open (`reward.pulse_ms`) | `reward_pulse.pulse_ms` | `500` | Live |
| Pulses (`reward.count`) | `reward_pulse.count` | `1` | Live |
| Gap between pulses (`reward.gap_ms`) | `reward_pulse.gap_ms` | `300` | Live |

<details>
<summary>All live settings (55)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `quiet_gate.enabled` | `true` |  | End the trial if an early touch crosses the movement or force threshold |
| `quiet_gate.move_m` | `0.03` | 0.005 – 0.2 | Displacement that ends the trial during the quiet window [m] |
| `quiet_gate.force_n` | `5.0` | 1 – 50 | Change in force that ends the trial during the quiet window [N] |
| `quiet_gate.penalty_sec` | `5.0` | 0 – 120 | Extra wait at park after an early touch [s], in addition to move_to_park.hold_sec |
| `quiet_gate.flashes` | `2` | 0 – 5 | how many flashes on an early touch, with the low tone; 0 = no visual cue |
| `quiet_gate.flash_sec` | `0.15` | 0.05 – 1 | each flash is on this long, then off this long [s] |
| `quiet_ramp.enabled` | `false` |  | on = after_trials trials in a row that reach the go cue add step_sec; an early touch takes back_sec off |
| `quiet_ramp.step_sec` | `0.1` | 0.01 – 2 | how much the window grows after each streak [s] |
| `quiet_ramp.after_trials` | `3` | 1 – 50 | trials in a row without an early touch before it grows |
| `quiet_ramp.back_sec` | `0.1` | 0 – 2 | how much an early touch shortens it [s]; 0 = never shorter |
| `quiet_ramp.min_sec` | `0.3` | 0 – 60 | never shorter than this [s] |
| `quiet_ramp.max_sec` | `2.0` | 0.1 – 60 | never longer than this [s] |
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one choice |
| `n_choice.end_tol_m` | `0.015` | 0.005 – 0.03 | this close to a rail's end counts as choosing it [m] |
| `n_choice.p_max` | `0.9` | 0 – 1 | the highest reward probability a direction recovers to |
| `n_choice.p_min` | `0.1` | 0 – 1 | the lowest it depletes to |
| `n_choice.deplete` | `0.3` | 0 – 1 | 0-1: how much of the way to p_min the chosen direction falls, per choice |
| `n_choice.recover` | `0.1` | 0 – 1 | 0-1: how much of the way to p_max every other direction rises, per choice (a time-out or early touch changes nothing) |
| `n_choice.start` | `"full"` | `full` · `random` | full = every direction starts at p_max \| random = each starts between p_min and p_max (read at the run's start) |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5]` |  | park pose A1..A7 [deg] (live: first used at the next park); A7 close to the start's 120, so the cable hangs at the bottom at park too (Zach, at the rig 2026-12-15); must equal PARK_DEG in LbrImpedanceControlServer.java |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch, a snatch or a cued wrong end only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `free_move.damping_ns_per_m` | `50.0` | 3 – 200 | Damping [N s/m]. Lower values make the arm easier to move. Below about 40 N s/m, it can oscillate. |
| `free_move.deadband_n` | `2.5` | 0 – 15 | Forces below this threshold are ignored [N]. Use 0 to disable the threshold. |
| `free_move.max_speed_mps` | `0.35` | 0.02 – 0.5 | cap on how fast the arm can be moved [m/s] |
| `free_move.accel_limit_mps2` | `4.0` | 0 – 10 | the arm's speed may change at most this fast [m/s^2] (0 -> 0.3 m/s in 0.08 s) |
| `free_move.force_filter_tau_sec` | `0.03` | 0 – 0.5 | low-pass on the force reading [s]; larger = smoother, but its lag destabilises the loop |
| `free_move.trail_m` | `0.005` | 0 – 0.03 | while pushed harder than low_force_n, the equilibrium is never more than this behind the arm along the push (spring &lt;= K \* trail) [m] |
| `free_move.low_force_n` | `10.0` | 0 – 30 | below this force the damping rises toward low_force_damping_ns_per_m [N] |
| `free_move.low_force_damping_ns_per_m` | `100.0` | 40 – 300 | the damping at the threshold (deadband_n) [N s/m]; = damping_ns_per_m turns this off |
| `free_move.tare_sec` | `1.0` | 0.2 – 5 | resting force is measured this long at the start of each session, then subtracted [s] |
| `free_move.tare_tol_n` | `2.0` | 0 – 10 | a resting force this far from the run's usual one (the median of the last tares) is a hand on the apple: use the usual one instead; 0 = off [N] |
| `free_move.spring.enabled` | `false` |  | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; a time-out ends the trial (no reward) and the arm parks after force_release.snatch_after_sec, taking the apple from the hand |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: 2 choices, 3, 4, 5, 6, 7, 8.* |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.lit` | `["all"]` |  | the whole ring; all, or directions (up, right, down, left) |

</details>

<details>
<summary>All per-run settings (68)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Z lock 2500, X/Y 1000, rot 120"` | `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `experiment` | `"n_choice"` |  | N-Choice: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 118.5]` |  | start pose, joint angles A1..A7 [deg]; A7 118.5 hangs the end effector's wires at 6 o'clock, seen from the chair (Zach, at the rig 2026-12-15) |
| `move_to_start.joint_move_tolerance` | `0.03` |  | Maximum joint error at the target [rad] |
| `move_to_start.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_start.cartesian_move_tolerance` | `0.03` |  | EE within this of the target counts as physically arrived [m] |
| `move_to_start.move_to_pos_v_max` | `[40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]` | 5 – 90 | peak joint speed [deg/s] |
| `move_to_start.move_to_pos_a_max` | `2.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_start.move_to_pos_j_max` | `5.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_start.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_start.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_start.physical_arrival_timeout_sec` | `0.0` |  | Wait this long for the measured arm position to reach the target [s]. Use 0 for no timeout. |
| `move_to_park.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_park.joint_move_tolerance` | `0.15` |  | Maximum joint error at the target [rad] |
| `move_to_park.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_park.cartesian_move_tolerance` | `0.05` |  | Maximum distance from the park target at arrival [m] |
| `move_to_park.move_to_pos_v_max` | `[60.0, 60.0, 60.0, 60.0, 60.0, 60.0, 60.0]` | 5 – 90 | peak joint speed, per joint [deg/s] |
| `move_to_park.move_to_pos_a_max` | `4.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_park.move_to_pos_j_max` | `20.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from where the SmartPad app left the arm (per-run); a first move across the straight elbow is refused, not slowed |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `free_move.jacobian_damping` | `0.1` |  | damping of the Jacobian inverse: larger = steadier, but reads a push weaker and more bent |
| `free_move.tare_max_n` | `10.0` |  | a resting force above this means someone touched it: keep the previous tare [N] |
| `free_move.leash_m` | `0.03` |  | the equilibrium never runs more than this ahead of the arm (force &lt;= K \* leash) [m] |
| `free_move.smartpad_stiffness_n_per_m` | `1000.0` |  | X stiffness of the required six-axis SmartPad profile; 0 disables the check [N/m] |
| `free_move.rail_axis` | `"rays"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | the asterisk: straight rails from the start in the frontal plane (helpers/rail_shapes.py). Per-run |
| `free_move.ray_layout` | `"2"` | `2` · `3` · `4` · `5` · `6` · `7` · `8` | how many choices (Number of choices, a Task setting), 2-8, evenly spaced: even numbers start at right, odd ones straight down (helpers/rail_shapes.layout_degs). Quoted: a string. Per-run |
| `free_move.ray_rotated` | `false` |  | turn every rail by half a step, 180/n deg: 2 vertical, 3 an upside-down Y, 4 an X (helpers/rail_shapes.layout_degs). Per-run |
| `free_move.ray_junction_m` | `0.03` | 0 – 0.05 | how far out along each rail the open junction reaches [m]: inside it the hand moves freely in the plane and its curved sides lead onto the rails, so he can switch rails without coming back exactly to the start; beyond it he is held to one rail. 0 = none; no effect with 2 choices (one straight rail). Per-run |
| `free_move.ray_length_m` | `0.07` | 0.02 – 0.15 | every rail's length from the start [m]: the lowest end keeps the apple bottom at 0.90 m. Per-run |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rails bound the motion) |
| `free_move_safety.max_speed_mps` | `1.5` |  | abort if the EE moves faster than this [m/s]: about twice the fastest hand push recorded (0.79 m/s, 5 samples in a row), so a monkey pushing harder still passes |
| `free_move_safety.speed_trip_samples` | `5` |  | consecutive over-speed samples needed to trip (filters single-sample noise) |
| `free_move_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `free_move_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `free_move_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `tare_calibration.enabled` | `true` |  | false = measure it in each trial's quiet window instead (checked with free_move.tare_tol_n) |
| `tare_calibration.source` | `"saved"` | `saved` · `saved_or_here` · `here` | saved = the newest Calibrate for this start pose and stiffness profile, and refuse to start without one; saved_or_here = else calibrate at Start; here = always calibrate at Start |
| `tare_calibration.max_age_h` | `12.0` | 0.1 – 24 | a saved calibration counts for this long after it was measured: one per work day [h] |
| `tare_calibration.hold_sec` | `4.0` | 1 – 30 | how long the arm holds at the start pose, untouched [s] |
| `tare_calibration.settle_sec` | `1.0` | 0 – 10 | the first part of the hold, while the arm settles, is not used [s] |
| `tare_calibration.steady_n` | `1.5` | 0.3 – 10 | every 0.25 s of the reading must stay this close to its mean, else it was touched: pause, Resume redoes it [N] |
| `tare_calibration.wait_for_resume` | `true` |  | after a calibration at Start: true = hold at park until Resume (bring the monkey in first); false = start the first trial at once |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |
| `ring_cue.led0_deg` | `266.5` | -360 – 360 | the ring map, seen from the chair at the start pose: the angle of pixel 0's leading edge, where the pixel numbers start (0 = his right, 90 = up; helpers/ring_map.py; docs/tasks/cued-reaches.md, "The rails and the ring"); 150 at A7 2, turned +116.5 with A7 to 118.5 |
| `ring_cue.clockwise` | `true` |  | the ring map: true when the pixel numbers run clockwise as he sees the ring |
| `ring_cue.arc_deg` | `90.0` | 6 – 180 | the ring map: how wide a direction's arc is, centred on its direction [deg] (90 = a quarter of the ring; 6-180) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `n_options`: how many directions there were to choose from
- `rotated`: 1 = the rails were turned by half a step (free_move.ray_rotated, per run), 0 = not, blank = not recorded
- `choice`: the direction chosen (the rail whose end was reached), blank if none
- `rewarded`: 1 = the choice paid, 0 = it did not, blank = no choice
- `p_chosen`: the chosen direction's reward probability, before the choice
- `best`: the direction(s) with the highest probability before the choice (\| between ties)
- `chose_best`: 1 = chose a best direction, 0 = not, blank = no choice
- `p_values`: every direction's probability before the choice (direction=p; ...)

**sessions.csv**

- `reward_rate`: choices that paid, of all choices [%]
- `pct_switch`: choices of a different direction from the one before [%]
- `choice_counts`: choices per direction (direction=n; ...)

</details>
<!-- END GENERATED: reference -->
