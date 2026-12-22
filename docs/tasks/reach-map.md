# Reach Map

Measure reach in each direction and save the results to the monkey’s profile.

**Status:** Built. In `main` with tests and demo mode (checked with a synthetic run); its rig checks are still to do (2026-12-04).

## At a glance

- **What it measures:** how far this monkey reaches from the start in each direction of the plane facing him. The map sets his profile's reach, which sets the rail ends of the rail tasks, instead of guessing and adjusting.
- **One trial** is one free-movement **session**, by default until **Stop**: he moves the arm left, right, up and down in the frontal plane (no movement toward or away from him), inside a box.
- **Juice:** on **Long moves**, every movement of at least `long_move.min_m` (6 cm), as it ends. On **New best**, a movement that goes farther in its direction than any before it this run.
- **Variants:** two tabs, **Long moves** (start here) and **New best**, switchable during a run (from the next session).
- **Where it sits:** in the monkey's profile, not the task menu: **Profile…**, then **Run the Reach Map…** in its Reach section, which selects it; **Start** runs it. It measures the monkey rather than training him, once or twice per animal (he sits in the same place every day), after Free Move and before the rail tasks.
- **Arm:** the free-move node at the vertical tasks' start (5 cm below the maze start, the middle of the arm's vertical span), `free_move.rail_axis: frontal`, its own box. SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile the dashboard allows for this task), damping 0.7, elbow 30, park elbow positive.
- **Unusual:** the Run pane is the map. **Save** writes the reach to the profile of the monkey recorded in the run, and only to his.

The admittance, the pre-task calibration and the feel are Free Move's: see [Free Move](free-move.md#the-pre-task-calibration).

## The trial

A trial is one session. A "trial" row in `trials.csv` is one session; with `session_sec` 0 a run is usually one session, cut short by **Stop** (or by **Pause**, after which **Resume** starts the next).

1. **Once per run:** the first move to park. The tare comes from the last **Calibrate** at this task's start pose ([the tare calibration](free-move.md#the-pre-task-calibration)), so the monkey can already be in. The SmartPad app hands over at this task's park (elbow positive, the **Park pose** dialog); if the arm's elbow bends the other way or is near straight, the first move is refused (**First move refused**): **Stop**, restart the app with Reach Map selected, **Start** ([Free Move, The trial](free-move.md#the-trial)).
2. **Park, then the start** (`trial_start`, `at_start`, `fixture_active`), and the guarded quiet window (`quiet_window_sec`, 0.5 s; root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the session as `early_touch` (the early-touch tone, 220 Hz, and yellow flashes). The window needs valid readings and can stall, as in [Free Move](free-move.md#the-trial).
3. **The go cue:** the whole ring green (`cue_preview`), the go tone (1500 Hz, 0.8 s; `cue_go`), then `armed`; the green stays lit until the arm has moved 1 cm (`cue_off`; `ring_cue.off_at: move`, as in every task but Foraging).
4. **The session.** He moves the arm in the frontal plane, inside the box. Each movement (rest to rest, counted once it has gone `long_move.confirm_m`, 2 cm) is logged: `move_start`, `move_end`.
   - **Long moves:** a movement of at least `long_move.min_m` pays as it ends (`long_move`).
   - **New best:** a movement pays when its farthest point from the start beats its direction's best this run by `reach_map.margin_m` (1 cm), and is at least `reach_map.min_m` (3 cm) from the start (`new_best`, argument `deg=..;reach=..;prev=..`). The plane is split into `reach_map.sectors` directions (12, every 30°).

   Either reward is the reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white for 1 s, at least `long_move.min_gap_sec` (1 s) apart. Rewards never overlap: one earned while the last is still being given has its tone and white ring at once, and its pulses follow when the valve is free. The bests last the whole run (a new session keeps them), so on **New best** the rewards thin out as the edges stop moving.
5. **No movement** of more than `quiet_gate.move_m` (3 cm) within `response_timeout_sec` (30 s) of the go ends the session as `response_timeout`, in silence, and the arm parks at once, with no hold.
6. **The end.** **Stop** or **Pause** ends the session at once and parks; **Stop** also cancels reward pulses not yet sent, **Pause** lets them finish. With `session_sec` above 0, the session ends as `session_end` (no juice in this task, so no tone and the ring dark): the arm holds `force_release.snatch_after_sec` (0.5 s; `snatch_wait`), then parks at the quick-retreat speed, taking the apple from his hand (`snatch`), and the next session starts.

## Outcomes and reward

The rewards come during the session (events `long_move` or `new_best`); the session's end never pays.

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `session_end` | `session_sec` (if above 0) runs out | No | Silent; ring dark; 0.5 s hold, then the snatch | Success |
| `response_timeout` | Arm not moved more than `quiet_gate.move_m` within `response_timeout_sec` of the go | No | Silent; ring dark; parks at once, no hold | Failure |
| `early_touch` | Hand on the apple in the quiet window | No | Early-touch tone (220 Hz); yellow flashes; quick park | Failure |
| `smartpad_mismatch`, `go_cue_failed` | As in [Free Move](free-move.md#outcomes-and-reward), with "Z lock 2500, X/Y 1000, rot 120" | No | | Aborted |
| `safety_trip`, `arm_lost` | A safety limit or [the arm lost](../../README.md#arm-lost) | No | | Aborted |
| `stop_requested`, `paused` | **Stop** or **Pause** | No | | Completed once the session had its go cue; before it, the operator's |

A run that ends with **Stop** is usually one session marked `stop_requested`. Since that is how a session with `session_sec` 0 ends, it counts as a completed session (Zach, 2026-12-07): its reaches and rewards are in the end-of-run summary, `sessions.csv` and the Run view. In `trials.csv` its outcome stays `stop_requested`.

## Variants

| Tab | `long_move.reward` | A movement pays when | Use it |
|---|---|---|---|
| **Long moves** (default) | `each_move` | It is at least `long_move.min_m` long (and `min_straightness`, if set) | First, while he learns the arm in this plane |
| **New best** | `new_best` | Its farthest point beats its direction's best this run by `reach_map.margin_m` | To push him to the edge of his reach; switch back to **Long moves** when the rewards thin out, then return |

The tab is live but applies from the next session. With `session_sec` 0 the session in progress runs on, so to switch: **Pause**, click the tab, **Resume**. The bests survive the pause. **New best** exists only in this task.

## Settings to know

**Before the first session**

- The monkey's profile must be selected (not `test`): the map can be saved only to the monkey recorded in the run.
- The feel comes from his profile ([Free Move, the feel](free-move.md#the-feel)): tune it in Free Move first.
- The SmartPad: the dashboard sends "Z lock 2500, X/Y 1000, rot 120" and the elbow-positive park; the Per-run tab offers only that profile ([Free Move, The SmartPad](free-move.md#the-smartpad)).

**During the run, on the Task tab**

- **Shortest rewarded move** (`long_move.min_m`, 0.06 m) and **Min time between rewards** (`long_move.min_gap_sec`): the **Long moves** reward.
- **Minimum improvement for a new best** (`reach_map.margin_m`, 0.01 m) and **Minimum reach to include** (`reach_map.min_m`, 0.03 m): the **New best** reward. A larger margin thins the rewards out sooner.
- **Comfortable reach percentile** (`reach_map.percentile`, 80): how the map turns his movements into a reach. The 80th percentile is how far he goes on most reaches that way, not his longest lunge. Changing `reach_map.sectors` starts the bests over.

All of these apply from the next session (see Variants). The box is per-run and set in the YAML: the **custom** preset, ±0.18 m sideways, 8 cm down and 6 cm up from this start (X is held by the plane).

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move, so he handles the arm and the feel is in his profile.
2. **Long moves** until he moves in every direction, then **New best**, back to **Long moves** when the rewards thin out, and **New best** again.
3. **Enough data:** the map needs at least 5 outward movements in a direction before it gives a reach there. The **Directions** tile shows how many directions have that.
4. **Then:** save the reach and go on to Cued Reaches, whose rail ends now fit him.

Run it once or twice per animal.

## Before the first session

Do these without a monkey, from `kuka test`, with a hand on the E-stop:

- [ ] **The handover.** With Reach Map selected, start the SmartPad app (chair empty): **Park pose** reads "Elbow positive", and the first move is short, with no drop ([Free Move](free-move.md#before-the-first-session)).
- [ ] **Start check.** The box passes the posture and floor checks from this start.
- [ ] **The calibration** at this start pose, as in [Free Move](free-move.md#before-the-first-session).
- [ ] **The plane.** Pushing toward or away from the chair moves nothing; left, right, up and down move freely, and the box's faces are soft walls.
- [ ] **New best.** It pays as the hand pushes out in a direction and stops paying once that direction's edge is reached (the log lists the bests per direction). Each reward plays the 800 Hz tone with the white ring for 1 s.
- [ ] **Timed session.** With `session_sec` 60: at the end the ring stays dark and silent, the arm holds 0.5 s, then parks at the quick-retreat speed whether or not the hand lets go.
- [ ] **The map.** Its points line up with the live view (**Arm** in the trial card), +Y to the subject's right.
- [ ] **Save.** Run under a practice monkey ID that has a profile (not `test`, which has none): the proposed values save, and a rail task then starts with those rail ends.

## Running a session

- **At Start**, the calibration runs; keep hands off. Then bring the monkey in and press **Resume**. If the SmartPad app holds other settings, **Start** first waits for **Use** on the SmartPad. **First move refused** (an older app, or one the dashboard cannot hear): **Stop**, restart it with Reach Map selected, **Start**.
- **The Run pane is the map,** read from the run's trajectory files as they are written and refreshed about every 5 s: where the hand went, the farthest point of each outward movement, the comfortable reach (the percentile) and the farthest reach per direction, and the box. Tiles: **Monkey**, **Movements**, **Mapped** (minutes), **Directions** (with at least 5 movements).
- **Arm-limited:** a direction whose comfortable reach is within 1 cm of the box is flagged: the arm, not the monkey, stopped him, and he would have gone farther. Such a value is unticked by default.
- **Save.** The table compares his current profile with the proposed reach for **Left**, **Right**, **Down** and **Up** (the comfortable reach of the right, up, left and down directions). Tick the values to keep and press **Save selected values to ...'s profile**. Each value must be 0.01 to 0.30 m. The profile keeps a record of the map it came from; the rail tasks use the values from their next run.
- **Left and right** are measured at this start, about 5 cm below the horizontal tasks' rail, where there is more room sideways; a few cm of height changes the sideways reach little. The note under the table says how the height difference was found.
- **Pause**, not **Stop**, to switch tabs or apply a change: the run and its bests carry on.

No problems recorded yet; this task has not been run on the rig.

## Data

One trial file per session, recorded from `trial_start` at park to the end of the park move.

**Events:** as Free Move's **Long moves** ([Free Move, Data](free-move.md#data)), plus `new_best` with `deg=..;reach=..;prev=..` (the direction, its new best and the previous one, m). A timed session's end is followed by `snatch_wait`, `snatch` (before 2026-12-04, `release_wait`, `released`).

**Trajectory columns:** `eq_dx`, `eq_dy`, `eq_dz`, `f_adm_x`, `f_adm_y`, `f_adm_z`, as in Free Move. The map is computed from the trajectory files (`robot_trajectory_*.csv`) from `armed` on.

**Learning measure:** none; the result is the map. `movements.csv` has one row per movement, with `reach_m` and `direction_deg` for each rewarded **New best**. The profile keeps a record of the map it was saved from (`reach_map` in the profile file, `reach_map_run` in its change log). The columns are listed in the reference below.

## Code

- [`helpers/reach_map.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/reach_map.py): the directions, the **New best** tracker, the comfortable reach and the four profile values (no ROS; tested in [`test_reach_map.py`](../../sinthlab_bringup/test/test_reach_map.py)).
- [`actions/long_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/long_move.py): the movements and both rewards on the arm.
- [`experiment_ctrl_gui/reach_view.py`](../../experiment_ctrl_gui/reach_view.py): the map on the dashboard, from the run's files.
- [`experiment_ctrl_gui/profiles.py`](../../experiment_ctrl_gui/profiles.py): the profile's reach and how it sets the rail ends.
- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py) and [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the session and the frontal plane.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `LongMoveTables`: the table columns.

## Open questions and history

- 2026-12-21 (Zach): rewards for movements never overlap. Movements can end `long_move.min_gap_sec` apart, so a burst of several pulses could run into the next reward; now the later one waits for it, as in Foraging.
- 2026-12-11 (Zach, 2026-12-07): the go cue stays lit until the reach starts, in every task but Foraging (`ring_cue.off_at: move`, now a standard cue: fixed, and checked by CI in every task YAML), so a monkey who looked away still sees it and green comes to mean go. It used to go dark at the go tone here.
- 2026-12-05 (Zach): the top bar reads as the steps of a session (Monkey, Set-up, Task, Reward), and the Reach Map moves from the task menu into the monkey's profile (**Profile…**): it is run once or twice per animal, not every day.
- 2026-12-05 (Zach): the apple's force sensor is recorded in every task (`end_effector.fsr_rate_hz` 100), ready for when it is installed.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#25, Zach): no session waits for release; a timed session's end holds 0.5 s, then the snatch (`snatch_wait`, `snatch`).
- 2026-12-04 (#37, Zach): the standard cues. Each reward plays the 800 Hz, 0.8 s reward tone (it was 1800 Hz, 0.3 s) with the white ring, only when the reward is given; the unpaid session end has no tone (it played the 800 Hz end tone).
- 2026-12-04 (#30): the calibration and the quiet window need valid, fresh readings ([Free Move](free-move.md#the-pre-task-calibration)).
- 2026-12-04 (#39, #32): the SmartPad app hands over at this task's elbow-positive park, and a first move from the other side is refused; the dashboard holds the task to the Z-lock profile.
- 2026-12-04 (#33): the run's folder is found by its Start id, so the map reads this run's files and the profile copy goes to this run; between runs, the view shows the dashboard's own last run of the task, else the selected monkey's run that started last.
- 2026-12-04 (#34): **Stop** cancels reward pulses not yet sent; **Pause** does not.
- 2026-12-03: page written.
- 2026-11-25: the pre-task calibration of the tare, in every free-move task.
- 2026-11-23: built (Zach), with the monkey profiles: Free Move in the frontal plane from the vertical tasks' start, **Long moves** or **New best**, the comfortable reach as the 80th percentile.
- Open (Zach): the dashboard README says both tabs can be selected during a run, but a tab click applies only from the next session; with the default `session_sec` 0 that needs **Pause** and **Resume**. Should `long_move.reward` apply within a session here?
- Open (Zach): the box reaches 6 cm up, but the default vertical rail runs 7 cm up. Up will usually read as arm-limited, and a saved up reach can be no more than about 6 cm.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run. In this task a trial is a whole session, so a change applies from the next session: with an untimed session (`session_sec` 0), only after **Pause** and **Resume**; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `reach_map`

| | |
|---|---|
| Dashboard | Monkey › Profile… › Reach Map |
| Tabs | **Long moves** · New best (default in bold). They set `long_move.reward`, live: clicking a tab during a run switches from the next session. |
| Parameter file | [`reach_map.yaml`](../../sinthlab_bringup/config/reach_map.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=reach_map` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 59 live, 71 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Shortest rewarded move [m] | `long_move.min_m` | `0.06` | 0.02 – 0.4 | Live | Long moves: shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves, New best.* |
| Min time between rewards [s] | `long_move.min_gap_sec` | `1.0` | 0 – 30 | Live | at least this long between two rewards [s] *Only in: Long moves, New best.* |
| Minimum improvement for a new best [m] | `reach_map.margin_m` | `0.01` | 0 – 0.05 | Live | a new best must beat the direction's last best by at least this [m] |
| Minimum reach to include [m] | `reach_map.min_m` | `0.03` | 0 – 0.1 | Live | reaches closer than this to the start never count [m] |
| Comfortable reach percentile | `reach_map.percentile` | `80.0` | 50 – 100 | Live | dashboard: a direction's reach = this percentile of its movements' reaches (comfortable reach) [%] |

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
<summary>All live settings (59)</summary>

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| `long_move.min_m` | `0.06` | 0.02 – 0.4 | Long moves: shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves, New best.* |
| `long_move.min_straightness` | `0.0` | 0 – 1 | 0-1: that distance over the path actually travelled must be at least this; 0 = not checked *Only in: Long moves, New best.* |
| `long_move.min_gap_sec` | `1.0` | 0 – 30 | at least this long between two rewards [s] *Only in: Long moves, New best.* |
| `long_move.start_speed_mps` | `0.03` | 0.01 – 0.3 | a movement starts when the arm moves faster than this [m/s] *Only in: Long moves, New best.* |
| `long_move.stop_speed_mps` | `0.02` | 0.005 – 0.3 | ...and ends once it has been slower than this for stop_sec [m/s]; &lt;= start_speed_mps *Only in: Long moves, New best.* |
| `long_move.stop_sec` | `0.3` | 0.05 – 2 | how long the arm must be slow for a movement to end [s] *Only in: Long moves, New best.* |
| `long_move.confirm_m` | `0.02` | 0.005 – 0.1 | a movement counts (event move_start) once it has gone this far from where it started [m] *Only in: Long moves, New best.* |
| `reach_map.sectors` | `12` | 4 – 36 | directions, a multiple of 4 so right, up, left and down each have their own |
| `reach_map.margin_m` | `0.01` | 0 – 0.05 | a new best must beat the direction's last best by at least this [m] |
| `reach_map.min_m` | `0.03` | 0 – 0.1 | reaches closer than this to the start never count [m] |
| `reach_map.percentile` | `80.0` | 50 – 100 | dashboard: a direction's reach = this percentile of its movements' reaches (comfortable reach) [%] |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5]` |  | park pose A1..A7 [deg] (live: first used at the next park); A7 the same as the start's, so the cable hangs at the bottom at park too (Zach, at the rig 2026-12-15); must equal PARK_DEG in LbrImpedanceControlServer.java |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | the arm not moved more than quiet_gate.move_m within this long after the go cue -> the session ends (event response_timeout), park [s] |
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
<summary>All per-run settings (71)</summary>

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
| `experiment` | `"reach_map"` |  | the same node as Free Move and the rail tasks, set by this YAML |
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
| `free_move.rail_axis` | `"frontal"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | frontal = free in the plane facing the monkey (base Y and Z); fixed in this task |
| `free_move.box.preset` | `"custom"` | `standard` · `more_x` · `most_x` · `centred` · `custom` | standard \| more_x \| most_x \| centred \| custom (the six values below) |
| `free_move.box.x_min_m` | `-0.05` |  | (custom) back: how far toward -X from the start [m], &lt;= 0 |
| `free_move.box.x_max_m` | `0.03` |  | (custom) forward: how far toward +X, toward the subject, from the start [m], >= 0 |
| `free_move.box.y_min_m` | `-0.18` |  | (custom) how far toward -Y from the start [m], &lt;= 0 |
| `free_move.box.y_max_m` | `0.18` |  | (custom) how far toward +Y from the start [m], >= 0 |
| `free_move.box.z_min_m` | `-0.08` |  | (custom) down: how far below the start [m], &lt;= 0 |
| `free_move.box.z_max_m` | `0.06` |  | (custom) up: how far above the start [m], >= 0 |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.32` |  | abort if the EE is dragged this far from the start: 12 cm past this box's farthest corner, against the spring (~120 N at 1000 N/m) [m] |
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

- `min_m`: shortest rewarded movement in force [m] (Long moves)
- `n_movements`: movements (rest to rest, each at least confirm_m)
- `n_long_moves`: movements rewarded (Long moves or New best)
- `n_new_best`: of them, Reach Map New-best rewards
- `mean_length_m`: mean movement length [m]
- `max_length_m`: longest movement [m]

**sessions.csv**

- `longest_move_m`: the longest movement of the run [m]
- `n_movements`: movements in the run
- `n_long_moves`: rewarded movements

**movements.csv**

- `movement`: movement number in the trial
- `t_confirmed`: when it had gone confirm_m (event move_start) [Unix s]
- `t_end`: when it ended (event move_end) [Unix s]
- `length_m`: straight-line distance, where it started to where it ended [m]
- `straightness`: length over the path travelled (1 = straight)
- `duration_s`: speed onset to end [s]
- `peak_speed_mps`: peak speed [m/s]
- `rewarded`: 1 = earned the reward (event long_move, or new_best in the Reach Map)
- `reach_m`: Reach Map, New best: how far from the start it got, in its direction [m] (rewarded ones only)
- `direction_deg`: Reach Map, New best: its direction, 0 = right, 90 = up [deg] (rewarded ones only)

</details>
<!-- END GENERATED: reference -->
