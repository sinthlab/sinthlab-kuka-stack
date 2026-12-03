# Free Move

Move freely within the workspace. Reward the session or individual movements.

**Status:** To confirm. The admittance was tuned on the rig by hand (recordings of 2026-10-26); the **Long moves** tab and the pre-task calibration still have rig checks to do (2026-12-03).

## At a glance

- **What he learns:** to hold the apple and move the arm. It goes wherever he pushes it and stays wherever he lets go. There is no goal and no cue to follow.
- **One trial** is one free-movement **session**: after the go tone he moves the arm anywhere inside a box around the start, for **Session length** (`session_sec`) or until **Stop**.
- **Juice:** on **Session**, once, when a timed session runs its full `session_sec`. On **Long moves**, for every movement of at least **Shortest rewarded move** (`long_move.min_m`, 0.10 m), as it ends. With `session_sec` 0 (the default) on **Session**, he gets no juice at all, on purpose: an untimed session gets him used to handling the arm without a trial structure (Zach, 2026-12-03).
- **Variants:** two tabs, **Session** and **Long moves**, switchable during a run (from the next session).
- **Where it sits:** the first pre-training task. It leads to Restricted Move, the Reach Map and Cued Reaches. The feel tuned here is saved to the monkey's profile and used by every free-move task.
- **Arm:** the free-move node at the maze start (end effector about (0.38, 0.01, 1.03) m, tool along +X toward him), in the `standard` box (8 × 36 × 13 cm). SmartPad "Uniform 1000", damping 0.7, elbow 30.
- **Unusual:** the feel is set on the dashboard (the monkey's profile), not on the SmartPad. At **Start** the arm measures its force reading at the start pose before the monkey is brought in: keep hands off the apple until it says **Calibrated**.

This page also describes what every free-move task shares: [the pre-task calibration](#the-pre-task-calibration), [the feel](#the-feel), [the box](#the-box) and [the monkey's profile](#the-monkeys-profile). How the free-move node works (the admittance, where the force comes from, the guards) is in the root README, [The free-move node](../../README.md#68-the-free-move-node-admittance-in-a-box).

## The trial

A trial is one session. A "trial" row in `trials.csv` is one session, from the wait at park to the next park.

1. **The first move and the calibration (once per run).** The arm moves slowly to park, then runs the [pre-task calibration](#the-pre-task-calibration) and holds at park: bring the monkey in, then press **Resume**.
2. **Park, then the start.** Event `trial_start`. The arm waits at park for `move_to_park.hold_sec` (2 s), moves to the start pose (`at_start`) and switches to the CLIK (`fixture_active`). It holds still.
3. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s; guarded, see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the session as `early_touch`: low tone, yellow flashes, no juice, a quick park and a penalty wait.
4. **The go cue.** The whole ring lights green for 0.3 s (`cue_preview`), then goes dark with the go tone (1500 Hz, 0.8 s; `cue_go`). From `armed` the arm follows his hand. With `ring_cue.off_at: move` the green stays on until he has moved the arm 1 cm (`cue_off`); with `end`, until the session ends.
5. **The session.** He moves the arm anywhere in [the box](#the-box). On **Long moves**, every movement of at least `long_move.min_m` earns the reward pulse, the reward tone (1800 Hz) and the whole ring white for 1 s as it ends (`long_move`). Each movement is logged (`move_start`, `move_end`).
6. **No movement.** If he has not moved the arm more than `quiet_gate.move_m` (3 cm) from where it was at the go within `response_timeout_sec` (30 s), the session ends as `response_timeout`, in silence, and the arm parks at once ([The response time-out](../../README.md#the-response-time-out--no-response-no-reward)). Once he has moved it, the session runs on.
7. **The end.** With `session_sec` above 0, the session ends as `session_end` when it runs out. The arm holds where it is. On **Session** the reward pulse fires and the whole ring turns white. The arm waits until he lets go (`release_wait`, `released`: under 3 N for 1 s), the ring goes dark, the end tone (800 Hz) plays as the arm leaves, and it parks. With `session_sec` 0 the session runs until **Pause** or **Stop**.
8. **The next session** starts at park, from step 2.

**Pause** and **Stop** end the session at once, with no cue and no release wait, and park the arm (root README, [Running an experiment](../../README.md#running-an-experiment)).

### The pre-task calibration

Every free-move task subtracts a resting force (the tare) from the arm's force reading. At **Start**, before the monkey is there, the arm goes to the start pose and holds there untouched for `tare_calibration.hold_sec` (4 s). The mean reading after `settle_sec` (1 s) is the tare, and the resting sag, for the whole run. It must be the start pose, not park: the error in the reading depends on the arm's posture.

- The reading must be steady (every 0.25 s within `tare_calibration.steady_n`, 1.5 N, of the mean) and under `free_move.tare_max_n` (10 N). If not, the run pauses at park ("Calibration failed"); keep clear and press **Resume** to redo it.
- Once done, the run pauses at park ("Calibrated, waiting") until **Resume** (`tare_calibration.wait_for_resume`). So **Start** can be pressed before the monkey arrives.
- **Pause** during the calibration parks the arm, and **Resume** redoes it.
- Each session still measures the reading in its quiet window and records how far it was from the calibration (`tare.off_n`, `hand_likely` in the sidecar): a record of early grabs, never used for the tare.
- A run has one calibration. To redo it (a long run in which the arm has warmed up), **Stop**, then **Start** again without the monkey.

With `tare_calibration.enabled: false`, each session's quiet window measures the tare instead, checked against the median of the run's last 9 (`free_move.tare_tol_n`, 2 N): a hand resting on the apple would otherwise become the "zero", and the arm would creep off when he lets go.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `session_end` | `session_sec` runs out | **Session**: yes. **Long moves**: no (it paid during the session) | **Session**: whole ring white until he lets go. End tone as the arm leaves | Success |
| `response_timeout` | Arm not moved more than `quiet_gate.move_m` within `response_timeout_sec` of the go | No | Silent; ring dark; parks at once | Failure |
| `early_touch` | Hand on the apple in the quiet window or the go cue's preview | No | Low tone; yellow flashes | Failure |
| `smartpad_mismatch` | The SmartPad app reports a stiffness other than "Uniform 1000" at the end of the quiet window | No | No go cue; the arm parks and the run holds until **Stop** | Aborted |
| `go_cue_failed` | The ring or the speaker did not confirm the go cue | No | The arm stays at the start; press **Stop** | Aborted |
| `safety_trip`, `stop_requested`, `paused` | A safety limit, **Stop** or **Pause** | No | | Aborted |

On **Long moves** the rewards come during the session: the event `long_move` (its length) with the reward pulse, the reward tone and the whole ring white for 1 s. A movement pays if it is at least `long_move.min_m` long, at least `long_move.min_straightness` straight (0 = not checked) and at least `long_move.min_gap_sec` (1 s) after the last reward. `n_rewards` in `trials.csv` counts them; `success` counts only how the session ended.

## Variants

| Tab | `long_move.reward` | Juice | Use it |
|---|---|---|---|
| **Session** (default) | `session` | Once per timed session, at its end | First sessions: handling the arm. Set `session_sec` above 0 |
| **Long moves** | `each_move` | Each movement of at least `long_move.min_m`, as it ends | Once he moves the arm: builds toward the maze's long movements. Raise `min_m` as he learns |

The tab is live: clicking it during a run applies from the next session. With `session_sec` 0 the session in progress runs until **Pause** or **Stop**, so the change waits: **Pause**, click the tab, **Resume**. Movements are segmented and logged only on **Long moves**.

A movement runs from one rest to the next. It starts when the arm moves faster than `long_move.start_speed_mps` (0.03 m/s), counts once it has gone `long_move.confirm_m` (2 cm) from where it rested, so a resting hand's bob of about 7 mm never does, and ends once the arm has been slower than `stop_speed_mps` (0.02 m/s) for `stop_sec` (0.3 s). Its length is the straight-line distance from where it started to where it ended; its straightness is that length over the path travelled.

## Settings to know

### The feel

The feel comes from the monkey's profile and is live in every free-move task. ROS moves the cabinet spring's equilibrium at a speed of force / damping, and the spring pulls the arm after it. Details in the root README, [The free-move node](../../README.md#68-the-free-move-node-admittance-in-a-box).

- `free_move.damping_ns_per_m` (**Damping**, 50 N s/m): the only resistance; lower is lighter. **Not below about 40:** the loop through his hand has about 170 ms of delay, and at 30 the arm moved in stop-go bursts, at 20 it trembled. At 50, 5 N moves the arm about 0.1 m/s.
- `free_move.deadband_n` (**Force threshold**, 2.5 N): a force below it moves nothing. Raise it if the arm creeps or oscillates when nobody touches it; lower it for a lighter start.
- `free_move.max_speed_mps` (**Top speed**, 0.35 m/s) and `free_move.accel_limit_mps2` (**Acceleration limit**, 4 m/s²): lower acceleration is smoother but laggier; around 1.5 m/s² the arm rocks against the hand.
- `free_move.low_force_n` (**Light-push range**, 10 N) and `free_move.low_force_damping_ns_per_m` (**Light-push damping**, 100 N s/m): extra damping for light forces, so a resting hand does not make the arm bob. Set the two dampings equal to turn it off.
- `free_move.jacobian_damping` (0.1, per-run): leave it. If the arm oscillates around the elbow, mostly in Z, first re-determine the tool's load data (root README, [Tool Load Data](../../README.md#tool-load-data-payload-calibration)), then raise `deadband_n`.

### The box

The equilibrium never leaves a box around the start, a soft wall like the floor: pushing past a face only stretches the cabinet spring (10 N per cm). The bounds are offsets from the start, base frame (X toward him, Y sideways, Z up), chosen per run with `free_move.box.preset`:

| `box.preset` | X back / forward | Y | Z down / up | Size |
|---|---|---|---|---|
| `standard` (default) | −0.05 / +0.03 | ±0.18 | −0.12 / +0.01 | 8 × 36 × 13 cm |
| `more_x` | −0.08 / +0.06 | ±0.14 | −0.08 / +0.01 | 14 × 28 × 9 cm |
| `most_x` | −0.10 / +0.08 | ±0.10 | −0.04 / 0 | 18 × 20 × 4 cm |
| `centred` | ±0.04 | ±0.12 | ±0.02 | 8 × 24 × 4 cm |
| `custom` | `box.x_min_m` / `x_max_m` | `box.y_min_m` / `y_max_m` | `box.z_min_m` / `z_max_m` | each min ≤ 0 ≤ max |

The arm reaches only about 3 cm up from this start but 12 cm down, so most of the box is below the start, and a longer X costs Y or Z. The dashboard checks the box against the start pose at every edit and at **Start**, and the node checks it again at start-up: a box that would bend the elbow (A4) under 30°, come within 10° of a joint limit or near a singular posture is refused, naming the point (root README, [Guards](../../README.md#guards)). Keep the area around the box clear.

### The monkey's profile

The feel, the pacing (quiet window and its guard, time to respond) and the reward belong to the monkey, not the task: one profile per monkey, applied to every task on the free-move node (all but Apple Pluck, Restricted Plane and the fixed-rails Maze). Tune the feel here during a run, then **Save to profile**: the next run of any free-move task starts with it. A running task keeps the profile it started with. Each save bumps the profile's version; the run's parameter file names it, and the recording folder gets `subject_profile.yaml`. The `test` subject has no profile and uses the YAML. Details in the dashboard README, [Monkey profiles](../../experiment_ctrl_gui/README.md#monkey-profiles).

### When to change what

**Before the first session**

- The feel: start from the defaults and tune it with the monkey, then save it to his profile.
- `free_move.box.preset`: `standard` unless he needs more depth (`more_x`, `most_x`).

**Between sessions, as he learns**

- **Session length** (`session_sec`): 0 (the default) for an untimed, unrewarded session on **Session**; above 0 to pay at the end of each timed session. A timed session also gives live changes a session boundary to apply at.
- **Shortest rewarded move** (`long_move.min_m`, **Long moves**): raise it as he learns. Too high and the rewards stop.
- `quiet_window_sec`, or the staircase `quiet_ramp.*`: lengthen the wait as he learns to hold still.

**Live, during a run**

Everything above except the box. Live changes apply from the next session, never within one.

## Training

Suggested; not yet tried with a monkey.

1. **Prerequisites:** none. This is the first task with the arm.
2. **Session,** untimed and unrewarded: free handling to get him used to the arm, the damping lowered as he gets confident (not below about 40).
3. **Long moves,** once he moves the arm: start at `min_m` 0.10 m and raise it live as his movements lengthen. `movements.csv` shows the lengths.
4. **Then:** the Reach Map, to set his profile's reach, and Restricted Move or Cued Reaches on a rail: the horizontal rail, then the vertical rail, then the [Maze](maze.md).

No criterion for moving on has been set. If he rests his hand on the apple without moving it, the session ends at `response_timeout_sec`; if early touches pile up, shorten `quiet_window_sec` or relax the guard in his profile.

## Before the first session

Do these without a monkey, from `kuka test`, with a hand on the E-stop:

- [ ] **Sign check (T1).** With `free_move.debug_log_enabled` on (per-run), push the tool gently sideways: the arm must move with the push. If it moves against it, stop at once: the force frame is wrong.
- [ ] **No creep.** Leave the arm untouched for 10 s: it must not move. Then move it around the space he will use and tune `damping_ns_per_m` and `deadband_n` live.
- [ ] **The box.** **Start** passes the box check (the log names the box in metres from the start). Pushing past a face is a soft wall, and the arm comes away from it at once.
- [ ] **The calibration.** At **Start** the arm goes to the start pose, holds about 4 s and parks; the dashboard says **Calibrated, waiting**, and **Resume** starts session 1. Touching the apple during the hold fails it and pauses; **Resume** redoes it. If an untouched arm fails repeatedly, raise `tare_calibration.steady_n` or `settle_sec` (the log line "Pre-task calibration done: tare ... (steady within X N)" gives the real spread).
- [ ] **Drift.** Over several sessions, the arm stays where it is let go. If it creeps, turn on the debug log, push the arm by hand to a few points, let go and read the force at rest: a reading that changes with position is the cause, not the tare.
- [ ] **Timed session.** With `session_sec` 60: at the end the ring turns white and the pulse fires, the arm holds until let go, the end tone plays as it leaves, and the next session starts.
- [ ] **Long moves.** With the debug log on, make a few long and short pushes: the log reports one movement per push with about the right length ("Long move n ... reward" or "Movement x cm ... no reward"). A hand resting on the apple reports none. The reward lands as the movement ends.
- [ ] **Pause and Resume** mid-session: the arm parks and holds; **Resume** starts the next session; the cut-short one is marked `paused`.
- [ ] **The profile.** Create a profile for the first monkey, tune the feel here, **Save to profile**, and confirm another free-move task starts with it: the run file header names the profile version, and the recording folder has `subject_profile.yaml`.

## Running a session

- **At Start**, the calibration runs; keep hands off. Then bring the monkey in and press **Resume**.
- **The Run pane** shows **Experiment time** (from session 1), **Sessions**, **Rewards**, **Juice**, **Session length** (median of the last 10), **Misses** (no response or early touch) and the **Mode** (the tab).
- **Watch the arm.** Stop-go bursts or trembling: the damping is too low. Creep when nobody touches it: raise `deadband_n`, or check the tare lines in the log. Bobbing under a resting hand: raise `low_force_damping_ns_per_m`.
- **Pause**, not **Stop**, for a break or to apply a change during an untimed session: the run, its calibration and the SmartPad app keep going.

Problems seen so far: damping 30 rang and 20 trembled, and an acceleration limit of 1.5 m/s² gave stop-go bursts (recordings of 2026-10-26); hence 50 and 4 m/s². A hand resting on the apple during the tare made the arm creep off by itself once he let go (with a monkey on the horizontal rail, 2026-11-25); hence the tare check and the pre-task calibration.

## Data

One trial file per session, recorded from `trial_start` at park to the end of the park move (root README, [Pre-training](../../README.md#pre-training) under Data Collected).

**Events:** `trial_start`, `at_start`, `fixture_active`, `cue_preview`, `cue_go`, `armed`, then on **Long moves** `move_start` (a movement has gone `long_move.confirm_m`), `move_end` (argument `length=..;straightness=..;duration=..;peak_speed=..`) and `long_move` (its length) for each rewarded one; then the outcome, `trial_end`, `release_wait`, `released`.

**Trajectory columns:** `eq_dx`, `eq_dy`, `eq_dz` (the commanded equilibrium minus the start, m) and `f_adm_x`, `f_adm_y`, `f_adm_z` (the force that moved it: tared, filtered and past the threshold, N), plus the apple's force sensor (`end_effector.fsr_rate_hz`, 100 Hz).

**Sidecar:** each session has a `tare` block (the quiet-window reading, the tare used and, with the calibration, its record, `off_n` and `hand_likely`) and its `rewards`.

**Learning measure:** on **Long moves**, `movements.csv` (one row per movement: length, straightness, duration, peak speed, rewarded) and per session `n_movements`, `n_long_moves`, `mean_length_m`, `max_length_m`. The columns are listed in the reference below.

## Code

- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the session, the calibration, the outcomes (one node for every free-move task).
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the admittance, the box, the leash, the trail, the let-go glide.
- [`actions/long_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/long_move.py) and [`helpers/long_moves.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/long_moves.py): the movements and the **Long moves** reward (no ROS; tested in [`test_long_moves.py`](../../sinthlab_bringup/test/test_long_moves.py)).
- [`helpers/tare_check.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/tare_check.py): the tare check and the pre-task calibration (tested in [`test_tare_check.py`](../../sinthlab_bringup/test/test_tare_check.py)).
- [`helpers/free_move_box.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/free_move_box.py) and [`helpers/start_grid.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/start_grid.py): the box presets and the posture check.
- [`actions/safety_stop_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/safety_stop_monitor.py): the speed and distance trips (`free_move_safety.*`).
- [`experiment_ctrl_gui/profiles.py`](../../experiment_ctrl_gui/profiles.py): the monkey's profile (tested in [`test_profiles.py`](../../sinthlab_bringup/test/test_profiles.py)).
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `LongMoveTables`: the table columns.

## Open questions and history

- 2026-12-03: page written.
- 2026-12-03 (Zach): an untimed session (`session_sec` 0, the default) pays nothing, on purpose. Free Move's **Session** tab and Restricted Move are for getting him used to handling the arm, without a trial structure; the more controlled tasks (Cued Reaches, Color Rule) may take over their training role. A timed session still pays at its end.
- 2026-12-02: the dashboard sends the SmartPad app its settings; the app asks for one confirmation.
- 2026-11-25: the pre-task calibration of the tare at the start pose, in every free-move task. Before it the same day, each trial's tare checked against the run's usual one, after the arm crept with a monkey on the horizontal rail.
- 2026-11-25: quiet window 0.5 s by default, with an optional staircase (off); an early touch parks quickly with two yellow flashes.
- 2026-11-24: one reward cue in every task, the whole ring white.
- 2026-11-23: **Long moves** tab added; monkey profiles; Free Move, Restricted Move and Cued Reaches made three cards (Zach). Free Move bounded to a box (Navin Modi).
- 2026-10-26: recordings of the arm moved by hand set the damping (50 N s/m) and the acceleration limit (4 m/s²).
- 2026-10-13: the hand's force computed from the joint torques instead of the estimated wrench (Navin Modi).
- 2026-09-30: pre-training tasks added, Free Move among them (Navin Modi).
- Open (Zach): whether the unrewarded tasks get a heading of their own on the dashboard (for example Acclimatization), apart from the rewarded ones, or whether Pre-training is renamed Training with these under it.
- Open (Zach): live changes (the tab, `long_move.min_m`) apply from the next session, so during an untimed session they need **Pause** and **Resume**. Intended, or should the long-move settings apply within a session?
- Open: no criterion for moving from **Session** to **Long moves**, or on to the rail tasks.
- Not built yet: **Touch and hold**, where the arm holds still and the reward comes for holding the apple (a force above a level for a time). It would teach contact and needs only the force reading.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML, then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run. In this task a trial is a whole session, so a change applies from the next session: with an untimed session (`session_sec` 0), only after **Pause** and **Resume**; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `free_move`

| | |
|---|---|
| Dashboard | Pre-training › Free Move |
| Tabs | **Session** · Long moves (default in bold). They set `long_move.reward`, live: clicking a tab during a run switches from the next session. |
| Parameter file | [`pretrain_free_move.yaml`](../../sinthlab_bringup/config/pretrain_free_move.yaml) |
| Launch file | [`iiwa7_pretrain_free_move.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_free_move.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Uniform 1000; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 64 live, 71 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Session length [s] | `session_sec` | `0.0` | 0 – 3600 | Live | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| Shortest rewarded move [m] | `long_move.min_m` | `0.1` | 0.02 – 0.4 | Live | shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves.* |
| Min straightness (0 = off) | `long_move.min_straightness` | `0.0` | 0 – 1 | Live | 0-1: that distance over the path actually travelled must be at least this; 0 = not checked *Only in: Long moves.* |
| Min time between rewards [s] | `long_move.min_gap_sec` | `1.0` | 0 – 30 | Live | at least this long between two rewards [s] *Only in: Long moves.* |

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
<summary>All live settings (64)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `quiet_gate.enabled` | `true` |  | End the trial if an early touch crosses the movement or force threshold |
| `quiet_gate.move_m` | `0.03` | 0.005 – 0.2 | Displacement that ends the trial during the quiet window [m] |
| `quiet_gate.force_n` | `5.0` | 1 – 50 | Change in force that ends the trial during the quiet window [N] |
| `quiet_gate.penalty_sec` | `5.0` | 0 – 120 | Extra wait at park after an early touch [s], in addition to move_to_park.hold_sec |
| `quiet_gate.flash_colour` | `[255, 200, 0, 0]` |  | early-touch cue: the whole ring flashes this colour (yellow, used for nothing else), RGBW at full value; visual_cue.brightness sets how bright |
| `quiet_gate.flashes` | `2` | 0 – 5 | how many flashes on an early touch, with the low tone; 0 = no visual cue |
| `quiet_gate.flash_sec` | `0.15` | 0.05 – 1 | each flash is on this long, then off this long [s] |
| `quiet_ramp.enabled` | `false` |  | on = after_trials trials in a row that reach the go cue add step_sec; an early touch takes back_sec off |
| `quiet_ramp.step_sec` | `0.1` | 0.01 – 2 | how much the window grows after each streak [s] |
| `quiet_ramp.after_trials` | `3` | 1 – 50 | trials in a row without an early touch before it grows |
| `quiet_ramp.back_sec` | `0.1` | 0 – 2 | how much an early touch shortens it [s]; 0 = never shorter |
| `quiet_ramp.min_sec` | `0.3` | 0 – 60 | never shorter than this [s] |
| `quiet_ramp.max_sec` | `2.0` | 0.1 – 60 | never longer than this [s] |
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| `long_move.min_m` | `0.1` | 0.02 – 0.4 | shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves.* |
| `long_move.min_straightness` | `0.0` | 0 – 1 | 0-1: that distance over the path actually travelled must be at least this; 0 = not checked *Only in: Long moves.* |
| `long_move.min_gap_sec` | `1.0` | 0 – 30 | at least this long between two rewards [s] *Only in: Long moves.* |
| `long_move.start_speed_mps` | `0.03` | 0.01 – 0.3 | a movement starts when the arm moves faster than this [m/s] *Only in: Long moves.* |
| `long_move.stop_speed_mps` | `0.02` | 0.005 – 0.3 | ...and ends once it has been slower than this for stop_sec [m/s]; &lt;= start_speed_mps *Only in: Long moves.* |
| `long_move.stop_sec` | `0.3` | 0.05 – 2 | how long the arm must be slow for a movement to end [s] *Only in: Long moves.* |
| `long_move.confirm_m` | `0.02` | 0.005 – 0.1 | a movement counts (event move_start) once it has gone this far from where it started [m] *Only in: Long moves.* |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]` |  | park pose A1..A7 [deg] (live: first used when the current session ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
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
| `force_release.snatch` | `false` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the arm not moved more than quiet_gate.move_m within this long after the go cue -> the session ends (event response_timeout), park [s] |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `800` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `600` | 10 – 10000 | end tone: length [ms] |
| `audio_cue_reward.frequency_hz` | `1800` | 37 – 32767 | reward tone: pitch [Hz] |
| `audio_cue_reward.duration_ms` | `300` | 10 – 10000 | reward tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at experiment start and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when a session runs its full session_sec (needs session_sec > 0), or with long_move.reward each_move for every long movement; no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"go"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 1, 2, 3]` | 0 – 3 | all four quarters (ring quarters 0-3 = pixels 0-14, 15-29, 30-44, 45-59) |
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | free to move -- green |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (71)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Uniform 1000"` | `Uniform 100` · `Uniform 400` · `Uniform 1000` · `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `experiment` | `"free_move"` |  | free_move \| move_vertical \| move_horizontal: the same node, set by this YAML |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from the other family's park. That move crosses a straight elbow posture. |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `free_move.jacobian_damping` | `0.1` |  | damping of the Jacobian inverse: larger = steadier, but reads a push weaker and more bent |
| `free_move.tare_max_n` | `10.0` |  | a resting force above this means someone touched it: keep the previous tare [N] |
| `free_move.leash_m` | `0.03` |  | the equilibrium never runs more than this ahead of the arm (force &lt;= K \* leash) [m] |
| `free_move.smartpad_stiffness_n_per_m` | `1000.0` |  | X stiffness of the required six-axis SmartPad profile; 0 disables the check [N/m] |
| `free_move.rail_axis` | `"none"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | none = free in every direction; x \| y \| z = only along that base axis through the start (Move Vertical / Horizontal) |
| `free_move.box.preset` | `"standard"` | `standard` · `more_x` · `most_x` · `centred` · `custom` | standard \| more_x \| most_x \| centred \| custom (the six values below) |
| `free_move.box.x_min_m` | `-0.05` |  | (custom) back: how far toward -X from the start [m], &lt;= 0 |
| `free_move.box.x_max_m` | `0.03` |  | (custom) forward: how far toward +X, toward the subject, from the start [m], >= 0 |
| `free_move.box.y_min_m` | `-0.18` |  | (custom) how far toward -Y from the start [m], &lt;= 0 |
| `free_move.box.y_max_m` | `0.18` |  | (custom) how far toward +Y from the start [m], >= 0 |
| `free_move.box.z_min_m` | `-0.12` |  | (custom) down: how far below the start [m], &lt;= 0 |
| `free_move.box.z_max_m` | `0.01` |  | (custom) up: how far above the start [m], >= 0 |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.32` |  | abort if the EE is dragged this far from the start: 8 cm past the box's farthest corner, against the spring (~80 N at 1000 N/m) [m] |
| `free_move_safety.max_speed_mps` | `1.5` |  | abort if the EE moves faster than this [m/s]: about twice the fastest hand push recorded (0.79 m/s, 5 samples in a row), so a monkey pushing harder still passes |
| `free_move_safety.speed_trip_samples` | `5` |  | consecutive over-speed samples needed to trip (filters single-sample noise) |
| `free_move_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `free_move_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `free_move_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `tare_calibration.enabled` | `true` |  | false = measure it in each trial's quiet window instead (checked with free_move.tare_tol_n) |
| `tare_calibration.hold_sec` | `4.0` | 1 – 30 | how long the arm holds at the start pose, untouched [s] |
| `tare_calibration.settle_sec` | `1.0` | 0 – 10 | the first part of the hold, while the arm settles, is not used [s] |
| `tare_calibration.steady_n` | `1.5` | 0.3 – 10 | every 0.25 s of the reading must stay this close to its mean, else it was touched: pause, Resume redoes it [N] |
| `tare_calibration.wait_for_resume` | `true` |  | true = then hold at park until Resume (bring the monkey in first); false = start the first trial at once |
| `force_release.update_rate` | `100` |  | Action loop rate [Hz] |
| `force_release.release_force_threshold_newton` | `3.0` |  | released when the external force stays below this [N] |
| `force_release.release_duration_sec` | `1.0` |  | ... continuously for this long [s] |
| `force_release.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `force_release.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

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
