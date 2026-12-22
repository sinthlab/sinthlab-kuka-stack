# Free Move

Move freely within the workspace. Reward the session or individual movements.

**Status:** To confirm. The admittance was tuned on the rig by hand (recordings of 2026-10-26); the **Long moves** tab, the pre-task calibration, the snatch at a session's end and the handover at this task's park still have rig checks to do (2026-12-04).

## At a glance

- **What he learns:** to hold the apple and move the arm. It goes wherever he pushes it and stays wherever he lets go. There is no goal and no cue to follow.
- **One trial** is one free-movement **session**: after the go tone he moves the arm anywhere inside a box around the start, for **Session length** (`session_sec`) or until **Stop**.
- **Juice:** on **Session**, once, when a timed session runs its full `session_sec`. On **Long moves**, for every movement of at least **Shortest rewarded move** (`long_move.min_m`, 0.10 m), as it ends. With `session_sec` 0 (the default) on **Session**, he gets no juice at all, on purpose: an untimed session gets him used to handling the arm without a trial structure (Zach, 2026-12-03).
- **Variants:** two tabs, **Session** and **Long moves**, switchable during a run (from the next session).
- **Where it sits:** the first task, under Handling. It leads to the Reach Map (run from **Profile…**) and Cued Reaches. The feel tuned here is saved to the monkey's profile and used by every free-move task.
- **Arm:** the free-move node at the maze start (end effector about (0.38, 0.01, 1.03) m, tool along +X toward him), in the `standard` box (8 × 36 × 13 cm). SmartPad "Uniform 1000" (the only profile the dashboard allows for this task), damping 0.7, elbow 30, park elbow positive.
- **Unusual:** the feel is set on the dashboard (the monkey's profile), not on the SmartPad. At **Start** the arm measures its force reading at the start pose before the monkey is brought in: keep hands off the apple until it says **Calibrated**. No session waits for him to let go: at the end the arm takes the apple back (the snatch).

This page also describes what every free-move task shares: [the pre-task calibration](#the-pre-task-calibration), [the feel](#the-feel), [the box](#the-box) and [the monkey's profile](#the-monkeys-profile). How the free-move node works (the admittance, where the force comes from, the guards) is in the root README, [The free-move node](../../README.md#68-the-free-move-node-admittance-in-a-box).

## The trial

A trial is one session. A "trial" row in `trials.csv` is one session, from the wait at park to the next park.

1. **The first move and the calibration (once per run).** The SmartPad app hands the arm over at this task's park, elbow positive (**Park** in its dialog, set by the dashboard; the app's one park since December 2026). Before moving, the arm checks its measured elbow (A4) bends the same way as the park. If it bends the other way or is within 10° of straight (an older app still holding the retired elbow-negative park), the first move is refused: no move, phase **First move refused**; press **Stop**, restart the SmartPad app with this task selected on the dashboard, then **Start** again. Otherwise the arm moves slowly to park, runs the [pre-task calibration](#the-pre-task-calibration) and holds at park: bring the monkey in, then press **Resume**.
2. **Park, then the start.** Event `trial_start`. The arm waits at park for `move_to_park.hold_sec` (2 s), moves to the start pose (`at_start`) and switches to the CLIK (`fixture_active`). It holds still.
3. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s; guarded, see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the session as `early_touch`: the early-touch tone (220 Hz, 0.8 s), yellow flashes, no juice, a quick park and a penalty wait. The guard counts only fresh, new and valid force readings: a gap over 0.15 s restarts the window's clock, and a stall (no valid reading for 1 s, or readings too sparse) holds the window, logged as `quiet_state_wait` and shown as "No valid robot state", until readings are steady again (`quiet_state_ok`).
4. **The go cue.** The whole ring lights green (`cue_preview`), then the go tone plays (1500 Hz, 0.8 s; `cue_go`). From `armed` the arm follows his hand. The green stays on until he has moved the arm 1 cm (`cue_off`; `ring_cue.off_at: move`, the same in every task but Foraging).
5. **The session.** He moves the arm anywhere in [the box](#the-box). On **Long moves**, every movement of at least `long_move.min_m` earns the reward cue as it ends (`long_move`): the reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white for 1 s. Each movement is logged (`move_start`, `move_end`).
6. **No movement.** If he has not moved the arm more than `quiet_gate.move_m` (3 cm) from where it was at the go within `response_timeout_sec` (30 s), the session ends as `response_timeout`, in silence, the ring dark, and the arm parks at once, with no hold ([The response time-out](../../README.md#the-response-time-out--no-response-no-reward)). Once he has moved it, the session runs on.
7. **The end.** With `session_sec` above 0, the session ends as `session_end` when it runs out. The arm holds where it is for `force_release.snatch_after_sec` (0.5 s; `snatch_wait`), then leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`, 1.25), taking the apple from his hand whether or not he has let go (`snatch`). On **Session** the reward pulse fires at the end, the reward tone (800 Hz, 0.8 s) starts with it and the whole ring turns white; the ring goes dark as the arm leaves, and the tone plays on. On **Long moves** the end pays nothing: the ring goes dark and there is no tone. With `session_sec` 0 the session runs until **Pause** or **Stop**.
8. **The next session** starts at park, from step 2.

**Pause** and **Stop** end the session at once, with no cue and no hold, and park the arm (root README, [Running an experiment](../../README.md#running-an-experiment)). **Stop** also cancels any reward pulses not yet sent (the rest of a burst, with `reward_pulse.count` above 1); **Pause** lets a reward already earned finish.

### The pre-task calibration

Every free-move task subtracts a resting force (the tare) from the arm's force reading. It is measured with nobody touching the apple: the arm goes to the start pose and holds there untouched for `tare_calibration.hold_sec` (4 s). The mean reading after `settle_sec` (1 s) is the tare, and the resting sag, for the whole run. It must be the start pose, not park: the error in the reading depends on the arm's posture.

**Calibrate, then switch tasks freely.** With the chair empty, select the task, have the SmartPad app running (started as for a run, once per session; if it asks for this task's settings, tap **Use**), and press **Calibrate** in the top bar's Set-up step. The selected task's own launch runs alone: the first move, the hold at the start pose, park; the calibration is saved and the launch ends. Every later run whose start pose and stiffness profile match uses it for `tare_calibration.max_age_h` (12 h: calibrate once a day at room set-up, and it lasts the work day), so the monkey can be brought in once and tasks switched as often as needed. The top bar shows the calibration's age; hovering it shows the tasks that share it. With today's settings three calibrations cover every free-move task:

| Start pose | Profile | Tasks |
|---|---|---|
| The maze start | Z lock | Cued Reaches Horizontal, Color Rule, Generated Maze |
| 5 cm lower | Z lock | Cued Reaches Vertical, Rails and Free, N-Choice, Foraging, Reach Map |
| The maze start | Uniform 1000 | Free Move |

**Calibrate all** (beside **Calibrate**, in the top bar's Set-up step) measures them all in one go, for room set-up: one calibration launch per start pose and profile, one after another, each started as soon as the one before has saved and ended. The selected task's group goes first and measures with that task; the others measure with Cued Reaches Horizontal or Vertical (the plainest launch) and Free Move. The SmartPad app stays alive between the launches: when the next one needs another stiffness profile (the Free Move group is "Uniform 1000", the others the Z lock), it waits for **Use** on the SmartPad; all of them use the elbow-positive park, so **Use** moves nothing. **Keep current** or **Cancel start** at that point ends the sequence. A start pose measured in the last 30 min is skipped, so pressing it again after a failure or **Stop** measures only what is left. **Stop** ends the sequence; a launch that saves nothing ends it too. Its button's tooltip lists the launches it would run.

Why it is keyed this way: the tare is the cabinet model's error at rest, which changes with posture, so it belongs to a start pose. The cabinet's stiffness does not change the tare, but the resting sag is the error divided by the stiffness, so the profile counts too. The park does not enter it (every free-move task parks at the elbow-positive park anyway). A calibration is also refused if the cabinet reported another tool than it did at the calibration.

`tare_calibration.source` (per-run) says where the tare comes from:

- `saved` (the default): the newest valid **Calibrate**. Without one, **Start** refuses with "Calibrate first", before anything moves. This is the safe default: calibrating at **Start** with the monkey in the room is what the standalone calibration avoids, since a hand resting still on the apple can pass the steadiness check and become the "zero" (the arm then creeps off when he lets go).
- `saved_or_here`: the saved one if valid; otherwise the run calibrates at **Start**, as below. For days without a monkey.
- `here`: always calibrate at **Start**: the arm goes to the start pose before the first trial, then the run pauses at park ("Calibrated, waiting") until **Resume** (`tare_calibration.wait_for_resume`).

The same checks apply to every calibration, standalone or at **Start**:

- Only valid readings count (a missing torque estimate is not a zero force), each one once (a reading repeated with the same cabinet time stamp counts once). They must cover the whole stretch from `settle_sec` to the end of the hold with no gap over 0.15 s, timed by the cabinet's stamps, so a slow callback on the ROS computer is not a gap but a dropout of the robot state is.
- The reading must be steady (every 0.25 s within `tare_calibration.steady_n`, 1.5 N, of the mean) and under `free_move.tare_max_n` (10 N).
- If any of this fails, the run pauses at park ("Calibration failed"), and the log gives the reason (for example "no valid reading for 0.30 s, from 2.10 to 2.40 s of the hold"). Keep clear and press **Resume** to redo it.
- **Calibrate** saves only if the cabinet reports the task's stiffness profile ("Calibration NOT saved" otherwise).
- **Pause** during the calibration parks the arm, and **Resume** redoes it.
- Each session still measures the reading in its quiet window and records how far it was from the calibration (`tare.off_n`, `hand_likely` in the sidecar): a record of early grabs, never used for the tare.

**Where it is kept, and what a run records.** Each calibration is a folder under `tare_calibrations/` in the recordings folder (`$SINTHLAB_DATA_DIR`, so `kuka test` and `kuka main` keep their own), holding `tare_calibration.json` (tare, spread, sag, start pose, profile, tool, park, time) beside the launch's `smartpad_params.json` and `run_launch.json`. A run's `experiment_start.json` and every trial sidecar (`tare.calibration`) name the calibration it used (`source` saved and its `id`, or `this_run`, or `off`).

With `tare_calibration.enabled: false`, each session's quiet window measures the tare instead, checked against the median of the run's last 9 (`free_move.tare_tol_n`, 2 N): a hand resting on the apple would otherwise become the "zero", and the arm would creep off when he lets go. The quiet-window reading, in either mode, also takes valid, distinct readings only; with none, the previous tare stays.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `session_end` | `session_sec` runs out | **Session**: yes. **Long moves**: no (it paid during the session) | **Session**: the reward tone (800 Hz) with the pulse; whole ring white for the 0.5 s hold, dark as the arm leaves. **Long moves**: ring dark, no tone. Then the snatch | Success |
| `response_timeout` | Arm not moved more than `quiet_gate.move_m` within `response_timeout_sec` of the go | No | Silent; ring dark; parks at once, no hold | Failure |
| `early_touch` | Hand on the apple in the quiet window or the go cue's preview | No | Early-touch tone (220 Hz); yellow flashes; quick park | Failure |
| `smartpad_mismatch` | The SmartPad app's report at the end of the quiet window is not the full "Uniform 1000" profile, or is missing or stale | No | No go cue; the arm parks and the run holds until **Stop** | Aborted |
| `go_cue_failed` | The ring or the speaker did not confirm the go cue within 0.25 s; the log, the trial record and the dashboard status say which and at which stage ("the ring did not confirm the preview within 250 ms", "the go tone did not start within 250 ms"), with what to check | No | The arm stays at the start; press **Stop** | Aborted |
| `safety_trip`, `arm_lost` | A safety limit or [the arm lost](../../README.md#arm-lost) | No | | Aborted |
| `stop_requested`, `paused` | **Stop** or **Pause** | No (**Stop** also cancels pulses not yet sent) | | Completed once the session had its go cue; before it, the operator's |

With `session_sec` 0, as shipped, **Stop** or **Pause** is how a session ends, so a session ended that way after its go cue counts as his session and as completed: its movements and rewards are in the end-of-run summary, `sessions.csv` and the Run view, the same rule as the [Reach Map](reach-map.md#outcomes-and-reward). In `trials.csv` its outcome stays `stop_requested` or `paused`.

On **Long moves** the rewards come during the session: the event `long_move` (its length) with the reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white for 1 s. A movement pays if it is at least `long_move.min_m` long, at least `long_move.min_straightness` straight (0 = not checked) and at least `long_move.min_gap_sec` (1 s) after the last reward. Rewards never overlap: one earned while the last is still being given has its tone and white ring at once, and its pulses follow when the valve is free. `n_rewards` in `trials.csv` counts them; `success` counts only how the session ended.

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

### The elastic

**Elastic: harder farther from the start** (`free_move.spring.enabled`, off), **Elastic stiffness** (`free_move.spring.stiffness_n_per_m`, 100 N/m) and, while the elastic is on, **Elastic return speed** (`free_move.spring.return_speed_mps`, 0), on the Task page here and in Cued Reaches, Chained Reaches, N-Choice, Color Rule and the Maze; live, from the next trial. A virtual spring toward the trial's start, as Apple Pluck's spring pull was (archived): the farther the apple is from where the go cue found it, the harder it is to push on. Holding it x from the start takes k x (100 N/m: 5 N at 5 cm, 10 N at 10 cm). It acts along the shape: along the rail, in the plane or the box, out along an N-Choice ray, and on the maze or a felt Chained Reaches track along the path from the start.

- **It never moves the apple on its own** by default. **Elastic return speed** (0) is the fastest the spring alone takes a let-go apple back toward the start; at 0 the apple stays where he lets go, as without the spring. Above 0 it goes back at most that fast, only once he has let go (while he holds the apple it stays put, even with less force than k x), and stops at the start; on the maze, and on a felt T in Chained Reaches, it stops at the first fork behind it, in the middle of the T's bar, under the stem. It never moves the apple away from the start or past it, and the cap bounds only speed: holding the apple out still takes the whole k x.
- **When it acts:** from the go cue to the outcome. The quiet window, the outcome's hold, the snatch and the move to park are as without it. After a Cued Reaches Free jump it pulls toward where the jump put the apple.
- **Data:** the sidecar's `spring` holds the stiffness, the return speed and the centre, so the felt force can be rebuilt (README, [Sidecar fields](../../README.md#sidecar-fields)).
- Not on the Reach Map's or Foraging's Task page: it would shorten the reach the map measures, and a return would carry the apple out of a zone he dwells in. In Long moves, a return speed above `long_move.start_speed_mps` (0.03 m/s) counts the way back as a movement.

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

The feel, the pacing (quiet window and its guard, time to respond) and the reward belong to the monkey, not the task: one profile per monkey, applied to every task (all run on the free-move node). Tune the feel here during a run, then **Save to profile**: the next run of any free-move task starts with it. A running task keeps the profile it started with. Each save bumps the profile's version; the run's parameter file names it, and at the end of the run the dashboard copies the profile into the run's recording folder (`subject_profile.yaml`). It finds that folder by the run's Start id (`start_id` in `run_launch.json`), not by the newest folder, and the folder name carries the subject as typed (`001` stays `001`). The `test` subject has no profile and uses the YAML. Details in the dashboard README, [Monkey profiles](../../experiment_ctrl_gui/README.md#monkey-profiles).

### The SmartPad

The dashboard sends the app this task's settings in six dialogs, the last one **Park pose** (elbow positive, the maze-family park), and the app hands the arm over at that park. This task is held to "Uniform 1000": the Per-run tab offers only that profile, the dashboard refuses another while editing, before sending and at **Start**, and before every go cue the arm checks the cabinet's own report against it (`smartpad_mismatch`). `free_move.smartpad_stiffness_n_per_m` (1000 N/m, per-run) must equal the profile's X stiffness; 0 turns the check off.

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
4. **Then:** the Reach Map, to set his profile's reach, and Cued Reaches on a rail: the horizontal rail, then the vertical rail, then the [Maze](maze.md).

No criterion for moving on has been set. If he rests his hand on the apple without moving it, the session ends at `response_timeout_sec`; if early touches pile up, shorten `quiet_window_sec` or relax the guard in his profile.

## Before the first session

Do these without a monkey, from `kuka test`, with a hand on the E-stop:

- [ ] **The handover.** With Free Move selected on the dashboard, start the SmartPad app (chair empty): the dialogs show "Uniform 1000" and **Park pose** "Elbow positive", the arm goes to that park, and ROS takes over there (the log says "First move: the arm is on this task's side of the elbow"); the first move is short, with no drop. Then, with the app holding the elbow-negative park (chosen by hand on the SmartPad), select Free Move and press **Start**: nothing launches until **Use** on the SmartPad, the arm then crosses to the elbow-positive park high over the base, and only then does ROS take over.
- [ ] **The profile check.** On the Per-run tab the stiffness list offers only "Uniform 1000".
- [ ] **Sign check (T1).** With `free_move.debug_log_enabled` on (per-run), push the tool gently sideways: the arm must move with the push. If it moves against it, stop at once: the force frame is wrong.
- [ ] **No creep.** Leave the arm untouched for 10 s: it must not move. Then move it around the space he will use and tune `damping_ns_per_m` and `deadband_n` live.
- [ ] **The box.** **Start** passes the box check (the log names the box in metres from the start). Pushing past a face is a soft wall, and the arm comes away from it at once.
- [ ] **The calibration.** With the chair empty, **Calibrate**: the arm goes to the start pose, holds about 4 s and parks, the log says "Calibration saved", the launch ends by itself, and the top bar shows its age. **Start** then begins session 1 with no hold at the start pose (the log names the saved calibration). With `tare_calibration.source` here, **Start** calibrates instead and the dashboard says **Calibrated, waiting**; **Resume** starts session 1. Touching the apple during the hold fails it and pauses; **Resume** redoes it. If an untouched arm fails repeatedly, read the reason in the log: a spread over `steady_n` (the log line "Pre-task calibration done: tare ... (steady within X N)" gives the real spread; raise `tare_calibration.steady_n` or `settle_sec`), or "no valid reading for ... s" (the robot state dropped out: check FRI, not the settings).
- [ ] **Calibrate all with the app kept alive** (chair empty). Start the SmartPad app once, then **Calibrate all**: every launch runs without restarting the app. Between a Z-lock launch and the Free Move one (or the other way round) the pill reads *Waiting for the SmartPad* and the app asks once; after **Use** the next launch starts by itself, and the arm only settles at the elbow-positive park between launches. All launches save ("Calibrate all done"). Then again with **Keep current** at that dialog: the sequence stops with "Calibrate all stopped (its launch was not started)", nothing moves, and pressing **Calibrate all** again measures only what is left.
- [ ] **The quiet window under load.** Over a run of normal sessions the quiet window ends on time, and the log has no "Quiet window waiting" and no `quiet_state_wait`: the real `lbr_state` rate and its cabinet time stamps pass the 0.15 s gap and 0.1 s staleness limits.
- [ ] **Drift.** Over several sessions, the arm stays where it is let go. If it creeps, turn on the debug log, push the arm by hand to a few points, let go and read the force at rest: a reading that changes with position is the cause, not the tare.
- [ ] **Timed session.** With `session_sec` 60, holding the apple at the end: the ring turns white and the pulse fires with the reward tone (800 Hz), together, before the arm moves; the arm holds 0.5 s, then leaves for park at the quick-retreat speed whether or not the hand lets go; the ring goes dark as it leaves, and the next session starts. On **Long moves** the same end is dark and silent.
- [ ] **No response.** Leave the arm untouched after the go: at `response_timeout_sec` it parks at once, silent, with no hold.
- [ ] **Long moves.** With the debug log on, make a few long and short pushes: the log reports one movement per push with about the right length ("Long move n ... reward" or "Movement x cm ... no reward"). A hand resting on the apple reports none. The reward lands as the movement ends, with the 800 Hz tone and the white ring for 1 s.
- [ ] **Pause and Resume** mid-session: the arm parks and holds; **Resume** starts the next session; the cut-short one is marked `paused`. With `reward_pulse.count` 3, **Stop** just after a reward cuts the rest of the burst (the sidecar shows `issued` and `cancelled`); **Pause** lets it finish.
- [ ] **The profile.** Create a profile for the first monkey, tune the feel here, **Save to profile**, and confirm another free-move task starts with it: the run file header names the profile version, and the recording folder has `subject_profile.yaml`.

## Running a session

- **At Start**, the calibration runs; keep hands off. Then bring the monkey in and press **Resume**.
- **At Start**, if the SmartPad app holds other settings, the run waits for **Use** on the SmartPad (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). If the dashboard shows **First move refused** (an older app, or one the dashboard cannot hear): **Stop**, restart the app with Free Move selected, **Start**.
- **The Run pane** shows **Experiment time** (from session 1), **Sessions**, **Rewards**, **Juice**, **Session length** (median of the last 10), **Misses** (no response or early touch) and the **Mode** (the tab). **Juice** reads `unknown` when the valve calibration has no profile for the reward's pulse count, and `≥` a subtotal when only some rewards are calibrated.
- **"No valid robot state"** during the quiet window: the window is waiting for readings (FRI or the robot state). It runs on by itself once they are steady; **Pause** or **Stop** ends it as usual.
- **Watch the arm.** Stop-go bursts or trembling: the damping is too low. Creep when nobody touches it: raise `deadband_n`, or check the tare lines in the log. Bobbing under a resting hand: raise `low_force_damping_ns_per_m`.
- **Pause**, not **Stop**, for a break or to apply a change during an untimed session: the run, its calibration and the SmartPad app keep going.

Problems seen so far: damping 30 rang and 20 trembled, and an acceleration limit of 1.5 m/s² gave stop-go bursts (recordings of 2026-10-26); hence 50 and 4 m/s². A hand resting on the apple during the tare made the arm creep off by itself once he let go (with a monkey on the horizontal rail, 2026-11-25); hence the tare check and the pre-task calibration.

## Data

One trial file per session, recorded from `trial_start` at park to the end of the park move (root README, [The free-move tasks](../../README.md#the-free-move-tasks) under Data Collected).

**Events:** `trial_start`, `at_start`, `fixture_active`, (`quiet_state_wait`, `quiet_state_ok`, if the quiet window stalled for want of readings), `cue_preview`, `cue_go`, `armed`, then on **Long moves** `move_start` (a movement has gone `long_move.confirm_m`), `move_end` (argument `length=..;straightness=..;duration=..;peak_speed=..`) and `long_move` (its length) for each rewarded one; then the outcome, `trial_end`, and after `session_end` `snatch_wait` (its argument the hold, s) and `snatch` (the arm leaves). Recordings from before 2026-12-04 have `release_wait`, `released` instead.

**Trajectory columns:** `eq_dx`, `eq_dy`, `eq_dz` (the commanded equilibrium minus the start, m) and `f_adm_x`, `f_adm_y`, `f_adm_z` (the force that moved it: tared, filtered and past the threshold, N), plus the apple's force sensor (`end_effector.fsr_rate_hz`, 100 Hz).

**Sidecar:** each session has a `tare` block (the quiet-window reading, the tare used and, with the calibration, its record, `off_n` and `hand_likely`) and its `rewards` (each with its `burst` id; a burst cut short by **Stop** also has `issued` and `cancelled`, and `trials.csv` shows it in `reward_bursts`, e.g. `1/3`).

**Run folder:** named with the subject as typed; it holds `run_launch.json` (the Start id, subject, task and start time), `smartpad_params.json` (what the app reported) and, from the end of the run, `subject_profile.yaml`.

**Learning measure:** on **Long moves**, `movements.csv` (one row per movement: length, straightness, duration, peak speed, rewarded) and per session `n_movements`, `n_long_moves`, `mean_length_m`, `max_length_m`. The columns are listed in the reference below.

## Code

- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the session, the calibration, the outcomes (one node for every free-move task).
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the admittance, the box, the leash, the trail, the let-go glide.
- [`actions/long_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/long_move.py) and [`helpers/long_moves.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/long_moves.py): the movements and the **Long moves** reward (no ROS; tested in [`test_long_moves.py`](../../sinthlab_bringup/test/test_long_moves.py)).
- [`helpers/tare_check.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/tare_check.py): the tare check and the pre-task calibration (tested in [`test_tare_check.py`](../../sinthlab_bringup/test/test_tare_check.py) and, for valid readings and gaps, [`test_force_validity.py`](../../sinthlab_bringup/test/test_force_validity.py)).
- [`actions/quiet_gate.py`](../../sinthlab_bringup/sinthlab_bringup/actions/quiet_gate.py): the guarded quiet window and its stall report.
- [`helpers/standard_cues.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the go, reward and early-touch cues, the same in every task (tested in [`test_standard_cues.py`](../../sinthlab_bringup/test/test_standard_cues.py)).
- [`actions/park_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/park_move.py) and [`helpers/smartpad_link.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py), `first_move_check`: the first move and the quick retreat of the snatch. [`helpers/stiffness_profiles.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/stiffness_profiles.py): the required profile and the park sent to the app.
- [`helpers/free_move_box.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/free_move_box.py) and [`helpers/start_grid.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/start_grid.py): the box presets and the posture check.
- [`actions/safety_stop_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/safety_stop_monitor.py): the speed and distance trips (`free_move_safety.*`).
- [`experiment_ctrl_gui/profiles.py`](../../experiment_ctrl_gui/profiles.py): the monkey's profile (tested in [`test_profiles.py`](../../sinthlab_bringup/test/test_profiles.py)).
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `LongMoveTables`: the table columns.

## Open questions and history

- 2026-12-21 (Zach): rewards for movements never overlap. Movements can end `long_move.min_gap_sec` apart, so a burst of several pulses could run into the next reward; now the later one waits for it, as in Foraging.
- 2026-12-11 (Zach, 2026-12-07): the go cue stays lit until the reach starts, in every task but Foraging (`ring_cue.off_at: move`, now a standard cue: fixed, and checked by CI in every task YAML), so a monkey who looked away still sees it and green comes to mean go. It used to go dark at the go tone here.
- 2026-12-05 (Zach): the task menu is grouped by training stage (Handling, Cued reaching, Routes, Choices, Search), with Free Move and the Reach Map under Handling; this settles the open question about a heading for the unrewarded tasks. Restricted Move is archived (`archive/legacy_tasks/`): tasks with trials and rewards matter more, and Free Move covers getting him used to the arm.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#40, Zach): the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together. A paid `session_end` now plays its tone at the outcome, with the pulse, instead of once the arm leaves (this settles the open question about it).
- 2026-12-04 (#25, Zach): no session waits for him to let go. After `session_end` the arm holds `force_release.snatch_after_sec` (0.5 s), then parks at the quick-retreat speed (`snatch_wait`, `snatch` replace `release_wait`, `released`); `force_release.snatch` and the release waiter are gone. A session nobody moved in still parks at once on time-out (#30).
- 2026-12-04 (#37, Zach): the standard cues. The reward tone is 800 Hz, 0.8 s, with every reward given, and only then: it replaces the long-move tone (1800 Hz, 0.3 s) and the timed session's end tone (800 Hz, 0.6 s). An unpaid session end (**Long moves**) has no tone. The go tone is 1500 Hz, 0.8 s; the early-touch tone 220 Hz, 0.8 s. The tones and colours are fixed, no longer settings.
- 2026-12-04 (#30): the pre-task calibration needs valid, distinct readings covering the hold from `settle_sec` to its end, no gap over 0.15 s; the quiet-window tare skips invalid readings; the quiet window needs fresh, new and valid readings and reports a stall (`quiet_state_wait`).
- 2026-12-04 (#39, Zach): the SmartPad app hands over at this task's own park (elbow positive, sixth dialog **Park pose**); a first move from the other side or near a straight elbow is refused (`park_mismatch`).
- 2026-12-04 (#32): the dashboard holds the task to "Uniform 1000" while editing, before sending and at **Start**; the Per-run tab offers only that profile, and `experiment` is read-only.
- 2026-12-04 (#33): each run's folder is found by its Start id (`run_launch.json`), so `subject_profile.yaml` and the `sessions.csv` row go to the right run; the subject is recorded as typed.
- 2026-12-04 (#34, Zach 2026-12-03): **Stop** cancels every reward pulse not yet sent; **Pause** does not.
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
- Open (Zach): live changes (the tab, `long_move.min_m`) apply from the next session, so during an untimed session they need **Pause** and **Resume**. Intended, or should the long-move settings apply within a session?
- Open: no criterion for moving from **Session** to **Long moves**, or on to the rail tasks.
- Not built yet: **Touch and hold**, where the arm holds still and the reward comes for holding the apple (a force above a level for a time). It would teach contact and needs only the force reading.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run. In this task a trial is a whole session, so a change applies from the next session: with an untimed session (`session_sec` 0), only after **Pause** and **Resume**; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `free_move`

| | |
|---|---|
| Dashboard | Handling › Free Move |
| Tabs | **Session** · Long moves (default in bold). They set `long_move.reward`, live: clicking a tab during a run switches from the next session. |
| Parameter file | [`free_move.yaml`](../../sinthlab_bringup/config/free_move.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=free_move` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Uniform 1000; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 55 live, 71 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Session length [s] | `session_sec` | `0.0` | 0 – 3600 | Live | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| Shortest rewarded move [m] | `long_move.min_m` | `0.1` | 0.02 – 0.4 | Live | shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves.* |
| Min straightness (0 = off) | `long_move.min_straightness` | `0.0` | 0 – 1 | Live | 0-1: that distance over the path actually travelled must be at least this; 0 = not checked *Only in: Long moves.* |
| Min time between rewards [s] | `long_move.min_gap_sec` | `1.0` | 0 – 30 | Live | at least this long between two rewards [s] *Only in: Long moves.* |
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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| `long_move.min_m` | `0.1` | 0.02 – 0.4 | shortest rewarded movement: straight-line distance from where it started to where it ended [m] *Only in: Long moves.* |
| `long_move.min_straightness` | `0.0` | 0 – 1 | 0-1: that distance over the path actually travelled must be at least this; 0 = not checked *Only in: Long moves.* |
| `long_move.min_gap_sec` | `1.0` | 0 – 30 | at least this long between two rewards [s] *Only in: Long moves.* |
| `long_move.start_speed_mps` | `0.03` | 0.01 – 0.3 | a movement starts when the arm moves faster than this [m/s] *Only in: Long moves.* |
| `long_move.stop_speed_mps` | `0.02` | 0.005 – 0.3 | ...and ends once it has been slower than this for stop_sec [m/s]; &lt;= start_speed_mps *Only in: Long moves.* |
| `long_move.stop_sec` | `0.3` | 0.05 – 2 | how long the arm must be slow for a movement to end [s] *Only in: Long moves.* |
| `long_move.confirm_m` | `0.02` | 0.005 – 0.1 | a movement counts (event move_start) once it has gone this far from where it started [m] *Only in: Long moves.* |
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
| `smartpad.stiffness_profile` | `"Uniform 1000"` | `Uniform 1000` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `experiment` | `"free_move"` |  | Free Move: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 118.5]` |  | start pose, joint angles A1..A7 [deg]; A7 118.5 hangs the end effector's wires at 6 o'clock, seen from the chair (Zach, at the rig 2026-12-15) |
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
| `free_move.rail_axis` | `"none"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | none = free in every direction; x \| y \| z = only along that base axis through the start (Move Vertical / Horizontal) |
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
| `free_move_safety.max_displacement_m` | `0.32` |  | abort if the EE is dragged this far from the start: 10 cm past the standard box's farthest corner, against the spring (~100 N at 1000 N/m) [m] |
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
