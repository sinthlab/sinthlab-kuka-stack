# Restricted Move

Move freely along one rail. Completing the timed session earns a reward.

**Status:** To confirm. In `main` and in demo mode; its rig checks as a task of its own, the snatch at a session's end and the handover at its park among them, are still to do (2026-12-04).

## At a glance

- **What he learns:** to move the arm along one straight rail, one leg of the maze. It goes wherever he pushes it along the rail and stays wherever he lets go; across the rail the cabinet spring holds it.
- **One trial** is one free-movement **session** on the rail, for **Session length** (`session_sec`) or until **Stop**. There is no target and no cue to follow.
- **Juice:** once, when a timed session runs its full `session_sec`. With `session_sec` 0 (the default) he gets no juice at all, on purpose: an untimed session gets him used to handling the arm without a trial structure (Zach, 2026-12-03).
- **Variants:** **Horizontal** (left and right, ±0.15 m) and **Vertical** (up and down, ±0.07 m), two experiments on one card, chosen per run.
- **Where it sits:** pre-training, after Free Move and before Cued Reaches on the same rail. Cued Reaches uses the same rails, with one reach to an end per trial; this task has no reach and no ends to reach.
- **Arm:** the free-move node on `free_move.rail_axis` `y` (Horizontal, from the maze start) or `z` (Vertical, from 5 cm lower, the middle of the arm's vertical span). SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile the dashboard allows for this task), damping 0.7, elbow 30, park elbow positive.
- **The rail ends come from the monkey's profile** (his reach, measured in the Reach Map). The feel, the pre-task calibration and the profile are Free Move's: see [Free Move](../../../../docs/tasks/free-move.md#the-feel).

## The trial

A trial is one session. A "trial" row in `trials.csv` is one session on the rail, from the wait at park to the next park.

1. **Once per run:** the first move to park. The tare comes from the last **Calibrate** at the variant's start pose ([the tare calibration](../../../../docs/tasks/free-move.md#the-pre-task-calibration)), so the monkey can already be in. The SmartPad app hands over at this task's park (elbow positive, the **Park pose** dialog); if the arm's elbow bends the other way or is near straight, the first move is refused (**First move refused**): **Stop**, restart the app with this variant selected, **Start** ([Free Move, The trial](../../../../docs/tasks/free-move.md#the-trial)).
2. **Park, then the start** (`trial_start`, `at_start`, `fixture_active`), and the guarded quiet window (`quiet_window_sec`, 0.5 s; root README, [The quiet window](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the session as `early_touch` (the early-touch tone, 220 Hz, and yellow flashes). The window needs valid readings and can stall, as in [Free Move](../../../../docs/tasks/free-move.md#the-trial).
3. **The go cue:** the rail's two ring quarters light green for 0.3 s (`cue_preview`), then go dark with the go tone (1500 Hz, 0.8 s; `cue_go`), then `armed`. Horizontal lights quarters 1 and 3 (right and left), Vertical 0 and 2 (up and down).
4. **The session.** Only his force along the rail counts. The arm moves only along it and stops at its ends (a soft wall: pushing further only stretches the spring).
5. **No movement** of more than `quiet_gate.move_m` (3 cm) within `response_timeout_sec` (30 s) of the go ends the session as `response_timeout`, in silence, and the arm parks at once, with no hold ([The response time-out](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-response-time-out--no-response-no-reward)).
6. **The end.** With `session_sec` above 0, the session ends as `session_end`: the reward pulse fires, the reward tone (800 Hz, 0.8 s) starts with it and the whole ring turns white, and the arm holds where it is for `force_release.snatch_after_sec` (0.5 s; `snatch_wait`). Then it leaves for park at the quick-retreat speed, taking the apple from his hand whether or not he has let go (`snatch`); the ring goes dark as it leaves, and the tone plays on. With `session_sec` 0 it runs until **Pause** or **Stop**, which end it at once and park, with no cue and no hold. **Stop** also cancels reward pulses not yet sent; **Pause** lets a reward already earned finish.
7. **The next session** starts at park, from step 2.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `session_end` | `session_sec` runs out | Yes | The reward tone (800 Hz) with the pulse; whole ring white for the 0.5 s hold, dark as the arm leaves. Then the snatch | Success |
| `response_timeout` | Arm not moved more than `quiet_gate.move_m` within `response_timeout_sec` of the go | No | Silent; ring dark; parks at once, no hold | Failure |
| `early_touch` | Hand on the apple in the quiet window | No | Early-touch tone (220 Hz); yellow flashes; quick park | Failure |
| `smartpad_mismatch`, `go_cue_failed` | As in [Free Move](../../../../docs/tasks/free-move.md#outcomes-and-reward), with "Z lock 2500, X/Y 1000, rot 120" | No | | Aborted |
| `safety_trip`, `stop_requested`, `paused` | A safety limit, **Stop** or **Pause** | No | | Aborted |

## Variants

| Variant | Experiment | `rail_axis` | Rail (default) | Set by the profile | Start |
|---|---|---|---|---|---|
| **Horizontal** | `restricted_move_horizontal` | `y` | −0.15 / +0.15 m | **Left**, **Right** | The maze start, end effector about (0.38, 0.01, 1.03) m |
| **Vertical** | `restricted_move_vertical` | `z` | −0.07 / +0.07 m | **Down**, **Up** | 5 cm lower, about (0.38, 0.01, 0.98) m |

The variant is chosen before **Start** and holds for the run; the card reopens on the one last used. Each has its own YAML, start pose and CLIK posture. On the vertical rail the arm reaches only about 7 cm up from its start, so the rail is centred in the arm's span rather than at the maze start. Every rail is checked at **Start** (15 points along it, posture and floor; root README, [Guards](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#guards)): a rail end the arm cannot reach safely is refused, naming the point. Profile values beyond a task's limits (0.30 m either way) are capped, with a note.

On the current ring quarter 3 (left) is dark, a hardware fault, so Horizontal's cue shows only the right quarter.

## Settings to know

**Before the first session**

- The monkey's profile: its feel (tuned in Free Move) and its reach (from the Reach Map) set the rail ends.
- The SmartPad: the dashboard sends "Z lock 2500, X/Y 1000, rot 120" and the elbow-positive park; the Per-run tab offers only that profile ([Free Move, The SmartPad](../../../../docs/tasks/free-move.md#the-smartpad)).

**Between sessions, as he learns**

- **Session length** (`session_sec`): 0 (the default) for an untimed, unrewarded session; above 0 to pay at the end of each timed session. Start short and lengthen it as he keeps moving the arm for longer. A timed session also gives live changes a session boundary to apply at.
- `quiet_window_sec`, or the staircase `quiet_ramp.*`: lengthen the wait as he learns to hold still.

**Live, during a run**

`session_sec`, the feel, the pacing and the reward are live and apply from the next session. The rail ends and the variant are per-run.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move (handling, feel saved to his profile) and the Reach Map (reach saved).
2. **Horizontal,** then **Vertical**: untimed, unrewarded sessions to get him used to the rail.
3. **Then:** Cued Reaches on the same rail, where the go cue lights an end and a reach to it pays.

No criterion for moving on has been set.

## Before the first session

Do these without a monkey, from `kuka test`, with a hand on the E-stop, on each rail:

- [ ] **The handover.** With the variant selected, start the SmartPad app (chair empty): **Park pose** reads "Elbow positive", and the first move is short, with no drop ([Free Move](../../../../docs/tasks/free-move.md#before-the-first-session)).
- [ ] **Start check.** With the monkey's profile selected, **Start** passes the rail check, and the log names the rail ends his reach set.
- [ ] **The calibration** at this variant's start pose, as in [Free Move](../../../../docs/tasks/free-move.md#before-the-first-session).
- [ ] **On the rail.** Pushing along it moves the arm; pushing across it only stretches the cabinet spring, and the arm returns to the rail. Each end is a soft wall.
- [ ] **Vertical, hold.** Let go at a few heights on the rail: the arm stays where it is let go.
- [ ] **Drift.** The arm does not creep along the rail after a let-go, over several sessions.
- [ ] **Ring.** The rail's quarters light green at the go as seen from the chair (Diagnostics, **Visual cue**, **Quarter 0** to **3**, with the arm at the start pose).
- [ ] **Timed session.** With `session_sec` 60, holding the apple at the end: the ring turns white and the pulse fires with the reward tone (800 Hz), together, before the arm moves; the arm holds 0.5 s, then parks at the quick-retreat speed whether or not the hand lets go; the ring goes dark as it leaves, and the next session starts.
- [ ] **Pause and Resume** mid-session: the arm parks and holds; **Resume** starts the next session.

## Running a session

- **At Start**, the calibration runs; keep hands off. Then bring the monkey in and press **Resume**. If the SmartPad app holds the other park, **Start** first waits for **Use** on the SmartPad, which moves the arm here. **First move refused** (an older app, or one the dashboard cannot hear): **Stop**, restart it with this variant selected, **Start**.
- **The Run pane** shows **Experiment time**, **Sessions**, **Rewards**, **Juice**, **Session length**, **Misses** and the **Rail**.
- **Watch the arm** as in [Free Move](../../../../docs/tasks/free-move.md#running-a-session). The creep that led to the tare check was seen with a monkey on the horizontal rail (in Cued Reaches, 2026-11-25).
- **Pause**, not **Stop**, for a break or to apply a change during an untimed session.

No problems recorded yet in this task itself.

## Data

One trial file per session, recorded from `trial_start` at park to the end of the park move (root README, [Pre-training](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#pre-training) under Data Collected).

**Events:** `trial_start`, `at_start`, `fixture_active`, (`quiet_state_wait`, `quiet_state_ok`, if the quiet window stalled), `cue_preview`, `cue_go`, `armed`, the outcome, `trial_end`, and after `session_end` `snatch_wait`, `snatch` (before 2026-12-04, `release_wait`, `released`). Movements are not segmented in this task (no `move_start` or `move_end`).

**Trajectory columns:** `eq_dx`, `eq_dy`, `eq_dz` and `f_adm_x`, `f_adm_y`, `f_adm_z`, as in Free Move; on a rail the equilibrium moves along one axis only.

**Sidecar:** the `tare` block and the `rewards`, as in Free Move. The run folder is as in [Free Move, Data](../../../../docs/tasks/free-move.md#data).

**Learning measure:** none of its own: sessions completed and rewards per run. This task adds no columns to `trials.csv` or `sessions.csv`.

## Code

- [`orchestrators/free_move_orchestrator.py`](../../../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the session (the same node as Free Move; no `centre_out` block, so a session per trial).
- [`actions/admittance_move.py`](../../../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the rail (`free_move.rail_axis`, `rail_min_m`, `rail_max_m`).
- [`helpers/start_grid.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/start_grid.py), `rail_problem`: the rail's posture check.
- [`experiment_ctrl_gui/profiles.py`](../../../../experiment_ctrl_gui/profiles.py), `reach_values`: the profile's reach to the rail ends.

## Open questions and history

- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#40, Zach): the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together. The paid session end plays its tone at the outcome, with the pulse, instead of once the arm leaves.
- 2026-12-04 (#25, Zach): no session waits for release; a timed session's end holds 0.5 s, then the snatch (`snatch_wait`, `snatch`).
- 2026-12-04 (#37, Zach): the standard cues. The paid session end plays the 800 Hz, 0.8 s reward tone as the arm leaves (it was the 800 Hz, 0.6 s end tone); the go tone is 1500 Hz, 0.8 s; the early-touch tone 220 Hz, 0.8 s.
- 2026-12-04 (#30): the calibration and the quiet window need valid, fresh readings ([Free Move](../../../../docs/tasks/free-move.md#the-pre-task-calibration)).
- 2026-12-04 (#39, #32): the SmartPad app hands over at this task's elbow-positive park, and a first move from the other side is refused; the dashboard holds both variants to the Z-lock profile.
- 2026-12-04 (#33): the run's folder is found by its Start id; the subject is recorded as typed.
- 2026-12-04 (#34): **Stop** cancels reward pulses not yet sent; **Pause** does not.
- 2026-12-03: page written.
- 2026-12-03 (Zach): an untimed session (`session_sec` 0, the default) pays nothing, on purpose. Free Move's **Session** tab and Restricted Move are for getting him used to handling the arm, without a trial structure; the more controlled tasks (Cued Reaches, Color Rule) may take over their training role. A timed session still pays at its end.
- 2026-11-25: the pre-task calibration of the tare, in every free-move task.
- 2026-11-23: Restricted Move made a card of its own (Zach): Free Move on a rail, a session per trial, rewarded at its end. Reaches to the rail's ends went to Cued Reaches.
- 2026-09-30: the horizontal and vertical rails added as pre-training (Move Horizontal and Move Vertical, Navin Modi).
- Open (Zach): whether the unrewarded tasks get a heading of their own on the dashboard (for example Acclimatization), apart from the rewarded ones, or whether Pre-training is renamed Training with these under it.
- Open: no criterion for moving on to Cued Reaches.
- Open: the apple's force sensor is not recorded in this task (no `end_effector.fsr_rate_hz` in either YAML).
- Open: `response_timeout_sec`'s YAML comment in both YAMLs still says a time-out "holds for release before park" and calls it a choice time; no trial waits for release since 2026-12-04 (#25), and in this task a time-out parks at once. The comment needs fixing in the YAMLs (the settings reference repeats it).

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML, then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run. In this task a trial is a whole session, so a change applies from the next session: with an untimed session (`session_sec` 0), only after **Pause** and **Resume**; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### Horizontal (`restricted_move_horizontal`)

| | |
|---|---|
| Dashboard | Pre-training › Restricted Move › Horizontal |
| Parameter file | [`pretrain_restricted_move_horizontal.yaml`](../../sinthlab_bringup/config/pretrain_restricted_move_horizontal.yaml) |
| Launch file | [`iiwa7_pretrain_restricted_move_horizontal.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_restricted_move_horizontal.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 47 live, 62 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Session length [s] | `session_sec` | `0.0` | 0 – 3600 | Live | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |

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
| Left (`reach.left_m`) | `free_move.rail_min_m` | `-0.15` | Per-run |
| Right (`reach.right_m`) | `free_move.rail_max_m` | `0.15` | Per-run |

<details>
<summary>All live settings (47)</summary>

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
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]` |  | park pose A1..A7 [deg] (live: first used when the current session ends) |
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
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the arm not moved more than quiet_gate.move_m within this long after the go cue -> the session ends (event response_timeout) and the arm parks at once [s] |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when a session runs its full session_sec (needs session_sec > 0); no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"go"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[1, 3]` | 0 – 3 | the right and left quarters, 0-3 |

</details>

<details>
<summary>All per-run settings (62)</summary>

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
| `experiment` | `"restricted_move_horizontal"` |  | the experiment this YAML runs, on the free-move node (orchestrators/free_move_orchestrator.py) |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from where the SmartPad app left the arm (per-run); a first move across the straight elbow is refused, not slowed |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `free_move.jacobian_damping` | `0.1` |  | damping of the Jacobian inverse: larger = steadier, but reads a push weaker and more bent |
| `free_move.tare_max_n` | `10.0` |  | a resting force above this means someone touched it: keep the previous tare [N] |
| `free_move.leash_m` | `0.03` |  | the equilibrium never runs more than this ahead of the arm (force &lt;= K \* leash) [m] |
| `free_move.smartpad_stiffness_n_per_m` | `1000.0` |  | X stiffness of the required six-axis SmartPad profile; 0 disables the check [N/m] |
| `free_move.rail_axis` | `"y"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | quoted: a bare y is read as true. The rail: the base Y axis through the start (none = free in every direction, as Free Move) |
| `free_move.rail_min_m` | `-0.15` | -0.3 – 0 | the rail's -Y end, from the start [m]: the equilibrium stops there |
| `free_move.rail_max_m` | `0.15` | 0 – 0.3 | the rail's +Y end, from the start [m] |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail bounds the motion) |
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
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>

### Vertical (`restricted_move_vertical`)

| | |
|---|---|
| Dashboard | Pre-training › Restricted Move › Vertical |
| Parameter file | [`pretrain_restricted_move_vertical.yaml`](../../sinthlab_bringup/config/pretrain_restricted_move_vertical.yaml) |
| Launch file | [`iiwa7_pretrain_restricted_move_vertical.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_restricted_move_vertical.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 47 live, 62 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Session length [s] | `session_sec` | `0.0` | 0 – 3600 | Live | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |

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
| Down (`reach.down_m`) | `free_move.rail_min_m` | `-0.07` | Per-run |
| Up (`reach.up_m`) | `free_move.rail_max_m` | `0.07` | Per-run |

<details>
<summary>All live settings (47)</summary>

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
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]` |  | park pose A1..A7 [deg] (live: first used when the current session ends) |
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
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the arm not moved more than quiet_gate.move_m within this long after the go cue -> the session ends (event response_timeout) and the arm parks at once [s] |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when a session runs its full session_sec (needs session_sec > 0); no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"go"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 2]` | 0 – 3 | the up and down quarters, 0-3 |

</details>

<details>
<summary>All per-run settings (62)</summary>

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
| `experiment` | `"restricted_move_vertical"` |  | the experiment this YAML runs, on the free-move node (orchestrators/free_move_orchestrator.py) |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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
| `free_move.rail_axis` | `"z"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | the rail: the base Z axis through the start (none = free in every direction, as Free Move) |
| `free_move.rail_min_m` | `-0.07` | -0.3 – 0 | the rail's lower end, from the start [m]: the equilibrium stops there (apple bottom 0.90 m) |
| `free_move.rail_max_m` | `0.07` | 0 – 0.3 | the rail's upper end, from the start [m]: the arm's reach ends just above |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail bounds the motion) |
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
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>
<!-- END GENERATED: reference -->
