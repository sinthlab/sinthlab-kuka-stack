# Color Rule

Ring color cues left or right. The rule reverses without warning at criterion.

**Status:** Built. In `main` with tests and demo mode; not yet run on the rig (2026-12-04).

## At a glance

- **What it measures:** learning a color-to-direction rule, then relearning it each time it flips without any signal. Only his outcomes tell him that the rule has changed.
- **One trial:** the whole ring flashes red or blue, then he pushes the apple to the left or the right end. One choice per trial.
- **Juice:** for the end the color means under the current rule, with the reward tone (800 Hz) and the whole ring white. The other end gets no juice, the wrong-choice tone (400 Hz) and a dark ring. These are the [standard cues](../../README.md#the-cues-the-same-in-every-task), the same in every task.
- **Reversal:** once he reaches criterion in a block (by default 80 % of the last 20 choices correct, at least 20 choices in the block), red and blue swap ends from the next trial. Nothing marks the reversal: the cues stay the same, and only the outcome of his choices (reward or wrong-choice tone) changes.
- **Variants:** **Rail** (held to a horizontal rail) or **No rail** (free in the plane facing him), chosen per run. The criterion is the same for both.
- **Where it sits:** under Choices in the task menu, a task of its own rather than a training step. Some days it is all that runs. He should already make cued left/right reaches reliably (Cued Reaches, Horizontal, **Cued, one choice**).
- **Arm:** the free-move node at the maze start, SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile it accepts), damping 0.7, elbow 30; the elbow-positive park. The arm takes the apple back 0.5 s after every outcome (the snatch).
- **Don't** add haptic guidance to this task: the buzz grows toward the correct end, so it would give the answer away. `colour_rule.yaml` has no `haptic` block on purpose.

## The trial

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec`, then moves to the start pose. (Before the run's first trial, the SmartPad app must have handed over at this task's park; see [Running a session](#running-a-session).)
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (guarded; see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch tone (220 Hz, 800 ms), yellow flashes, no juice, the arm parks quickly, and a penalty wait follows. The window counts only fresh, valid force readings: if the robot state stalls, it waits (`quiet_state_wait`, "No valid robot state" on the dashboard).
3. **The cue.** The **whole ring** lights red or blue (`ring_cue.colours.rule_red` / `rule_blue`). Event `cue_colour` (red / blue), then `target` (the end that color means under the rule in force). Colors are drawn at random, never more than `rule.max_repeats` of the same color in a row.
4. **The go.** The go tone plays (1500 Hz, 800 ms). The red or blue stays lit until the arm has moved 1 cm (`cue_off`; `ring_cue.off_at: move`, as in every task but Foraging), so a monkey who looked away still sees the instruction. The response clock starts at `armed`.
5. **The choice.**
   - **Rail:** reaching an end of the rail, within `centre_out.end_tol_m` of it.
   - **No rail:** reaching `centre_out.free_reach_m` (0.12 m) to the left or the right of the start.

   The correct end gets the reward pulse, the reward tone (800 Hz, 800 ms) and the reward cue (the whole ring white). The wrong end gets the wrong-choice tone (400 Hz, 800 ms) and a dark ring.
6. **The snatch.** The arm holds where it is for `force_release.snatch_after_sec` (0.5 s), then parks at the quick retreat's speed, taking the apple from his hand (`snatch_wait`, `snatch`); the ring goes dark as it leaves, and the reward tone plays on. A wrong choice is treated the same way: there is no immediate retreat or extra time-out in this task.
7. **No choice** within `response_timeout_sec` (30 s) ends the trial as `response_timeout`: no tone, the ring dark; the arm holds 0.5 s, then snatches, as after a choice.
8. **The rule update.** After a choice, the block's window is updated. If the block now meets the criterion, the mapping flips for the next trial, and that trial's events start with `reversal`.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `reach` | He reaches the end the color means | Yes | Reward tone (800 Hz, 800 ms); whole ring white until the arm leaves 0.5 s later | Success |
| `reach_wrong` | He reaches the other end | No | Wrong-choice tone (400 Hz, 800 ms); ring dark; holds 0.5 s, then snatches; then `wrong_timeout_sec` at park (0 s by default) | Failure |
| `response_timeout` | No choice within `response_timeout_sec` | No | No tone; ring dark; holds 0.5 s, then snatches | Failure |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz, 800 ms); yellow flashes; quick park, then `quiet_gate.penalty_sec` | Failure |
| `smartpad_mismatch` | The cabinet reports another stiffness profile (checked before the go) | No | No go cue; the arm parks and the run holds at park until **Stop** | Aborted |
| `safety_trip`, `stop_requested`, `paused`, `arm_lost` | A safety limit, **Stop**, **Pause** or [the arm lost](../../README.md#arm-lost) | No | Ring dark; the arm parks | Aborted |

Only `reach` and `reach_wrong` count toward the criterion. A trial with no choice neither helps nor hurts it. With a burst reward (`reward_pulse.count` above 1), **Stop** cancels the pulses not yet sent; **Pause** lets an earned burst finish while the arm parks.

## Variants

| Tab | `free_move.rail_axis` | The arm | A choice is |
|---|---|---|---|
| **Rail** (default) | `y` | Held to one horizontal rail through the start, set by the monkey's reach (±0.15 m by default) | Reaching an end, within `centre_out.end_tol_m` |
| **No rail** | `frontal` | Free in the plane facing him: left, right, up and down, never toward or away | Reaching `centre_out.free_reach_m` to the left or right |

The tab is chosen before **Start** and holds for the run. With **No rail**, the arm also stays inside Free Move's box (`free_move.box.*`, `standard`: up to 1 cm above the start, ±18 cm sideways, 12 cm down). The box keeps an upward push away from the singular pose above the start. Keep `free_reach_m` inside the box's sideways reach.

Use **Rail** first. Move to **No rail** once he handles the rule on the rail. The dashboard notes when `free_reach_m` is beyond the monkey's profile reach.

## Settings to know

**Before the first session**

- The monkey's profile sets the feel, the reward and the rail ends (**Rail** only). Tune the feel in Free Move and save it to the profile first; the Color Rule then starts with it.
- `rule.red_end`: which end red means in block 1. Every run starts at block 1 with this mapping, so a run that never reaches criterion always rewards the same color-to-end pairing.
- `centre_out.end_tol_m` (**Rail**): both ends must lie at least 5 mm beyond it, or a hand that has not moved could score; a tolerance or a rail end that breaks this is refused on an edit and at **Start**, and by the node as a live change.
- **SmartPad (Per-run tab):** this task runs only on "Z lock 2500, X/Y 1000, rot 120"; the stiffness dropdown offers only that profile, and **Start** refuses another.
- `force_release.snatch_after_sec` (0.5 s, live): how long the arm holds after the outcome before it takes the apple back. The snatch itself is not a setting.
- **The cues are fixed.** The tones and the go, reward and early-touch colors are shown read-only under **Fixed**. Red and blue (`ring_cue.colours.rule_red` / `rule_blue`) are this task's own cue colors.

**Between sessions, as he learns**

- `rule.criterion_pct`, `rule.window`, `rule.min_trials`: the criterion. A lower criterion or a shorter window gives more reversals per session; a longer `min_trials` keeps blocks long enough to measure learning.
- `centre_out.free_reach_m` (**No rail**): the choice distance. Shorter is easier.
- **Elastic** (`free_move.spring.enabled`, `stiffness_n_per_m`, off): harder to push the farther the apple is from the start, along the rail or in the plane; see [The elastic](free-move.md#the-elastic).
- `quiet_window_sec`, or the staircase `quiet_ramp.*`: lengthen the wait as he learns to hold still.

**Live, during a run**

All the `rule.*` settings are live. They apply from the next choice, and the block is not reset. The block's count and window carry over, so a new criterion can trigger a reversal on the very next choice. The tab (**Rail** / **No rail**) is not live.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move (handling, feel tuned and saved to the profile), then Cued Reaches, Horizontal, up to **Cued, one choice** with green arc cues. The ring then tells him where to go; here the whole ring lights, and only its color says which end. The reward and wrong-choice tones are the same as in Cued Reaches, so he arrives knowing what they mean.
2. **First sessions, Rail,** with the default criterion.
3. **Reversals:** follow `choices_to_criterion` in `sessions.csv` across days. It should fall as he learns that the rule flips.
4. **No rail,** once reversals on the rail are routine.

If he keeps choosing one end whatever the color, `chosen_end` in `trials.csv` shows it. Lowering `rule.max_repeats` breaks up long runs of one color.

## Before the first session

Do these without a monkey, from `kuka test`:

- [ ] **Park and the first move.** With the task selected, *Before you start* lists **Park pose** elbow positive, and the SmartPad app (the version with the per-task park) takes the arm there; after **Start** the first move is short. Started with the elbow-negative park chosen by hand instead, the run shows **First move refused** and does not move.
- [ ] **SmartPad profile.** On the Per-run tab the stiffness dropdown lists only "Z lock 2500, X/Y 1000, rot 120".
- [ ] Red and blue are clearly different from where the monkey sits, with the whole ring lit.
- [ ] **Outcome cues.** A correct end plays the 800 Hz tone with the white ring; a wrong end plays the 400 Hz tone with the ring dark; a time-out plays nothing. Each tone lasts 800 ms.
- [ ] **Snatch.** After a correct end, a wrong end or a time-out, the arm holds 0.5 s, then parks whether or not the apple is held, and is not violent against a firm grip.
- [ ] A reversal leaves no trace he could perceive: the same go cue, the same tones for a correct and a wrong end, the same arm feel. Only which end pays changes.
- [ ] **Rail:** pushing along the rail to each end registers the choice, with the right outcome for the color.
- [ ] **No rail:** the plane feels free, the arm stays in the box, and 12 cm left and right is comfortable from the chair.
- [ ] With a monkey's profile selected, Start uses it: the run file header names the profile version, and the recording folder has `subject_profile.yaml`.

## Running a session

- **Before Start**, the SmartPad app must be running: start it once per session, with this task selected on the dashboard (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). If it holds the other park (the elbow-negative park, chosen by hand on the SmartPad), **Start** waits for **Use** on the SmartPad, which moves the arm to this task's park (elbow positive) high over the base; then the run starts by itself. If the dashboard shows **First move refused** anyway (an older app, or one the dashboard cannot hear), nothing moves: press **Stop**, restart the app with this task selected, then **Start** again.
- **Before Start**, with the chair empty: **Calibrate** in the top bar's Set-up step measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Run pane** shows the tab (**Mode**), the **Block**, the **Mapping** in force and the **Criterion window** (% correct over the window, as of the last trial).
- **Pause**, not **Stop**, for a break: the block and its window survive a Pause. A Stop and a new Start begin again at block 1 with `rule.red_end`. **Stop** also cancels any reward pulses still to come; **Pause** lets an earned burst finish.
- The pre-task calibration and the quiet window need valid, fresh force readings: a dropout fails the calibration (**Resume** redoes it) or makes the window wait ("No valid robot state"; check FRI).

No problems recorded yet; this task has not been run on the rig.

## Data

**Events:** `reversal` (first trial of a new block; argument = the new mapping), `cue_colour` (red / blue), `target` (the end the color means), then `reach` or `reach_wrong` with the end chosen, or `response_timeout`; then `snatch_wait` and `snatch`. Recordings from before 2026-12-04 have `release_wait` and `released` instead.

**Sidecar:** each trial has a `rule` block with the state before the choice: the mapping, the block number, the choices so far in the block, and the window's % correct.

**Learning measures:** `correct` per trial; per session, `pct_right` (correct choices), `n_reversals` and `choices_to_criterion` (mean choices per completed block). The columns are listed in the reference below.

## Code

- [`helpers/rule_schedule.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/rule_schedule.py): the mapping, the criterion and the reversals (no ROS; tested in [`test_rule_schedule.py`](../../sinthlab_bringup/test/test_rule_schedule.py)).
- [`actions/centre_out.py`](../../sinthlab_bringup/sinthlab_bringup/actions/centre_out.py): the reach and its ends; `centre_out.target: rule` (fixed in this task; the node refuses another value).
- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the trial.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `ColourRuleTables`: the table columns.

## Open questions and history

- 2026-12-11 (Zach, 2026-12-07): the go cue stays lit until the reach starts, in every task but Foraging (`ring_cue.off_at: move`, now a standard cue: fixed, and checked by CI in every task YAML), so a monkey who looked away still sees it and green comes to mean go. Here the red or blue instruction used to go dark at the go tone, after about 0.3 s.
- 2026-12-05 (Zach): the apple's force sensor is recorded in every task (`end_effector.fsr_rate_hz` 100), ready for when it is installed.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#25): the snatch is the standard in every task and `force_release.snatch` is gone (Zach). This task used to wait for his hand to let go; it now holds 0.5 s after every outcome, time-outs included, then parks at the quick-retreat speed.
- 2026-12-04 (#37): the standard cues (Zach). The old confirmation tone for either choice (800 Hz, 350 ms) is gone: a correct end plays the reward tone (800 Hz, 800 ms), a wrong end the new wrong-choice tone (400 Hz, 800 ms). The go tone is 800 ms (was 500 ms). A reversal still changes no cue: the outcome of his choices is the only sign.
- 2026-12-04 (#29, #30, #32, #34, #39): every rail end at least 5 mm beyond `centre_out.end_tol_m`; force guards need valid, fresh readings; the Z-lock profile enforced on the Per-run tab; **Stop** cancels pending reward pulses, **Pause** does not; the SmartPad app hands over at this task's park, and a first move across the straight elbow is refused.
- 2026-12-03: page written as the example for the task page standard.
- 2026-11-24: one reward cue in every task, the whole ring white. White because red and blue are this task's cues.
- 2026-11-23: built as a tab on Move Horizontal, then made a task of its own the same day (Zach): some days it is all that runs. **Rail** and **No rail** added, with the same criterion.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `colour_rule`

| | |
|---|---|
| Dashboard | Choices › Color Rule |
| Tabs | **Rail** · No rail (default in bold). They set `free_move.rail_axis`, per-run: chosen before Start. |
| Parameter file | [`colour_rule.yaml`](../../sinthlab_bringup/config/colour_rule.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=colour_rule` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 58 live, 72 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Red target in the first block | `rule.red_end` | `"right"` | `left` · `right` · `down` · `up` | Live | Target end for red in the first block (left or right). Blue cues the opposite end. |
| Criterion window [choices] | `rule.window` | `20` | 1 – 100 | Live | Number of recent choices used to evaluate performance within a block |
| Criterion [% correct] | `rule.criterion_pct` | `80.0` | 50 – 100 | Live | Correct choices required for a reversal [% of the criterion window] |
| Min choices per block | `rule.min_trials` | `20` | 1 – 200 | Live | Minimum choices in a block before a reversal can occur |
| Max repeats of one color | `rule.max_repeats` | `3` | 0 – 20 | Live | at most this many trials in a row with the same cue colour (0 = no cap) |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | Rail: this close to an end counts as reaching it [m] *Only in: Rail.* |
| No-rail choice distance [m] | `centre_out.free_reach_m` | `0.12` | 0.03 – 0.2 | Live | No rail: reaching this far to the left or right of the start is the choice [m] *Only in: No rail.* |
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
| Left (`reach.left_m`) | `free_move.rail_min_m` | `-0.15` | Per-run |
| Right (`reach.right_m`) | `free_move.rail_max_m` | `0.15` | Per-run |

<details>
<summary>All live settings (58)</summary>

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
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Rail: this close to an end counts as reaching it [m] *Only in: Rail.* |
| `centre_out.free_reach_m` | `0.12` | 0.03 – 0.2 | No rail: reaching this far to the left or right of the start is the choice [m] *Only in: No rail.* |
| `rule.red_end` | `"right"` | `left` · `right` · `down` · `up` | Target end for red in the first block (left or right). Blue cues the opposite end. |
| `rule.window` | `20` | 1 – 100 | Number of recent choices used to evaluate performance within a block |
| `rule.criterion_pct` | `80.0` | 50 – 100 | Correct choices required for a reversal [% of the criterion window] |
| `rule.min_trials` | `20` | 1 – 200 | Minimum choices in a block before a reversal can occur |
| `rule.max_repeats` | `3` | 0 – 20 | at most this many trials in a row with the same cue colour (0 = no cap) |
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
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Rail, No rail.* |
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
| `ring_cue.lit` | `["left", "right"]` |  | the left and right arcs, with the rule off and no choice; all, or directions (up, right, down, left) |
| `ring_cue.colours.rule_red` | `[255, 0, 0, 0]` | 0 – 255 | colour rule: the red cue, the whole ring |
| `ring_cue.colours.rule_blue` | `[0, 0, 255, 0]` | 0 – 255 | colour rule: the blue cue, the whole ring |

</details>

<details>
<summary>All per-run settings (72)</summary>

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
| `experiment` | `"colour_rule"` |  | Color Rule: the experiment this YAML runs, on the free-move node |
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
| `free_move.rail_min_m` | `-0.15` | -0.3 – 0 | the rail's -Y end, from the start [m]: the equilibrium stops there |
| `free_move.rail_max_m` | `0.15` | 0 – 0.3 | the rail's +Y end, from the start [m] |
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
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail or the box bounds the motion) |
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

- `target`: the end the cue colour means (the correct end)
- `chosen_end`: the end chosen, blank if none
- `correct`: 1 = the end the colour means, 0 = the other end, blank = no choice
- `cue_colour`: the cue colour (red / blue)
- `mapping`: the mapping in force this trial (red=&lt;end>,blue=&lt;end>)
- `block`: block number (1 = before the first reversal)
- `choices_in_block`: choices already made in this block, before this trial
- `window_pct`: % correct over the criterion window, before this trial
- `reversal`: 1 = first trial after a reversal (the mapping just flipped, unsignaled)

**sessions.csv**

- `n_reversals`: rule reversals reached
- `choices_to_criterion`: mean choices per completed block

</details>
<!-- END GENERATED: reference -->
