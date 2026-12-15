# Foraging

Search the arena for hidden rewards. One environment per session, new each day.

**Status:** Built. In `main` with tests and demo mode; not yet run on the rig (2026-12-04).

## At a glance

- **What it measures:** learning where hidden reward zones are within one session. The arena and the zones stay the same on every trial of the day, so the search should get shorter and more direct as the session goes on.
- **One trial:** after the go cue he moves the apple freely inside a felt arena until he has found every zone, or until the time limit. Every trial starts from the same place, the start pose, near the arena's centre.
- **Juice:** each zone pays once per trial, when his hand has stayed in it for `forage.dwell_sec` (0 s, on entry, by default), with the reward cue (the 800 Hz reward tone and the whole ring white). Several zones give several rewards in one trial.
- **Help:** a warm-zone cue lights the ring amber while his hand is near a zone he has not yet emptied. By default it narrows over the first trials of the run, then fades and goes off.
- **Variants:** **Plane** (the plane facing him; zones are circles) or **3-D** (zones are spheres), chosen per run.
- **Where it sits:** under Search in the task menu: a task of its own, and also a training stage. He should handle the arm in Free Move first.
- **Arm:** the free-move node at Move Vertical's start (5 cm below the maze start, as N-Choice), inside a custom box: about 30 cm side to side, 13 cm up and down, 8 cm in depth. SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile the dashboard offers for this task, and checked before every go cue), damping 0.7, elbow 30, park elbow positive. The feel comes from the monkey's profile (see [Free Move](free-move.md)).
- **Watch out:** the time limit is `forage.time_limit_sec` (60 s), not the profile's **Time to respond** (`response_timeout_sec` is unused here). A probe has its own length, `forage.probe_sec`. The arm never waits for him to let go: 0.5 s after the trial ends it takes the apple back to park.

## The trial

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec`, then moves to the start pose.
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (guarded; see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch cue (the 220 Hz tone, yellow flashes), no juice, the arm parks quickly, and a penalty wait follows.
3. **The trial's plan.** The warm-zone cue's radius and brightness for this trial are set, and whether it is a probe (event `probe`); they go into the sidecar's `forage` block.
4. **The go cue.** The whole ring lights green for about 300 ms (`cue_preview`), then goes dark as the go tone (1500 Hz, 800 ms) plays (`cue_go`). In this task the light always goes out at the go; `ring_cue.off_at` is not used. The search clock starts at `armed`: `forage.time_limit_sec` for a search, `forage.probe_sec` for a probe.
5. **The search.** The arm follows his hand in the plane facing him (**Plane**) or in 3-D (**3-D**), inside the arena's walls, which he feels as a soft wall (see [Free Move](free-move.md) for the box). While his hand is within the warm radius of a zone he has not emptied this trial, the ring lights amber (`warm_on`, then `warm_off` when he leaves that radius).
6. **A zone pays.** Entering a zone is `zone_enter`. Once his hand has stayed in it for `forage.dwell_sec`, it pays: `zone` with its index, the reward pulse, and the reward cue: the reward tone (800 Hz, 800 ms) and the whole ring white for 1 s; then the ring goes dark, or amber again near another zone. The white ring and the tone come at once on every zone. The pulses of zones found in quick succession wait for each other and never overlap: a zone found while the previous zone's burst still runs gets its ring and tone on arrival, and its pulses follow when the valve is free (Zach, 2026-12-14). The tone and the white ring follow the reward itself: after **Stop**, the zone is still marked and counted, with no tone and no white ring. Entering a zone already emptied this trial is `zone_revisit`, and pays nothing.
7. **The end.**
   - **Every zone found:** `forage_done`, at once on the last zone. If its pulses are still queued behind the previous zone's burst, they play out while the arm parks and at park, and the next trial waits for them. **Pause** lets them finish; **Stop** cancels them. That zone's reward tone is the only tone; there is no separate end tone. If that zone paid, the ring stays white until the arm leaves.
   - **Time up:** no more zones by `forage.time_limit_sec` (60 s) ends the trial as `response_timeout`, in silence, with the ring dark. The zones found by then have paid.
   - **A probe trial** (if probes are on) has no warm cue and pays nothing. It runs on its own clock, `forage.probe_sec` (20 s), whatever `forage.time_limit_sec` is, and ends as `probe_end`, in silence, with the ring dark.
8. **The snatch and park.** However the trial ended, the arm holds where it is for `force_release.snatch_after_sec` (0.5 s; event `snatch_wait`), then leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`), taking the apple from his hand whether or not he still holds it (`snatch`). The ring goes dark as it leaves; a reward tone already playing carries on.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `zone` (not an outcome) | His hand stays `forage.dwell_sec` in a zone not yet emptied this trial | Yes, once per zone per trial | Reward tone (800 Hz); whole ring white for 1 s | (the trial goes on) |
| `forage_done` | The last zone is found | Yes (the last zone's) | That zone's reward tone only; whole ring white until the arm leaves | Success |
| `response_timeout` | `forage.time_limit_sec` from `armed` before every zone has paid (not on a probe) | The zones found have paid | Silent; ring dark | Failure |
| `probe_end` | A probe trial reaches `forage.probe_sec` | No | Silent; ring dark | Neither (blank) |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz); yellow flashes | Failure |
| `safety_trip`, `smartpad_mismatch`, `go_cue_failed`, `stop_requested`, `paused`, `arm_lost` | A safety limit, the wrong SmartPad profile, an unconfirmed go cue, **Stop**, **Pause** or [the arm lost](../../README.md#arm-lost) | No more zones | | Aborted |

A time-out after some zones were found is still a failure in `success`; `n_found` says how far he got. Probes are left out of the scoring: `success` is blank for a probe in `trials.csv`, and `pct_completed`, `n_searches` and `pct_all_found` in `sessions.csv`, the run summary and the Run pane's counts leave probes out. The summary's notes say "N trials and M probes". A probe that ends in `go_cue_failed` or `safety_trip` still counts as aborted.

Every tone lasts 800 ms, and the cues are the same in every task (root README, [The cues](../../README.md#the-cues-the-same-in-every-task)). After `forage_done`, `response_timeout` and `probe_end` the arm holds 0.5 s, then snatches the apple back to park; after an early touch or an abort it parks at once.

## Variants

| Tab | `free_move.rail_axis` | The arm | A zone is |
|---|---|---|---|
| **Plane** (default) | `frontal` | Free in the plane facing him: left, right, up and down, never toward or away | A circle of `forage.zone_radius_m` |
| **3-D** | `none` | Free in every direction, including 3 cm toward him and 5 cm away | A sphere of `forage.zone_radius_m` |

The tab is chosen before **Start** and holds for the run, with the rest of the environment. Use **Plane** first; **3-D** adds depth to the search but has only 8 cm of it.

The arena is the box `free_move.box.*` (always the custom box), as a `rectangle` or an `ellipse` (`free_move.box.shape`: the ellipse, or the ellipsoid in 3-D, inscribed in the box). Both are per-run.

## Settings to know

**Before the first session**

- The monkey's profile sets the feel and the reward. Tune the feel in Free Move and save it to the profile first.
- The arena (`free_move.box.*`, per-run). The dashboard and the experiment at start-up refuse a box the arm cannot reach in a safe posture from this start.
- `forage.seed` (**Environment (0 = today's)**, per-run). 0 gives today's environment, from the date and the monkey: the same all day, so a restart keeps it, and new the next day. Any other number repeats that environment; the seed in use is in the start-up log and in the `seed` column. The `test` subject has its own environment each day.

**Between sessions, as he learns**

- `forage.n_zones` and `forage.zone_radius_m` (**Zones**, **Zone radius [m]**, per-run): one large zone at first, then several smaller ones. An edit that makes the zones not fit with their margins (`forage.wall_margin_m`, `start_clear_m`, `min_gap_m`) is refused with the reason, and so is Start. The default arena takes at most 2 zones of 3 cm, or 4 to 5 of 2 cm, in **Plane**; in **3-D** its 8 cm depth takes zones of up to about 3 cm radius. Zones are placed from the seed, so near that limit a setting that fits one day can be refused the next.
- `free_move.box.shape`: the rectangle or the ellipse.

**Live, during a run**

- `forage.dwell_sec` (**Dwell to pay [s]**): 0 at first, raised over training so that only a stop in the zone pays, not passing through it.
- `forage.time_limit_sec` (**Search time limit [s]**, 60 s). It limits searches only; a probe always lasts `forage.probe_sec` (20 s).
- `force_release.snatch_after_sec` (0.5 s): how long the arm holds after the trial's end before it takes the apple back to park. The 0.8 s reward tone plays on as the arm leaves.
- `warm.mode` (**Warm-zone cue**): `schedule` (the default), `always` (full radius and brightness on every trial, the training version) or `off`. With `schedule`, over the first `warm.shrink_trials` trials (5) the warm radius shrinks from `warm.start_factor` (2.5) times the zone radius to `warm.fade_factor` (1.5) times it; over the next `warm.fade_trials` (5) the cue holds that radius while it dims; then it is off. With the defaults the radius is 2.5, 2.25, 2, 1.75 and 1.5 times the zone radius on trials 1-5 at full brightness, then 1.5 times on trials 6-10 at 5/6, 4/6, 3/6, 2/6 and 1/6 brightness, and off from trial 11. `warm.fade_factor` above 1 is what makes the fade visible: at the zone radius the cue would light only once his hand is in the zone, which with `forage.dwell_sec` 0 pays at once and gives the ring to the reward cue. `warm.fade_factor` may not exceed `warm.start_factor` with `schedule` (the radius only shrinks). The shrink reaches `warm.fade_factor` on its last trial, so with `warm.shrink_trials` 1 that one trial is already at `warm.fade_factor` and `warm.start_factor` is not used; use 2 or more to start wider. The schedule counts every trial of the run, early touches and paused trials included, and starts again at a new **Start**.
- `probe.probability` (**Probe trials [fraction]**, 0 = none) and `probe.after_trial` (10): probes test where he searches without the cue or rewards. Unrewarded trials weaken learning, so keep them rare.

The environment (the tab, the arena, the seed, the zones) is not live: it must not change within the session.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move in its box (handling, feel tuned and saved to the profile).
2. **First sessions, Plane,** one large zone (`forage.zone_radius_m` 0.04 or 0.05 m), `forage.dwell_sec` 0, and `warm.mode: always`, so the amber cue leads him to it on every trial.
3. **The cue withdrawn:** `warm.mode: schedule`, so it narrows and fades over each session's first trials.
4. **Harder searches:** a dwell that rises over sessions, then more and smaller zones, then **3-D**.
5. **Probes,** rarely, once he finds the zones quickly without the cue.

Within a session, `t_all_s`, `path_m` and `revisits` in `trials.csv` should fall as he learns where the zones are; `t_all_first3_s` against `t_all_last3_s` in `sessions.csv` sums this up per session. If he stops searching, go back to `warm.mode: always` or a larger zone.

## Before the first session

Do these without a monkey, from `kuka test`:

- [ ] With Foraging selected on the dashboard, the SmartPad app's dialog shows **Park pose** "Elbow positive", and the app puts the arm at that park. At **Start** the log says "First move: the arm is on this task's side of the elbow", and the first move is short. The **Per-run** tab's stiffness list offers only the Z-lock profile.
- [ ] The arena passes the start-up posture check at this start, in **Plane** and in **3-D**.
- [ ] The ellipse wall (`free_move.box.shape: ellipse`) feels like a wall, as the rectangle's does.
- [ ] The amber warm cue reads clearly from where the monkey sits, and differs from the white reward, the green go and the yellow early-touch flashes. The fade lights fewer of the ring's pixels, each in the full amber, so it keeps its hue at `visual_cue.brightness` 0.02 (dimming the colour itself turned it red, then dark, on the rig on 2026-12-14). With `warm.fade_trials` 5 the steps are 50, 40, 30, 20 and 10 of the 60 pixels: check that every step is amber and that each looks fainter than the one before.
- [ ] With `warm.shrink_trials` 0 and `warm.fade_trials` 5 (`forage.dwell_sec` 0), moving the apple slowly toward the zone lights the amber cue about half a zone radius before the zone pays, on each of the five trials, with fewer pixels each time; trial 6 has no cue.
- [ ] With `forage.dwell_sec` at 1 s, passing through a zone pays nothing and staying in it pays: the reward tone (800 Hz, 800 ms), the white ring for 1 s, and the pulse.
- [ ] With two zones close together, both reward tones play, one after the other, and the log has no "Audio cue skipped because playback was delayed". With `reward_pulse.count` 3 and the second zone reached during the first zone's burst: its white ring and tone come as the hand reaches it, and its drops follow the first burst. If it is the last zone, the hold and the park start at once, and its drops play out while the arm parks and at park.
- [ ] Finding the last zone plays its reward tone and no other tone; the ring stays white, then the arm holds 0.5 s and parks at the quick-retreat speed, whether or not the apple is held. A time-out does the same, silent and with the ring dark.
- [ ] With `reward_pulse.count` 3, **Stop** right after a zone pays: the pulses not yet sent do not fire, and the trial's `reward_bursts` in `trials.csv` shows the pulses sent of 3 (for example `1/3`).
- [ ] Zones pay where the Arm view draws them.
- [ ] A restart the same day keeps the environment: the same seed in the start-up log, the same zones.
- [ ] With `probe.probability` 1, `probe.after_trial` 1, `forage.time_limit_sec` 10 and `forage.probe_sec` 20, a trial runs without the warm cue, pays nothing and ends as `probe_end` after 20 s, with `success` blank in `trials.csv`. With `probe.probability` back at 0, the next search ends as `response_timeout` after 10 s.

## Running a session

- **Before Start**, the SmartPad app must be running: start it once per session, with Foraging selected on the dashboard (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). If it holds the other park (the elbow-negative park, chosen by hand on the SmartPad), **Start** waits for **Use** on the SmartPad, which moves the arm to this task's park (elbow positive) high over the base; then the run starts by itself. If the dashboard shows **First move refused** anyway (an older app, or one the dashboard cannot hear), nothing moves: press **Stop**, restart the app with Foraging selected, then **Start** again.
- **Before Start**, with the chair empty: **Calibrate** in the top bar's Set-up step measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Run pane** shows **Mode** (Plane or 3-D), **Zones found · last trial**, **Time to all · last 5** and the **Warm-zone cue**'s brightness on the last trial, with the shared tiles. The Arm view draws the arena and today's zones. The shared tiles leave probes out; hovering over **Trials** shows how many.
- **Pause**, not **Stop**, for a break: the environment and the warm cue's schedule survive a Pause, and the rewards of zones already found finish while the arm parks. **Stop** cancels every reward pulse not yet sent, queued zone rewards included. After a **Stop**, a new **Start** the same day has the same environment, but the schedule starts again at trial 1.

No problems recorded yet; this task has not been run on the rig.

## Data

**Events:** `probe` (before the go, on a probe trial), `warm_on` / `warm_off`, `zone_enter`, `zone` and `zone_revisit` (each with the zone's index), then `forage_done`, `response_timeout` or `probe_end`, then `snatch_wait` (with the hold in seconds) and `snatch` as the arm leaves.

**Sidecar:** each trial has a `forage` block (the seed, the space, the arena's shape, the zone radius, the zones' centres from the start, the warm radius and brightness, probe or not, the dwell) and a `forage_result` block (the zones in the order found, `paid` (the zones that sent a reward), the time each was found from the go, revisits, the path length, the time the cue was lit). Each reward is in the sidecar's `rewards` list with its burst id; a burst that **Stop** cut short also has `issued` and `cancelled`, and `trials.csv` shows each reward's pulses sent of those scheduled in `reward_bursts`. A trial ended by an early touch, **Pause** or **Stop** has no `forage_result`.

**Learning measures:** per trial, `n_found`, `all_found`, `t_first_s`, `t_all_s`, `revisits` and `path_m`; per session, `pct_all_found` and the median time to find all over the first and the last three searches. The columns are listed in the reference below.

## Code

- [`helpers/forage.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/forage.py): the day's seed, the zones, the arena's walls, the warm cue's schedule, probes and the zone tracker (no ROS; tested in [`test_forage.py`](../../sinthlab_bringup/test/test_forage.py)).
- [`actions/forage.py`](../../sinthlab_bringup/sinthlab_bringup/actions/forage.py): runs the search, marks the zones, drives the warm cue, and gives a zone's reward cue only when its reward was sent (`last_paid()` for the last zone).
- [`helpers/standard_cues.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the reward cue, the same in every task.
- [`helpers/experiment_control.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/experiment_control.py): the reward pulses, queued so that zones' bursts never overlap, and cancelled by **Stop** (tested in [`test_reward_burst.py`](../../sinthlab_bringup/test/test_reward_burst.py)).
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the arm in the arena, its walls and the start-up posture check.
- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the trial.
- [`experiment_ctrl_gui/server.py`](../../experiment_ctrl_gui/server.py) refuses Start when the zones do not fit; [`experiment_ctrl_gui/live_view.py`](../../experiment_ctrl_gui/live_view.py) draws the arena and the zones.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `ForageTables`: the table columns.

## Open questions and history

- 2026-12-11 (Zach's 2026-12-07 rig check, follow-up 7): `warm.fade_factor`, the warm radius the cue holds while it fades (default 1.5 times the zone radius), which is also where the shrink ends. Before, the shrink ended at the zone radius and every fade trial held it there, so with `forage.dwell_sec` 0 the cue lit only with the hand already in the zone, which paid at once: with **Trials to shrink** 0 and **Trials to fade** 5 there was no cue at all, and with the defaults the last shrink trial and all five fade trials showed none. Zach chose 1.5 times the zone radius over fading at the start radius.
- 2026-12-05 (Zach): an edit to the zones or the arena that leaves no room for them is refused when it is made, not only at Start (the dashboard's checks are one list, `settings_check.py`).
- 2026-12-05 (Zach): the apple's force sensor is recorded in every task (`end_effector.fsr_rate_hz` 100), ready for when it is installed.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 ([#40](https://github.com/sinthlab/sinthlab-kuka-stack/pull/40)): the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together. A zone found while the previous zone's reward is still running gets its tone when its own pulse goes, no longer on entry.
- 2026-12-04 ([#28](https://github.com/sinthlab/sinthlab-kuka-stack/pull/28)): a probe runs on its own clock, `forage.probe_sec`, whatever `forage.time_limit_sec` is, and ends as `probe_end`. Before, a shorter search limit cut it short as `response_timeout`. Scoring leaves probes out: the run summary, `success_pct` in `sessions.csv` and `success` in `trials.csv` (blank for a probe), older probes included.
- 2026-12-04 ([#34](https://github.com/sinthlab/sinthlab-kuka-stack/pull/34)): a zone plays the reward tone and flashes the white ring only when its reward was actually sent, and the last zone's white ring at the trial's end needs `last_paid()`. Before, with `reward_pulse.enabled` false, zones still gave the cue. **Stop** cancels every reward pulse not yet sent, queued zone rewards included; **Pause** does not (Zach, 2026-12-03). New: `forage_result.paid`, and the common `trials.csv` columns `reward_bursts` and `reward_gap_ms`.
- 2026-12-04 ([#25](https://github.com/sinthlab/sinthlab-kuka-stack/pull/25)): the arm no longer waits for him to let go. After every end (all found, time up, a probe's end) it holds `force_release.snatch_after_sec` (0.5 s), then parks at the quick-retreat speed (events `snatch_wait`, `snatch`, which replace `release_wait`, `released`). `force_release.snatch` is gone (Zach, after a rig test).
- 2026-12-04 ([#37](https://github.com/sinthlab/sinthlab-kuka-stack/pull/37)): the cues are the same in every task. A zone's reward tone is 800 Hz, 800 ms (it was 1800 Hz, 300 ms), and the confirmation tone at the last zone is gone, so the question of whether both tones were audible together no longer arises. Reward tones are never dropped: two zones close together play one after the other. The go tone lasts 800 ms (it was 500 ms).
- 2026-12-04 ([#39](https://github.com/sinthlab/sinthlab-kuka-stack/pull/39)): the SmartPad app hands over at this task's own park (elbow positive), set in a sixth dialog, **Park pose**. A first move from the other side, or near a straight elbow, is refused (**First move refused**).
- 2026-12-04 ([#32](https://github.com/sinthlab/sinthlab-kuka-stack/pull/32)): the dashboard offers, sends and starts only the Z-lock profile for this task, the one the trial guard requires.
- 2026-12-04 ([#33](https://github.com/sinthlab/sinthlab-kuka-stack/pull/33)): the subject reaches the node exactly as typed (`001` stays `001`), so the node's day seed uses the same subject as the dashboard's check that the zones fit.
- 2026-12-03: page written.
- 2026-11-25: changes shared by every free-move task: the quiet window starts at 0.5 s, with an optional staircase; an early touch gets a quick retreat and yellow flashes; the resting force is calibrated at Start, before the monkey is in.
- 2026-11-24: designed with Zach and built the same day: one environment per session, Plane or 3-D, rectangle or ellipse, zones placed from a seed of the date and the monkey, a fixed start, a dwell that rises over training, a warm-zone cue that narrows then fades (on throughout in the training version), probes off by default. No context cue: one environment per session needs none.
- Open: the warm cue's schedule and `probe.after_trial` count every trial of the run, early touches included. With the defaults, trial 10 is still the last fade step, so probes can start one trial before the cue is off. Should they count searches only?
- Open: whether the zones fit is found by placing them from the seed, so a setting near the limit fits on some days and is refused on others (3 zones of 3 cm in **Plane** fitted on 1 day in 40, checked offline). Should Start then try another placement, or should the limit be stated per arena?
- Not built yet: random starts, an L-shaped arena, zones that deplete within a session (patch depletion).

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `forage`

| | |
|---|---|
| Dashboard | Search › Foraging |
| Tabs | **Plane** · 3-D (default in bold). They set `free_move.rail_axis`, per-run: chosen before Start. |
| Parameter file | [`forage.yaml`](../../sinthlab_bringup/config/forage.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=forage` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 59 live, 77 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Zones | `forage.n_zones` | `1` | 1 – 6 | Per-run | how many hidden zones; train with one large zone, then several smaller |
| Zone radius [m] | `forage.zone_radius_m` | `0.03` | 0.01 – 0.06 | Per-run | each zone's radius [m] |
| Arena shape | `free_move.box.shape` | `"rectangle"` | `rectangle` · `ellipse` | Per-run | the arena's shape: rectangle \| ellipse (the ellipse, or ellipsoid in 3-D, inscribed in the box). Per-run |
| Dwell to pay [s] | `forage.dwell_sec` | `0.0` | 0 – 5 | Live | LIVE: the hand must stay in a zone this long before it pays [s]; 0 = on entry; raise over training |
| Warm-zone cue | `warm.mode` | `"schedule"` | `schedule` · `always` · `off` | Live | schedule \| always \| off |
| Warm radius at first [x zone] | `warm.start_factor` | `2.5` | 1 – 6 | Live | the warm radius at first, as a multiple of the zone radius (>= 1) |
| Trials to shrink | `warm.shrink_trials` | `5` | 0 – 50 | Live | trials over which the warm radius shrinks from start_factor to fade_factor |
| Warm radius while fading [x zone] | `warm.fade_factor` | `1.5` | 1 – 6 | Live | the warm radius while the cue fades, as a multiple of the zone radius (1 to start_factor); the last shrink trial ends at it |
| Trials to fade | `warm.fade_trials` | `5` | 0 – 50 | Live | then trials over which the cue fades to off: fewer of its pixels light, each the full colour, so it stays amber |
| Probe trials [fraction] | `probe.probability` | `0.0` | 0 – 1 | Live | chance that a trial is a probe, from after_trial on; 0 = none (unrewarded trials weaken learning) |
| Probes from trial | `probe.after_trial` | `10` | 1 – 500 | Live | probes only from this trial on; with the warm schedule set here (5 + 5) trial 10 is the cue's last, faintest step (1/6) and it is off from trial 11 |
| Probe length [s] | `forage.probe_sec` | `20.0` | 5 – 120 | Live | LIVE: how long a probe trial lasts [s], whatever time_limit_sec is (a probe has no search limit) |
| Search time limit [s] | `forage.time_limit_sec` | `60.0` | 5 – 600 | Live | LIVE: the longest search from the go [s] (response_timeout); the zones found by then have paid |
| Environment (0 = today's) | `forage.seed` | `0` |  | Per-run | 0 = today's environment (from the date and the monkey: the same all day, new each day); any other number repeats that environment |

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one search |
| `forage.time_limit_sec` | `60.0` | 5 – 600 | LIVE: the longest search from the go [s] (response_timeout); the zones found by then have paid |
| `forage.dwell_sec` | `0.0` | 0 – 5 | LIVE: the hand must stay in a zone this long before it pays [s]; 0 = on entry; raise over training |
| `forage.probe_sec` | `20.0` | 5 – 120 | LIVE: how long a probe trial lasts [s], whatever time_limit_sec is (a probe has no search limit) |
| `warm.mode` | `"schedule"` | `schedule` · `always` · `off` | schedule \| always \| off |
| `warm.start_factor` | `2.5` | 1 – 6 | the warm radius at first, as a multiple of the zone radius (>= 1) |
| `warm.shrink_trials` | `5` | 0 – 50 | trials over which the warm radius shrinks from start_factor to fade_factor |
| `warm.fade_factor` | `1.5` | 1 – 6 | the warm radius while the cue fades, as a multiple of the zone radius (1 to start_factor); the last shrink trial ends at it |
| `warm.fade_trials` | `5` | 0 – 50 | then trials over which the cue fades to off: fewer of its pixels light, each the full colour, so it stays amber |
| `probe.probability` | `0.0` | 0 – 1 | chance that a trial is a probe, from after_trial on; 0 = none (unrewarded trials weaken learning) |
| `probe.after_trial` | `10` | 1 – 500 | probes only from this trial on; with the warm schedule set here (5 + 5) trial 10 is the cue's last, faintest step (1/6) and it is off from trial 11 |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | unused here: a search's limit is forage.time_limit_sec (this one is the monkey profile's pacing) |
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
| `ring_cue.colours.warm` | `[255, 96, 0, 0]` | 0 – 255 | the warm-zone cue -- amber, faded by lighting fewer pixels (the trial's brightness); no other cue uses it |

</details>

<details>
<summary>All per-run settings (77)</summary>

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
| `experiment` | `"forage"` |  | Foraging: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `forage.seed` | `0` |  | 0 = today's environment (from the date and the monkey: the same all day, new each day); any other number repeats that environment |
| `forage.n_zones` | `1` | 1 – 6 | how many hidden zones; train with one large zone, then several smaller |
| `forage.zone_radius_m` | `0.03` | 0.01 – 0.06 | each zone's radius [m] |
| `forage.min_gap_m` | `0.02` | 0 – 0.1 | zones at least this far apart, edge to edge [m] |
| `forage.wall_margin_m` | `0.005` | 0 – 0.05 | zones at least this far inside the arena's walls [m] |
| `forage.start_clear_m` | `0.03` | 0 – 0.1 | zones at least this far from the start, edge to centre [m] |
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
| `free_move.box.preset` | `"custom"` | `standard` · `more_x` · `most_x` · `centred` · `custom` | foraging's arena is always the custom box: the six values below |
| `free_move.box.shape` | `"rectangle"` | `rectangle` · `ellipse` | the arena's shape: rectangle \| ellipse (the ellipse, or ellipsoid in 3-D, inscribed in the box). Per-run |
| `free_move.box.x_min_m` | `-0.05` |  | (custom) back: how far toward -X from the start [m], &lt;= 0 |
| `free_move.box.x_max_m` | `0.03` |  | (custom) forward: how far toward +X, toward the subject, from the start [m], >= 0 |
| `free_move.box.y_min_m` | `-0.15` |  | (custom) how far toward -Y from the start [m], &lt;= 0 |
| `free_move.box.y_max_m` | `0.15` |  | (custom) how far toward +Y from the start [m], >= 0 |
| `free_move.box.z_min_m` | `-0.07` |  | (custom) down: how far below the start [m], &lt;= 0 |
| `free_move.box.z_max_m` | `0.06` |  | (custom) up: how far above the start [m], >= 0 |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the box bounds the motion) |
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

- `space`: plane (the plane facing him) or 3-D
- `arena`: the arena's shape
- `seed`: the environment's seed (the same all session)
- `n_zones`: zones in the environment
- `n_found`: zones found this trial, paid or not (with rewards off none pays)
- `all_found`: 1 = every zone found, 0 = not, blank = a probe or no search
- `found_order`: the zones in the order found (their index)
- `t_first_s`: the first zone's reward, from the go cue [s]
- `t_all_s`: the last zone's reward when all were found, from the go cue [s]
- `revisits`: entries into a zone already emptied this trial (working-memory errors)
- `path_m`: the hand's path length during the search [m] (in the plane, or in 3-D)
- `warm_factor`: the warm radius this trial, as a multiple of the zone radius
- `warm_brightness`: the warm-zone cue's brightness this trial (0 = off)
- `warm_on_s`: time the warm-zone cue was lit [s]
- `probe`: 1 = a probe trial (no cue, no rewards)
- `dwell_s`: the dwell a zone needed to pay [s]

**sessions.csv**

- `pct_zones_found`: zones found, of all zones, over the searches [%]
- `t_all_first3_s`: median time to find every zone, the run's first 3 [s]
- `t_all_last3_s`: median time to find every zone, the run's last 3 [s]
- `pct_all_found`: searches that found every zone [%]
- `n_searches`: trials with a search (not probes, not aborted)
- `seed`: the environment's seed

</details>
<!-- END GENERATED: reference -->
