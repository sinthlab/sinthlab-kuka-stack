# Sinthlab KUKA Stack

A ROS 2 (Jazzy) control stack for running **compliant "apple‑pluck" experiments** on a KUKA
LBR iiwa7. It is built as an *overlay* on top of the [`lbr_fri_ros2_stack`][^1], adding the
high‑level experiment orchestration, motion actions, and the KUKA Sunrise (FRI) applications
needed to drive the arm.

All experiments run in FRI **position** mode, with the **cabinet** (`LbrImpedanceControlServer`)
providing the Cartesian spring at 1000 Hz. Apple-pluck / perturb stream **joint** setpoints via
`LBRJointPositionCommandController`; restricted-plane / maze stream a fixture-constrained **Cartesian
equilibrium** via `kuka_clik_controller`. Python state machines sequence each trial
(move → cue → monitor displacement → recoil → repeat).

The repo also carries the physical end of the rig: the parametric
[end‑effector design](end_effector_design/README.md) and the
[end‑effector board firmware](end_effector_metro_code/README.md) — a NeoPixel cue ring triggered
over an RS‑422 serial link through the media flange or over the board's own Wi‑Fi, whose **appearance
is configured on the board over its Wi‑Fi**, see [§6.7](#67-end-effector-board--the-visual-cue) — and
the [Inside electric flange data path](in_electric_flange_data_path/README.md): building that serial
link, from the X76 plug to the software, with its tests and troubleshooting. The
[reward and sync box](reward_and_sync_box/README.md) — the 24 V juice-valve driver (foot pedal, hand
switch or NSP TTL trigger) and the Beckhoff TTL stack that sends trial events to the NSP — is
documented with its parts list, wiring and panel CAD.

**To run an experiment, start with the
[experiment control dashboard](#quick-start-the-experiment-dashboard)**, a local web page for
picking an experiment, editing its parameters, Start / Stop, changing cues between trials,
and following the status and log. Every experiment can also be run from a terminal
([§5](#5-running-experiments-on-hardware)).

**Before running a task for the first time, read its page in [docs/tasks](docs/tasks/README.md)**: what the
monkey does, what earns juice, which settings matter and which can change during a run, the rig checks, and
what is recorded. Each page ends with a settings reference generated from the code.

Why FRI **position** mode rather than torque mode (ROS-side impedance), and when torque mode would be
worth reconsidering, is in the [appendix](#appendix--why-fri-position-mode-not-torque-mode).

## Table of Contents
- [Quick start: the experiment dashboard](#quick-start-the-experiment-dashboard)
- [1. Hardware Setup (KUKA Arm)](#1-hardware-setup-kuka-arm)
- [2. Windows Laptop Setup](#2-windows-laptop-setup)
- [3. Building the Stack](#3-building-the-stack)
- [4. Simulation & Visualization (no hardware)](#4-simulation--visualization-no-hardware)
- [5. Running Experiments on Hardware](#5-running-experiments-on-hardware)
  - [Scenario quick reference](#scenario-quick-reference)
  - [Task pages (docs/tasks)](docs/tasks/README.md): one page per dashboard task, each task described there only
- [6. Software Architecture](#6-software-architecture)
  - [6.8 The free-move node: admittance in a box](#68-the-free-move-node-admittance-in-a-box)
- [7. Data Collected](#7-data-collected)
- [8. Neural Synchronisation](#8-neural-synchronisation)
- [9. Troubleshooting](#9-troubleshooting)
- [10. Development & Contributing](#10-development--contributing)
- [Acknowledgement](#acknowledgement)
- [Appendix — why FRI position mode, not torque mode](#appendix--why-fri-position-mode-not-torque-mode)

---

## Quick start: the experiment dashboard

The experiment control dashboard runs on the ROS computer. Use it to select a task, adjust settings, start or stop a run, and monitor trials and recordings. You can also run experiments from a terminal. See [Running experiments on hardware](#5-running-experiments-on-hardware), [Without the dashboard](#without-the-dashboard), and the [dashboard developer guide](experiment_ctrl_gui/README.md).

> ⚠️ **Use the SmartPad emergency stop in an emergency.** The dashboard’s **Stop** button ends the trial and parks the arm before stopping the ROS launch. On the first run of any experiment, work in **T1** and keep a hand on the emergency stop.

### Start the dashboard
On the ROS computer wired to the arm, with the workspace built ([§3](#3-building-the-stack)):

```bash
~/lbr-stack/src/sinthlab-kuka-stack/experiment_ctrl_gui/run_gui.sh     # then open http://localhost:8080
```

Under WSL2 a Windows browser works, because Windows forwards `localhost` to WSL. `run_gui.sh`
sources ROS 2 and the workspace first. The page needs nothing extra installed and loads nothing
from the internet.

**Try it without the robot first.** This runs a simulated experiment with the same controls;
nothing is launched and nothing connects to the arm:

```bash
python3 ~/lbr-stack/src/sinthlab-kuka-stack/experiment_ctrl_gui/server.py --demo
```

| Option | Effect |
|---|---|
| `--port 8081` | serve on another port |
| `--robot-name lbr` | the arm's ROS namespace (default `lbr`) |
| `--demo` | simulated robot: nothing is launched |
| `--host 0.0.0.0` | serve beyond this computer. **Anyone who can reach the port can start the robot.** Prefer an SSH tunnel: `ssh -L 8080:localhost:8080 <ros-box>` |

### Rig shortcuts
One command updates a workspace, rebuilds it and starts its dashboard: [`experiment_ctrl_gui/kuka.sh`](experiment_ctrl_gui/kuka.sh). The target sets the workspace, the branch, the port and where recordings go; the steps are the same for every target.

| Command | Workspace | Branch | Dashboard | Recordings |
|---|---|---|---|---|
| `kuka main` | `~/lbr-stack` | `main` only | http://localhost:8080 | the real data folder |
| `kuka test <branch>` | `~/lbr-test-full` | that branch (a PR's, say): fetched, switched to, pulled | http://localhost:8081 | `~/lbr-test-full/test-recordings` |
| `kuka test` | `~/lbr-test-full` | the branch it already has (the last one tried), pulled again | http://localhost:8081 | as above |

Each run loads ROS (colcon needs it to build), checks the checkout has no uncommitted edits, pulls with `--ff-only`, builds every ROS package in this repo (`sinthlab_bringup`, `sinthlab_description` and the vendored controllers, the compiled CLIK among them) and starts `run_gui.sh`. It stops at the first step that fails, so the dashboard never starts on a half-updated workspace. Options: `--no-pull` (rebuild and start what is checked out; takes no branch; `kuka main --no-pull` still stops unless the checkout is `main` exactly as last fetched from GitHub, with no uncommitted edits or local commits), `--build-all` (every package in the workspace, the lbr stack included), and anything after `--` goes to the dashboard, which keeps the target's port unless the options set one (`kuka test -- --demo` serves on 8081, `kuka test -- --port 8082` on 8082). `KUKA_MAIN_WS` / `KUKA_TEST_WS` move a workspace. To add a target, add one line to the `case` in `kuka.sh`.

Run one dashboard at a time: both launch the connection to the arm.

There is no shared testing branch: each feature lives on its own branch off `main` with its own PR, and `kuka test <branch>` tries it on the arm. To try two unmerged branches together, merge them into a throwaway `test/<date>` branch, test that, and delete it after; it never gets a PR. Once a branch's PR has merged, GitHub deletes the branch, so `kuka test` alone then says so: name the next branch, or `kuka test main`.

**Install, once, on the rig.** The command runs the copy in `~/lbr-stack`, which changes only when `main` does, so the line first pulls `main` there: until `~/lbr-stack` has `kuka.sh`, the link points at nothing and bash answers `kuka: command not found`.

```bash
git -C ~/lbr-stack/src/sinthlab-kuka-stack pull --ff-only && mkdir -p ~/bin && ln -sf ~/lbr-stack/src/sinthlab-kuka-stack/experiment_ctrl_gui/kuka.sh ~/bin/kuka
```

Open a new terminal (Ubuntu puts `~/bin` on the path at login), then `kuka main` or `kuka test <branch>`. For a double-click from Windows, copy [`kuka-main.bat`](experiment_ctrl_gui/windows/kuka-main.bat) and [`kuka-test.bat`](experiment_ctrl_gui/windows/kuka-test.bat) to the desktop (`kuka-test.bat` asks for the branch; Enter re-tests the last one); if WSL has more than one distro (`wsl -l -v`), add `-d <name>` after `wsl.exe` in each.

### Dashboard layout

- **Top bar.** Select a monkey and task, adjust the reward, and start or stop a run. The status indicators report the ROS connection, the robot's FRI state, and the run state.
- **Left column.** Follow the current trial, arm position, and trial events. **Run** shows the current or latest run, including trial outcomes and task-specific measures. **Session history** compares the next run’s settings with the last three sessions for the selected subject and task. Before a run, expand **Before you start** for the SmartPad checklist.
- **Right column.** **Task** shows frequently adjusted settings. **Monkey** shows profile settings used by the selected task. **All settings** contains the **Live**, **Per-run**, and **Fixed** tabs.
- **Log.** The bottom bar shows the latest message and the warning count. Select **Open log** to see more.

Choose a subject in **Session history** to review their sessions. This leaves the monkey selected for the run unchanged. To reuse a setting for the selected monkey, select a value from a past session or choose **Use last session’s settings**.

Copy complete recording folders directly into the data directory to see them in **Session history**. The dashboard reads their trial metadata while idle and groups them by the recorded subject and task.

### Live view

Expand **Arm** in the trial card to see the measured end-effector position, the last 8 seconds of movement, and the bounds of the current trial. Select **Open live view** for a larger view in a new tab. The front view is from the subject’s side, with Y to the right and Z up. In the top view, Y points right and X points down toward the subject. See the [live view reference](experiment_ctrl_gui/README.md#live-view) for the bounds shown for each task.

### Diagnostics

Select **Diagnostics** to test the cue ring and TTL outputs without moving the arm.

- **Visual cue.** Choose Wi-Fi or serial, then select **Check board**. For Wi-Fi, join the `KUKA_NEOPIXEL` network. For serial, attach the StarTech adapter to WSL to reach the board through X76. Select **Trigger cue** to test the current cue settings or use **LED-by-LED test** to identify dark pixels.
- **TTL sync.** Run **PulseTestServer** or **LbrImpedanceControlServer** on the SmartPad. Enter the cabinet address and select **Check outputs**. To send a test pulse, specify the output, pulse width, number of repetitions, and interval. Test pulses are disabled during experiments.

Demo mode simulates both devices. See the [diagnostics reference](experiment_ctrl_gui/README.md#diagnostics-page) for the available commands and connection details.

### Post-processing

Select **Post-processing** to export a session to NWB. Select the robot run and, if available, the Blackrock NSP recording. Enter the subject and session information, then select **Create NWB**. When the file is ready, enter the mounted server folder and select **Upload**. The dashboard verifies the copy by checksum.

With an NSP recording, export aligns the robot data to the NSP clock using the trial start and end pulses (`ainp2` and `ainp3` by default). The experiment start pulse (`ainp4` by default) is stored separately. An input renamed in Central is still found as `ainpN`. Export requires `pynwb` and `neo`. See the [post-processing reference](experiment_ctrl_gui/README.md#post-processing-page) for installation and file details.

### Running an experiment
1. **Select a task.** The task menu groups experiments and [pre-training tasks](docs/tasks/README.md#the-tasks). Use the tabs beside the task name to choose a mode or rail, if offered.
2. **Prepare the SmartPad (once per session).** If `LbrImpedanceControlServer` is not running yet, start it; *Before you start* shows whether it is reporting and what it holds. The dashboard sends it the selected task's settings (FRI send period, remote IP, stiffness profile, damping, elbow stiffness, park), so it shows them in one dialog: check the task name and values and tap **Use**. If it says no settings arrived, check the dashboard is open with the task selected and tap **Try again**; to choose by hand, tap **Choose manually** and make the selections listed under *Before you start* (each question also offers **Cancel**). See [SmartPad settings from the dashboard](#smartpad-settings-from-the-dashboard). The app then puts the arm at **this task's park**, out of reach, in position control: if it is already at a park pose (where every run leaves it) it goes straight there (across to the other park if need be, high over the base); otherwise it goes to mechanical zero and on to the park (no prompt; hold the enabling switch while it moves; see [Start-up posture](#start-up-posture)). It then waits for ROS, and stays alive across runs: each Start just reconnects, a Start on a task of the other park family first asks on the SmartPad and moves the arm to that park, and the app ends after 30 min with no run ([The app stays alive across runs](#smartpad-app-stays-alive)).
   - **Cue over the serial link** (`visual_cue.trigger: serial`): the StarTech adapter must be
     attached to WSL — `ls /dev/ttyUSB*` shows `/dev/ttyUSB0`. After any WSL restart or crash, or a
     Windows reboot, [re-attach it](in_electric_flange_data_path/README.md#re-attach-after-wsl-restarts-or-crashes) first.
3. **Check the parameters** ([below](#live-per-run-and-fixed-parameters)). Edited rows get an
   `edited` badge, and ↺ puts one back to the YAML value. Hover over any parameter for its full
   help.
4. **▶ Start.** This runs `ros2 launch sinthlab_bringup <experiment>.launch.py`, plus your edited
   parameters if you changed any. The status card then follows each trial, e.g.
   `start → at start → quiet → go cue → armed → threshold → park → end`. Before the first trial the
   arm makes one slow move to the [park pose](#park-pose--out-of-reach-between-trials), out of reach.
   If the SmartPad app holds another task's settings, nothing launches yet: the run pill reads *Waiting for the SmartPad* and the app shows this task's settings in one dialog. Tap **Use** and the run starts by itself; **Keep current** on the SmartPad, or **Cancel start** on the dashboard, drops the Start.
5. **Change live settings** under **All settings → Live**. Most changes take effect at the next trial and show a purple `next trial` badge until then. Move speed changes take effect at the next move, which can occur within the current trial. Accepted edits carry over for the same monkey and task after Stop or a dashboard restart. Use **Reset edits** between runs to clear them.
6. **⏸ Pause** ends the trial in progress at once and parks the arm, like Stop, but the run goes on: the
   arm holds at park, out of reach, until **▶ Resume** starts the next trial. Nothing is relaunched — the
   ROS launch, the FRI session and the SmartPad app keep running — so a pause costs no restart. The
   cut-short trial is saved, marked `paused` (an aborted trial in `trials.csv`). Live changes made while
   paused apply from the resumed trial; **Stop** while paused ends the run. It works the same in every
   task (`<ns>/<orchestrator>/pause` and `/resume`, std_srvs/Trigger, from a terminal).
7. **■ Stop** ends the trial in progress at once — no cue, no release wait — **parks the arm**,
   and only then Ctrl-Cs the launch, so FRI always closes with the arm out of reach. The cut-short
   trial is saved, marked `stop_requested`. While it parks the button reads **Parking… (press to
   skip)**: a second press Ctrl-Cs at once, wherever the arm is. If the orchestrator does not
   answer, or the arm has not parked within 60 s, the launch is stopped anyway.
   - **The SmartPad app stays alive.** Once the launch has ended with the arm at park, the app holds that park in position control and waits for the next Start, with no prompt. If the run ended with the arm away from park (Stop pressed twice, a fault, a safety stop, a crash), the app asks on the SmartPad instead: **Move to park** (via mechanical zero, to the park of the task selected on the dashboard) or **End app**. Nothing moves until someone taps.
   - **However a run ends** — any Stop, a finished run or a crash — the dashboard then ends every node
     the launch left behind, so a lingering process can never block the next run.
   - **From a terminal**, Ctrl-C reaches every process at once, so nothing parks first. To park, call
     `ros2 service call /lbr/<orchestrator>/stop std_srvs/srv/Trigger` and Ctrl-C once the log says it
     is holding.
8. **Validate recording** checks this run's data folder
   (`analysis/validate_recording.py --folder …`) and prints the result in the log. To plot the
   run afterwards, see [Working with the data](#working-with-the-data).

**The log** is the launch's own output from every node, colour-coded by level. Filter it by level or
text, or turn off *Follow* to scroll back. It is also saved to `experiment_ctrl_gui/logs/`.

**An experiment started in a terminal** is picked up automatically. Live changes work
from the page; stop it with Ctrl-C in its own terminal.

### Live, Per-run and Fixed parameters

| Tab | When it can change | What is in it |
|---|---|---|
| **Live** | Any time, **including while running**; normally applies from the next trial | cue switches, colours, tones and timing; NSP sync; move speeds; the pull threshold and hold; the perturbation; the start pose (apple pluck); the maze timeout ([full list](#live-parameters)) |
| **Per-run** | Before **Start**, then **locked for the run** | everything else in the experiment YAML: the start pose in restricted plane / maze, rails, checkpoints and goal, move tolerances, safety limits, the fixture profile, the displacement axis, frames, debug logging |
| **Fixed** | Not from the dashboard: in the file named | what every experiment shares: launch arguments, `iiwa7_hardware_controllers.yaml`, the CLIK redundancy posture. The SmartPad (FRI) selections are listed here as the app shows them, but they are per-run parameters, `smartpad.*` in each task's YAML, which the dashboard sends to the app ([SmartPad settings from the dashboard](#smartpad-settings-from-the-dashboard)) |

- **Your edits never change the package YAML.** They go into a copy for that run, and every
  recorded trial's sidecar keeps the full parameter set it ran with, live changes included.
- **Poses** are 7 joint angles in degrees. They are checked against the iiwa7 joint limits, and a
  nearly straight (singular) arm is refused — by the dashboard and again by the orchestrator.
  - **The elbow must bend in the same direction at start and park** (A4 on the same side); an edit that flips one
    is refused — see [Park pose](#park-pose--out-of-reach-between-trials).
  - **Apple Pluck:** the start pose is live. The next trial moves to it from park.
  - **The park pose is live everywhere.** Like every live change it applies as the next trial
    begins, when the arm is already at park, so the arm first goes to the new park when that trial
    ends.
  - **Restricted Plane and Maze:** the CLIK redundancy posture follows an edited start pose
    automatically.
  - **Maze:** a new start moves the whole maze with it. Run `check_maze.py` on the edited copy
    before trusting it.
  - **Start height:** under the start pose (Per-run), enter a height above the
    ground for [the floor's](#the-floor--a-height-the-end-effector-never-goes-below) reference point
    (apple bottom or base edge) and solves the start pose that puts it there: straight up or down
    from the current start, same orientation. It refuses heights below the floor, out of reach, near
    a joint limit or singular, or whose move from park dips below the floor. Needs ROS sourced
    (`run_gui.sh`); without it the field says so.
- **Amber ⚠ notes** flag parameters other things depend on; **blue 🔗 notes** name what else an
  edit changes. Rails and checkpoints must keep their number of entries; adding a rail is a YAML
  edit.
- **Values are checked** for type, range and allowed choices before they are sent, and again inside
  the orchestrator. A refused change says why.

### Live parameters
**Every experiment:**

| Parameter | Meaning |
|---|---|
| `quiet_window_sec` | pause at the start pose before the go cue [s] (0.5 in every task: short to begin training; lengthen it by hand or with `quiet_ramp`) |
| `quiet_ramp.*` | the [quiet-window staircase](#the-quiet-window--hands-off-until-the-go-cue), off by default |
| `quiet_gate.enabled`, `quiet_gate.move_m`, `quiet_gate.force_n`, `quiet_gate.penalty_sec` | the [guarded quiet window](#the-quiet-window--hands-off-until-the-go-cue): touching the apple before the go cue ends the trial with no reward and a penalty wait (on, 3 cm, 5 N, 5 s) |
| `move_to_park.hold_sec` | wait at park before each trial's move to the start [s] (default 2.0) |
| `move_to_park.target_joint_position` | the park pose, A1..A7 [deg]; first used when the next trial ends. Checked against the limits, and A4 must keep the start's sign |
| `audio_cue.enabled` | master switch for every beep; off, the trial runs the same but silent. The tones themselves are [the same in every task](#the-cues-the-same-in-every-task) and not settings |
| `visual_cue.enabled` | master switch for the NeoPixel ring |
| `visual_cue.trigger` | how cues reach the ring: `serial` (the RS-422 link) or `wifi` (the board's access point); the experiment is the same either way |
| `visual_cue.colours.<site>` | `[r, g, b, w]` per cue site |
| `nsp_sync.enabled`, `nsp_sync.cabinet_ip`, `nsp_sync.trial_start_output`, `nsp_sync.trial_end_output`, `nsp_sync.pulse_width_ms` | [sync pulses to the Blackrock NSP](#sync-to-the-blackrock-nsp): on/off, the cabinet's address (default `172.31.1.147`), the EL2124 output pulsed at trial start and at trial end (1–4, default 1 and 2, different from each other and from `nsp_sync.experiment_start_output`, default 3, which is per-run), and the pulse width (10–5000 ms, default 500) |
| `haptic.enabled`, `haptic.min_pct`, `haptic.max_pct`, `haptic.ramp_start_m`, `haptic.ramp_full_m` | maze, Move Vertical / Horizontal: the [haptic guidance](#haptic-guidance-and-the-force-sensor) — on/off, the strength where the buzz starts and at its strongest (0–100 %, min ≤ max), and the distances to the goal where it starts and reaches full strength (full closer than start) |
| `reward_pulse.enabled`, `reward_pulse.output`, `reward_pulse.pulse_ms` | the [reward pulse](#reward-pulse) on a successful trial — on/off (default on), the EL2124 output cabled to the reward box (1–4, default 4, different from the `nsp_sync` outputs), and how long the valve stays open (10–5000 ms, default 500) |
| `move_to_start.speed_scale`, `move_to_park.speed_scale` | **move speed** (slider, 0.25–2, default 1): time-stretches the move — 0.5 = twice as slow, 2 = twice as fast. **Applies at once** (badge *next move*), from the next move — even within the current trial; a move already under way finishes at its speed. Each change is logged in the trial sidecar's `live_changes`. See [Move speed](#move-speed). |

**Plus, per experiment** (`…displacement` = `apple_pluck_impedance_control_displacement`):

| Experiment | Extra live parameters |
|---|---|
| Apple Pluck | `response_timeout_sec`; **the resistance** `resistance.stiffness_n_per_m` (slider + text box in steps of 10, from 50 N/m up to the SmartPad's profile; see [Resistance](docs/tasks/apple-pluck.md#resistance)), `…displacement.cartesian_displacement_threshold_m`, **after the snap** `force_release.snatch_after_sec` (the hold before the snatch, 0.5 s by default; see [the trial](docs/tasks/apple-pluck.md#the-trial)), **the start pose** (`move_to_start.target_joint_position`; its elbow must bend the same way as the park pose's) |
| Apple Pluck — **perturb and perturb bump paradigms** (shown under *Pluck perturb* / *Pluck perturb bump*) | the perturbation: `perturb_start.polar_r_m` (capped per plane; **0 = an unperturbed trial**), `perturb_start.polar_theta_deg`, `perturb_start.polar_plane`; **when** (perturb only, after the go cue): `perturb_start.start_delay_mode` (`fixed` / `random`), `start_delay_sec` (fixed), `start_delay_min_sec` / `start_delay_max_sec` (random); `perturb_start.baseline_settle_sec` (perturb only); and its speed `perturb_start.speed_scale` (perturb only; applies at once) |
| Apple Pluck — **perturb bump paradigm only** (shown under *Pluck perturb bump*) | the grasp: `grasp.threshold_n`, `grasp.hold_sec`; **when**, after the grasp: `grasp.delay_mode` (`fixed` / `random`), `grasp.delay_sec` (fixed, default **0** — at once), `grasp.delay_min_sec` / `grasp.delay_max_sec` (random); **how fast** the bump moves: `grasp.bump_speed_scale` (slider, 0.25–3, default 3; applies at once) |
| Apple Pluck — **random start paradigm only** (shown under *Pluck random start*) | none live. The start positions `random_start.positions.*` (`[a, b]` m from the start pose) and `random_start.plane` are **per-run**. The start pose above is their origin: changing it moves them all |
| Restricted Plane | `response_timeout_sec`, `…displacement.cartesian_displacement_threshold_m`, `…displacement.force_release_shutdown_delay_sec` |
| Maze | `response_timeout_sec`, `virtual_fixtures.rail_lead_sec` (how easy moving along a rail feels: + lighter, − heavier, −0.15 to +0.05 s) |
| Free Move | `session_sec` (0 = until Stop), `response_timeout_sec`, `force_release.snatch_after_sec` (the hold before the snatch, 0.5 s; every free-move task has it); the ring `ring_cue.quarters`, `ring_cue.colours.*`; the feel `free_move.damping_ns_per_m` (3–200, lower = lighter), `free_move.deadband_n` (0–15, default 2.5), `free_move.max_speed_mps` (≤ 0.5), `free_move.accel_limit_mps2`, `free_move.force_filter_tau_sec`, `free_move.tare_sec`, `free_move.trail_m` (0–0.03), `free_move.low_force_n` (0–30), `free_move.low_force_damping_ns_per_m` (40–300) |
| Move Vertical / Move Horizontal | the same as Free Move (`session_sec`, the ring, the feel `free_move.*`), and the [centre-out reach](docs/tasks/cued-reaches.md#the-trial) `centre_out.*`; the rail itself (`free_move.rail_axis`, `rail_min_m`, `rail_max_m`) is per-run |

These are deliberately **not** live:
- `cartesian_axis`: it changes what the threshold means, so it is a different experiment, not a
  different trial.
- **Safety limits:** a limit must not be loosened mid-session.
- **Move tolerances** (`joint_move_tolerance`, `cartesian_move_tolerance`): they decide when a move
  counts as arrived.
- **The start pose in Restricted Plane and Maze:** those experiments hand the arm to the CLIK, whose
  redundancy posture must equal the start pose and is read once, when the controller starts; and the
  maze's geometry hangs off the start. Edit it per-run (the posture then follows automatically).
- **Maze rails, checkpoints and goal:** verified offline by `check_maze.py`.
- **The pre-training rails:** checked by IK for reach; edit them per-run.

### Move speed
Every joint-space move — to the start, to park, the perturbation — has one **`speed_scale`**
slider (Live tab, 0.25–2, default 1). It time-stretches the whole move: it multiplies that move's
limits `move_to_pos_v_max` / `_a_max` / `_j_max` (Per-run, the base) by s, s² and s³, which makes the
move take exactly **1/s as long** along the same path. 0.5 = twice as slow, 2 = twice as fast.

*Why a scale and not the limits themselves.* These moves are short — a few to ~18° of joint travel —
so the joints never reach `v_max` (changing it does nothing), and `a_max` / `j_max` act only through
square and cube roots: quartering `a_max` stretches a 1.1 s move to just 1.5 s. The scale changes
all three together, so every move, however short, changes by exactly the factor you set.

| Move (apple pluck, from the start pose) | ×0.5 | ×1 | ×2 |
|---|---|---|---|
| Back from a 10 cm pull to the start | 2.3 s | 1.1 s | 0.6 s |
| Perturbation, 5 cm | 1.5 s | 0.7 s | 0.4 s |
| Random start, C → N (5 cm) | 2.1 s | 1.0 s | 0.5 s |

*When it applies.* **At once, from the next move** — not at the next trial: lower the park speed
during a pull and that trial's park move already uses it. A move already under way finishes at the
speed it started with: lowering the limits mid-move would leave the trajectory generator holding an
acceleration above the new limit, and its correction overshoots the target. Every change goes into the
trial sidecar's `live_changes` (name, value, time and CSV row), and every move into its `moves`: the
scale it ran at, the effective (scaled) limits and its duration — so each move's speed is recorded
directly, ready to use as an experimental variable. Joint speed stays capped at 90 deg/s after scaling.

### Parameter help
Each parameter shows a one-line description. **Hover over its name**, or tab to it, for the full
help:
- the type, YAML default, and allowed range or choices;
- whether it is live;
- the **notes from the YAML**: the reasoning, measurements and knobs;
- any caution or linked parameters.

Group headings and Fixed rows have the same help. To send someone straight to one parameter's help:
`http://localhost:8080/?exp=perturb&hover=perturb_start.polar_theta_deg`.

All of it is read from the YAML files themselves, so the page and the files cannot disagree. To
document a new parameter, see [§10](#10-development--contributing).

### Without the dashboard
The same controls from a terminal (namespace `lbr`, apple pluck shown). The orchestrator nodes are
`apple_pluck_orchestrator` (all paradigms), `restricted_plane_orchestrator` and
`maze_orchestrator`; for pre-training, `free_move_orchestrator` (Free Move, Move Vertical and Move
Horizontal).

```bash
ros2 launch sinthlab_bringup iiwa7_apple_pluck_impedance_control.launch.py                 # start; Ctrl-C stops
ros2 launch sinthlab_bringup iiwa7_apple_pluck_impedance_control.launch.py params_file:=/path/edited.yaml

ros2 topic echo /lbr/experiment_status                                                     # where the run is
ros2 param set /lbr/apple_pluck_orchestrator visual_cue.enabled false                       # live: next trial
ros2 param set /lbr/apple_pluck_orchestrator move_to_start.speed_scale 0.5                  # half-speed approach, now
ros2 service call /lbr/apple_pluck_orchestrator/stop std_srvs/srv/Trigger                    # end trial now, park, hold
```

A `ros2 param set` on anything that is not live is **rejected with the reason**, because the
orchestrator read it once at start-up. A start pose whose elbow bends the other way from the park
pose is refused. The maze, restricted-plane and
pre-training launches also accept `clik_nullspace_cfg:=`.

### Files the dashboard writes
| Where | What |
|---|---|
| `experiment_ctrl_gui/runs/<exp>_<time>.yaml` | the edited parameter copy a Start used (only when something was edited), plus `…_clik_nullspace.yaml` when a CLIK start pose was edited |
| `experiment_ctrl_gui/logs/<exp>_<time>.log` | the full launch output of each run |
| `analysis/YYYYMMDD_subject_task_HHMMSS/` | the trial recordings, written by the orchestrator as always ([§7](#7-data-collected)) |
| `analysis/sessions.csv` | one row per run, added when the run ends ([behavioural tables](#behavioural-tables-trialscsv-and-sessionscsv)) |

None of these are committed to git.

### If something is wrong
- **"ROS ✗" in the top bar.** The dashboard was started without ROS sourced, so use `run_gui.sh`.
  Start, Stop and the log still work, but live changes and robot state need ROS.
- **"Robot: no state".** Nothing is publishing `/lbr/lbr_state` yet: the launch has not connected
  to FRI, or the SmartPad app is not running (it ends after 30 min with no run, or after **End app**). *Before you start* says whether the app is reporting. Start it on the SmartPad, then Start.
- **The run pill reads "Waiting for the SmartPad".** The app holds other settings (tap **Use** on the SmartPad), or it is still parking or showing a dialog. Hover over the pill for the reason; **Cancel start** drops the Start.
- **The run pill stays on "Starting…".** The orchestrator has not reported yet. Look in the log for
  its first lines or an exception.
- **A live change is refused.** The message gives the reason: not a live parameter, out of range, or
  wrong type. A per-run parameter needs Stop, edit, Start.
- **Stop takes a while.** The nodes shut down in order. After 20 s the dashboard escalates, and the
  log says so.
- **The cue ring does not light.** Open **Diagnostics → Visual cue**: *Check board*, then *Fire cue* over
  Wi-Fi. That separates the board and ring from the wiring; see [Diagnostics](#diagnostics).
- **The serial cue link stopped answering after WSL restarted or crashed** (log: `serial port …
  cannot be opened`, or Diagnostics → Visual cue, path Serial, *Check board* fails). The adapter left WSL with it.
  Restart the dashboard (`run_gui.sh` attaches it again). If that fails, in PowerShell:
  `usbipd attach --wsl --busid <busid>`; if that fails too, `usbipd detach`, `unbind`, `bind` (as
  administrator), then `attach` again. Full steps:
  [Re-attach after WSL restarts or crashes](in_electric_flange_data_path/README.md#re-attach-after-wsl-restarts-or-crashes).
- **"Dashboard disconnected".** The dashboard server stopped. Restart it. If it was running an
  experiment, that experiment was stopped cleanly when the server stopped.

---

## 1. Hardware Setup (KUKA Arm)
- Use the "Quick Start guide" to cable up the Arm, Cabinet and the SmartPad.
- For the Safety on the X11 interface in the Cabinet:
  - First create 6 jumper cables with the provided pins.
  - Based on the PIN diagram (pg‑53 of `Spez_KUKA_Sunrise_Cabinet_en.pdf`, section 6.6.2),
    jump pins 1/2, 10/11 (external E‑Stop), 3/4, 12/13 (Operator Safety) and 5/6, 14/15
    (Safety stop 1).

---

## 2. Windows Laptop Setup
> **Why Windows + WSL2?** KUKA's robot software (Sunrise Workbench) requires Windows, while our
> stack requires Ubuntu. We use the Windows laptop to install applications onto the robot, and
> run our stack inside WSL2 (Ubuntu) on the same laptop to control the arm.

### Prerequisites
- Install Ubuntu 24.04 with `wsl --install -d Ubuntu-24.04` (the version matters — do **not**
  install the default).
- Confirm you are on WSL version 2 (`wsl -l -v` shows the version and the installed distro).
- Make sure the robot controller box is on.
- Install `Sunrise Workbench` on the laptop. For our arm version we use
  `SunriseWorkbench-1.17.0.4-setup.exe`, provided by KUKA Support.
- Install the FRI plugin in the Sunrise Workbench project (steps to be elaborated).
- For the neural-sync outputs only ([§8](#8-neural-synchronisation)): install **KUKA WorkVisual 5.0.5
  Build 600**, the build the Sunrise.OS 1.17 release notes name (Workbench: *Help → Sunrise.OS
  Release Notes*), with the `Sunrise.kop` option package from this Workbench's installation. Sunrise Workbench opens it to edit
  the cabinet's I/O configuration.

### Connection Verification
- Connect your computer to the robot controller at **X66** (default IP `172.31.1.147`) via an
  ethernet cable.
- Put your computer on the same network — set your IP to `172.31.1.148` (or anything else in the
  `/16` subnet).
  - On Windows: Settings → Network & Internet → Ethernet, edit the IPv4 manual setup to IP
    `172.31.1.148` and gateway `255.255.0.0`; leave other options as is and save.
- Ping the robot from PowerShell — `ping 172.31.1.147` — and expect something like:
  ```
  PING 172.31.1.147 (172.31.1.147) 56(84) bytes of data.
  64 bytes from 172.31.1.147: icmp_seq=1 ttl=64 time=0.868 ms
  ```
- Enable Hyper‑V on the laptop.
- Set up networking for WSL2: open WSL settings (in the Start menu) and change the Networking
  mode to **Mirrored**.
  <img width="1582" height="630" alt="image" src="https://github.com/user-attachments/assets/fe185222-e883-4979-a1f6-e80539cf166a" />
- In a PowerShell window **with admin privileges**, allow inbound Hyper‑V connections:
  ```powershell
  Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
  ```
  This also lets in the SmartPad app's settings report (UDP 30001, see
  [Cancelling the app / settings report](#smartpad-app-close-and-settings-report)). If the dashboard says
  *No report from the SmartPad app* while FRI works, check that port first.

### Install Application to Robot
Follow [these steps](https://lbr-stack.readthedocs.io/en/latest/lbr_fri_ros2_stack/lbr_fri_ros2_stack/doc/hardware_setup.html#install-applications-to-the-robot)
to install the application to the robot. Our application is
[`sunrise_controller_code/LbrImpedanceControlServer.java`](sunrise_controller_code/LbrImpedanceControlServer.java),
with [`TtlPulser.java`](sunrise_controller_code/TtlPulser.java) beside it in the same package, and
[`PulseTestServer.java`](sunrise_controller_code/PulseTestServer.java) as a second app for testing the
neural-sync lines ([§8](#8-neural-synchronisation)). Copy all three into the Sunrise project and
redeploy from Sunrise Workbench whenever any of them changes.

### Tool Load Data (payload calibration)
The cabinet must know the end‑effector's mass, or the compliant control modes (Cartesian / joint
impedance) refuse to activate. With an uncalibrated tool the experiment launch aborts with (a log from when the limit was 2 Nm; it is now 4 Nm, see the [install step](#fri-torque-limit)):
```
[lbr_fri_ros2::StateGuard]: External torque not in limits for joint lbr_A2. Measured: 2.4 Nm, limit: 2 Nm
... External torque limits exceeded. Perform load data calibration!
```
You define a **tool** in Sunrise Workbench, then let the controller measure its mass and centre of
mass with the smartPAD's **Load data** view (Sunrise.OS 1.16 SI manual §7.5; ours is 1.17).

1. **Define the tool** in Sunrise Workbench — open the project's `RoboticsAPI.data.xml` and add a
   tool under `objectTemplates`. Keep the TCP at the flange (all‑zero transform) so the FRI control
   point stays aligned with the ROS `lbr_link_ee`, and leave `loadData` at zero (Determine fills it):
   ```xml
   <objectTemplates>
     <toolTemplate class="" defaultMotionFrameRef="/SinthLabIiwa7EE_link_ee" name="SinthLabIiwa7EE">
       <frames>
         <frame name="SinthLabIiwa7EE_link_ee">
           <transformation a="0.0" b="0.0" c="0.0" x="0.0" y="0.0" z="0.0"/>
         </frame>
       </frames>
       <loadData cogA="0.0" cogB="0.0" cogC="0.0" cogX="0.0" cogY="0.0" cogZ="0.0"
                 inertiaX="0.0" inertiaY="0.0" inertiaZ="0.0" mass="0.0"/>
     </toolTemplate>
   </objectTemplates>
   ```
   `defaultMotionFrameRef` must match the frame name exactly. **Synchronize** the project to the controller.
2. **Determine the load** on the smartPAD, in **T1**: at the **Robot** level select the **Load data**
   tile → pick `SinthLabIiwa7EE` → hold the enabling switch → **Determining the load data** →
   **Apply**. Then **synchronize** the project so Sunrise Workbench keeps the values.
   - Only the wrist moves: A7 goes to 0° then to −90°, and A6 swings ±95° (A1–A4 stay put). Tick
     **Restricted motion range for axis 6** (±15° around the start) if the effector could hit the arm.
   - Start from a pose well away from singularities, and make sure nothing on the tool can move: tie
     down cables and any battery pack. Loose parts, or anyone touching the robot, falsify the result.
   - **Below 1 kg KUKA calls the mass measurement unreliable.** Weigh the effector, enter the mass in
     the tool's `loadData`, synchronize, then choose **Use existing mass** so only the centre of mass
     is measured.
3. **Attach the tool in the FRI app** so the cabinet actually compensates it: in
   `sunrise_controller_code/LbrImpedanceControlServer.java`, create the tool
   (`createFromTemplate("SinthLabIiwa7EE")`), `attachTo(lbr_.getFlange())`, and move the **tool**
   instead of the bare flange. Without this the guard still trips even after Determine.

> **Apply** stores the mass / COM on the controller; synchronizing copies them back into the project's
> `RoboticsAPI.data.xml`. Re‑run after any change to the end‑effector — a different apple height or a
> moved battery pack counts. **Stale load data shows up as** a steady external torque at rest on the
> shoulder and elbow (A2, A4) that grows as the arm moves away from the start, and in Free Move as a
> sustained ~1 Hz oscillation, mostly in Z. The `gravitation` vector in `RoboticsAPI.data.xml` assumes a standard floor mount;
> set it to match if the arm is mounted otherwise.

### Joint-limit safe stop (cabinet safety configuration)
A hard or fast pull on a compliant arm can drag a joint past its **software limit switch**. The
cabinet then locks the arm with a joint-limit error on the smartPAD, and getting out of that has
needed re-mastering. ROS cannot prevent it: it only moves the spring's equilibrium (the CLIK and the
joint moves already keep their commands inside the limits), and the hand moves the arm itself. On a
soft profile the spring's pull is small (Uniform 100: 10 N for 10 cm), so no ROS-side "wall" stops a
determined pull. The cabinet's own safety monitoring can: it stops the arm a few degrees **before**
the software limit, as an ordinary safety stop.

Set it up once, in Sunrise Workbench (names as in the Sunrise.OS safety-configuration manual; check
them against your version):

1. Open the project's **`SafetyConfiguration.sconf`** → **Customer PSM**.
2. Add **three rows**, one each for **A2, A4 and A6**: category **Workspace monitoring**, AMF 1 **Axis
   range monitoring** (that axis, the minimum and maximum below), AMF 2 and 3 empty, reaction
   **Stop 1 (on-path)**. The safety configuration allows only three instances of axis range
   monitoring, so they go on the joints that actually run close to their limits:

   | Axis | Software limit | Monitored range | Closest seen in recordings |
   |---|---|---|---|
   | A2 | ±120° | **−112° … 112°** | 102° (maze) |
   | A4 | ±120° | **−112° … 112°** | 106° (maze) |
   | A6 | ±120° | **−105° … 105°** | 102° (apple pluck, elbow folded the wrong way) |

   A1, A3, A5 and A7 (±170–175°) never came within 140° of their limits. The margin (8° on A2/A4,
   15° on A6) leaves room to brake before the software limit; if a hard pull still reaches it,
   narrow the range, and if normal runs trip it, widen it. Keep every pose you configure inside these ranges, or its move
   trips the stop.
3. **Synchronize** the project to the controller. The smartPAD then reports **"safety configuration
   is not activated"** and the robot will not move: a changed safety configuration stays inactive
   until it is signed off on the smartPAD.
4. **Activate it** (menu names as in KUKA's Sunrise documentation; your version may word them
   slightly differently):
   1. On the smartPAD, open the **Station** (or **Robot**) level → **Safety** → **Activation**.
   2. Press **Activate** and enter the **safety maintenance password** (the "Safety maintenance" user
      group's password: KUKA's default is in the operating manual, or ask whoever administers the
      cabinet if it was changed). If Activate is greyed out, first switch to that user group: main
      menu → **User group**.
   3. Check that the safety view now shows the configuration as **active**, with a new checksum, and
      that the error has cleared.
5. **Do KUKA's safety acceptance** (the checklist in the operating manual) and record the new
   checksum. KUKA requires it after any change to the safety configuration.
6. **Test in T1** before an experiment: jog A2 and A4 slowly toward ±112° and A6 toward ±105°, and check each stops
   there (smartPAD error *axis range monitoring, instance N*), then recover it as below. Then run a
   normal maze trial and check it does not trip.

**When it trips** — in a test or an experiment, where the FRI session ends as for an E-stop:

1. Switch the smartPAD's operating mode to **KRF** (controlled robot retraction). It allows slow
   jogging while a safety monitor is violated.
2. Acknowledge the message, enable, and jog the tripped axis slowly back inside its range.
3. Switch back to the previous mode (T1 or AUT) and restart the run.

**When the axis went past its software limit as well** (±120° on A2/A4/A6; smartPAD: *hardware
limit exceeded*): the monitor stops the arm, but a hard pull on a soft spring can carry the joint on
past the limit while it brakes. The software limit switches are not part of the safety controller
(Sunrise.OS manual §3.5.2.3: non-safety machine protection), so KRF does not lift them, and the
arm will not enable even in KRF. An unmastered axis has no software limits, so the way out is to
unmaster that axis, move it back, and master it again (manual §7.3):

*Unmaster and move it back*
1. Switch the smartPAD to **T1**. Note which axis is past its limit and on which side (the error
   message, or the **Axis position** view).
2. **Robot** level → **Mastering** tile. The Mastering view lists every axis and whether it is
   mastered.
3. Press **Unmaster** for that axis only. Nothing moves; the axis now shows as unmastered.
4. Acknowledge the messages, select **axis-specific jogging** (an unmastered robot allows nothing
   else) and set a low jog override (10 %).
5. Hold the enabling switch and jog **only that axis** back towards zero, well inside its monitored
   range (±112°, A6 ±105°).

*Master it again*
6. Still in the Mastering view, pick the tool: the **end-effector tool** if its tool offset has been
   taught (the axis shows a taught offset), otherwise **No tool**. Always use the same choice, and
   master from the same arm pose (the cannon position with a tool, the vertical stretch without).
7. Hold the enabling switch and press **Master** for the axis. It searches for its mastering mark,
   then moves to its zero position. Keep the enabling switch held until it stops; the axis now shows
   as mastered.

*Reference it and restart*
8. **Position referencing.** A remastered axis is not position-referenced, and the axis-range
   monitors are position-based, so they are not safe until it is (manual §13.13.1). Jog the axis
   over 0° slowly (< 30 °/s; the 10 % override is well under) through **±10.5°** (A6/A7: **±14°**)
   on each side. The safety controller references it as it crosses; the smartPAD's referencing
   message clears.
9. Check the **Safety** view shows the configuration active with no errors, switch back to the
   previous mode, restart the SmartPad app and restart the run.

---

## 3. Building the Stack
> These steps run inside **WSL2 / Ubuntu 24.04**.

1. Install ROS 2 development tools (see this [guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) for details):
   ```bash
   sudo apt update && sudo apt install locales
   sudo locale-gen en_US en_US.UTF-8
   sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
   export LANG=en_US.UTF-8
   sudo apt install software-properties-common
   sudo add-apt-repository universe
   sudo apt update && sudo apt install curl -y
   export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
   curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
   sudo dpkg -i /tmp/ros2-apt-source.deb
   sudo apt update && sudo apt install ros-dev-tools
   sudo apt update
   sudo apt upgrade
   sudo apt install ros-jazzy-desktop
   sudo apt install python3-pip
   ```
2. Create a workspace, clone, and install dependencies:
   ```bash
   source /opt/ros/jazzy/setup.bash
   mkdir -p lbr-stack/src && cd lbr-stack
   vcs import src --input https://raw.githubusercontent.com/sinthlab/sinthlab-kuka-stack/main/sinthlab_lbr_stack.repos
   rosdep install --from-paths src -i -r -y
   ```
3. <a id="fri-torque-limit"></a>**(Hardware only)** Set the FRI external-torque limit to **4.0 Nm** in both workspaces and check it. `lbr_fri_ros2`'s StateGuard checks the *external joint torque at activation of compliant control modes*: every time ROS switches the arm into impedance, each joint must read under the limit. The limit is in the upstream config `src/lbr_fri_ros2_stack/lbr_description/ros2_control/lbr_system_config.yaml`; the pinned version (`jazzy-v2.4.3`, in `sinthlab_lbr_stack.repos`) ships it at 2.0, and this repo does not override it, so edit that file in each workspace, with the check enabled:
   ```yaml
   state_guard:
     external_torque_safety_check: true
     external_torque_limit: 4.0   # both stacks (2026-12-04): ROS takes over at the elbow + park
   ```
   Each workspace has its own copy (`~/lbr-stack` for `kuka main`, `~/lbr-test-full` for `kuka test`). Check both with `grep -n external_torque_limit ~/lbr-stack/src/lbr_fri_ros2_stack/lbr_description/ros2_control/lbr_system_config.yaml` (and the same under `~/lbr-test-full`); after an edit, rebuild that workspace. The StateGuard's own error message also prints the limit in force (`limit: 4 Nm`).

   Why 4 Nm (decided 2026-12-04): the SmartPad app hands the arm to ROS at the task's own park (#39), and for every task but Apple Pluck and Restricted Plane that is the elbow + park ([Start-up posture](#start-up-posture)). At rest there A2 reads 2.2 Nm, so with the upstream 2.0 the handover is refused (seen on the rig, 2026-12-02). Production (`~/lbr-stack`) and the test stack (`~/lbr-test-full`) both run 4.0, so a branch tried with `kuka test` meets the same check as `kuka main`. This replaces the earlier advice to keep 2 Nm and to set the limit back to 2.0 before experiments: do not set either workspace to 2.0. Open question: A2 reading 2.2 Nm with nothing touching the arm suggests the tool's load data do not match what is mounted. Navin is to check it (§2 "Tool Load Data"); if recalibrating brings the residual well under 2 Nm, the limit can be revisited. Skip this for mock/sim.
4. Install the required Python packages (only needed once per WSL session install):
   ```bash
   pip install pyoptas ruckig --break-system-packages
   ```
5. Build:
   ```bash
   colcon build --symlink-install
   ```

---

## 4. Simulation & Visualization (no hardware)

The experiments themselves need the real arm: the cabinet provides the impedance spring and the
force estimate, which no simulation here reproduces. To try the trial flow and the dashboard without
it, run the dashboard in demo mode ([Quick start](#quick-start-the-experiment-dashboard)). To look at
the arm itself:

**Mock arm in RViz** (upstream `lbr_bringup`)
```bash
# Terminal 1 — the mock arm
source install/setup.bash
ros2 launch lbr_bringup mock.launch.py model:=iiwa7
```
```bash
# Terminal 2 — visualize
source install/setup.bash
ros2 launch lbr_bringup rviz.launch.py \
  rviz_cfg_pkg:=lbr_bringup \
  rviz_cfg:=config/mock.rviz
```

**Physics simulation in Gazebo** (upstream `lbr_bringup`)
```bash
source install/setup.bash
ros2 launch lbr_bringup gazebo.launch.py model:=iiwa7
```

**MoveIt with apple (mock or gazebo)**
```bash
source install/setup.bash

# Mock + MoveIt + RViz
ros2 launch sinthlab_bringup iiwa7_moveit_apple.launch.py mode:=mock rviz:=true

# Gazebo + MoveIt + RViz
ros2 launch sinthlab_bringup iiwa7_moveit_apple.launch.py mode:=gazebo rviz:=true
```

---

## 5. Running Experiments on Hardware
> Python dependencies (`pyoptas`, `ruckig`) must be installed once per WSL session install (see
> [Building the Stack](#3-building-the-stack)).
>
> ⚠️ **Safety first.** On the first run of any scenario, operate in **T1** (reduced speed) with a
> hand on the E‑stop. The arm is actively controlled the moment a SmartPad application is running.
>
> **Start-up posture.** Every time `LbrImpedanceControlServer` starts, it puts the arm at the park of the task being started, in position control and without asking: the Apple Pluck park `[0, −55, 0, −95, 0, 10, 0]` (elbow negative: Apple Pluck, Restricted Plane) or the maze-family park `[−3.6, 45, −3.6, 95, 0.7, 90, −15.7]` (elbow positive: every other task). Already parked, it goes straight there (high over the base); otherwise it goes to mechanical zero and then to the park. ROS takes over at that park, so each experiment's first move is short. The app [stays alive across runs](#smartpad-app-stays-alive): after a run that ends at a park it holds that park and never crosses without a person: **Use** on a Start for a task of the other park family moves it across first. **Keep the space above the arm clear**: at zero the arm stands fully upright. **Keep the chair empty while the app starts** (the start-up moves run without a prompt). In T1/T2 the moves between runs need the enabling switch, like any move. Why: [Start-up posture](#start-up-posture).
>
> ⚠️ **Older copies of the app** (before December 2026) instead always bow forward to a "ready" pose
> `[0, 10, 0, −80, 0, 90, 0]`, sweeping the apple ~0.69 m toward the monkey at ~0.8 m high; this broke
> the end effector on the monkey chair. Start one only with the chair empty. An app with the park
> start-up reports `"startup": "park"` in its settings (`smartpad_params.json` in each run's folder).
>
> An app with the park start-up but from before the per-task park (no `"park"` in its report) always hands over at the Apple Pluck park. With this ROS code an elbow-positive task then refuses its first move (it would cross the straight elbow under impedance): deploy the current app.

### Running from the dashboard
The [dashboard](#quick-start-the-experiment-dashboard) runs exactly the launches below, with the
SmartPad checklist, parameters, status and log on one page. The steps below are the terminal way, and
what the dashboard does for you. The launches accept `params_file:=/path/to.yaml` to run an edited
parameter copy; the maze, restricted-plane and pre-training launches also accept `clik_nullspace_cfg:=`.

### Scenario quick reference
| # | Scenario | Launch file | SmartPad app (FRI) | ROS controller | Page |
|---|----------|-------------|--------------------|----------------|------|
| 1 | Apple Pluck          | `iiwa7_apple_pluck_impedance_control.launch.py` | `LbrImpedanceControlServer` | `LBRJointPositionCommandController` | [Apple Pluck](docs/tasks/apple-pluck.md) |
| 2 | Restricted on Plane  | `iiwa7_move_restricted_plane.launch.py`         | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Restricted Plane](docs/tasks/restricted-plane.md) |
| 3 | Apple Pluck, perturb paradigm | `iiwa7_apple_pluck_impedance_control.launch.py paradigm:=perturb` | `LbrImpedanceControlServer` | `LBRJointPositionCommandController` | [Apple Pluck](docs/tasks/apple-pluck.md#variants) |
| 3c | Apple Pluck, perturb bump paradigm | `iiwa7_apple_pluck_impedance_control.launch.py paradigm:=perturb_bump` | `LbrImpedanceControlServer` | `LBRJointPositionCommandController` | [Apple Pluck](docs/tasks/apple-pluck.md#variants) |
| 3b | Apple Pluck, random start paradigm | `iiwa7_apple_pluck_impedance_control.launch.py paradigm:=random_start` | `LbrImpedanceControlServer` | `LBRJointPositionCommandController` | [Apple Pluck](docs/tasks/apple-pluck.md#random-start-positions) |
| 4 | Maze, fixed rails    | `iiwa7_maze.launch.py`                          | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Maze](docs/tasks/maze.md) |
| 5 | Color Rule (Rail / No rail) | `iiwa7_colour_rule.launch.py` (`free_move.rail_axis` `y` / `frontal`) | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Color Rule](docs/tasks/color-rule.md) |
| 6 | N-Choice (asterisk of rails) | `iiwa7_n_choice.launch.py` | `LbrImpedanceControlServer` | `kuka_clik_controller` | [N-Choice](docs/tasks/n-choice.md) |
| 7 | Cued Reaches: Horizontal, Vertical, Rails (switchable), Free (3-D; jumps and bumps) | `iiwa7_pretrain_move_<variant>.launch.py` (`horizontal`, `vertical`, `rails`, `free`) | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Cued Reaches](docs/tasks/cued-reaches.md) |
| 8 | Foraging (Plane / 3-D) | `iiwa7_forage.launch.py` | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Foraging](docs/tasks/foraging.md) |
| 9 | Maze, generated (a new maze each day) | `iiwa7_maze_gen.launch.py` | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Maze](docs/tasks/maze.md#variants) |
| P | Pre-training: Free Move, Reach Map, Restricted Move (Horizontal / Vertical) | `iiwa7_pretrain_free_move.launch.py`, `iiwa7_reach_map.launch.py`, `iiwa7_pretrain_restricted_move_<rail>.launch.py` | `LbrImpedanceControlServer` | `kuka_clik_controller` | [Free Move](docs/tasks/free-move.md), [Reach Map](docs/tasks/reach-map.md), [Restricted Move](docs/tasks/restricted-move.md) |

**One control paradigm.** Every scenario uses FRI **POSITION** command mode with the **cabinet**
(`LbrImpedanceControlServer`) running the Cartesian impedance spring at 1000 Hz. They differ only in
what ROS streams into it:

- **Apple Pluck, all paradigms (1, 3, 3b & 3c)** — **joint** setpoints via `LBRJointPositionCommandController`
  (straight to the FRI position command, no IK).
- **Restricted-plane / Maze (2 & 4)** — a fixture-constrained **Cartesian equilibrium** via
  `kuka_clik_controller` (Cartesian target → IK → joint positions).

> **The two things that decide how a fixture feels:**
>
> 1. **Soft-inside comes from tracking, not from low stiffness.** Inside the allowed region the
>    fixture's projection returns the *measured* pose, so the spring error — and hence the force — is
>    ~zero **whatever K is**. High K only bites at the walls and on locked axes. What breaks this is
>    **tracking lag**: if the commanded equilibrium cannot keep up with the operator's hand it falls
>    behind *cumulatively* and `K × error` is felt as resistance in every direction. That is governed
>    by `kuka_clik_controller.max_linear_velocity` (**1.0 m/s**, well above hand-guiding speed) and
>    the fixture's `max_target_step_m` (**0.05 m**).
> 2. **Use an anisotropic stiffness profile.** `LbrImpedanceControlServer` takes a full per-axis
>    `{X,Y,Z,A,B,C}` diagonal. A *uniform* profile forces one compromise for locked axes, walls and
>    free motion alike, and for the maze no uniform value works (400 = mushy walls, 3000 = heavy
>    everywhere). Lock the constrained axis hard and keep the free axes firm enough for
>    walls; the interior stays free by (1).

### The cues: the same in every task
A monkey moves between tasks over training, so each cue means the same thing in all of them: the same sound and the same light in every task ([`standard_cues.py`](sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py)).

| Cue | Tone | Ring | When |
|---|---|---|---|
| **Go** | 1500 Hz, 800 ms (`audio_cue_play`) | green, out at the go (or later, `ring_cue.off_at`) | the trial's go |
| **Reward** | 800 Hz, 800 ms (`audio_cue_reward`) | the whole ring solid white: until the arm leaves at a free-move trial's end, else 1 s (`REWARD_FLASH_SEC`) | with every reward that is given: a correct reach or choice, a paid N-Choice ray, the maze goal or a paid fork, a Foraging zone, a long move, Apple Pluck's snap, a timed session's end |
| **Wrong choice** | 400 Hz, 800 ms (`audio_cue_wrong`) | dark | a choice that was not paid: `reach_wrong` (Cued Reaches one choice, Color Rule, Cued Reaches Free) and `choice_unrewarded` (N-Choice). Only tasks with choices have it |
| **Early touch** | 220 Hz, 800 ms | flashes yellow (`quiet_gate.flash_colour`) | the apple moved in the quiet window |

Every tone lasts 800 ms. The reward tone starts with the valve: the reward itself starts it, just before its first pulse is sent ([Reward pulse](#reward-pulse)). With the snatch (a 0.5 s hold), it plays on as the arm leaves. Every task sends the reward ring's pattern itself, so the board's saved cue pattern (which may spin, and has its own length) never shows a reward. No reward given (the reward pulse off, a maze fork with `reward_pulse.maze_checkpoints` off) means no reward cue either. Nothing else plays a tone: a time-out, a Foraging probe's end and a session end that pays nothing leave the ring dark and silent. Cued, can correct plays nothing at the wrong end (the trial goes on). The cues are not settings: the dashboard shows the tones and the go, reward and early-touch colours read-only under Fixed, refuses an edit, and drops a value saved for a monkey (with a warning in the log). `audio_cue.enabled` (live) mutes every tone; `quiet_gate.flashes` and `flash_sec` stay settings.

**A requirement for every task, including new ones.** A task YAML has the go and reward tones, the wrong-choice tone if it has choices (a `centre_out`, `n_choice` or `free_reach` block), the green go, white reward and yellow early-touch colours, and no other `audio_cue_<name>` tone. CI checks every task YAML in `sinthlab_bringup/config` ([`test_standard_cues.py`](sinthlab_bringup/test/test_standard_cues.py)). A new outcome plays its tone through the orchestrator's outcome (in the free-move tasks, `helpers.standard_cues.outcome_tone`), never a tone of its own. The reward tone is never started by the outcome: a new task hands it to the reward once, in its constructor (`self.control.set_reward_tone(...)`), and the reward starts it with its pulse. To change a cue, change `standard_cues.py` and every YAML in one commit.

### The quiet window — hands off until the go cue
Every experiment waits `quiet_window_sec` at the start before its go cue, and takes its resting
references then: the pull baseline and resting pose (apple pluck), the resting force (perturb bump,
Free Move), where the fixture anchors (maze, restricted plane). A hand on the apple in that window
corrupts the trial that follows, so the window is **guarded**
([`quiet_gate.py`](sinthlab_bringup/sinthlab_bringup/actions/quiet_gate.py)): if the apple is moved
or pushed before the go cue,

1. the trial **ends without reward** — event `early_touch`, no go cue;
2. the ring **flashes yellow** twice with the low tone (`quiet_gate.flashes`, `flash_sec`; the colour and tone are [fixed](#the-cues-the-same-in-every-task)),
   and the arm **parks**, quicker than usual (`move_to_park.early_touch_speed_scale`);
3. a **penalty wait** (`quiet_gate.penalty_sec`, on top of `move_to_park.hold_sec`) runs before the next
   trial — shaping "wait for the go cue".

The window starts short (0.5 s) and is lengthened as the animal learns to wait: by hand (`quiet_window_sec`
is live), or with the **staircase** (`quiet_ramp.enabled`, off by default;
[`quiet_ramp.py`](sinthlab_bringup/sinthlab_bringup/helpers/quiet_ramp.py)). After every trial it adds
`quiet_ramp.step_sec` (0.1 s) once `after_trials` (3) trials in a row reached the go cue, takes `back_sec`
(0.1 s) off after an early touch, and stays within `min_sec`–`max_sec` (0.3–2 s); the new value is set as the
live `quiet_window_sec`, so it applies from the next trial, shows on the dashboard and is in each trial's
sidecar. The guard only catches touches after the window's first 0.2 s (and during the go cue's preview),
so below about 0.3 s it catches little.

Both checks compare with the window's first 0.2 s, so each pose's resting sag and resting force do
not count:

| Setting (live) | Default | Ends the trial when |
|---|---|---|
| `quiet_gate.move_m` | 0.03 m | the apple moves this far |
| `quiet_gate.force_n` | 5 N | the hand force changes this much (from the joint torques) |
| `quiet_gate.penalty_sec` | 5 s | — the penalty wait at park after an early touch |
| `quiet_gate.enabled` | true | — false = a plain timed wait |

The defaults come from the recordings: an untouched arm still settles by up to 16 mm on Uniform 100
(7 mm on 400) and its force reading wanders by up to 3 N, while an early pull moved it 74 mm with
31 N. A very light touch can pass unnoticed; lower the two thresholds with care, or untouched trials
will be broken off as the arm settles.

**The guard needs readings.** Guarded, the window ends only after `quiet_window_sec` of continuous readings that are fresh (robot state received within 0.1 s), new (another cabinet time stamp than the last reading, so a cached state published again does not count) and valid (finite joint positions and torques). A gap over 0.15 s restarts the window's clock, still against the resting reference (a gap inside the first 0.2 s fixes it from the readings before the gap), so a touch during a dropout is caught when the readings return. After 1 s without a reading, or after three restarts without a steady run of readings (readings too sparse to cover the window), the window keeps waiting, the log says why, and the dashboard shows "No valid robot state" (event `quiet_state_wait`; then `quiet_state_ok` once readings have been steady for 1 s, or the whole window if shorter). This holds in every task with a guarded quiet window: Free Move, Apple Pluck, the maze and Restricted Plane. Stop and Pause end it as any quiet window. With `quiet_gate.enabled` false it remains a plain timed wait, with no readings needed.

### The response time-out — no response, no reward
Every experiment ends a trial in which the animal does not respond in time, with one setting,
`response_timeout_sec`: **30 s** in every YAML, live (2–600 s). When it runs out:

1. the trial **ends without reward** — event `response_timeout`, then `trial_end` (the NSP pulse);
2. the arm **parks**, and the next trial follows as usual. In the fixed-rail Maze the timeout cue shows (the ring dark, no tone) and the arm waits for release first. Every free-move task with a trial outcome (Cued Reaches, Color Rule, N-Choice, Foraging, the generated maze) holds for `force_release.snatch_after_sec` (0.5 s), in silence, then snatches the apple back to park, as after any other outcome. A free-movement session nobody moved in (Free Move, Reach Map, Restricted Move) parks at once, as do Apple Pluck and Restricted Plane. The choice tasks' window starts at `armed`. Partial movement does not extend it.

| Experiment | Counts from | A response is |
|---|---|---|
| Apple pluck | `armed` (the baseline is locked) | the pull reaching the threshold (`snap`) |
| Apple pluck, perturb bump | the go cue (`grasp_wait`), then again from `armed` | the grasp; then the pull reaching the threshold |
| Restricted plane | `armed` | the pull reaching the threshold (`snap`) |
| Maze | `maze_armed` (the go cue) | reaching the goal |
| Centre-out, Color Rule, N-Choice | `armed` | reaching a choice threshold |
| Free Move | `armed` (the go cue) | the arm moved more than `quiet_gate.move_m` (3 cm) from where it was at the go cue; after that the session runs on to `session_sec` or Stop |
| Move Vertical, Move Horizontal | `armed` (the go cue) | the [centre-out reach](docs/tasks/cued-reaches.md#the-trial): the arm at an end of the rail (with `centre_out.enabled` off: as Free Move) |

### The floor — a height the end effector never goes below
Every experiment has a **floor**: a height above the ground (the robot stands on the ground, so
it is the base frame's z) that one point of the end effector must stay above. It is in each
experiment's YAML as `floor` (Per-run on the dashboard):

| Parameter | Meaning |
|---|---|
| `floor.height_m` | the floor, height above the ground [m]. **0.88** in every experiment |
| `floor.reference` | which point must stay above it: `apple_bottom` (lowest point of the ball) or `base_edge` (lowest point of the Ø188 base: its bottom face when the base is horizontal, the rim's edge when tilted) |
| `floor.trip_margin_m` | how far below the floor the measured point may get before the trial is aborted (default 0.03 m) |

Both reference points follow the tool's orientation, from the end-effector geometry (apple centre
215.5 mm from the flange, Ø45 ball; base Ø188, 16–93 mm from the flange). It is enforced in three
layers ([`helpers/floor.py`](sinthlab_bringup/sinthlab_bringup/helpers/floor.py)):

1. **A soft wall** wherever ROS moves the spring's equilibrium: the maze, restricted plane and rail
   fixtures and Free Move never put it below the floor, so pushing further down stretches the
   cabinet spring. At their profiles (1000–2500 N/m) that is 10–25 N per cm. In apple pluck the
   resistance softener stops following a pull downward at the floor, so the full profile holds from
   there (Uniform 100: 1 N per cm, not a wall).
2. **A trip:** the safety monitor of every experiment (apple pluck's is `pluck_safety`, floor only)
   aborts the trial and parks if the measured point gets `trip_margin_m` below the floor — event
   `safety_trip`. The next trial follows as usual.
3. **Checks before the arm moves.** The floor must stay clear of everything the experiment asks the
   arm to do:
   - the start and park poses and the joint-space move between them (and every random-start
     position and the move to it);
   - **apple pluck:** a pull straight **down** to the threshold, from the start, every random-start
     position and the perturbed start, must stay 1 cm above the floor, so the floor is never what
     ends a pull. With the default start (apple bottom 1.057 m) and the 10 cm threshold, the floor
     can be at most 0.947 m;
   - **maze and Move Vertical:** the lowest rail point must be 1 cm above the floor (Move Vertical: at most
     0.891 m; maze: 0.906 m). Free Move has no task to protect: only the start and park.

   **The dashboard refuses a setup that breaks these, with the reason and the highest floor that
   would work** — when you edit the floor, a pose, the threshold, the paradigm, the random-start
   positions, the perturbation or the rails (Per-run or live), and again at Start, before anything
   launches ([`floor.setup_problem`](sinthlab_bringup/sinthlab_bringup/helpers/floor.py)). The run
   itself re-checks the start and park at start-up and refuses live pose edits; launched outside
   the dashboard, a refused setup ends with one "Not starting: …" line instead of a traceback. A
   perturbation that would still go below the floor is raised to it, with a warning.

The floor guards the **end effector**. In the poses these experiments use, the rest of the arm is
higher, but nothing checks the elbow or wrist against it. `check_park.py` also reports the floor
on the park ↔ start path.

### Tasks
Each task's description, trial, outcomes and reward, settings, training, rig checks and data are on its page in
[docs/tasks](docs/tasks/README.md), one page per dashboard card; the **Page** column of the
[quick reference](#scenario-quick-reference) links each scenario to its page. What every task shares stays here (the
quiet window, the response time-out and the floor, above), and how the shared machinery works, the free-move node
included, is in [§6](#6-software-architecture).

---

## 6. Software Architecture
The stack separates **hard real‑time physical loops** from **high‑level orchestration**, so that
Python state transitions never compromise the 1000 Hz hardware control loops.

**Parameters come from the YAML only.** Every experiment parameter is read with `get_required_param`
([`helpers/node_utils.py`](sinthlab_bringup/sinthlab_bringup/helpers/node_utils.py)): no defaults
in code, so a key missing from the YAML stops the orchestrator at startup with its name. Only values
the launch supplies (`robot_description`, `paradigm_override`, `subject`) are optional,
via `get_launch_param`. Live changes go through the dashboard ([Live parameters](#live-parameters)).

### 6.1 System Overview — data flow
Both paths end in a joint **position command** over FRI, and the **cabinet's Cartesian impedance
provides the compliance**. Every start and park move sends **joint** setpoints via
`LBRJointPositionCommandController`, and so does the whole apple-pluck / perturb trial. For their
fixture phase, restricted-plane / maze switch to `kuka_clik_controller` and send a fixture-constrained
**Cartesian equilibrium**, which it IKs to joints. Robot state flows *back up* to the Python actions
and the recorder, and the operator drives the orchestrator from the dashboard or a terminal.

```mermaid
flowchart TB
    OPS["Operator<br/>dashboard or terminal"]
    ORCH["<b>Layer 3</b> · Orchestrator node (one per experiment)<br/>+ ExperimentControl: status · stop · live params"]
    ACT["<b>Layer 3</b> · Actions<br/>moves · perturbation · resistance · admittance · fixture / maze · monitors · cues"]
    REC["<b>Layer 3</b> · TrialRecorder<br/>CSV + JSON sidecar per trial"]
    KIN["<b>Layer 2</b> · Kinematics<br/>optas FK · tf2 poses"]
    JPC["<b>Layer 1</b> · LBRJointPositionCommandController<br/>joint positions → FRI<br/>apple / perturb, every start / park move"]
    CLIK["<b>Layer 1</b> · kuka_clik_controller<br/>Cartesian equilibrium → IK → joints<br/>fixture phase (switched in by the orchestrator)"]
    EE["End-effector cue ring"]
    APP["<b>Cabinet · 1000 Hz</b> · LbrImpedanceControlServer (FRI app)<br/>per-axis Cartesian impedance · POSITION mode"]
    ARM["iiwa7 arm"]
    BCAST["<b>Layer 1</b> · Broadcasters<br/>lbr_state · joint_state · force_torque"]

    OPS -- "launch · status · live params · stop" --> ORCH
    ORCH --> ACT
    ORCH -- "events" --> REC
    ACT -. "FK / pose" .-> KIN
    ACT -- "LBRJointPositionCommand" --> JPC
    ACT -- "PoseStamped target_frame" --> CLIK
    ACT -- "cue" --> EE
    JPC -- "joint position cmd (FRI)" --> APP
    CLIK -- "joint position cmd (FRI)" --> APP
    APP <--> ARM
    APP -- "FRI state" --> BCAST
    BCAST -- "LBRState · wrench" --> ACT
    BCAST -- "LBRState (cabinet clock)" --> REC

    classDef l3 fill:#e8f0fe,stroke:#4a6fd0,color:#111
    classDef l2 fill:#eef7ee,stroke:#4a9a4a,color:#111
    classDef l1 fill:#fff4e5,stroke:#d08a2a,color:#111
    classDef hw fill:#f3e8fd,stroke:#8a4ad0,color:#111
    class ORCH,ACT,REC l3
    class KIN l2
    class JPC,CLIK,BCAST l1
    class APP,ARM,EE hw
```

Blue: Layer 3, orchestration (Python). Green: Layer 2, kinematics (Python). Orange: Layer 1,
real-time control (C++, ros2_control). Purple: hardware.

The actions, one by one, are in the [§6.2 table](#62-composition--the-launch-brings-up-hardware-the-orchestrator-runs-the-experiment).
The visual cue fires over the RS-422 serial link or the ring's Wi-Fi, whichever `visual_cue.trigger`
selects ([§6.7](#67-end-effector-board--the-visual-cue)).

> **Where the "feel" is decided.** The fixture geometry (Python) says *where* the walls are; the
> cabinet's **per-axis stiffness** says *how firm* they are; and the **tracking clamps**
> (`kuka_clik_controller.max_linear_velocity`, `virtual_fixtures.max_target_step_m`) decide whether the
> allowed region feels free. All three must be set together — see the note in section 5.

### 6.2 Composition — the launch brings up hardware, the orchestrator runs the experiment
The codebase keeps a hard line between **hardware bring‑up** and **experiment logic**, and that line
*is* the launch ↔ orchestrator boundary:

```mermaid
flowchart LR
    D["dashboard or terminal"] -- "ros2 launch<br/>[params_file:=…]<br/>[clik_nullspace_cfg:=…]" --> L["iiwa7_*.launch.py<br/>(thin per-experiment wrapper)"]
    L --> B["experiment_base.launch.py<br/>(shared)"]
    B --> HW["iiwa7_hardware.launch.py<br/>FRI client · ros2_control<br/>robot_state_publisher · controller spawners"]
    B --> O["orchestrator node<br/>trial state machine"]
    O --> A["actions<br/>(moves · monitors · cues · controller switch)"]
    O --> C["ExperimentControl<br/>status · stop · live params · NSP hook"]
    O --> R["TrialRecorder<br/>(not restricted-plane)"]
```

- **Launch files own the hardware.** Every experiment launch is a *thin wrapper* (~25 lines) over one
  shared [`experiment_base.launch.py`](sinthlab_bringup/launch/experiment_base.launch.py), which does
  the identical hardware setup for every experiment: build the `robot_description`, include
  `iiwa7_hardware.launch.py` (FRI client + `ros2_control` + broadcasters), and start the
  orchestrator. A wrapper supplies only the three things that differ — the **config YAML**, the
  **orchestrator** to run, and the **controllers**: `lbr_joint_position_command_controller` is always
  the ACTIVE one, and the fixtures additionally load `kuka_clik_controller` INACTIVE for the
  orchestrator to switch to.

- **The orchestrator owns the ROS side.** Each experiment has exactly one orchestrator node (1:1 with
  its launch) that builds the experiment's **trial state machine** (Free Move, Move Vertical and Move
  Horizontal share `free_move_orchestrator`, configured by their YAML). The orchestrators are kept
  **independent** (no shared base) so each reads top‑to‑bottom as one self‑contained experiment.

- **Orchestrators are composed only of actions.** An orchestrator holds no inline robot logic; it is a
  wiring of reusable **action** objects, each with a uniform `start()` → `on_complete` shape, chained
  by callbacks. Changing a step means swapping an action, not rewriting the node:

  | Action | Responsibility |
  |--------|----------------|
  | `MoveToPositionJointSpace` | drive to an absolute joint target (FRI position cmd). Used for every start move |
  | `ParkMove` | the move to the park pose, out of reach: the run's first move (slow) and the end of every trial. Refuses a park pose whose elbow bends the other way from the start |
  | `PerturbInitialPosition` | polar (r, θ) perturbation from the start pose (joint‑space DLS‑IK) |
  | `ResistanceSoftener` | from `armed` to the snap, let the equilibrium follow part of the pull, so the felt stiffness is below the SmartPad's, and hold so until the snatch; never toward a straight elbow, within 14° of a joint limit, or below the floor (apple / perturb) |
  | `SwitchControllerAction` | switch between the joint controller and `kuka_clik_controller` (restricted-plane / maze) |
  | `MoveRestrictedOnAPlaneAction` / `MoveInMazeAction` | stream the fixture‑constrained equilibrium to `kuka_clik_controller` |
  | `CartesianImpedanceDisplacementMonitor` | baseline → displacement threshold → snap → hold for the dwell (restricted plane; apple pluck has none) → complete |
  | `CheckpointMonitor` | maze checkpoints (reward once each, any order) and the goal |
  | `AdmittanceMoveAction` | Free Move: moves the equilibrium at force ÷ damping, leashed to the arm; within a box around the start, or on one rail (Move Vertical / Horizontal) |
  | `SafetyStopMonitor` | runaway backstop: too far or too fast → abort to park (restricted-plane / maze / pre-training). Free Move's distance trip is 0.32 m, past its box. In every experiment it also trips when the robot state (`lbr_state`) stops arriving for `state_timeout_sec` (0.5 s) |
  | `ForceReleaseWaiter` | wait until the operator lets go (external force ≈ 0) before the maze parks (the free-move tasks snatch instead) |
  | `AudioCue` / `VisualCue` / `WaitAction` | tone cue / NeoPixel ring cue / one‑shot delay |
  | `RingStateCue` | the free-move tasks: holds a ring state (cue quarters, the reward cue's whole white ring, dark) via the board's `/segments` |
  | `TrialRecorder` (helper) | one CSV + JSON sidecar per trial ([§7](#7-data-collected)) |
  | `ExperimentControl` (helper) | outside control: `<ns>/experiment_status` (JSON, latched), `<ns>/<orchestrator>/stop` (end the trial now, park, hold), the live-parameter gate, and the NSP event hook |

  **Outside control.** Every orchestrator creates one
  [`ExperimentControl`](sinthlab_bringup/sinthlab_bringup/helpers/experiment_control.py) and ends each
  trial with `control.begin_trial(self._next_trial)` rather than starting the next one directly.
  That call is where, after a Stop, the arm holds at park instead, and where accepted live-parameter
  changes are applied: `_reload_live()` calls `reload()` on the cue, monitor and perturbation actions.
  So a change never lands mid-trial. The dashboard ([`experiment_ctrl_gui/`](experiment_ctrl_gui/README.md))
  is built on these interfaces, and anything else can use them too.

  <a id="start-up-posture"></a>**Start-up posture: at the task's park, out of reach.** Every time the **Sunrise app** starts, before ROS is involved and with no prompt, it puts the arm at the park of the task being started, in plain position control (and it keeps the arm at a park between runs: [The app stays alive across runs](#smartpad-app-stays-alive)):

  ```
  already within 5° of either park pose (every joint)  ->  straight to the task's park
  anywhere else  ->  mechanical zero [0, 0, 0, 0, 0, 0, 0]  ->  the task's park
  ```

  and only then opens FRI and switches Cartesian impedance on. The task's park is the elbow − park `[0, −55, 0, −95, 0, 10, 0]` (Apple Pluck, Restricted Plane) or the elbow + park `[−3.6, 45, −3.6, 95, 0.7, 90, −15.7]` (every other task). The dashboard's settings line says which (`park=elbow_neg` or `park=elbow_pos`, from the sign of A4 in the task's `move_to_park.target_joint_position`); with **Choose manually** it is the sixth question. The app takes only those two words and maps them to its own pose constants (`targetPark()`): it never moves to a pose received over the network. A line without `park` (an older dashboard) means the elbow − park, as before. ROS's first move (`move_to_park`) then begins at the task's own park, so it is short and never crosses the straight elbow.

  *The handover and the torque check.* ROS checks the external torque on every joint as it switches the arm into impedance (`external_torque_limit` in `lbr_system_config.yaml` of the ROS stack, outside this repo; see the [install step](#fri-torque-limit) for checking it). On the rig (2026-12-02) a maze start failed that check at the elbow + park with the limit at 2.0 Nm (A2 read 2.2 Nm). Production (`~/lbr-stack`) runs with 4.0 Nm; the test stack (`~/lbr-test-full`) must too, or ROS cannot take over at the elbow + park. A2 reading 2.2 Nm at rest suggests the tool's load data does not match what is mounted; until December 2026 the app avoided the question by always handing over at the elbow − park, which made every elbow + task's first move cross the straight elbow under impedance (the arm visibly dropped, and it failed a few times).

  *Modeled clearance.* On a straight joint-space line between the poses (the path a synchronized PTP follows), in the pinned iiwa7 model, the apple centre (0.2155 m along the tool axis from the flange, `APPLE_M` in [`diagnostics/check_park.py`](sinthlab_bringup/diagnostics/check_park.py), in the base frame) stays:

  | Leg | Furthest forward | Lowest |
  | --- | --- | --- |
  | mechanical zero → elbow − (Apple Pluck) park | 0.19 m | 1.09 m |
  | mechanical zero → elbow + (maze-family) park | 0.20 m | 1.14 m |
  | one park → the other (either way; crosses the straight elbow at 1.38 m, in position control) | 0.20 m | 1.09 m |

  That is above and behind the trial start (~0.5–0.6 m out, ~1.0 m up). These are geometry of the apple's centre, not measured clearance: they leave out the apple's size, the effector and the arm's other links, the chair and the animal, and the controller's actual trajectory. Physical clearance has not been measured on any leg.

  *Not covered: the leg to mechanical zero.* From anywhere other than a park, the app first goes to zero, and that leg starts wherever the arm was left. From a shipped task start the apple begins at the trial start, 0.51 to 0.60 m forward (Move Vertical's start, shared by several tasks: 0.594 m out, 0.99 m up), and passes back to zero; from an interrupted move, a jog or a custom park it is not modeled at all. Until that leg has been checked on the rig, start the app away from a park pose only with the chair empty.

  Until December 2026 the app always went zero → a "ready" pose `[0, 10, 0, −80, 0, 90, 0]` that bowed forward and down: the apple swept out to ~0.69 m at ~0.82 m high, past the trial start and into the monkey chair, and ROS's first move from there to the maze-family park swept the same space. That broke the end effector.

  *Why.* The arm could otherwise be left in any posture — a previous experiment's start, a jog, a
  half-finished move — and the joint path from there to the next experiment's start is different every
  time. Some of those postures and paths pass through or near a **singular configuration** (a
  straight or folded arm, where the Jacobian's smallest singular value drops toward **0**). There the
  cabinet's Cartesian impedance cannot act in some directions, so ROS's joint targets are tracked
  badly or the arm locks up. The cabinet's own **position** controller has no such problem, so the app
  leaves any such posture in position control. Going through zero gives one known, repeatable route
  from anywhere, and the park poses are well conditioned (smallest singular value 0.235 and 0.24) with
  every experiment's start reachable from the park on its side of the elbow.

  *What to watch.* At zero the arm stands fully upright, so keep the space above it clear, and hold the
  enabling switch while it moves (T1). Separately, the dashboard and orchestrator refuse a *start pose*
  that is nearly straight (max(|A2|, |A4|, |A6|) < 12°), so ROS never parks the arm in a singular pose.

  <a id="park-pose--out-of-reach-between-trials"></a>**Park pose — out of reach between trials.** Every
  experiment runs

  ```
  wherever the arm is  →(slow)→  PARK  →(hold_sec)→ start → trial → PARK  →(hold_sec)→ start → …
  ```

  so between trials the apple is **out of the monkey's reach**: pulled back over
  the robot's base and raised, at about **(0.2, 0, 1.1) m** in every experiment. The pose is
  `move_to_park.target_joint_position` in each experiment's YAML, also live on the dashboard; the move is `ParkMove`.

  *Two postures, one place.* The experiments hold the arm in two elbow postures: apple pluck and
  Restricted Plane bend the elbow one way (A4 < 0), the maze, rails and Free Move the other (A4 > 0).
  Between the two, every joint-space path passes **A4 = 0 — a straight, singular elbow**, where the
  cabinet's Cartesian impedance cannot follow (the same failure as a straight arm at start-up). The
  maze's hand pose has no usable elbow-negative solution (only mirror postures 6° from the joint
  limits), so the two families stay, and each parks at the same place with its own elbow:

  | Family | Experiments | Park pose (A1..A7, deg) |
  |---|---|---|
  | elbow − | Apple pluck (all paradigms), Restricted Plane | `[0, −55, 0, −95, 0, 10, 0]` |
  | elbow + | Maze, Move Vertical / Horizontal, Free Move | `[−3.6, 45, −3.6, 95, 0.7, 90, −15.7]` |

  A park pose whose elbow bends the other way from the start is **refused** — by the dashboard, at a
  live start-pose change, and at start-up.

  *The first move.* The run's first move goes from the park pose the arm is at to this experiment's. The SmartPad app hands over at this experiment's own park, so the move is short (`move_to_park.first_move_speed_scale`, 0.5 in every experiment; a live speed change during it applies only after it). Before it, ROS waits for the arm's joint state and checks the **measured** elbow (A4) against the experiment's park ([`smartpad_link.first_move_check`](sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py)). If it bends the other way, or is within 10° of straight, the first move would cross (or start at) a straight elbow under impedance, so it is **refused**: no move, the dashboard says *First move refused* with the reason, and the run holds where the app left the arm, at a park, out of reach. Press Stop, restart the SmartPad app with this task selected, then Start again. This happens with an app started for a task of the other family, and with every elbow + task on an app from before the per-task park (it always hands over at the elbow − park): deploy the new app with this change. The app's report (`"park"`, its sender and age) goes into the log line, but it is never trusted for this: a stray sender, a lost report or a listener that could not bind cannot cause a crossing. A Stop or Pause before the first move holds the arm where the app left it. Every later move stays on one side.
  `move_to_start.speed_scale` 0.7 (live) — a little slower than the other moves.

  *The wait at park.* After reaching park — the first time and after every trial — the arm waits
  `move_to_park.hold_sec` (live, 2 s) before it moves to the next trial's start. The trial (and its
  `trial_start` sync pulse) begins as that wait does.

  *Ending a run parks first.* The dashboard's Stop leaves the arm at park before anything else
  happens; FRI closes only after that (see Running an experiment).

  *Arriving at the start.* Apple pluck's move to the start waits until the apple is really there
  (`move_to_start.wait_for_physical_arrival`, within 3 cm, 1.5 s at most): it comes ~40 cm from park on
  a soft spring and lags the command, and the quiet window — the grasp detector's tare, the pull's
  baseline — must start with the arm at rest.

  *Checked offline* (σ_min = smallest singular value of the Jacobian, 0 = singular): park ↔ every start
  in its family, including the 9 random-start positions, σ_min ≥ 0.16 and ≥ 24° from every joint
  limit. From the end of a trial straight to park: as good as from there back to the start was, for a
  12 cm pull in any direction, the whole maze / rail region and Free Move within 0.30 m. Park takes two
  extra moves per trial, ~2–3 s each at speed scale 1.

  *Is it out of reach?* For apple pluck, park holds the apple ~32 cm behind its start and 3 cm higher;
  for the maze family, ~40 cm back and 10 cm up. That is a judgement from the robot's side — check
  it against the chair. To move it, edit `move_to_park.target_joint_position` (live) keeping A4's
  sign. The dashboard checks the limits and the elbow, not the path, so check the path to the start
  first:
  `IIWA7_URDF=/tmp/iiwa7.urdf ros2 run sinthlab_bringup check_park.py --params <the edited YAML>`.

  <a id="smartpad-app-close-and-settings-report"></a>**Cancelling the app.** Every set-up question has a
  **Cancel** choice, which ends the app before anything moves. Once it is running, end it with the
  SmartPad's own stop; ROS sees the FRI session end. Neither is a safety function — the E-stop is the
  E-stop. Between runs the app holds the last run's park in position control; with no run for 30 min it ends by itself.

  **The app reports its settings to ROS.** FRI carries robot state only, so ROS cannot see what was
  chosen on the SmartPad. Once the dialogs are answered, the app sends its selections — profile name,
  the stiffness values, damping, elbow stiffness and damping, FRI send period, tool — as one JSON line
  over UDP to the chosen remote IP, port **30001** (and **30004** for the dashboard), once a second until it ends. The selections
  cannot change during a run; the report is repeated only so it gets through (ROS starts after the
  app, and UDP can drop a packet). Whether the app is still running is FRI's to say, not this.
  [`helpers/smartpad_link.py`](sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py) listens
  and keeps the latest report:

  - the run's folder gets **`smartpad_params.json`** (one per run, beside the trials), so the data says
    what the cabinet actually ran. It is written when the run starts (`received: false` until a report
    arrives) and rewritten when the report comes in, so it holds the report however late it arrived;
  - the dashboard shows it under *Before you start* and flags any difference from the checklist;
  - apple pluck takes the resistance base from it, re-read at every trial
    (`resistance.base_stiffness_n_per_m` only until a report arrives).

  It is best effort: if no report arrives (an older app on the cabinet, the network, a firewall), the
  experiment runs exactly as before and the sidecar says `received: false` with the reason. The port
  is `SETTINGS_PORT` on both sides (the Java app and `smartpad_link.py`); keep them equal. The report also says where the settings came from: `"source": "dashboard"` with the dashboard's `"task"`, or `"source": "smartpad"` when they were chosen in the six dialogs, and `"park"`: the park the app moved the arm to and handed over at (`elbow_neg` or `elbow_pos`; none from an older app), recorded and shown but not trusted: the run's first move is checked against the measured elbow ([The first move](#park-pose--out-of-reach-between-trials)).

  <a id="smartpad-settings-from-the-dashboard"></a>**SmartPad settings from the dashboard.** The app's five settings are task settings, so each task's YAML holds them as per-run parameters under `smartpad:` (`send_period_ms`, `remote_ip`, `stiffness_profile`, `damping`, `nullspace_stiffness`), and they can be changed for a run on the Per-run tab. The sixth, the park, follows the sign of A4 in `move_to_park.target_joint_position`. Only the values the app itself offers are accepted; [`helpers/stiffness_profiles.py`](sinthlab_bringup/sinthlab_bringup/helpers/stiffness_profiles.py) lists them, and a test checks that its lists equal the Java arrays. The dashboard ([`smartpad_sender.py`](experiment_ctrl_gui/smartpad_sender.py)) sends them to the cabinet (`172.31.1.147`, or `$KUKA_CABINET_IP`), UDP port **30003**, once a second, as one line:

  ```
  SINTHLAB_SETTINGS v1;key=maze_gen;task=Maze - Generated;period=10;ip=172.31.1.148;profile=Z lock 2500, X/Y 1000, rot 120;damping=0.7;elbow=30.0;park=elbow_pos;settle=skip
  ```

  - **The choices.** Four stiffness profiles: `Uniform 100`, `Uniform 400` and `Uniform 1000` (rotation 300), and `Z lock 2500, X/Y 1000, rot 120` (`{1000, 1000, 2500, 120, 120, 120}`, in the flange's axes); damping ratios 0.1, 0.2, 0.3, 0.7 and 1.0 (at 0.1 and 0.2 the elbow's damping stays at 0.3, Sunrise's minimum); elbow (null-space) stiffness 30, 15 or 5 Nm/rad. Each task's page says which it uses and why. A new profile goes into `LbrImpedanceControlServer.java` and `stiffness_profiles.py` together.
  - **Which task.** While a run the dashboard launched is going (or stopping, and until the reports of its nodes, which can outlive the launch by a few seconds, go stale), the settings it started with; otherwise the task selected on the page, with today's edits. While a run started from a terminal is reporting, nothing is sent: its settings are not known to the dashboard, and the selected task's would name the wrong task. If the app asks then, choose that run's settings by hand. *Before you start* says which task is being sent, or why nothing is. Because the dashboard sends all the time, it does not matter whether the app or the dashboard starts first.
  - **On the SmartPad.** As it starts, the app listens on 30003 for up to 3 s. With a valid line it shows the task name, the five values and the park in one dialog: **Use**, **Choose manually** (six questions: the five settings and the park) or **Cancel**. With no line it says so and offers **Try again** (open the dashboard, select the task, then tap it), **Choose manually** or **Cancel**. With a value that is not one of its own choices (a park other than `elbow_neg` or `elbow_pos` included) it logs why and asks the six questions. A line without `park` (an older dashboard, e.g. production before this change, since the cabinet's app is shared) means the elbow − park, as before. Starting the app stays a SmartPad action.
  - **Checks.** The Per-run tab, the sender and Start all refuse `smartpad.*` values that are not among the app's. A free-move task (one whose YAML has `free_move.smartpad_stiffness_n_per_m` above 0) is also held to the one profile its trial guard demands (`required_profile`: Uniform 1000 for Free Move, the Z-lock profile for the others), and that parameter must equal the profile's X stiffness; the Per-run tab offers only that profile (plus the current one while it is wrong, so it can be changed). An edit is refused only for a problem it causes or for its own setting, so the damping can still be changed while the profile is wrong; Start names what to fix. Tasks without the guard (Apple Pluck, Restricted Plane, the fixed-rail maze) take any of the app's profiles. Free-move tasks still check the cabinet's own report before every go cue, so a different profile chosen by hand on the SmartPad is caught as before. Start also refuses a park pose with A4 = 0, and every task checks the measured elbow against its park before its first move ([The first move](#park-pose--out-of-reach-between-trials)).
  - **Not sent** in demo mode, and only one dashboard should run at a time (two would both send). The port is `SETTINGS_IN_PORT` in the Java app and `PORT` in `smartpad_sender.py`; keep them equal. Sunrise opens UDP 30000 to 30010 to applications (30001: settings report, 30002: TTL commands, 30003: these settings, 30004: the report again, for the dashboard).

  <a id="smartpad-app-stays-alive"></a>**The app stays alive across runs.** Restarting the app costs its dialogs and its start-up moves, so it is started once per session on the SmartPad, and each dashboard Start just reconnects. Starting it stays a SmartPad action: the dashboard never starts it.

  - **Between runs.** When ROS goes away (the dashboard's Stop parks the arm first, then ends the launch) and the arm is within 5° of either park, the app holds the park the run ended at and waits for the next run. If ROS's last command was that park (every joint within 1°), nothing moves: the arm stays where the impedance spring left it, a little off the commanded pose, and the next run's hold starts from that same commanded park. Otherwise one short PTP in position control, with no prompt, settles the arm onto the park. Why not always the PTP: the cabinet plans every motion from the commanded pose, so a position-controlled move that starts from the sagged arm stops with *Motion Paused, One or more robots are not on the planned path* until **Start** is pressed (in AUT too; in T1/T2 with the enabling switch held), and then first puts the arm back on the commanded pose. That happened after every run on the rig (2026-12-07, 12-11). Each run end logs the largest gap between the commanded and measured joints. If the cabinet turns out to stop the next run's hold the same way, start the dashboard with `KUKA_SMARTPAD_SETTLE=ptp` (the line's `settle=ptp`): the app then settles with a PTP after every run, as before. The app never crosses to the other park without a person: if the run ended at the park other than the app's (a run from a terminal, a YAML with the other park), that park becomes the app's, and a Start for the other park asks first (**Use**). If the arm is away from both parks (Stop pressed twice, a fault, a safety stop, a crash), the monkey may be in reach, so nothing moves until someone answers on the SmartPad: **Move to park** (mechanical zero, then the park of the task selected on the dashboard, read again when you tap; if it changed while the dialog was open, the app asks again) or **End app**. Clear the space first. In T1/T2 the moves need the enabling switch, like any move. **Use** and **Move to park** right after a run can stop for **Start** the same way, since the arm comes from impedance control.
  - **Motion paused.** When one of the app's moves stands still for 2 s, its report says `"paused": true` with the operating mode (`"mode"`: `T1`, `T2`, `AUT`), and the dashboard shows a banner: *Motion paused. Press Start on the SmartPad.* (AUT), or *Motion paused. Hold the enabling switch and press Start on the SmartPad.* (T1/T2). A Start that waits for the app says so too.
  - **Waiting for ROS.** The app keeps one FRI session open and waits for ROS on it one second at a time, reading the dashboard's latest line in between; with **30 min** without a run, a SmartPad answer or a move, it ends by itself. It opens a new session after each run, and after **Use** changes the send period or remote IP (they belong to the session).
  - **Changed settings.** While nothing runs, the dashboard keeps sending the selected task's settings and the app just follows the line, so browsing tasks never asks anything. Only Start matters: every Start adds `start=<id>` to the line (the Start's id, kept for the run). If the app's report shows it holds the task's settings and park and is waiting, the dashboard launches at once. If it holds other settings, or the other park (a task of the other park family), the dashboard does not launch yet and the run pill reads *Waiting for the SmartPad*. The app shows that task's settings and park in **one** dialog: **Use** (it takes them; for the other park it first moves the arm there, one PTP high over the base, with no FRI session open, reporting `parking` all along; only once the arm is there and a session is open again does it report `waiting`, and the dashboard launches by itself), **Keep current** (nothing launches) or **End app**. **Cancel start** on the dashboard drops the Start; if the dialog is still open, the app still takes the settings on **Use**, but nothing launches. While the app is still parking, showing a dialog or serving the last run, a Start waits for it the same way. When the app is ready, the dashboard runs all of Start's checks again before it launches; the monkey cannot be changed while a Start waits, and a change to the task's SmartPad settings drops it.
  - **If the dashboard cannot hear the app** (no report: the network, a firewall, or an older app), Start launches at once, as before. The app still checks: if ROS connects while the line's `start=<id>` names other settings than its own, it closes that session and asks (Use / Keep current / End app) instead of running with the wrong settings; stop the run on the dashboard and start it again. The other way round, if **the app cannot hear the dashboard** (it cannot open 30003, or no line arrived in the last 3 s), its report says `"listening": false` and a Start for other settings is refused at once with that reason instead of waiting for a dialog that would never come; the app tries to reopen the port every second. The app sends its report to the computer that sends the line, so a dashboard on another remote IP still hears it. The dashboard listens only to the cabinet's address (`172.31.1.147`, or `$KUKA_CABINET_IP`) and logs once if a report comes from elsewhere.
  - **Status.** The app's report says what it is doing (`state`: `parking`, `waiting`, `asking`, `running`, `ending`), which park it holds (`park`), whether it hears the dashboard (`listening`), how many runs it has served (`runs`) and its answer to the last start request (`answered`, `answer`: `use`, `keep`, `invalid`). *Before you start* shows it. With no report (no app running, or an older app that ends after each run), Start launches as before. If the dashboard cannot listen on 30004, it says so in the log and launches as before.
  - **What is assumed until the rig shows it.** When ROS goes away during the overlay hold, the app expects a `CommandInvalidException` and parks; any other exception ends the app as before, and the SmartPad log names it. Awaiting the same FRI session again after a timed-out wait (if the cabinet refuses, the app logs *Awaiting the same FRI session again failed* and opens a new session after each wait, only while no client is connecting), a PTP right after the aborted overlay, the PTP across to the other park after **Use**, and the ROS client connecting to a new session after each run are what the first rig test checks. Off the rig, `sunrise_controller_code/sim/KeepAliveHarness.java` runs the app's keep-alive logic against stand-ins for the arm, FRI and the dialogs (`sinthlab_bringup/test/test_smartpad_app_sim.py`, which needs a JDK).

  A trial is then literally a chain of actions — e.g. apple‑pluck:
  `move_to_start → quiet_window → audio_cue → monitor → (snap cue) → move_park → repeat`.

### 6.3 Hardware Bring‑up Sequence
Controllers are spawned in a deliberate order: `joint_state_broadcaster` first (it needs no URDF
and proves the controller_manager has received the robot description), then the controllers that
parse the URDF in `on_init()`.

```mermaid
sequenceDiagram
    actor Op as Operator
    participant CAB as KUKA cabinet (SmartPad)
    participant ROS as ros2 launch (dashboard ▶ Start, or terminal)
    participant CM as controller_manager
    participant ORCH as Orchestrator

    Op->>CAB: Start LbrImpedanceControlServer, pick the scenario's stiffness profile
    Note over Op,CAB: hold the enabling switch
    CAB->>CAB: to the task's park (park=elbow_neg / elbow_pos from the dashboard): already at a park pose, one PTP;<br/>else joint PTP to mechanical zero, then the park (position control)
    Note over CAB: opens FRI, waits for the FRI client (stays alive across runs; ends after 30 min with no run)
    Op->>ROS: ros2 launch sinthlab_bringup iiwa7_*.launch.py
    ROS->>CM: start ros2_control_node (FRI client) + robot_state_publisher
    CM-->>CAB: FRI session → COMMANDING_ACTIVE
    ROS->>CM: spawn joint_state_broadcaster
    Note over CM: its spawner exits only once it is ACTIVE,<br/>i.e. the URDF has been received
    ROS->>CM: spawn estimated_wrench_interface · lbr_state_broadcaster ·<br/>force_torque_broadcaster · lbr_joint_position_command_controller
    opt restricted-plane / maze
        ROS->>CM: spawn kuka_clik_controller INACTIVE
    end
    ROS->>ORCH: start orchestrator (after startup_delay, default 0 s)
    ORCH->>ORCH: wait for the first lbr_state, then trial 1 → move to start
    ORCH-->>Op: experiment_status (dashboard status card)
```

### 6.4 Layers
**Layer 1 — Real‑time control (C++ / ros2_control)**
- **Cabinet‑side Cartesian impedance (`LbrImpedanceControlServer`):** the KUKA cabinet runs the
  Cartesian‑impedance virtual spring at 1000 Hz with a **per‑axis** `{X,Y,Z,A,B,C}` stiffness diagonal,
  so it can enforce axis‑aligned fixtures in hardware (lock a plane, firm walls on the free axes). ROS
  only streams the equilibrium to it.
- **`LBRJointPositionCommandController` (lbr_ros2_control):** the **apple‑pluck / perturb** controller
  — forwards joint positions straight to the FRI position command (no IK). Typed message
  `lbr_fri_idl/LBRJointPositionCommand` on `…/command/lbr_joint_position_command`.
- **`kuka_clik_controller` (IDRA Lab, vendored):** the **restricted‑plane / maze** controller — a
  Closed‑Loop IK tracker that converts the fixture's Cartesian equilibrium into joint commands. Message
  `geometry_msgs/PoseStamped` on `…/kuka_clik_controller/target_frame`. Its `max_linear_velocity` caps
  how fast that equilibrium may chase the operator's hand and is the main "does the fixture feel free"
  knob.

**Layer 2 — Kinematics math (Python)**
- **`optas`:** used inside the Python actions for fast Forward Kinematics (FK) and analytical
  Jacobian conversions, avoiding singular‑matrix crashes when reading Cartesian poses or mapping
  forces.

**Layer 3 — State‑machine orchestration (Python)**
The experimental flows are orchestrated by high‑level `rclpy` nodes (one per experiment), each
composed entirely of the modular actions catalogued in §6.2 — `MoveToPositionJointSpace`,
`PerturbInitialPosition`, `ResistanceSoftener`, `SwitchControllerAction`,
`MoveRestrictedOnAPlaneAction` / `MoveInMazeAction`, the monitors, `AudioCue`, `VisualCue`, `WaitAction` —
plus `TrialRecorder` and `ExperimentControl`. The per‑scenario flows are below.

### 6.5 Control rates — why a 1000 Hz spring but a 10 ms FRI period
The cabinet's control loop and the FRI network exchange run on **two different clocks** — don't
conflate them:

| Clock | What it does | Rate |
|-------|--------------|------|
| **Cabinet control loop** | Computes the Cartesian‑impedance law (`F = K·(x_target − x) − D·v`) and applies joint torques. | **1 ms (1000 Hz)** — fixed by KUKA Sunrise |
| **FRI send period** | Network packet exchange with the ROS client: ROS pushes a new **equilibrium** (joint positions for apple‑pluck, a Cartesian pose for restricted‑plane) and reads back state. | **10 ms (100 Hz)** — you pick 1 / 2 / 5 / 10 ms |

So selecting **10 ms does not slow the spring down.** The cabinet keeps evaluating the impedance
physics every 1 ms against the latest equilibrium; FRI only refreshes the *target* (the spring's
anchor) and the *feedback* 100×/second.

**Between FRI packets**, the cabinet holds the last commanded equilibrium and runs the 1 kHz loop
against it, smoothing the stepwise 10 ms updates via `joint_position_tau` (a 40 ms EMA in
`lbr_system_config.yaml`) so the arm doesn't jerk. Because the target moves slowly (a start pose, a
gentle pull), a 100 Hz anchor refresh is plenty — the 1 kHz loop fills in the dynamics.

**Why 10 ms and not 1 ms?** The FRI send period is a hard deadline the *client* must meet; miss it
and the session drops out of `COMMANDING_ACTIVE` and the robot stops. The client is ROS 2 on
**WSL2 — not a real‑time OS** — over a jittery ethernet link, so reliably hitting a 1–2 ms deadline
is impractical while 10 ms is robust. It also matches the ROS rate (`controller_manager`
`update_rate: 100` in `config/iiwa7_hardware_controllers.yaml`) — no point sending faster than ROS produces
commands.

This decoupling is the whole reason the impedance lives **on the cabinet**: the fast,
safety‑critical loop stays at 1 kHz on a real‑time controller, while the slow, non‑real‑time ROS
link only streams a position target at 100 Hz. Running the impedance in ROS instead would pin the
spring law to that ~100 Hz link — far coarser and riskier for torque control.

### 6.6 Experiment State Flows
Each flow is one trial. The event token each step logs is in brackets (see [§7](#events-per-experiment)).
A trial runs from `trial_start` — at park, as the wait before the move to start begins — to
`trial_end`, marked at the outcome: the threshold, the goal, the timeout, the session's end, or any
failure (early touch, no response in time, safety trip, no grasp, Stop). These two are the
[NSP sync pulses](#sync-to-the-blackrock-nsp). The move back to park after `trial_end` is still in
the trial's file.
Every trial ends in `control.begin_trial(...)`: it applies any pending live changes, then starts the
next trial; after a Stop it holds at park instead, and the dashboard ends the launch.
**In every flow, the quiet window is guarded:** moving or pushing the apple before the go cue goes
straight to park without reward [`early_touch`], and the next trial starts only after the penalty wait
([The quiet window](#the-quiet-window--hands-off-until-the-go-cue)). The diagrams leave that branch out.
**No response in time** ends the trial too, without reward, then parks [`response_timeout`]
([The response time-out](#the-response-time-out--no-response-no-reward)); the diagrams show it.

**Flow 1 — Apple Pluck** (joint controller throughout). The **random start** paradigm runs this same flow;
only `MoveToStart` targets that trial's start position, picked at `trial_start`. Every flow begins
with one slow move to the [park pose](#park-pose--out-of-reach-between-trials) and ends each trial there.
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> QuietWindow : at start [at_start]
    QuietWindow --> GoCue : quiet_window_sec (1 s) [quiet_end]
    GoCue --> Monitor : audio + visual cue [cue_go]
    Monitor --> Snap : baseline locked, pull softened to the resistance [armed]<br/>pull ≥ threshold (0.1 m, norm) [snap, trial_end]
    Snap --> Snatch : snap cue [cue_snap], the resistance holds [snatch_wait]
    Snatch --> Park : snatch_after_sec (0.5 s), quick retreat from the equilibrium [snatch, recover_start]
    Monitor --> Park : the apple below the floor [safety_trip, trial_end]
    Monitor --> Park : no pluck within response_timeout_sec (30 s) of armed [response_timeout, trial_end]
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next trial: the wait at park [trial_start]
    NextTrial --> [*] : after Stop: holds at park, the launch ends
```

**Flow 2 — Restricted Plane** (joint moves, CLIK fixture). Recorded by `TrialRecorder` like the others,
with `disp_m` as the extra column.
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> SwitchToCLIK : at start [at_start]
    SwitchToCLIK --> QuietWindow
    QuietWindow --> GoCue : quiet_window_sec [cue_go]
    GoCue --> Fixture : fixture + monitor + safety on [armed]
    note right of Fixture
      Projects the measured pose onto the active
      fixture (sine rail by default) and streams it
      as the cabinet-impedance equilibrium.
    end note
    Fixture --> Snap : pull ≥ threshold (0.12 m, z) [snap, trial_end]<br/>fixture off, snap cue
    Snap --> SwitchToJoint : dwell (force_release_shutdown_delay_sec)
    Fixture --> SwitchToJoint : SAFETY trip — too far / too fast [safety_trip, trial_end]
    Fixture --> SwitchToJoint : no pull past the threshold within response_timeout_sec (30 s) [response_timeout, trial_end]
    SwitchToJoint --> Park : [recover_start]
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next trial (after Stop: holds, the launch ends)
```

**Flow 3 — Apple Pluck, perturb paradigm** (joint controller throughout). The cue comes **before** the
perturbation: the monkey starts reaching, then the apple is displaced.
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> QuietWindow : at start [at_start]
    QuietWindow --> GoCue : quiet_window_sec [quiet_end]
    GoCue --> PerturbDelay : audio + visual cue [cue_go]
    PerturbDelay --> Perturb : start_delay_sec (1.5 s) [perturb_delay_start]
    Perturb --> Monitor : polar (r, θ) move done [perturb_applied]
    Monitor --> Snap : settle baseline_settle_sec (1 s), pull softened to the resistance [armed]<br/>pull ≥ threshold [snap, trial_end]
    Snap --> Park : snap cue, snatch_after_sec (0.5 s), quick retreat [snatch_wait, snatch, recover_start]
    Monitor --> Park : no pluck within response_timeout_sec (30 s) of armed [response_timeout, trial_end]
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next trial (after Stop: holds, the launch ends)
```

**Flow 3c — Apple Pluck, perturb bump paradigm** (joint controller throughout). The perturbation waits
for the grasp, so it lands while the hand is on the apple.
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> QuietWindow : at start [at_start]<br/>resting force measured (tare)
    QuietWindow --> GoCue : quiet_window_sec [quiet_end]
    GoCue --> GraspWait : audio + visual cue [cue_go]
    GraspWait --> Delay : |F − tare| ≥ threshold_n for hold_sec [grasp]
    GraspWait --> Park : no grasp within response_timeout_sec (30 s) [response_timeout, trial_end]
    Delay --> Perturb : grasp.delay_* (default 0, at once) [perturb_delay_start]
    Perturb --> Monitor : polar (r, θ) move done [perturb_applied]
    Monitor --> Snap : baseline = perturbed spring position, at once [armed]<br/>pull ≥ threshold [snap, trial_end]
    Snap --> Park : snap cue, snatch_after_sec (0.5 s), quick retreat [snatch_wait, snatch, recover_start]
    Monitor --> Park : no pluck within response_timeout_sec (30 s) of armed [response_timeout, trial_end]
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next trial (after Stop: holds, the launch ends)
```

**Flow 4 — Maze** (joint moves, CLIK fixture)
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> SwitchToCLIK : at start [at_start]
    SwitchToCLIK --> QuietWindow : [fixture_active]
    QuietWindow --> GoCue : quiet_window_sec [cue_go]
    GoCue --> Maze : rails + checkpoints + timeout + safety on [maze_armed]
    Maze --> Maze : checkpoint reached → reward cue [checkpoint]
    Maze --> ReleaseWait : goal [goal] or response_timeout_sec (30 s) [response_timeout], then [trial_end]<br/>fixture off, goal / timeout cue [release_wait]
    ReleaseWait --> SwitchToJoint : operator lets go [released]
    Maze --> SwitchToJoint : SAFETY trip — no cue, no wait [safety_trip, trial_end]
    SwitchToJoint --> Park
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next trial (after Stop: holds, the launch ends)
```

**Flow 5 — Free Move, Move Vertical, Move Horizontal** (joint moves, CLIK with admittance — on a rail, one centre-out reach per trial, for the last two)
```mermaid
stateDiagram-v2
    [*] --> FirstPark : from wherever the arm is, slow [parking]
    FirstPark --> MoveToStart : at park, the wait (move_to_park.hold_sec) begins [trial_start]<br/>then the move to start
    MoveToStart --> SwitchToCLIK : at start [at_start]
    SwitchToCLIK --> QuietWindow : hold, measure the resting force (tare) [fixture_active]
    QuietWindow --> Free : quiet window ends, ring lights for 300 ms [cue_preview]<br/>ring off and tone [cue_go], then admittance and speed monitor on [armed]
    QuietWindow --> Free : rail tasks: the goal lit with the go cue [target]
    Free --> Hold : session_sec runs out (Free Move), the arm holds [session_end, trial_end, snatch_wait]
    Free --> Hold : rail tasks: a goal end gives the reward and its tone [reach, trial_end]<br/>other end: the wrong-choice tone [reach_wrong, trial_end], then [snatch_wait]
    Free --> SwitchToJoint : Stop -- no tone, no hold [stop_requested, trial_end]
    Hold --> SwitchToJoint : snatch_after_sec (0.5 s), the snatch at the quick retreat's speed [snatch]
    Free --> SwitchToJoint : SAFETY trip (too fast) [safety_trip, trial_end]
    Free --> Hold : choice deadline with no reach [response_timeout, trial_end, snatch_wait]
    Free --> SwitchToJoint : free session without movement of quiet_gate.move_m within response_timeout_sec (30 s) of the go cue [response_timeout, trial_end]
    SwitchToJoint --> Park
    Park --> NextTrial : at park, out of reach
    NextTrial --> MoveToStart : next session (after Stop: holds, the launch ends)
```

### 6.7 End-effector board — the visual cue

The [apple‑pluck end effector](end_effector_design/README.md) carries its own microcontroller, an
**Adafruit Metro M4 AirLift**, which drives the 60‑LED RGBW **NeoPixel ring** on the cover as a
**visual cue** for the subject. Its CircuitPython firmware lives in
[`end_effector_metro_code/`](end_effector_metro_code/README.md).

**The cue is on and off with a timer.** The ROS computer sends `CUE` over an RS‑422 serial link
that runs through X76 and the media flange to the tool connector; the board runs its configured cue,
then answers `ACK CUE` once the ring is lit:

```
   ROS computer ─USB─► StarTech ══ X76 1/2 ══ media flange ══ tool pins 9/10 ──► MikroE ──► Metro D8
                ◄──────────────── X76 4/5 ══ media flange ══ tool pins 12/13 ◄── MikroE ◄── Metro D0
                                                                                  ring on, then off
```

**Power reaches the effector the same way:** the cabinet's 24 V comes down the X650/X651 data cable
to **tool pins 1/2**, into the Tobsun converter, down to the 5 V rail. Full pinout in
[`end_effector_design/README.md`](end_effector_design/README.md#tool-connector-pinout).

**The cabinet does not trigger the cue.** This arm has the **Media flange Inside electric**, a
pass‑through with no cabinet‑driven I/O, and the Sunrise project has no generated I/O groups
(`src/com/kuka/generated/` does not exist). The Sunrise application plays no part in the cue.

**The wire path is an RS‑422 serial link.** One full-duplex differential link carries both the cue
trigger and, later, the sensor data off the tool. A dry-contact relay on X76 1–2 would be **two
orders of magnitude slower** — a mechanical contact is 5–15 ms against ~80 µs of wire time.

| | |
|---|---|
| ROS box | **StarTech ICUSB422IS** — isolated USB↔RS‑422, 2500 Vrms, FTDI FT232RL |
| Tool | **MIKROE‑2821 RS485 3 Click** — SN65HVD31, full duplex, 3.3 V |
| Link | shielded twisted pair on the CTR pairs through the flange |

Notes:

- **No optocoupler.** The StarTech isolates the link from the ROS computer (2500 Vrms), and the
  tool side runs on the Metro's own 3.3 V.
- **`latency_timer` must be set to 1.** FTDI defaults to 16 ms of buffering, which would hand back
  exactly the delay the serial link was chosen to avoid. See §9.
- **The full build** — parts and links, the X76 plug assembly, wiring, WSL2 setup, tests and
  troubleshooting — is in [`in_electric_flange_data_path/`](in_electric_flange_data_path/README.md); the command set is in
  [the firmware README](end_effector_metro_code/README.md#the-serial-link).
- **The ack marks the light.** The firmware writes `ACK CUE` only after `pixels.show()`, so its
  arrival on the ROS computer is a per-trial cue-delivery timestamp, about 1 ms after the ring lit.

**Choosing the path.** The experiments never know which path a cue takes: `visual_cue.trigger` in each
experiment's YAML picks it, and it can be changed live (dashboard or `ros2 param set`), taking effect
from the next trial.

```yaml
visual_cue:
  enabled: true                 # master switch
  trigger: "serial"             # serial (the RS-422 link) or wifi (the board's access point)
  serial_port: "/dev/ttyUSB0"   # the StarTech adapter in WSL (serial only)
  remote_board: "192.168.4.1"   # the board on its own access point (wifi only)
  brightness: 0.02              # the whole ring, 0-0.3 (0 = the board's own); live
  colours:                      # optional, per cue site: [r, g, b, w]
    play: [0, 255, 0, 0]        # trial start: green
    snap: [0, 0, 0, 255]        # threshold reached, the reward: white (the reward cue in every task)
```

| | `serial` | `wifi` |
|---|---|---|
| Needs | the StarTech attached to WSL (automatic with `run_gui.sh`; by hand `usbipd attach --wsl --busid <id>`) | this computer joined to the board's **`KUKA_NEOPIXEL`** network (its Ethernet link to the robot is separate) |
| Check it | Diagnostics → Visual cue, path **Serial**: **Check board** | Diagnostics, path **Wi-Fi**: **Check board**, or `curl http://192.168.4.1/status` |
| A cue | `CUE` or `CUE r g b w` | `GET /cue`, after `/config?r=..&g=..&b=..&w=..` for a colour |
| A ring state (pre-training) | `SEG f colors` / `OFF` | `/segments?factor=f&colors=…` / `/off` |
| Delivery time | a few ms, every cue | varies from cue to cue |
| Code | [`visual_cue_serial.py`](sinthlab_bringup/sinthlab_bringup/actions/visual_cue_serial.py) | [`visual_cue_remote.py`](sinthlab_bringup/sinthlab_bringup/actions/visual_cue_remote.py) |

Either way each cue site can carry its own colour (`visual_cue.colours`): green at trial start, and white
for every reward (the snap, Maze checkpoints and goal): the reward cue, the same in every task. A Maze
timeout is dark: no reward, no reward cue. The reward cue is sent whole, not left to the board's saved pattern
(`VisualCue.show_reward`): the whole ring solid white for 1 s (`REWARD_FLASH_SEC`), then dark, as in the free-move tasks. Maze pays once per checkpoint per trial when `reward_pulse.maze_checkpoints` is enabled. The goal also pays. Closely spaced rewards use separate valve pulses. Commands go out from one background thread, so a
slow or missing board never stalls a trial; every cue is logged with its round trip, a failed one says
why, and the board's acknowledgement — sent only once the ring is lit — is recorded as
`cue_visual_ack`. [`VisualCue`](sinthlab_bringup/sinthlab_bringup/actions/visual_cue.py) is called
beside `AudioCue` at all eight cue sites.

**Brightness is the task's setting.** Every colour is at full value (255 on its channel), so `visual_cue.brightness` alone sets how bright the
ring is, the same for the cue and the reward. Every task sends it (default 0.02, about 5 of 255; at most 0.3:
the POWER note in `end_effector_metro_code/code.py`) to the board when it starts and whenever it is changed
(Live), into the board's RAM only, so the ring is as bright as the task says whatever it was left at, and the
value is in each trial's record. Over serial this needs board firmware that answers `GET` (the current
`code.py`); older firmware replies `ERR` and the log says so. A brightness set in Diagnostics lasts until the
next run starts.

**Quarter-ring states (pre-training).** The pre-training tasks do not flash a cue; they *hold* a
state on the ring — chosen quarters green for the cue, the whole ring white for a reward (the reward cue,
the same in every task), dark otherwise — on either path. See
[Cued Reaches](docs/tasks/cued-reaches.md#the-rails-and-the-ring) and [Free Move](docs/tasks/free-move.md#the-trial).

#### Changing what the cue looks like

**On the board, not in ROS**, apart from a per‑event colour (`visual_cue.colours`
above). Brightness, pattern, segments, duration, rate and the default colour live **on the board** and
are set over the board's **own Wi‑Fi access point**:

1. Join **`KUKA_NEOPIXEL`** from a laptop or phone (the board hosts it; it never joins another
   network). The board is always at **`192.168.4.1`**.
2. Call `/config` with any subset of settings — unsent fields are unchanged:
   ```bash
   curl "http://192.168.4.1/config?r=0&g=255&b=0&w=0&pattern=segment&segments=6&duration=1.2"
   curl  http://192.168.4.1/cue              # try it, no robot needed
   curl "http://192.168.4.1/config?save=1"   # keep it across reboots
   curl  http://192.168.4.1/status           # read everything back, incl. the live trigger pin
   ```
3. **`brightness` (0.0–1.0) is not capped in firmware.** At 1.0 the 60‑LED ring can draw up to
   **~4.8 A at 5 V**; the default `0.2` is a conservative starting point, not a measured limit for
   your build. Before raising it, check the converter rating, the 5 V wiring gauge, that 5 V is
   injected at all four quarter‑ring joints, and the temperature inside the casing — the effector
   is handled by an animal. The
   [power section](end_effector_metro_code/README.md#power--read-before-raising-brightness) has
   the per‑colour current table.

The split is deliberate: each cue says *when*, and the board — already configured by hand — decides
*what*. A cue adds only a colour per event: pattern, duration and brightness stay a commissioning
step.

> **Full settings reference, wiring, patterns, and the commissioning order are in
> [`end_effector_metro_code/README.md`](end_effector_metro_code/README.md).**

### Haptic guidance and the force sensor

The apple also carries a **coin ERM motor** and an **FSR**, both on the same serial link as the cue
(wiring and placement: [end-effector README, "Haptics and force sensor"](end_effector_design/README.md#haptics-and-force-sensor);
firmware: [`HAP` and `FSR`](end_effector_metro_code/README.md#the-serial-link)). One link object per
port carries all three ([`visual_cue_serial.py`](sinthlab_bringup/sinthlab_bringup/actions/visual_cue_serial.py)),
whichever path `visual_cue.trigger` picks for the cues: the haptics and the sensor always use the serial
link on `visual_cue.serial_port`.

**Haptic guidance** ([`haptic_guidance.py`](sinthlab_bringup/sinthlab_bringup/actions/haptic_guidance.py)):
the apple buzzes harder the closer the hand brings it to the goal. From the go until the trial ends:

| Distance to the goal *d* | Strength |
|---|---|
| *d* ≥ `haptic.ramp_start_m` | 0 (silent) |
| between | `haptic.min_pct` → `haptic.max_pct`, linearly as *d* falls |
| *d* ≤ `haptic.ramp_full_m` | `haptic.max_pct` |

| Experiment | The goal | Default ramp |
|---|---|---|
| **Maze** | the nearest reward point **not yet passed** this trial: an unvisited fork (checkpoint), or the goal; distance to the edge of its sphere. A fork already passed no longer pulls | 0.06 m → 0 m |
| **Move Horizontal** | the goal end of the rail: with `either` the nearer end, with `cued` the cued end only | 0.10 m → 0.02 m: silent within 5 cm of the centre |
| **Move Vertical** | the same, on its rail | 0.05 m → 0.02 m: silent within 2 cm of the centre |

`haptic.min_pct` (30) is where the buzz starts: a coin ERM needs some drive before it spins at all.
All of `haptic.*` is live, read at the next trial. The strength goes to the board 20 times a second;
the board drops the motor to 0 on its own if it stops hearing from the experiment for 0.5 s, and the
experiment silences it at the trial's end and at Stop. Free Move and the experiments without a
`haptic` block do not buzz.

**The force sensor.** With `end_effector.fsr_rate_hz` > 0 (100 by default, in every experiment) the
board streams the FSR and every trial file gets four more columns (see the
[data dictionary](#end-effector-force-sensor-all-experiments)). Before the first session, measure how
much the motor leaks into the reading:

```bash
ros2 run sinthlab_bringup check_haptic_fsr.py          # no experiment running; prints the reading at 0/30/60/100 %
```

### 6.8 The free-move node: admittance in a box
Every task on `free_move_orchestrator` (Free Move, Reach Map, Restricted Move, Cued Reaches, Color Rule, N-Choice,
Foraging and the generated Maze) moves the arm the same way. What each task does with it, and the settings an
operator changes (the feel, the box, the pre-task calibration, the monkey's profile), are on the task pages,
starting with [Free Move](docs/tasks/free-move.md#the-feel). This section is how it works.

**Admittance.** ROS owns the cabinet spring's **equilibrium** and moves it at a speed proportional to the hand's
force (`speed = force / free_move.damping_ns_per_m`); the cabinet spring then pulls the arm after it
([`admittance_move.py`](sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py)). The CLIK still does the IK;
ROS only moves the target point. `free_move.rail_axis` sets where the equilibrium may go: a box around the start
(`none`), the plane facing the monkey (`frontal`), one rail (`y`, `z`, or `switch` between them), the N-Choice
asterisk (`rays`) or the generated maze (`maze`). On a rail only the force along it counts.

**A loop through the hand.** Force → equilibrium → cabinet → arm → hand is a loop with about 170 ms of delay, and it
is stable only if the damping is high enough for how firmly the hand holds: at 30 N s/m the arm moved in stop-go
bursts, at 20 it trembled, so `damping_ns_per_m` stays at about 40 or above (50 by default: 5 N moves the arm about
0.1 m/s, 10 N about 0.2 m/s). The other feel settings act on the same loop:

- `deadband_n` (2.5 N): a **round** threshold, the same in every direction. Below it nothing moves; from twice it the
  force counts in full. It also absorbs the arm's own model errors (below).
- `accel_limit_mps2` (4 m/s²): the force reading is noisy and flickers across the threshold, and without a limit the
  speed follows every jolt and the motion feels bumpy. Too low (about 1.5 m/s²) and the arm lags the hand: it moves
  in stop-go bursts and rocks against the hand at about 1.5 Hz.
- `force_filter_tau_sec` (0.03 s): a low-pass on the force. Larger is smoother, but its lag adds to the loop's delay
  and makes it ring sooner.
- `low_force_n` (10 N) and `low_force_damping_ns_per_m` (100): a hand resting on the apple makes the loop bob (about
  1.6 Hz in Z, up to about 7 mm). Below `low_force_n` the damping rises toward `low_force_damping_ns_per_m` at the
  threshold, halving the loop's gain there; pushes above it feel as set by `damping_ns_per_m`.
- `trail_m` (5 mm): a strong push moves the arm faster than the equilibrium may move, so the hand drags the arm ahead
  of it against the spring, and on letting go the spring pulls it back: a jerk, then a spring-back. While the arm
  moves faster than 0.1 m/s, the equilibrium stays at most this far behind it along the push, so the spring resists
  a fast drag by at most 5 N (1000 N/m × 5 mm). "Behind" is measured from where the arm would rest on the rail and
  above the floor, so a fast push down at the floor never pulls the equilibrium forward.
- `max_speed_mps` (0.35 m/s): the speed cap.

**Where the force comes from.** The node computes the hand's force from the arm's **external joint torques**
(`F = pinv(J)ᵀ τ_ext`), with a damped Jacobian inverse (`jacobian_damping`, per-run, 0.1) and the round threshold.
It does not use lbr's estimated wrench topic, which applies its 2 N dead band per axis, so a diagonal push, split
across axes that switch on and off independently, snaps between them. (That topic is still used elsewhere, e.g. the
maze's release check.) The torques also carry the arm's own model errors (gravity, dynamics, the tool's load data), which
the elbow amplifies most:

| `jacobian_damping` | A push is read at | Direction bent by up to | 1 Nm of elbow (A4) error reads as |
|---|---|---|---|
| 0.02 | 99 to 100 % | 0 deg | 4.3 N; on the arm this oscillated (about 1 Hz, mostly Z) |
| **0.1** (default) | 78 to 96 % | 6 deg | 3.4 N |
| 0.2 | 47 to 85 % | 17 deg | 2.0 N |

At 0.1 the 2.5 N threshold absorbs a model error of up to 0.74 Nm at the elbow (A4) and 1.1 Nm at the shoulder (A2);
a steady larger error (stale load data showed about 1 Nm and 2 to 3 Nm) creeps or oscillates the arm. 0.1 with the
2.5 N threshold is smooth and stable on this arm, diagonals included, and the bend is a constant small offset for a
pose, never a snap between axes. If the arm oscillates around the elbow, mostly in Z, first re-determine the tool's
[load data](#tool-load-data-payload-calibration), the largest model error, then raise `deadband_n` or
`jacobian_damping`; `debug_log_enabled` (per-run) logs the per-joint torques. A per-joint torque dead band is not a
fix: an X push loads A2 and A4 in opposite directions, so it would bend X pushes by 34 to 86 deg. The estimate also
drifts a little with posture, so far from the start some directions can feel slightly assisted or held back.

**The equilibrium is integrated from force, never copied from the arm.** An equilibrium set to the measured pose
gives zero spring force, and the arm sinks under the gravity residual (the collapse a threshold give-in once
caused). That is also why an untouched arm holds its height on the vertical rail. Upstream
`lbr_ros2_control/AdmittanceController` integrates from the measured joints and assumes a stiff, position-controlled
arm, so it is not used here.

**Letting go: the arm glides to a stop and holds.** A hand usually lets go while the arm is still moving. If the
equilibrium simply braked, the arm would coast past it and the spring would slowly pull it back, by up to a
centimetre. So for up to 0.3 s after a let-go the equilibrium follows the arm (plus its resting sag, measured with
the tare), then freezes where the arm stopped.

**The tare.** The force at rest, about 5 N from the gravity residual and the tool-load model, is subtracted from
every reading. By default it is measured with the chair empty by the dashboard's **Calibrate** and reused by every
run at that start pose for 12 h (the [tare calibration](docs/tasks/free-move.md#the-pre-task-calibration)): the reading's error comes from the arm's
model and depends on its posture, so it must be the start pose, not park (park bends the elbow about 95 deg, the
start about 49 deg). Without it, each trial's quiet window measures the tare, checked against the median of the
run's last 9 (`free_move.tare_tol_n`, [`tare_check.py`](sinthlab_bringup/sinthlab_bringup/helpers/tare_check.py)):
a hand resting on the apple would otherwise become the zero, and the arm would creep off when he let go (seen with a
monkey on the horizontal rail, 2026-11-25). Both take valid, distinct readings only: a missing torque estimate is
not a zero force, and a state repeated with the same cabinet time stamp is one reading. The calibration also needs
them to cover the hold from `settle_sec` to its end with no gap over 0.15 s (timed by the cabinet's stamps), or it
fails and says why; a quiet-window tare with no valid reading keeps the previous one.

**Why a stiff profile.** The spring is what makes the arm follow the moving equilibrium and hold where it stops, so
it must be firm: at 1000 N/m the arm trails by a few mm, and rotation 300 (120 in the "Z lock" profile) holds the
tool's orientation. A soft profile makes it sag and lag, so it is no longer admittance: on "Uniform 100" the arm ran
on by 2 to 7 cm after every let-go, and a push during that run-on moved it much further. So every free-move task
checks the profile the SmartPad app reports ([settings report](#smartpad-app-close-and-settings-report)) before the
go cue, the full six-axis diagonal against the task's ("Uniform 1000" for Free Move, "Z lock 2500, X/Y 1000, rot
120" for the others). With another profile, or a missing or stale report while the check is on, there is no go cue
(`smartpad_mismatch`), the log says why, and the arm parks and holds: Stop, restart the app with the right profile,
and Start again. The dashboard applies the same requirement before the app is involved: the Per-run tab offers only
the task's profile, and an edit, the settings sent to the app and Start are refused with another
([`stiffness_profiles.py`](sinthlab_bringup/sinthlab_bringup/helpers/stiffness_profiles.py), `required_profile`).

**The box and the arm's limits.** From the maze start, along one axis alone, the arm reaches about X −0.15 / +0.10,
Y ±0.21 and Z −0.29 / +0.03 m, holding the start's orientation: only about 3 cm up, because the elbow straightens.
A box's corners combine directions: forward with sideways straightens the elbow, back with down takes A6 to its
limit, so a longer X costs Y or Z, and every cm up costs forward reach or width. Outside the safe region the elbow
straightens: moved 0.4 m sideways and 10 cm up, the elbow passed 0 deg (a straight arm, singular) with a jerk,
flipped to the other elbow posture, and the arm ran on in it until the stack stopped. Hence the posture check
below. The box presets are on the [Free Move page](docs/tasks/free-move.md#the-box).

#### Guards
Every guard on the free-move tasks, from the setup to the trial:

| Guard | A box (`free_move.box.*`) | A rail (`free_move.rail_min_m` / `rail_max_m`) | Where it acts | What happens |
|---|---|---|---|---|
| **Posture check of the workspace** | every corner, edge middle and face centre | 15 points along it | the dashboard, on every edit and at Start; **and the experiment at start-up**, however it was started | refused, naming the point: the experiment does not run. With the start's orientation held, the elbow (A4) must stay **at least 30 deg** bent (the jerk of 2026-11-23 began at about 23 deg, on the way to a straight elbow), every joint **at least 10 deg** from its limit, and the arm away from singular postures (σ_min ≥ 0.08) |
| **The workspace wall** | the box | the rail's ends | every tick of the trial | the equilibrium never passes it; pushing further only stretches the cabinet spring (a soft wall, 10 N per cm at 1000 N/m) |
| **The floor** | yes | yes | the setup check (start, park, the move between, a rail's bottom end), then every tick | a soft wall for the equilibrium; the arm `floor.trip_margin_m` (3 cm) below it trips the safety stop ([The floor](#the-floor--a-height-the-end-effector-never-goes-below)) |
| **The leash** (`leash_m`, 3 cm) | yes | yes | every tick | the equilibrium never runs more than 3 cm ahead of the arm, so a bad force reading pulls at most 30 N |
| **Speed trip** (`free_move_safety.max_speed_mps`) | 1.5 m/s for 5 samples | 1.5 m/s for 5 samples | the trial, from the go cue | safety stop: the trial ends (`safety_trip`) and the arm parks |
| **Distance trip** (`free_move_safety.max_displacement_m`) | 0.32 m from the start in Free Move and Reach Map (8 cm past the box's farthest corner); off in the other box tasks | off: the rail bounds the motion | the trial, from the go cue | safety stop |
| **Robot state watchdog** (`free_move_safety.state_timeout_sec`) | 0.5 s | 0.5 s | the trial, from the go cue | no `lbr_state` for that long: safety stop, logged "the arm stopped reporting" |
| **SmartPad stiffness** (`free_move.smartpad_stiffness_n_per_m`) | yes | yes | the dashboard, on every edit, before sending to the app and at Start; then before every go cue | the dashboard offers and sends only the task's profile; at the go, another profile than the task's (or no current report): no go cue; the arm parks and holds |

The speed trip is about twice the fastest hand push recorded (0.79 m/s sustained), so a strong push passes and a
runaway does not; the speed is measured between the arm's tf updates, using their own timestamps. None of these
limits where the arm may go inside the workspace: they stop a runaway or a bad reading. The posture checks use the
same robot model and limits on the dashboard and in the experiment
([`start_grid.py`](sinthlab_bringup/sinthlab_bringup/helpers/start_grid.py): `box_problem`, `rail_problem`; a
too-long rail fails like this: `the rail point +0.268 m from the start straightens the elbow to A4 29 deg`). They
check the workspace against the **start pose**, so changing the start (the start-height field,
`move_to_start.target_joint_position`) re-checks it.

---

## 7. Data Collected

### One CSV + one JSON sidecar per trial, for every experiment

Plus, once per run in the same folder, **`smartpad_params.json`**: what the SmartPad app reported it
runs with (`settings`: `stiffness_profile`, `stiffness` {X,Y,Z,A,B,C}, `damping`,
`nullspace_stiffness`, `nullspace_damping`, `send_period_ms`, `tool`; `received`, `from`) — or
`received: false` and why. See [the settings report](#smartpad-app-close-and-settings-report).
And **`experiment_start.json`**: when the run's experiment start sync pulse was sent (`t_wall`, `t_ros`;
`fri_s`/`fri_ns` if the arm's state had arrived), `pulse_sent` (false with `nsp_sync.enabled` off), the
`output`, the `experiment` and the `session_id`. The same record is in every sidecar as `experiment_start`.

Verified on hardware 2026-09-23: 100 Hz, clean cabinet clock, all 10 apple-pluck events captured in
order, every trial passing `validate_recording.py`. Every column is defined in the data dictionary
below.

| | Apple pluck (pluck) | Apple pluck (perturb) | Apple pluck (perturb bump) | Apple pluck (random start) | Restricted Plane | Maze |
|---|---|---|---|---|---|---|
| Columns | **42** | **42** | **42** | **42** | **42** | **47** |
| Extra over the core | `disp_m` | `disp_m` | `disp_m` | `disp_m` | `disp_m` | `rel_a` `rel_b` `corridor` `off_rail` `rail_dist` `rail_nearest` |
| Events | 10 | 12 | 14 (8 on `response_timeout` with no grasp) | 10 | 7 (`snap` or `safety_trip`) | 12 |
| Sidecar extras | `paradigm`, `threshold_m` | `paradigm`, `threshold_m`, `perturbation` | `paradigm`, `threshold_m`, `perturbation` | `paradigm`, `threshold_m`, `start_position`, `start_joint_deg` | `threshold_m`, `fixture` | `maze_geometry` |
| Size | 2.9 MB/min | 2.9 MB/min | 2.9 MB/min | 2.9 MB/min | 2.9 MB/min | 3.2 MB/min |

**The 41-column core**

| Block | Cols | Contents |
|---|---|---|
| Time | 5 | `t`, `t_wall`, `t_ros`, **`fri_s`, `fri_ns`** |
| EE pose | 7 | `x y z` + quaternion |
| Joints | 21 | `meas_A1..A7`, `cmd_A1..A7`, `ext_A1..A7` — rad and Nm |
| FRI health | 6 | `tracking`, `session`, `quality`, `safety`, `drive`, `control` |
| Events | 2 | `event`, `event_arg` |

Why each earns its place:

- **`fri_s`/`fri_ns`** is the cabinet's own clock — the anchor for aligning to the Blackrock NSP.
- **The quaternion** captures the apple's orientation, so an off-axis pull is measured.
- **`cmd − meas`** is the impedance droop — under Cartesian impedance the arm lags its equilibrium by
  `F / k`, and that lag is signal, not error. A steady offset at rest points at un-modelled tool mass.
- **`ext_A1..A7`** measures a pull with no force sensor fitted.
- **FRI health per sample** makes a bad trial self-diagnosing.
- **`disp_m`** (pluck/perturb, restricted plane) is the dependent variable of the experiment. Recording it per sample is
  also what lets the threshold crossing be interpolated to sub-millisecond, which the 10 ms cabinet
  stamp cannot give on its own.

### Events, per experiment

**Every experiment** may also record **`early_touch`** — the apple was moved or pushed in the quiet
window ([The quiet window](#the-quiet-window--hands-off-until-the-go-cue)). The trial then ends there
without reward: `trial_start`, `at_start` (and `fixture_active` on the CLIK), `early_touch`, `trial_end`,
the move to park. `validate_recording.py` accepts such a trial as complete.

Every experiment may record **`response_timeout`** — no response within
`response_timeout_sec` ([The response time-out](#the-response-time-out--no-response-no-reward)). The
trial ends there without reward: `response_timeout`, `trial_end`, the move to park, with no `snap`,
`cue_snap` or `snatch` (in the maze, the release wait first). `validate_recording.py` accepts such a trial as complete.

#### Apple pluck

**Records from** `_next_trial()` (at park, the wait before the move to start) **to** `on_park_complete()`
— the whole trial including the approach and the return to park, not just the pull.

**Extra column (1):** `disp_m` — displacement from the locked baseline, computed by
`CartesianImpedanceDisplacementMonitor` every tick. **The dependent variable of the experiment.**

**Events**, in trial order. Some callbacks mark more than one event:

| Orchestrator callback | `event` | `event_arg` | Marked when |
|---|---|---|---|
| `_next_trial()` | `trial_start` | trial index | at park, the wait before the move to start begins |
| `on_move_complete()` | `at_start` | — | the arm has reached the start pose |
| `on_quiet_window_complete()` | `quiet_end` | — | the quiet window has elapsed |
| `on_quiet_window_complete()` | `cue_go` | — | the audio + visual go cues have been fired |
| `on_monitor_armed()` | `armed` | — | the baseline is locked; the animal may pull |
| `on_monitor_snap()` | `snap` | **displacement, m** | the pull crosses the threshold |
| `on_monitor_snap()` | `trial_end` | trial index | right after `snap`; also right after `response_timeout`, `safety_trip`, `early_touch` or `stop_requested` when one of those ends the trial |
| `on_monitor_snap()` | `cue_snap` | — | the snap cues have been fired |
| `on_monitor_snap()` | `snatch_wait` | hold, s | the hold (`force_release.snatch_after_sec`) before the arm leaves |
| `on_snatch()` | `snatch` | none | the hold is over: the quick retreat to park begins, whether or not the hand holds on; then `recover_start` |
| `_park_if_ready()` | `recover_start` | — | after `snatch`, once the elbow is bent (normally at once): the move to park begins |
| (before 2026-12-04) | `freeze`, `release_wait` | none | the release, when the snatch could be switched off: the pull-back released, then the wait for the arm to rest. Older recordings have them; `validate_recording.py` still accepts them |
| `_check_elbow()` | `elbow_flipped` | A4, deg | at `at_start` or before the park: the elbow bends the wrong way (the run carries on) |
| `on_response_timeout()` | `response_timeout` | — | no pluck within `response_timeout_sec` of `armed`; followed by `trial_end`, `recover_start` and the park |
| `on_safety_trip()` | `safety_trip` | — | the apple went more than `floor.trip_margin_m` below [the floor](#the-floor--a-height-the-end-effector-never-goes-below); followed by `trial_end`, `recover_start` and the park |

**Cue delivery events** (all three experiments, fired from the cue classes rather than the state
machine, so they can appear anywhere and more than once):

| Event | Fired when | `event_arg` | Observed or inferred? |
|---|---|---|---|
| `cue_visual_ack` | the board acknowledges a cue (`ACK CUE` on serial, the `/cue` reply on Wi-Fi) | round trip, ms | **observed** — the firmware calls `pixels.show()` before it answers, on either path, so an ack means the ring is already lit |
| `cue_audio_end` | the beep subprocess exits | process lifetime, s | **observed** — `[console]::Beep` blocks for exactly `duration_ms`, so the sound's START is `end − duration_ms` |

These exist because `AudioCue.on_complete` fires when `Popen` *returns* — about 49 ms in on WSL2,
and roughly 290 ms before any sound (the Windows process takes ~340 ms to spawn). Nothing else in
the system observes either cue, so without these the record cannot say when the animal was cued.

`armed` is the one that matters behaviourally — it is the moment the baseline locks and the animal
may pull. Reaction time is `snap − armed`.

#### Apple pluck, perturb paradigm

Identical to the pluck paradigm, plus two events between `cue_go` and `armed`:

| Orchestrator callback | `event` | `event_arg` | Marked when |
|---|---|---|---|
| `on_audio_complete()` | `perturb_delay_start` | delay, s | the go cue is out; the wait before the perturbation starts |
| `on_perturb_complete()` | `perturb_applied` | magnitude, m | the perturbation move has finished |

`armed` then comes after the monitor's settle (`perturb_start.baseline_settle_sec`), so the baseline is the
post-perturbation rest pose.

The applied perturbation **vector** is constant within a trial and goes in the sidecar, not in a
column.

#### Apple pluck, perturb bump paradigm

As perturb, but between `cue_go` and `perturb_delay_start` the trial waits for the grasp:

| Orchestrator callback | `event` | `event_arg` | Marked when |
|---|---|---|---|
| `on_audio_complete()` | `grasp_wait` | — | the go cue is out; the grasp detector is armed |
| `on_grasp()` | `grasp` | force, N | the hand force (after the tare) has stayed ≥ `grasp.threshold_n` for `grasp.hold_sec` |
| `on_response_timeout()` | `response_timeout` | — | no grasp within `response_timeout_sec`; followed by `trial_end` and `recover_start` |

`perturb_delay_start` (arg: the delay this trial drew) then counts from `grasp`, and `armed` comes the
moment the perturbation finishes, with the baseline at the perturbed spring position — no settle wait.
Bump latency is `perturb_applied − grasp`; the detection itself lags the first contact by about the
hold time plus the force reaching the threshold.

#### Maze

**Records from** `_next_trial()` (at park) **to** park complete — the approach and the settle included,
not just the maze phase.

**Extra columns (6):** `rel_a`, `rel_b`, `corridor`, `off_rail`, `rail_dist`, `rail_nearest`

**Events:**

| Orchestrator callback | `event` | `event_arg` |
|---|---|---|
| `_next_trial()` | `trial_start` | trial index |
| `on_move_complete()` | `at_start` | — |
| `on_switched_to_fixture()` | `fixture_active` | — |
| `on_quiet_window_complete()` | `cue_go` | — |
| `on_go_complete()` | `maze_armed` | — |
| `on_checkpoint_reward(i)` | `checkpoint` | **index** |
| `on_goal_reached()` | `goal` | — |
| `on_timeout()` | `response_timeout` | — (not solved within `response_timeout_sec`) |
| `on_safety_trip(reason)` | `safety_trip` | reason code |
| the outcome above | `trial_end` | trial index |
| `force_release.start()` | `release_wait` | — |
| force release complete | `released` | — |

`off_rail` transitions stay a column rather than events — it toggles too often to be useful as one.

#### Pre-training

**Records from** `_next_trial()` (at park) **to** park complete, like the maze.

**Extra columns:** all three have six of their own: `eq_dx`, `eq_dy`, `eq_dz` (the commanded equilibrium minus the start,
base frame, m) and `f_adm_x`, `f_adm_y`, `f_adm_z` (the force that moved it: tared, filtered and
past the threshold, base frame, N).

**Events:**

| Orchestrator callback | `event` | `event_arg` |
|---|---|---|
| `_next_trial()` | `trial_start` | trial index |
| `on_move_complete()` | `at_start` | — |
| `on_switched_to_fixture()` | `fixture_active` | — |
| `on_quiet_window_complete()` | `cue_go` | — |
| `on_go_complete()` | `armed` | — |
| `on_session_over()` | `session_end` | — (`session_sec` ran out; then the snatch) |
| `on_response_timeout()` | `response_timeout` | — (not moved `quiet_gate.move_m` within `response_timeout_sec` of the go cue; parks at once) |
| `on_safety_trip(reason)` | `safety_trip` | reason code |
| the outcome above | `trial_end` | trial index |
| the outcome above, after `trial_end` | `snatch_wait` | the hold, s (`force_release.snatch_after_sec`) |
| `on_snatch()` | `snatch` | — (the quick retreat to park; until 2026-12-04 most tasks waited for the hand instead: `release_wait`, `released`) |

---

### The cabinet clock, measured

`check_clock_drift.py` on the real arm, 29 996 samples over 300 s:

| | |
|---|---|
| Populated | yes — real Unix epoch |
| Resolution | **quantised to 10.000 ms**, exactly the FRI sample period |
| Sample spacing | median 10.000 ms, **p99 10.000 ms** |
| Drift vs the ROS box | **< 0.1 ppm** |
| Discontinuities | none |
| Absolute offset | ~15 min ahead — **harmless**, it is the *rate* that matters |

The stamp is an exact, jitter-free **sample grid**, not a free-running clock. It says which sample
with no ambiguity; sub-sample event timing comes from interpolating the signal, not from reading the
clock. Drift is a non-issue — an hour accumulates under 0.4 ms.

### Cue delivery is measured, not assumed

`AudioCue.on_complete` fires when `Popen` **returns** — about 49 ms in on WSL2, and roughly **290 ms
before any sound** (the Windows process takes ~340 ms to spawn). Audio and visual therefore fire in
the same callback but arrive ~340 ms apart. Two events close that gap:

| Event | Fired when | Arg | |
|---|---|---|---|
| `cue_audio_end` | the beep process exits | lifetime, s | **observed** — `[console]::Beep` blocks for exactly `duration_ms`, so the sound's START is `end − duration_ms` |
| `cue_visual_ack` | the board acknowledges a cue (`ACK CUE` on serial, the `/cue` reply on Wi-Fi) | round trip, ms | **observed** — the firmware calls `pixels.show()` before it answers, on either path, so an ack means the ring is already lit |

There is **no photodiode and no microphone**. Robot events (snap, checkpoints, goal) align to neural
data well under 10 ms; cue-locked analysis still depends on the two markers above, which over the serial link
arrives within a few ms of the ring lighting (§6.7).

### Sync to the Blackrock NSP

The hardware path — the Beckhoff stack inside the reward and sync box, on the cabinet's EtherCAT, BNC lines to the NSP, and the
cabinet code that pulses them — is in [§8 Neural Synchronisation](#8-neural-synchronisation). Every
orchestrator passes
`TrialRecorder(..., on_event=self.control.on_event)`, and `mark()` calls it **synchronously, before
anything else**, so a pulse leaves at the same instant the event is logged. There is one call site,
so the two cannot drift apart in a later edit. At `trial_start` (at park, as the wait before the move
to start begins) and `trial_end` (the outcome or failure — [§6.6](#66-experiment-state-flows)),
[`helpers/experiment_control.py`](sinthlab_bringup/sinthlab_bringup/helpers/experiment_control.py)
sends the cabinet one UDP datagram, `PULSE <output> <width ms>`, to `<nsp_sync.cabinet_ip>:30002`
([the cabinet code](reward_and_sync_box/README.md#the-code)). The send takes well under a millisecond and
never blocks the trial.

**Experiment start.** Once per run, as the experiment's node comes up and before trial 1, the trial
recorder ([`trial_recorder.py`](sinthlab_bringup/sinthlab_bringup/actions/trial_recorder.py)) sends one
`PULSE` on `nsp_sync.experiment_start_output` through the same path: the NSP's marker of when the
experiment started. Its send time is recorded in the run folder's **`experiment_start.json`** and in
every trial's sidecar (`experiment_start`), and the log says *NSP sync: experiment start pulse*. It is
sent whether the experiment is started from the dashboard or a terminal.

All of it applies to **every experiment and pre-training task**: Apple Pluck (every paradigm),
Restricted Plane, Maze, Free Move, Move Vertical and Move Horizontal, each with the same defaults.

The settings are the `nsp_sync` block of each experiment YAML. All but the experiment start output
are live (the dashboard's *Live* tab, applied at the next trial boundary); that one is per-run, read at
launch:

| Parameter | Default | Meaning |
|---|---|---|
| `nsp_sync.enabled` | `true` | send the pulses |
| `nsp_sync.cabinet_ip` | `172.31.1.147` | the cabinet's address on the network this computer reaches it by (X66: `172.31.1.147`) |
| `nsp_sync.trial_start_output` | `1` | EL2124 output (front jack SYNC 1–4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | EL2124 output pulsed at trial end |
| `nsp_sync.experiment_start_output` | `3` | EL2124 output pulsed once per run, before trial 1 (per-run). The three outputs must all differ |
| `nsp_sync.pulse_width_ms` | `500` | how long each pulse stays high, 10–5000 ms |

If the outputs are changed, change the post-processing page's sync channels to the NSP analog inputs
those jacks are cabled to.

#### Reward pulse

A successful trial opens the juice valve: at its outcome — the **snap** in apple pluck and restricted
plane, the **goal** in the maze, the **centre-out reach** to a goal end in Move Vertical and Move
Horizontal, and in Free Move a **session that runs its full `session_sec`** — the experiment sends `PULSE <reward_pulse.output> <reward_pulse.pulse_ms>`
to the cabinet the same way. That output's jack, **SYNC 4**, is cabled to the reward box's **NSP**
jack, so the valve stays open for `pulse_ms`: that is the reward size. Failures (no response, early
touch, safety trip, Stop, a reach to the wrong end) get none. A Free Move session with `session_sec` 0
runs until Stop, so it never sends one: set a session length to reward it.

It is independent of `nsp_sync.enabled` and uses the same `nsp_sync.cabinet_ip`. Each reward is logged
(*Reward: PULSE 4 500 (SYNC 4, valve open 500 ms) on snap.*). The settings are the `reward_pulse`
block of every experiment YAML, all live:

| Parameter | Default | Meaning |
|---|---|---|
| `reward_pulse.enabled` | `true` | send the reward pulse on a successful trial |
| `reward_pulse.output` | `4` | EL2124 output (front jack SYNC 1–4) cabled to the reward box's NSP jack; must differ from the `nsp_sync` outputs |
| `reward_pulse.pulse_ms` | `500` | how long the valve stays open, 10–5000 ms |
| `reward_pulse.count` | `1` | pulses per reward: more than 1 gives a burst of separate drops, each `pulse_ms` long |
| `reward_pulse.gap_ms` | `300` | closed valve between a burst's pulses, 100–5000 ms (pulses must not touch: the cabinet stretches a pulse that is still high into one long opening) |

**The reward tone goes with the pulse.** Every task hands its reward tone to the reward (`ExperimentControl.set_reward_tone`), which starts it in the same step that sends the reward's first pulse: the tone is queued, then the pulse is sent, well under a millisecond apart, in every task. A reward that waits for the one before it (two Foraging zones or a maze fork then the goal, close together) gets its tone when its pulse goes. A burst plays one tone, with its first pulse. A reward not given (`reward_pulse.enabled` off, or after Stop, which also cancels pulses not yet sent) plays no tone. The tone is queued first because its path (the Windows audio player) is the slower one; the log gives the gap that remains for each reward (*Reward tone on reach: started N ms after its pulse was commanded (the Windows player's START).*), the player's own estimate of when the sound began.

**Calibrating the reward: milliseconds to microlitres.** `pulse_ms` is a time, not a volume.
[`analysis/reward_calibration.py`](analysis/reward_calibration.py) measures the conversion. It sends the
same `PULSE 4 <ms>` command in batches (50 openings each by default, shuffled widths, 3 batches per width,
plus blank batches with no pulse); you weigh each batch. Then it fits volume per pulse against width and
gives the width for a volume. The dashboard's **Reward calibration** page runs the same steps with buttons
(see below); the script does them in a terminal:

```bash
python3 analysis/reward_calibration.py sweep --widths 20 40 60 100 150 200 300 --out reward_calib/2026-11-24.csv
python3 analysis/reward_calibration.py fit reward_calib/2026-11-24.csv --density 1.0 --out reward_calib/profile.json
python3 analysis/reward_calibration.py ms --profile reward_calib/profile.json 100 250   # -> reward_pulse.pulse_ms
python3 analysis/reward_calibration.py check --profile reward_calib/profile.json --width 133   # before a session
```

Run it with the arm parked under **PulseTestServer** (it never moves the arm), with no experiment running,
the session's fluid, reservoir fill, tubing and spout, the line primed, FLUSH off and the pedal and hand
switch unplugged. A sweep can be stopped and resumed (the same command continues it). A pulse the cabinet
does not confirm stops the batch, which is redone; it is never repeated blindly. Pulses must be at least
0.3 s apart with the valve closed (`TtlPulser` extends a pulse that is still high, so overlapping pulses
would merge into one long opening). Widths whose batches vary by more than 10 % are left out of the
calibrated range, and a volume outside that range is refused. `--demo` runs the whole procedure against
a simulated cabinet. Recalibrate after changing the valve, tubing, spout, fluid or reservoir.

**Rewards of several drops** (`reward_pulse.count` > 1): calibrate the burst itself with
`sweep --burst N --burst-gap-ms G` (the same N and G as the experiment's). Each opening adds a fixed
amount on top of its width, and the line may not recover between drops, so a burst is not N single
pulses. The fit is then microlitres per reward against each pulse's width, and `ms` says which
`count`, `gap_ms` and `pulse_ms` to set. Keep each burst setting in its own sweep file. `trials.csv`
counts every opening commanded (`reward_pulses`), the total valve time, and each reward as pulses
commanded/scheduled (`reward_bursts`: Stop cancels a burst's pulses not yet sent, so a cut burst reads `1/3`;
Pause lets an earned burst finish). Commanded is not proof the valve opened: the NSP's SYNC line is.

**The calibration the dashboard uses.** Commit each calibration's files (the sweep CSVs, plans and the
`fit --model interp` profiles, one per burst setting) to `analysis/reward_calibrations/<date>_<setup>/`, with
a README saying what was measured. The dashboard (`experiment_ctrl_gui/reward_volume.py`) reads the newest
folder: every task's Reward section shows mL per reward (⚠ outside the calibrated widths, or for a burst
whose gap differs from its calibration), can set the valve time from a volume, and the Run monitor shows the
juice given and the rate per hour. A reward with no calibration for its pulse count makes the juice
`unknown`; a run that mixes calibrated and uncalibrated rewards shows the calibrated subtotal (`≥`), and the
copied summary says how many rewards it covers. A burst whose gap differs from its calibration's is marked `≈`. Current: `2026-11-23_gravity_reservoir`, provisional (the gravity-fed
reservoir's flow falls as it empties, ±10 %): about 0.78–1.69 mL for one pulse of 100–400 ms, and every
opening costs ~0.45 mL before its width counts. Redo it once the pressure system is in.

**The Reward calibration page** (the dashboard's top bar, beside Post-processing and Diagnostics) does all of
this without a terminal, through the same functions and files (`experiment_ctrl_gui/calibration.py`):
**In use** plots and tabulates the calibration the dashboard uses; **Check before a session** dispenses a batch
at the width you will reward with, takes the net mass and says how far it is from the calibration (±5 % is
fine; logged in the set's `checks.csv`); **New calibration** plans a sweep per reward size into a set
(`<date>_<setup>/single`, `burst2`, ...), dispenses one batch at a time (tare, dispense, weigh), and fits it.
**Prime the line** opens the valve 10 × 200 ms and records nothing. The pulses are timed by the dashboard
server, so reloading the page loses nothing; **Stop** sets every output low between pulses and marks the batch
aborted. Dispensing is refused while an experiment runs, and Start is refused while the page is dispensing.
Fitting the first sweep of a new set switches the dashboard to that set, so calibrate every reward size you
use (the page says which sizes the new set still lacks). Commit the new folder afterwards.

**Two pulses per trial are enough.** One at each end gives offset *and* local rate; every other event
is already in the CSV on the cabinet clock, so the fitted map carries them along for free. Each event
has its own line, so a dropped pulse shows up as a missing edge on that line instead of silently
mispairing every subsequent trial.

**The log says whether it works.** The cabinet answers every command. The first answer is logged
(*NSP sync: the cabinet confirms pulses*); a refusal is logged as an error with the cabinet's reason
(e.g. the outputs are unavailable because the I/O configuration is missing); no answer within a second
is warned once per address (the experiment app is not running, or `cabinet_ip` is wrong).

### Behavioural tables: trials.csv and sessions.csv
The recording above holds everything, but not in a form you can open and read. Beside it, every run
folder gets plain tables of what happened, written as each trial ends:

| File | One row per | Holds |
|---|---|---|
| `<run folder>/trials.csv` | trial | the common columns below, then the task's own (centre-out: target, closed end, chosen end, correct) |
| `<run folder>/movements.csv` | movement | Long moves only: length, straightness, duration, peak speed, rewarded |
| `<run folder>/tables.md` | | what every column means |
| `analysis/sessions.csv` | run (Start to Stop) | date, subject, experiment, paradigms, trials, % success, rewards, valve time, the task's key settings at the start and what changed during the run, plus the task's own summary (centre-out: % correct) |

**Common columns:** run, session id, **subject**, experiment, paradigm, trial, times (trial start, go
cue, outcome, trial end; Unix s on the ROS computer), outcome (`reach`, `reach_wrong`, `snap`, `goal`,
`response_timeout`, `early_touch`, `safety_trip`, `stop_requested`, …), success (1 / 0 / blank for an
aborted trial), go-to-outcome latency, rewards, reward pulses and total valve-open time (as commanded; the
sidecar keeps each reward under `rewards`, with its scheduled `count` and, if Stop cut it short, `issued`),
each reward's pulses commanded/scheduled, the burst gap, partial, and the code version (git SHA, dirty).

**The sidecar stays the record; the tables are views of it.** They are computed from the sidecars by
[`helpers/outcome_tables.py`](sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), so they can
be rebuilt at any time, including for runs recorded before they existed or started from a terminal:

```bash
python3 analysis/outcome_tables.py                 # every run in the data folder
python3 analysis/outcome_tables.py <run folder>    # one run
```

The recorder appends to `trials.csv` as each trial ends; the dashboard adds the run's `sessions.csv`
row when the run ends.

A rebuild never loses a row: it builds the new tables in a staging folder and moves them into place only
when each trial already in `trials.csv` or a unit table has a readable sidecar (same session and experiment)
and nothing changed while it worked. Otherwise it prints why and leaves that run's tables as they were (a
copy still under way: run it again when the copy finishes). A sidecar that cannot be read and whose trial is
in no table, such as the last trial of a run stopped mid-write, is left out and noted; macOS `._*` files are
ignored. Older `expt_*` folders with sidecars count as runs here, in Session History and in the
Post-processing picker. Writers of `sessions.csv` take turns through `sessions.csv.lock`.

**The subject.** The dashboard asks for a subject ID at every Start (`test` for a run without an
animal) and passes it as the launch argument `subject:=<id>`; from a terminal, add `subject:=<id>` to
the `ros2 launch` line. The launch hands it to the orchestrator as a string, exactly as typed: `001` and `1`
are different subjects, and `0`, `False` or `null` are IDs like any other. The dashboard also passes
`start_id:=<id>`, which the recorder writes into the run folder (`run_launch.json`) so the dashboard finds
this run's folder and no other; from a terminal it is left out.

**The data folder** is `~/lbr-stack/src/sinthlab-kuka-stack/analysis`, or `$SINTHLAB_DATA_DIR` if set,
for the recorder and the dashboard alike, so a dashboard started from a test checkout (`~/lbr-test`)
still finds the runs.

**Adding a task's columns.** Register a `TaskTables` subclass for the experiment in
`helpers/outcome_tables.py` (the module's docstring has a template; `CentreOutTables` is a worked
example): the columns and their descriptions, the key settings for `sessions.csv`, and how to read each
column from the trial's events and parameters. Anything a task wants in its table must be marked as an
event (`recorder.mark("choice", end)`) or be a parameter. An experiment with no class of its own gets
the common columns.

### The sidecar

Everything constant within a trial: experiment, trial index, session and subject id, all four clocks
sampled together at trial start **and** end, FRI state, active controllers, git SHA, start pose,
baseline, perturbation, maze geometry, and the full resolved parameter dump.

Two fields worth knowing:

- **`events`** — every `mark()` with the moment it *actually* happened (`t`, `t_wall`, `t_ros`,
  `fri_s`, `fri_ns`) and the CSV row it landed on. The CSV column is quantised to the 10 ms grid;
  this is not. Use the column to **find** an event, the sidecar to **time** it. This is what a TTL
  pulse lines up against.
- **`partial`** — true until the trial completes. The sidecar is written at `start()` and kept current
  on every event, so an interrupted trial still has one and identifies itself rather than looking
  like a finished trial with events missing.

- **`maze_geometry`** embeds the corridors as they were *at record time*. Without it a six-month-old
  run silently plots against whatever `maze_params.yaml` says today.

### Data dictionary

Every column, what it holds and where it comes from. `LBRState` fields are copied straight from
`<ns>/lbr_state`; "derived" means the recorder computes it.

#### Time (all experiments)

| Column | Unit | Source | Meaning |
|---|---|---|---|
| `t` | s | derived | Seconds since the recorder started. Convenience axis for plotting; **not** an alignment clock. |
| `t_wall` | s (Unix epoch) | `time.time()` on the ROS box | Absolute wall time at the moment the callback ran. Use to correlate with video files — but see the clock section below: the ROS box clock was measured ~3 min off. |
| `t_ros` | s | `node.get_clock().now()` | ROS clock. Matches TF stamps, so it is the right clock for reasoning about anything ROS-side. |
| `fri_s` | s (Unix epoch) | `LBRState.time_stamp_sec` | Cabinet clock, seconds part. |
| `fri_ns` | ns | `LBRState.time_stamp_nano_sec` | Cabinet clock, nanoseconds part. **Quantised to the 10 ms sample period** — see the clock section below. Together with `fri_s` this is the exact, jitter-free sample grid and the anchor for NSP alignment. |

#### End-effector pose (all experiments)

Forward kinematics of `measured_joint_position`, expressed in `lbr_link_0` (the robot base).
Computed by the recorder rather than read from TF, so pose and joints share one timestamp.

| Column | Unit | Meaning |
|---|---|---|
| `x` `y` `z` | m | EE position in the base frame. |
| `qx` `qy` `qz` `qw` | — | EE orientation as a unit quaternion (scalar last). The apple can be pulled off-axis, so orientation is measured, not assumed. |

#### Joints (all experiments)

Seven values each, `A1`…`A7`, base to wrist. **Radians and newton-metres — SI throughout.**
(`record_fri_session.py` writes degrees; the two files are deliberately not the same convention.)

| Column | Unit | Source | Meaning |
|---|---|---|---|
| `meas_A1..A7` | rad | `measured_joint_position` | Where the arm actually is. |
| `cmd_A1..A7` | rad | `commanded_joint_position` | Where the cabinet is commanding it to be — under Cartesian impedance this is the *equilibrium*, not a position the arm will reach. |
| `ext_A1..A7` | Nm | `external_torque` | Torque the cabinet attributes to outside forces, gravity model removed. This is how a pull is measured without a force sensor. A steady non-zero value at rest means un-modelled tool mass. |

**`cmd − meas` is the impedance droop.** Under Cartesian impedance the arm deliberately lags its
equilibrium by `F / k`; that difference is the signal, not an error.

#### FRI health (all experiments)

Mostly constant. Included per-sample so a bad trial is self-diagnosing without cross-referencing a
second file.

| Column | Source | Values |
|---|---|---|
| `tracking` | `tracking_performance` | 0…1. How well the cabinet is following the command; drops when the commanded pose is unreachable or the arm is being fought. |
| `session` | `session_state` | 0 IDLE · 1 MONITORING_WAIT · 2 MONITORING_READY · 3 COMMANDING_WAIT · **4 COMMANDING_ACTIVE** (the only one in which commands take effect) |
| `quality` | `connection_quality` | 0 POOR · 1 FAIR · 2 GOOD · 3 EXCELLENT |
| `safety` | `safety_state` | **0 NORMAL_OPERATION** · 1 SAFETY_STOP_LEVEL_0 · 2 LEVEL_1 · 3 LEVEL_2 |
| `drive` | `drive_state` | 0 OFF · 1 TRANSITIONING · **2 ACTIVE** |
| `control` | `control_mode` | 0 POSITION · **1 CART_IMP** · 2 JOINT_IMP · 3 NO_CONTROL |

Anything other than session 4 / safety 0 / drive 2 for any part of a trial means that trial is
suspect, and `validate_recording.py` fails it.

#### Events (all experiments)

| Column | Meaning |
|---|---|
| `event` | Empty on most rows. On the first sample at or after an event, the token from the event tables above. Several events can land on one sample; they share the cell, joined with `|`. |
| `event_arg` | One number whose meaning depends on the token: trial index, displacement in m at `snap`, checkpoint index, perturbation magnitude, safety reason code. Empty where the token carries no payload. |

Events land on a **sample boundary**, so their time is known to ±5 ms from the row alone. Recover
finer timing by interpolating the underlying signal — see the clock section below.

#### Apple pluck / perturb only

| Column | Unit | Source | Meaning |
|---|---|---|---|
| `disp_m` | m | `CartesianImpedanceDisplacementMonitor` | Distance of the EE from the baseline pose locked at `armed`, along `cartesian_axis` (`norm` = 3-D distance). **`nan` when the monitor is not measuring**: before `armed`, and from the end of the post-snap hold onward. **The dependent variable.** The trial ends when it crosses `cartesian_displacement_threshold_m`. Recording it per sample is what makes the crossing time recoverable to sub-millisecond by interpolation. |

#### Maze only

All maze coordinates are **relative to the anchor** — the EE pose captured after the fixture's
`anchor_settle_sec` — and lie in the plane left free by `restricted_axis` (the maze is in Y-Z, so
`a` = Y and `b` = Z).

| Column | Unit | Meaning |
|---|---|---|
| `rel_a` | m | In-plane offset from the anchor along the first free axis. |
| `rel_b` | m | Same, second free axis. Plot `rel_b` against `rel_a` to get the maze view. |
| `corridor` | index | Index of the nearest corridor **when on-rail**, else **−1**. Not a strict inside/outside test: the corridors are zero-width lines, so "on rail" means within `on_rail_tol` of one. |
| `off_rail` | 0 / 1 | 1 when the arm is further than `on_rail_tol` from every corridor — i.e. being actively pulled back by the virtual fixture. Mirrors `corridor == -1`. |
| `rail_dist` | m | Distance to the **nearest** corridor segment, always populated. On-rail it is ≤ `on_rail_tol`; off-rail it is how hard the fixture is working. |

`rail_nearest` is the index of the nearest corridor, **always populated** — on-rail or not. Off-rail,
`corridor` reads −1, and `rail_nearest` says *which* corridor the arm has been pushed off.

#### End-effector force sensor (all experiments)

With `end_effector.fsr_rate_hz` > 0 ([haptic guidance and the force sensor](#haptic-guidance-and-the-force-sensor)),
four columns after the experiment's own. Each row carries the **latest** force sample when the row was
written (rows follow `lbr_state`, ~100 Hz); a repeated `fsr_t_ms` is the same sample.

| Column | Unit | Meaning |
|---|---|---|
| `fsr_raw` | 0–65535 | The FSR divider on the board's A2 (`AnalogIn.value`). Higher = more force; uncalibrated. |
| `fsr_t_ms` | ms | The board's own clock when that sample was taken. |
| `fsr_age_ms` | ms | How long before this row the sample arrived on the ROS computer. Growing values mean the stream stopped. |
| `haptic_pct` | % | The haptic strength the board was driving **at that sample**: mask or model motor leakage with it. |

All four are blank (`nan`) until the first sample arrives.

#### Sidecar fields

| Field | Meaning |
|---|---|
| `schema_version` | Bump when columns change, so loaders can branch. |
| `experiment` | `apple_pluck` · `maze` (and the pre-training tasks). Older perturb recordings say `perturb`; `validate_recording.py` reads both |
| `paradigm` | Apple pluck: `pluck`, `perturb`, `perturb_bump` or `random_start` |
| `trial_index` | Counter within the session. |
| `session_id` | Shared by every trial from one launch. |
| `subject` | Animal identifier, from a ROS param. |
| `clock_sync.start/end` | All four clocks sampled together at both ends of the trial. Gives the offsets *and* the drift over that trial. |
| `fri` | `sample_time_s`, and the session/control mode at trial start. |
| `controllers_active` | Which ros2_control controllers were running — catches "wrong controller was loaded". |
| `git` | Commit SHA and dirty flag of the stack that produced the file. |
| `experiment_start` | The run's experiment start sync pulse, the same in every trial of the run: `t_wall`, `t_ros`, `fri_s`/`fri_ns` (null if the arm's state had not arrived yet), `pulse_sent`, `output`. Also in the run folder's `experiment_start.json`. |
| `start_pose` | Commanded and measured joint vectors at trial start. |
| `baseline` | Apple pluck / perturb: the pose `disp_m` is measured from. |
| `resistance` | Apple pluck / perturb: `base_stiffness_n_per_m` (the SmartPad profile), `felt_stiffness_n_per_m` and `follow_fraction` this trial ran with. |
| `perturbation` | Apple pluck, perturb / perturb bump: the perturbation (`r_m`, `theta_deg`, `plane`), its `trigger` (`go_cue` or `grasp`) and `delay_mode` (`fixed` / `random`; the delay itself is the `perturb_delay_start` event's arg). Constant per trial, hence metadata not a column. |
| `start_position` | Apple pluck, random start paradigm: which start position this trial used — by default `C` (origin), `N`, `NE`, `E`, `SE`, `S`, `SW`, `W`, `NW`, as the monkey sees them ([random start positions](docs/tasks/apple-pluck.md#random-start-positions)). |
| `plane`, `offset_m` | Apple pluck, random start paradigm: that position's plane and `[a, b]` offset from the start [m]. |
| `start_joint_deg` | Apple pluck, random start paradigm: the joint pose A1..A7 [deg] it was solved to. |
| `maze_geometry` | Maze: corridors, checkpoints and goal **as they were at record time**. Without this an old run silently plots against whatever `maze_params.yaml` says today. |
| `moves` | Every joint-space move of the trial (start, perturbation, park), as it ran: `move`, its `speed_scale`, the **effective** limits after scaling (`v_max_deg_s` — after the 90 deg/s cap — `a_max_rad_s2`, `j_max_rad_s3`), the planned `duration_s`, `from_deg` / `to_deg`, and the `t` / CSV `row` it started at. So each move's speed is on record directly, not reconstructed from the parameters. |
| `live_changes` | Live parameters applied **mid-trial** (only the move `speed_scale`s do that): each with `name`, `value`, `t`, `t_wall` and the CSV `row` it took effect at. The move it applies to is the next one that starts. Absent when nothing changed. |
| `params` | Full resolved ROS parameter dump for the orchestrator node, taken when the trial starts, so it includes any live change applied at that trial (dashboard or `ros2 param set`) and a dashboard run's per-run edits. |
| `events` | **Every `mark()` with the moment it actually happened** — `t`, `t_wall`, `t_ros`, `fri_s`, `fri_ns` and the CSV row it landed on. The CSV column is quantised to the 10 ms sample grid; this is not. Use the column to *find* an event, this to *time* it — and it is what a TTL pulse lines up against. |

### Sizing

```
47 columns × ~12 B × 100 Hz  ≈  55 KB/s  ≈  3.3 MB/min
```

A 10-minute maze run is ~33 MB. Rows are written **incrementally** and flushed on every event row,
and the sidecar is rewritten on every event — so a crash or Ctrl-C costs at most the last fraction
of a second, and the interrupted trial is marked `partial: true` rather than looking complete.

Recorded data is gitignored ([Where files go](#where-files-go)).

### Working with the data
After a session, check the recordings, then plot them. The scripts in `analysis/` need only Python 3
with numpy and matplotlib: no ROS, no pandas. They run on the ROS computer, or on any laptop you
copy a run folder from `analysis/` to (keep the `.csv` and `.meta.json` pairs together).

**1. Find the run.** Each launch writes one folder, `analysis/YYYYMMDD_subject_task_HHMMSS/`, with
one CSV and one `.meta.json` sidecar per trial ([Where files go](#where-files-go)). The dashboard's
Run card shows the folder of the current run.

```bash
cd ~/lbr-stack/src/sinthlab-kuka-stack/analysis
ls -d [0-9]*/                                   # one folder per launch, newest last
```

**2. Validate it** before analysing anything. The dashboard's **Validate recording** button runs the
same check.

```bash
python3 validate_recording.py --folder 20260923_M1_apple-pluck_160523
python3 validate_recording.py                   # just the newest trial
python3 validate_recording.py --all             # every trial in every folder
```

It checks each trial for:
- the right schema;
- the sample rate, with no gaps;
- a monotonic cabinet clock;
- a healthy FRI session, safety state and drives for the whole trial;
- every expected event, once and in order;
- a complete sidecar;
- for pluck / perturb, that the `disp_m` peak agrees with whether `snap` happened.

Exit code 1 if any trial fails, so it can gate a batch script. A trial cut off by a Ctrl-C passes as
`PASS (partial)`: what is there is sound, but it did not finish. One ended by **Stop** is
complete on disk (it ends at park) but carries `stop_requested` and lacks the events after it.

**3. Plot it.**

```bash
python3 plot_trajectory.py                                        # newest trial, in a window
python3 plot_trajectory.py --folder 20260924_M1_maze_101500 # every trial of one run, overlaid
python3 plot_trajectory.py --file 20260924_M1_maze_101500/robot_trajectory_20260924_101512.csv
python3 plot_trajectory.py --folder <run> --save run.png          # static image of the final frame
python3 plot_trajectory.py --file <trial.csv> --save trial.gif    # animated GIF of the 3-D path
```

Paths are relative to `analysis/` (absolute paths work too). On WSL or any headless computer use
`--save`; a `.png` is the final frame, and a `.gif` animates.

| Option | Effect |
|---|---|
| `--file <csv>` | one trial |
| `--folder <run folder>` | every trial of one launch, overlaid |
| `--all` | every trial in every folder, overlaid (mixes runs; mostly for a quick look) |
| `--save out.png` \| `out.gif` | write a file instead of opening a window |
| `--no-anim` | draw the whole 3-D path at once |
| `--fps 25`, `--frames 250` | GIF playback rate and length (more frames = smoother, slower to render) |
| `--elev 22`, `--azim -58` | 3-D view angle; `--elev 0 --azim 0` looks straight down +X |
| `--stretch-x` | magnify X to show drift off the maze plane. **This distorts the view**, and the title says so |

**What the two panels show:**
- **Left, apple pluck / perturb: displacement against time.**
  - `disp_m` in mm, with the threshold line;
  - markers at `cue_go`, `armed`, `perturb_applied` (perturb) and `snap`;
  - reaction time is the gap between `armed` and `snap`;
  - with `--folder`, every trial overlaid and labelled by its start time.
- **Left, maze: the maze face-on** (sideways a × vertical b, metres from the start).
  - the rails in grey, the forks (checkpoints) as orange rings, the goal as a green star;
  - the operator's path, with red dots wherever it was off a rail;
  - rails come from the trial's sidecar, so the plot shows the maze that was actually run.
- **Right, every experiment: the 3-D end-effector path** in the base frame, with the start and every
  trial event marked. It is animated with `--save *.gif`. With `--folder` it shows the last trial.

**4. Retime a GIF** to line up with camera footage, without re-rendering:

```bash
python3 retime_gif.py trial.gif --show          # how long it plays now
python3 retime_gif.py trial.gif 57 -o synced.gif   # make it play in exactly 57.0 s
```

**Your own analysis.** A trial is a plain CSV plus a JSON sidecar; the
[data dictionary](#data-dictionary) documents every column and field.

```python
import csv, json
rows = list(csv.DictReader(open("20260923_M1_apple-pluck_160523/robot_trajectory_20260923_160541.csv")))
meta = json.load(open("20260923_M1_apple-pluck_160523/robot_trajectory_20260923_160541.meta.json"))
events = meta["events"]            # precise event times (wall, ROS and cabinet clock)
params = meta["params"]            # every parameter this trial ran with
```

Align to neural data with the cabinet clock, `fri_s` / `fri_ns`; see
[Sync to the Blackrock NSP](#sync-to-the-blackrock-nsp).

### Where files go

Each launch gets a folder named `YYYYMMDD_subject_task_HHMMSS`, using the rig’s local 24-hour clock.

```
analysis/
  20260923_M1_apple-pluck_160523/
      robot_trajectory_20260923_160523.csv
      robot_trajectory_20260923_160523.meta.json
      robot_trajectory_20260923_160541.csv
      ...
```

The subject comes from the dashboard or the `subject:=` launch argument. A launch without a subject uses `unknown`. Task names use hyphens between words, such as `color-rule` and `n-choice`. Launches with the same name in the same second get a suffix such as `-02`. Each folder holds one CSV and one JSON sidecar per trial, and `run_launch.json`: the subject, task and start time, and the dashboard's Start id (`null` for a launch from a terminal).

**All of it is gitignored** (run folders and any loose `analysis/*.csv` / `*.meta.json`). Recorded data is never version-controlled.

## 8. Neural Synchronisation

Trial events reach the Blackrock NSP as **5 V TTL pulses on BNC lines** (output 1 = trial start,
output 2 = trial end), sent by the Sunrise cabinet through a small Beckhoff EtherCAT stack (EK1100,
EL9505, EL2124) that lives in the reward-and-sync box. The hardware, its wiring, the cabinet's
WorkVisual configuration, the cabinet code (`TtlPulser`, `PulseTestServer`) and the step-by-step tests
are all in [`reward_and_sync_box/README.md`](reward_and_sync_box/README.md#sync-ttl-pulses-to-the-nsp).

---

## 9. Troubleshooting
- **A new run hangs at the controller spawners** (e.g. waiting on `estimated_wrench_interface` /
  the wrench broadcaster) and nothing moves. The spawners only finish once the new launch's FRI
  connection to the SmartPad app is up, so the connection never came up. In order of likelihood:
  1. **A process from the previous run is still alive** — typically an old `ros2_control_node`
     still holding the FRI connection. **The dashboard cleans these up itself**: whenever a run ends
     (stopped, finished or crashed) it ends anything the launch left behind (Ctrl-C, then SIGTERM, then
     SIGKILL, logged as *Cleaning up …*), and before every Start it ends leftovers of any earlier run,
     including one started from a terminal. From a terminal alone, check and clean with
     `ps -ef | grep -E "ros2_control_node|spawner|_orchestrator|robot_state_publisher" | grep -v grep`
     and `pkill -f "ros2_control_node|controller_manager/spawner|_orchestrator.py|robot_state_publisher"`.
  2. **The app is not running.** It ends after 30 min with no run (SmartPad log: *No run for 30 min: ending the app*), after **End app**, or on an exception. *Before you start* says whether it is reporting. Start it on the SmartPad, then Start. (An app older than December 2026 waits only 60 s for ROS, then ends.)
  3. **Started too early**: before the app reached *Waiting for ROS* (still moving to zero / park). The dashboard waits for that by itself when the app reports its state; with an older app, Stop, wait for *Creating FRI connection to …* on the SmartPad, and Start again.
- **Visual cues over the serial link stop after WSL restarts or crashes.** The StarTech adapter is
  detached from WSL whenever WSL stops. Restart the dashboard (`run_gui.sh` attaches it again), or
  re-attach it with usbipd (detach → unbind → bind → attach if a plain `attach` fails):
  [Re-attach after WSL restarts or crashes](in_electric_flange_data_path/README.md#re-attach-after-wsl-restarts-or-crashes).
- **The arm stops with a safety error and will not move** — the smartPAD shows *axis range
  monitoring, instance N* (or a *motion paused* message) after a hard or fast pull. A joint reached
  its monitored range (A2/A4 ±112°, A6 ±105°, see
  [Joint-limit safe stop](#joint-limit-safe-stop-cabinet-safety-configuration)) and the cabinet
  stopped it. The FRI session has ended, so the run cannot carry on. Recover with **KRF**:
  1. Switch the smartPAD's operating mode to **KRF** (controlled robot retraction). It allows slow
     jogging while a safety monitor is violated.
  2. Acknowledge the message, enable, and jog the tripped axis slowly back inside its range (the
     instance number follows the order the rows were added: 1 = A2, 2 = A4, 3 = A6).
  3. Switch back to the previous mode (T1 or AUT), restart the SmartPad app if it ended, and restart
     the run.

  If the smartPAD says *hardware limit exceeded* instead, the joint went past its software limit
  (±120°) while braking, and KRF does not lift that: unmaster the axis, jog it back, remaster
  ([steps](#joint-limit-safe-stop-cabinet-safety-configuration)).
- **"Overrun detected", the arm stops or jerks, or never reaches its start.** Record what the robot and
  ROS were doing, reproduce the problem, and read the summary:
  ```bash
  ros2 run sinthlab_bringup record_fri_session.py      # second terminal, BEFORE the launch; Ctrl-C when done
  ```
  It prints each notable event as it happens: FRI session, connection-quality, safety and drive changes;
  gaps in the robot state stream; controller overruns and their loop time; the commanded joints jumping;
  the arm lagging its commanded pose; high external torque; A6 near the wrist singularity; and the trial
  steps. It saves `fri_session.csv`, `events.txt` and `summary.txt`.
- **Before trusting any timestamp for neural alignment.** The cabinet clock in `<ns>/lbr_state` is
  what trial data will be aligned to the Blackrock NSP with (see
  [§7 Data Collected](#7-data-collected)), and it is **not NTP-disciplined** — it
  was measured ~11 min fast on 2026-09-22. That offset is harmless (trials are anchored by the sync
  pulse, so only the clock's *rate* matters), but the rate has to be measured:
  ```bash
  ros2 run sinthlab_bringup check_clock_drift.py                 # 5 minutes, namespace /lbr
  ros2 run sinthlab_bringup check_clock_drift.py --seconds 900   # longer = tighter drift estimate
  ```
  It reports four things: whether `time_stamp_nano_sec` actually carries sub-second information (if
  it is constant, the timestamp is useless for alignment and the recording design has to change);
  the drift in ppm and how many ms that accumulates over a trial, a block and a session; the absolute
  offset; and any step discontinuity, which would corrupt alignment silently. Exit code is non-zero
  if the resolution check fails or a step is found.

  - Overruns that start right **after** the session leaves `COMMANDING_ACTIVE` mean the cabinet dropped
    FRI: check the FRI send period chosen on the smartPAD is `10` ms, and the Ethernet link to the cabinet.
  - Overruns **without** a session change point at the laptop missing its deadlines: close other load
    (browsers, video, the recording software), and disconnect other networks (such as the ring's Wi-Fi)
    to test whether they are the cause.
- **RViz shows nothing / Gazebo crashes immediately.** The graphics library may be trying to use a
  GPU that isn't available. Force software rendering, then relaunch:
  ```bash
  export LIBGL_ALWAYS_SOFTWARE=1
  ```

---

## 10. Development & Contributing
- This stack follows an **underlay → overlay** structure. It reuses
  [`lbr_fri_ros2_stack`](https://github.com/lbr-stack/lbr_fri_ros2_stack)[^1], which in turn has
  ROS 2 as its underlay — so our code imports classes and functions from `lbr_fri_ros2_stack`.
- The `sinthlab_lbr_stack.repos` file lists every repository dependency that gets imported during
  setup. After setup, `~/lbr-stack/src` (the default) contains 4 repositories.
- **We own and manage only `sinthlab-kuka-stack`** — make changes only in that folder. Its git
  repository is [here](https://github.com/sinthlab/sinthlab-kuka-stack).
  - To contribute, create your own branch and open a pull request on GitHub so changes can be
    tracked and approved.
- If you use Copilot (or another AI‑assisted editor), open the codebase from the **root**
  (`~/lbr-stack` by default) so the agent can index the whole codebase including its dependencies.

> **Maintainer (Navin Modi) disclosure:** for my development I have used VS Code and Claude / Copilot
> agents for assisted development.

### Testing / rebuild loop
After making changes, rebuild from the workspace root (`~/lbr-stack` by default), re‑source, and
relaunch:
```bash
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```

Five offline checks run without hardware and are worth using before a deploy:
```bash
# maze geometry: rails, connectivity, reachability, CLIK nullspace, duplicate YAML keys
ros2 run sinthlab_bringup check_maze.py

# cue ring firmware: the real code.py against stubbed CircuitPython, on a virtual clock
python3 sinthlab-kuka-stack/end_effector_metro_code/test_code.py

# every YAML parameter has a one-line description (the dashboard's help is read from these)
python3 sinthlab-kuka-stack/experiment_ctrl_gui/check_param_docs.py

# every dashboard task has a page in docs/tasks, with a current settings reference
python3 sinthlab-kuka-stack/experiment_ctrl_gui/task_docs.py --check

# the dashboard, against a simulated experiment (no ROS needed)
python3 sinthlab-kuka-stack/experiment_ctrl_gui/server.py --demo
```

**Documenting a parameter.** Every key in `sinthlab_bringup/config/*.yaml` carries a one-line
description on its own line: what it is, with units, e.g. `polar_r_m: 0.05  # perturbation distance
from the start [m]`. Longer reasoning goes in comment lines directly above the key. The dashboard
shows both, under each parameter and in its hover help. Add a new parameter the same way.

**A new task uses the standard cues.** The same go, reward, wrong-choice and early-touch cues as every other task ([The cues](#the-cues-the-same-in-every-task)); `sinthlab_bringup/test/test_standard_cues.py` fails until it does.

---

## Acknowledgement
This work is built on top of Huber et al.[^1]; all original credit for `lbr_fri_ros2_stack` goes to
that team.

The vendored controllers in [`vendored_controllers/`](vendored_controllers/) —
`kuka_clik_controller`, `controller_base`, and `debug_msg` — are by the **IDRA Lab** (University of
Trento), from [`idra-lab/ros2_effort_controller`](https://github.com/idra-lab/ros2_effort_controller)
(branch `kuka-prop-ctrl`), used via
[`idra-lab/kuka_lbr_control`](https://github.com/idra-lab/kuka_lbr_control). They are distributed
under the Apache License 2.0 (see [`vendored_controllers/LICENSE`](vendored_controllers/LICENSE)).

## License
Copyright 2026 Matt Perich. Licensed under the [Apache License 2.0](LICENSE); see also
[`NOTICE`](NOTICE). The vendored controllers keep their own license and authors (above).

[^1]: LBR-Stack: ROS 2 and Python Integration of KUKA FRI for Med and IIWA Robots, Journal of Open Source Software. [doi](https://doi.org/10.21105/joss.06138)

---

## Appendix — why FRI position mode, not torque mode

Every experiment runs in FRI **position** mode, with the cabinet computing the Cartesian spring. FRI
**torque** mode (cabinet gravity compensation only, the whole spring computed in ROS) looks like the
route to variable impedance, but on this arm it has hard constraints.

### What torque mode does on this arm

1. **In `ClientCommandMode.TORQUE` the joint position you send is not the servo reference.** The cabinet
   servos to the `positionHold` pose captured when the Sunrise app starts, and the commanded torque is
   added on top: push the arm and it springs back to the app-start pose whatever position is commanded.
   **Torque mode can only perturb the arm around that anchor; it cannot drive it anywhere**, so it
   cannot run a move-to-start.
2. **Zero cabinet stiffness is unusable.** `JointImpedanceControlMode(0,…,0)` leaves nothing holding the
   joints, so the ~2.5 Nm gravity-compensation residual makes the arm drift until FRI aborts with
   **"illegal axis delta"** — even with zero commanded torque, using lbr's own
   `lbr_torque_command_controller`.
3. **Non-zero cabinet stiffness stops the drift but tethers the arm** to the app-start pose:

   | K [Nm/rad] | sag (2.5 Nm residual) | tether at EE 20 cm from start |
   |---|---|---|
   | 30 | ~4.8 deg (visible) | ~9 N |
   | 50 | ~2.9 deg (not visible) | ~16 N |

   K = 30 is the lowest that holds, and that tether adds to every fixture force.
4. **Both the sag and the stiffness floor are set by the gravity residual** (`sag = residual / K`). With
   a 0.5 Nm residual, K = 10 would sag less than K = 50 does at 2.5 Nm, with a third of the tether. So
   torque mode's quality is gated on gravity-compensation accuracy.
5. **Echoing the measured joint position as the FRI position command breaks under fast motion.** FRI
   limits how much the commanded position may change per cycle; a raw echo changes as fast as the
   operator's hand and trips "illegal axis delta". It needs rate limiting.
6. **The idra-lab effort controllers abort the process** (`std::terminate`) if a newly desired joint
   torque differs from the applied one by more than 10 Nm, and joint damping of `2*sqrt(K)` turns
   velocity noise into large torque swings — at K = 200 a 0.14 rad/s transient trips it, less than the
   arm's own glide speed.

### Why position mode is enough

**Soft-inside does not come from low stiffness.** Inside a corridor the fixture's projection returns the
measured pose, so the spring error — and the force — is ~zero whatever K is. High K only bites at the
walls. Firm walls and a free interior are therefore not in conflict, *provided the equilibrium can
track the hand*. Position mode gets both from two settings:

- **The CLIK tracking clamps:** `kuka_clik_controller.max_linear_velocity` (1.0 m/s) and
  `max_target_step_m` (0.05 m) let the commanded equilibrium keep up with hand-guiding speed, so it never
  falls behind cumulatively.
- **An anisotropic cabinet stiffness:** `LbrImpedanceControlServer` takes a full per-axis
  `{X,Y,Z,A,B,C}` diagonal, e.g. `Z lock 2500, X/Y 1000, rot 120` =
  `{1000, 1000, 2500, 120, 120, 120}` (flange frame) — lock the constrained axis hard, keep the free axes firm enough
  for walls.

### When torque mode would be worth reconsidering

Only when **both** hold:

- the real end effector is mounted **and** SmartPad **Determine** has been run and persisted to
  `RoboticsAPI.data.xml`, so the gravity residual — and with it the stiffness floor and the tether —
  drops; **and**
- the experiment design can accept an operator pre-positioning the arm, since torque mode anchors at
  the app-start pose and cannot drive there itself.

A useful first test is a **zero-torque float**: stream `joint_position = measured, torque = 0` through
`lbr_torque_command_controller` and see whether the arm simply holds its pose. If it drifts, gravity
compensation is not good enough and nothing above that layer will work.
