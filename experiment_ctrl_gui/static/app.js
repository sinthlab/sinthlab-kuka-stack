"use strict";
// KUKA Experiment Control -- front end. Talks only to server.py (same origin).

// The trial steps each orchestrator reports (TrialRecorder.mark / ExperimentControl.on_event). A trial
// runs from trial_start (at park, as the wait before the move to start begins) to trial_end (the
// outcome, or a failure); the park move after it is the trial's tail.
// Cue-delivery tokens (cue_audio_end, cue_visual_ack, cue_snap, freeze) go to the event list only.
const STEPS = {
  apple_pluck: ["trial_start", "at_start", "quiet_end", "cue_go", "armed", "snap", "trial_end", "recover_start"],
  // Apple pluck, perturb paradigm (picked by the paradigm, see stepsFor).
  apple_pluck_perturb: ["trial_start", "at_start", "quiet_end", "cue_go", "perturb_delay_start", "perturb_applied",
            "armed", "snap", "trial_end", "recover_start"],
  // Apple pluck, perturb bump paradigm: the perturbation waits for the grasp.
  apple_pluck_perturb_bump: ["trial_start", "at_start", "quiet_end", "cue_go", "grasp_wait", "grasp",
            "perturb_delay_start", "perturb_applied", "armed", "snap", "trial_end", "recover_start"],
  restricted_plane: ["trial_start", "at_start", "cue_go", "armed", "snap", "trial_end", "recover_start"],
  maze: ["trial_start", "at_start", "fixture_active", "cue_go", "maze_armed", "checkpoint", "goal",
         "trial_end", "release_wait", "released"],
};
// Pre-training. Free Move: each trial is one session, ended by session_sec or Stop. Move Vertical /
// Horizontal are Free Move on a rail, one centre-out reach per trial (target, then reach / reach_wrong).
// Every free-move task ends with the snatch (snatch_wait, then snatch); only the fixed-rail Maze waits for release.
STEPS.restricted_move_horizontal = STEPS.restricted_move_vertical = STEPS.free_move = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "session_end",
                   "trial_end", "snatch_wait", "snatch"];
STEPS.reach_map = STEPS.free_move;
STEPS.n_choice = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "choice",
                  "trial_end", "snatch_wait", "snatch"];
STEPS.forage = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "zone", "forage_done",
                "trial_end", "snatch_wait", "snatch"];
STEPS.maze_gen = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "maze_branch", "goal",
                  "trial_end", "snatch_wait", "snatch"];
STEPS.move_free = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "grip", "reach",
                   "trial_end", "snatch_wait", "snatch"];
STEPS.chained_reach = ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "corner", "reach",
                       "trial_end", "snatch_wait", "snatch"];
STEPS.move_vertical = STEPS.move_horizontal = STEPS.move_rails = STEPS.colour_rule =
  ["trial_start", "at_start", "fixture_active", "cue_go", "armed", "reach",
   "trial_end", "snatch_wait", "snatch"];
const STEP_LABEL = {
  trial_start: "start", at_start: "at start", quiet_end: "quiet", cue_go: "go cue", armed: "armed",
  snap: "threshold", recover_start: "park", trial_end: "end", perturb_delay_start: "delay",
  perturb_applied: "perturbed", fixture_active: "fixture", maze_armed: "maze active", checkpoint: "checkpoint",
  goal: "goal / timeout", release_wait: "hold", released: "to park", snatch_wait: "hold", snatch: "to park", threshold: "threshold",
  session_end: "session ended", grasp_wait: "wait for grasp", grasp: "grasped", reach: "reach", choice: "choice",
  grip: "grip", zone: "zone", forage_done: "all found", maze_branch: "dead end", corner: "corner",
};
const PHASE_TEXT = {
  starting: "Starting", trial_start: "At park, before moving to start", at_start: "Quiet window", quiet_end: "Go cue",
  cue_preview: "Showing cue preview", cue_visual_ack: "Cue lit. Waiting for the go tone",
  cue_visual_off: "Go cue", cue_audio_start: "Go cue", cue_go: "Go cue", armed: "Waiting for pull", snap: "Pull threshold reached",
  cue_snap: "Pull threshold reached", release_wait: "Waiting for release", recover_start: "Moving to park", trial_end: "Trial ended",
  parking: "Moving slowly to park",
  park_mismatch: "First move refused",
  perturb_delay_start: "Waiting to apply perturbation", perturb_applied: "Perturbation applied. Settling",
  fixture_active: "Fixture active. Quiet window", maze_armed: "Navigating maze", checkpoint: "Navigating maze",
  goal: "Goal reached. Waiting for release", timeout: "Timed out. Waiting for release",
  go_cue_failed: "Go cue not confirmed. Press Stop to end the run",
  safety_trip: "Safety abort. Moving to park", released: "Moving to park",
  early_touch: "Early touch. Trial unrewarded. Parking before the penalty wait",
  response_timeout: "Response timed out. Trial unrewarded. Moving to park",
  stopped: "Stopped. Holding at park", cue_audio_end: null,
  paused: "Pausing. Ending the trial and moving to park", paused_held: "Paused at park. Press Resume to continue",
  // The pre-task calibration (tare_calibration): at Start, before the monkey is in.
  tare_calibration: "Calibrating at the start pose. Keep clear of the apple",
  paused_calibrated: "Calibrated. Bring the monkey in, then press Resume",
  paused_calibration_failed: "Calibration failed. Keep clear of the apple, then press Resume to retry",
  // Calibrate (tare.js): the standalone calibration, saved or not, then the launch ends.
  tare_saved: "Calibration saved. Ending the launch", tare_not_saved: "Calibration not saved (see the log). Press Stop",
  // The quiet window's guard (actions/quiet_gate.py) has no valid robot state: the window waits for it.
  quiet_state_wait: "No valid robot state. Quiet window waiting (check FRI); Stop or Pause ends the trial",
  quiet_state_ok: "Robot state back. Quiet window",
  threshold: "Pull threshold reached. Returning",
  session_end: "Session ended",
  grasp_wait: "Waiting for grasp", grasp: "Grasp detected. Waiting to apply perturbation",
  grasp_timeout: "No grasp detected. Resetting",
  stop_requested: "Stop requested. Ending trial and moving to park",
  // The snatch: the hold after the outcome cue, then the arm leaves whether or not he lets go.
  snatch_wait: "Outcome cue. The arm leaves in a moment", snatch: "Moving to park (snatch)",
  // ring_cue.off_at move: the go cue's light stays on until he starts moving.
  cue_off: "Moving. Go cue off",
  closed_end: null,      // the one-direction trial's closed half of the rail, marked just before `target`
  cue_colour: null, reversal: null,   // the Color Rule's cue and reversal marks, just before `target`
};
// Where a phase means something different per experiment.
const PHASE_TEXT_BY_EXP = {
  free_move: { armed: "Free movement within the workspace", session_end: "Session ended",
               // Long moves (long_move.reward each_move): each movement is reported as it starts and ends.
               move_start: "moving", move_end: "Free movement within the workspace",
               long_move: "Long movement rewarded" },
  move_vertical: { session_end: "Session ended",
                   target: "Go cue lit", armed: "Waiting for a reach", reach: "End reached and rewarded", reach_wrong: "Wrong end. No reward. Parking", wrong_end: "Wrong end. Waiting for the cued end", },
  move_rails: { session_end: "Session ended",
                target: "Go cue lit", armed: "Waiting for a reach", reach: "End reached and rewarded", reach_wrong: "Wrong end. No reward. Parking", wrong_end: "Wrong end. Waiting for the cued end", },
  move_horizontal: { session_end: "Session ended",
                     target: "Go cue lit", armed: "Waiting for a reach", reach: "End reached and rewarded", reach_wrong: "Wrong end. No reward. Parking", wrong_end: "Wrong end. Waiting for the cued end", },
  n_choice: { armed: "Waiting for a choice",
              choice: "Choice rewarded", choice_unrewarded: "Choice unrewarded" },
  colour_rule: { target: "Color cue lit", armed: "Waiting for a choice",
                 reach: "Correct choice rewarded", reach_wrong: "Incorrect choice. No reward" },
  forage: { armed: "Searching", warm_on: "Searching (warm-zone cue on)", warm_off: "Searching", zone_enter: "Searching",
            zone_revisit: "Searching (an emptied zone)", zone: "Zone found and rewarded. Searching", probe: "Probe trial",
            forage_done: "Every zone found", probe_end: "Probe over",
            response_timeout: "Time up" },
  move_free: { target: "Cue lit", armed: "Waiting for a reach", grip: "Reaching", jump: "Apple jumped",
               jump_end: "Waiting for a reach", jump_skipped: null, bump: "Bump", bump_end: "Reaching",
               reach: "Reach rewarded", reach_wrong: "Reach outside the target. No reward" },
  chained_reach: { target: "First cue lit", armed: "Waiting for the first leg", corner: "At the corner. Second cue lit",
                   wrong_end: "Wrong arm. Waiting for the cued arm",
                   reach: "Goal reached and rewarded", reach_wrong: "Wrong way. No reward" },
  reach_map: { armed: "Mapping reach in the frontal plane", session_end: "Session ended",
               move_start: "moving", move_end: "Mapping reach in the frontal plane",
               long_move: "Long movement rewarded", new_best: "New longest reach in this direction rewarded" },
  restricted_move_horizontal: { armed: "Free movement along the rail", session_end: "Session ended" },
  restricted_move_vertical: { armed: "Free movement along the rail", session_end: "Session ended" },
  maze: { release_wait: "Waiting for release", response_timeout: "Timed out. Waiting for release" },
  maze_gen: { armed: "In the maze", maze_branch: "In a dead end", dead_end: "At the end of a dead end",
              maze_route: "In the maze", goal: "Goal reached and rewarded",
              response_timeout: "Time up" },
  restricted_plane: { release_wait: "Waiting for release" },
};
// The reward: on every task's front page (Task view), first, since it is the setting changed most over
// training (started large, rolled back). Also in the Monkey view, with the rest of the profile.
const REWARD_ROWS = ["reward_pulse.pulse_ms", "reward_pulse.count", "reward_pulse.gap_ms"];
const REWARD_STEP_MS = 10;
// Task view group headings.
const GROUP_LABEL = { general: "Session", centre_out: "Choice", rule: "Color Rule", n_choice: "Choices", long_move: "Movements",
                      reach_map: "Reach map", free_move: "Geometry", reward_pulse: "Reward",
                      apple_pluck_impedance_control_displacement: "Pull", resistance: "Pull", perturb_start: "Perturbation",
                      grasp: "Grasp", virtual_fixtures: "Fixture", free_reach: "Reach", perturb: "Perturbations", grip: "Grip",
                      forage: "Environment", warm: "Warm-zone cue", probe: "Probe trials", chain: "Chain",
                      ring_cue: "Go cue", force_release: "After the outcome", maze: "Maze" };
// mL per reward from the valve calibration (experiment_ctrl_gui/reward_volume.py does the same sums):
// interpolated within a profile's calibrated widths, its straight-line fit outside them (marked).
// mL per reward, from the valve calibration (juice.js holds the sums, and fmtMl).
function rewardVolume(ms, count = 1, gap = null) { return rewardVolumeFrom(S.cal, ms, count, gap); }
// Set a parameter of the selected experiment: live while it runs (if live), else for the next run.
async function setParam(name, value) {
  const p = (S.params[S.selected]?.params || []).find((x) => x.name === name);
  const live = isRunningSelected() && p && p.tier === "live";
  const r = await act(() => live ? api("/api/live", { name, value }) : api(`/api/params/${S.selected}`, { name, value }),
                      `${name} = ${value}${live ? " from the next trial" : " for the next run"}`);
  if (!live) await loadParams(S.selected, true);
  return r;
}
const TAB_HELP = {
  task: {
    running: "Live settings apply from the next trial. Per-run settings are locked until the run ends.",
    idle: "Changes apply when you start the next run.",
  },
  monkey: {
    running: "Live edits apply from the next move or trial. Save them to the profile to use them in future runs.",
    idle: "Changes here apply to the next run. Save them to the profile to use them in future runs.",
  },
  live: {
    running: "Purple marks changes queued for the next trial. Move speed applies from the next move and each speed change is logged in the trial sidecar.",
    idle: "Set initial values here. You can also edit these settings during a run.",
  },
  run: {
    running: "These settings are locked during a run. Stop the run before editing them.",
    idle: "These settings apply when the next run starts. The dashboard uses a copy of the task YAML and saves the values used in each trial’s sidecar.",
  },
  fixed: {
    running: "To change these settings, use the SmartPad or edit the listed configuration files.",
    idle: "To change these settings, use the SmartPad or edit the listed configuration files.",
  },
};

const $ = (s, el = document) => el.querySelector(s);
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const store = {
  get(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private window */ } },
};

const S = {
  experiments: [], groups: [], group: "experiments", selected: new URLSearchParams(location.search).get("exp") || store.get("exp", "apple_pluck"),
  tab: new URLSearchParams(location.search).get("tab") || store.get("tab", "live"),   // ?exp=maze&tab=run
  // The settings view: task (today's few), monkey (the profile's, as this task uses them) or all (Live / Per-run / Fixed).
  pview: new URLSearchParams(location.search).get("view") || store.get("pview", "task"),
  prof: null, profSig: null,      // /api/profile: the monkey, its profile, the layout, the change log
  cal: null,                      // /api/reward/calibration: the valve calibration, for mL per reward
  rewardPop: false, warnCount: 0, curView: "task",
  params: {}, app: null, events: [], lastPhaseT: null, logs: [], lastSeq: 0,
  logLevel: "all", logFilter: "", paramFilter: "", renderSig: "", renderDeferred: false,
};

// ---------------------------------------------------------------- server calls
async function api(path, body) {
  const opt = body === undefined ? {} : {
    method: "POST", headers: { "Content-Type": "application/json", "X-Experiment-Ctrl": "1" },
    body: JSON.stringify(body),
  };
  const r = await fetch(path, opt);
  const data = await r.json().catch(() => ({}));
  if (!r.ok || data.ok === false) throw new Error(data.error || `${r.status} ${r.statusText}`);
  return data;
}
function toast(msg, kind = "") {
  const t = document.createElement("div");
  t.className = `toast ${kind}`;
  t.textContent = msg;
  $("#toasts").appendChild(t);
  setTimeout(() => t.remove(), kind === "err" ? 9000 : 4000);
}
async function act(fn, okMsg) {
  try {
    const r = await fn();
    if (r?.warning) toast(r.warning, "err");
    else if (okMsg) toast(r && r.message ? `${okMsg}: ${r.message}` : okMsg, "ok");
    return r;
  }
  catch (e) { toast(e.message, "err"); return null; }
}

// ---------------------------------------------------------------- derived state
function statusLive() {
  const s = S.app && S.app.status;
  return s && !s.stale ? s : null;
}
function reportedStiffness() {     // X stiffness the SmartPad app reports [N/m], or null
  const r = (statusLive() || {}).smartpad;
  const k = r && r.received && r.settings && Array.isArray(r.settings.stiffness) ? Number(r.settings.stiffness[0]) : NaN;
  return Number.isFinite(k) && k > 0 ? k : null;
}
function runningKey() {
  const a = S.app; if (!a) return null;
  if (a.runner.state !== "idle" && a.runner.experiment) return a.runner.experiment;
  const s = statusLive(); return s ? s.experiment : null;
}
function isRunningSelected() { return runningKey() === S.selected; }
function exp(key) { return S.experiments.find((e) => e.key === key); }
// Paradigm experiments (apple pluck; Move Vertical / Horizontal): the run's paradigm is the
// experiment's paradigm_param (`paradigm`, or `centre_out.target`).
function paradigmParam(key) { return exp(key)?.paradigm_param || "paradigm"; }
// A live paradigm parameter (the rails' centre_out.target) can be switched during the run, from the next trial.
function paradigmIsLive(key) {
  const d = S.params[key], name = paradigmParam(key); const p = d && d.params.find((x) => x.name === name);
  return !!p && p.tier === "live";
}
// While `key` runs: the paradigm the current trial runs (`now`) and one waiting for the next trial (`next`).
function runningParadigm(key) {
  const s = statusLive(), name = paradigmParam(key);
  if (!s || runningKey() !== key || s.experiment !== key) return { now: null, next: null };
  const now = s.live && name in s.live ? String(s.live[name]) : null;
  const next = s.pending && name in s.pending ? String(s.pending[name]) : null;
  return { now, next: next === now ? null : next };
}
// The paradigm in effect: while running, the current trial's; with upcoming, the next trial's.
function paradigmOf(key, upcoming = false) {
  const run = runningParadigm(key);
  if (run.now !== null) return upcoming && run.next !== null ? run.next : run.now;
  const d = S.params[key], name = paradigmParam(key); const p = d && d.params.find((x) => x.name === name);
  return p ? String(p.value) : null;
}
function expLabel(key) {
  const e = exp(key); if (!e) return key ?? "";
  const pr = (e.paradigms || []).find((x) => x.key === paradigmOf(key));
  return pr ? `${e.label} · ${pr.label}` : e.label;      // e.label already names a card's variant
}
function stepsFor(key) {
  if (key === "apple_pluck" && paradigmOf(key) === "perturb") return STEPS.apple_pluck_perturb;
  if (key === "apple_pluck" && paradigmOf(key) === "perturb_bump") return STEPS.apple_pluck_perturb_bump;
  return STEPS[key] || [];
}

// ---------------------------------------------------------------- experiments list
// Cards: an experiment is a card of its own, unless it shares one (Experiment.card: Restricted Move and Cued
// Reaches each hold a horizontal and a vertical experiment). A card with several shows a variant row (Rail)
// above the selected experiment's paradigm tabs; the variant last used on a card is remembered.
function cardsOf(group) {
  const cards = [];
  for (const e of S.experiments.filter((x) => x.group === group)) {
    const key = e.card || e.key;
    let c = cards.find((x) => x.key === key);
    if (!c) { c = { key, label: e.card_label || e.label, summary: e.card_summary || e.summary, members: [] }; cards.push(c); }
    c.members.push(e);
  }
  return cards;
}
function renderExperiments() {
  // The run bar's task picker: one drop-down of cards, grouped Experiments / Pre-training, then chips for the
  // card's variant (Rail: Horizontal / Vertical) and the selected experiment's paradigm.
  const box = $("#task-picker"), rk = runningKey(), sel = exp(S.selected);
  const selCard = sel ? (sel.card || sel.key) : null;
  const cards = S.groups.map((g) => ({ g, cs: cardsOf(g.key) }));
  box.innerHTML = `<select id="task-select" aria-label="Task"${rk ? ` disabled title="Stop ${esc(expLabel(rk))} to change the task"` : ""}>` + cards.map(({ g, cs }) =>
    `<optgroup label="${esc(g.label)}">` + cs.map((c) => `<option value="${esc(c.key)}"${c.key === selCard ? " selected" : ""}>` +
      `${esc(c.label)}${c.members.some((m) => m.key === rk) ? " ● running" : ""}</option>`).join("") + `</optgroup>`).join("") + `</select>`;
  $("#task-select").onchange = (ev) => {
    const c = cards.flatMap((x) => x.cs).find((x) => x.key === ev.target.value); if (!c) return;
    const target = c.members.find((m) => m.key === rk) || c.members.find((m) => m.key === store.get(`variant.${c.key}`)) || c.members[0];
    select(target.key);
  };
  const card = cards.flatMap((x) => x.cs).find((x) => x.key === selCard);
  if (card && card.members.length > 1) {          // each variant is its own experiment: fixed while one of them runs
    const locked = card.members.some((m) => m.key === rk);
    const row = document.createElement("span"); row.className = "chips"; row.setAttribute("role", "tablist"); row.setAttribute("aria-label", `${card.label} rail`);
    for (const m of card.members) {
      const t = document.createElement("button"); const on = m.key === sel.key;
      t.className = `chip${on ? " on" : ""}`; t.textContent = m.variant || m.label; t.setAttribute("role", "tab"); t.setAttribute("aria-selected", String(on));
      t.disabled = locked && !on; t.title = locked ? "Fixed for this run — stop to change it" : `${card.label}: ${m.variant || m.label}`;
      t.onclick = () => { if (!t.disabled && !on) select(m.key); };
      row.appendChild(t);
    }
    box.appendChild(row);
  }
  if (sel) renderParadigmTabs(sel, box, rk);
  const edits = S.app && sel ? (S.app.edited[sel.key] || 0) : 0;
  $("#task-sub").textContent = card ? `${card.summary}${edits ? ` · ${edits} edit${edits > 1 ? "s" : ""} for the next run` : ""}` : "";
  $("#task-sub").title = card ? card.summary : "";
}
function renderParadigmTabs(e, box, rk) {
  // The paradigm chips (apple pluck: normal / perturb / ...; the rails: either / cued / one end only). They set the
  // paradigm parameter for the next run. While that experiment runs they are locked -- unless the parameter is
  // live (the rails, the Reach Map's reward): then they switch it from the next trial, and the one waiting is marked.
  if (!(e.paradigms || []).length || !S.params[e.key]) return;
  const running = rk === e.key, live = running && paradigmIsLive(e.key);
  const run = running ? runningParadigm(e.key) : { now: null, next: null };
  const cur = paradigmOf(e.key), locked = running && !live;
  if (box.querySelector(".chips")) { const sep = document.createElement("span"); sep.className = "chip-sep"; box.appendChild(sep); }
  const row = document.createElement("span"); row.className = "chips"; row.setAttribute("role", "tablist"); row.setAttribute("aria-label", `${e.label} paradigm`);
  for (const pr of e.paradigms) {
    const t = document.createElement("button");
    const isNext = pr.key === run.next;
    t.className = `chip${pr.key === cur ? " on" : ""}${isNext ? " next" : ""}`; t.setAttribute("role", "tab");
    t.setAttribute("aria-selected", String(pr.key === cur));
    t.textContent = pr.label + (isNext ? " · next trial" : "");
    t.disabled = locked && pr.key !== cur;
    t.title = locked ? "Fixed for this run — stop to change it"
      : live ? (pr.key === cur && !run.next ? "Running now" : `Switch to ${pr.label.toLowerCase()} from the next trial`)
      : `Run ${e.label} in the ${pr.label.toLowerCase()} paradigm`;
    t.onclick = async () => {
      if (locked) return;
      if (live) {          // the status update that follows re-renders the chips
        if (pr.key === (run.next ?? cur)) return;
        await act(() => api("/api/live", { name: paradigmParam(e.key), value: pr.key }), `${e.label}: ${pr.label.toLowerCase()} from the next trial`);
        return;
      }
      if (pr.key === cur) return;
      await act(() => api(`/api/params/${e.key}`, { name: paradigmParam(e.key), value: pr.key }));
      await loadParams(e.key, true); renderExperiments(); renderControls();
    };
    row.appendChild(t);
  }
  box.appendChild(row);
}
async function select(key) {
  const rk = runningKey();
  if (rk && key !== rk) { toast(`Stop ${expLabel(rk)} before selecting another task.`, "err"); key = rk; }
  S.selected = key; store.set("exp", key); postSelected();
  if (exp(key)?.card) store.set(`variant.${exp(key).card}`, key);   // the card reopens on this rail
  if (!runningKey()) { SV.data = SV.hist = null; setTimeout(() => refreshSession(true), 0); }
  S.group = exp(key)?.group ?? S.group;
  renderExperiments(); renderChecklist();
  await loadParams(key);
  renderExperiments();          // the paradigm tabs need the parameters
  renderControls();
}
// The SmartPad app's settings for a task: from its loaded parameters (today's edits), else the experiment list.
function smartpadOf(key) { return S.params[key]?.smartpad || exp(key)?.smartpad || {}; }
// Tell the server which task is selected: the dashboard sends that task's SmartPad settings to the app
// (smartpad_sender.py) while nothing runs. Also repeated if the server forgot (restarted).
function postSelected() {
  if (!S.selected || runningKey()) return;
  S.selectPosted = Date.now();
  api("/api/select", { experiment: S.selected }).catch(() => { /* the next state update retries */ });
}
// What the SmartPad app last reported (server.py _smartpad_app); it stays alive across runs.
function appLine(p) {
  if (!p) return "";
  if (!p.alive) return "SmartPad app: not reporting. Start it on the SmartPad.";
  if (!p.keep_alive) return "SmartPad app: an older version, which ends after each run.";
  const doing = { waiting: "waiting for Start", parking: "moving to park", asking: "showing a dialog", running: "serving a run" }[p.state] ?? p.state;
  const park = { elbow_neg: "elbow-negative park", elbow_pos: "elbow-positive park" }[p.park];
  return `SmartPad app: ${esc(doing)}, holds <strong>${esc(p.profile)}</strong>${park ? ` at the ${park}` : ""}${p.task ? ` (${esc(p.task)})` : ""}, ${Number(p.runs) || 0} run${Number(p.runs) === 1 ? "" : "s"} so far.`;
}
function checklistSig() {
  const p = S.app?.smartpad_app;
  return JSON.stringify([S.selected, smartpadOf(S.selected), S.app?.smartpad_sending, !!S.app?.external,
    p && [p.alive, p.keep_alive, p.state, p.profile, p.park, p.task, p.runs]]);
}
function renderChecklist() {
  const e = exp(S.selected); if (!e) return;
  const want = smartpadOf(e.key);
  const sp = Object.entries(want).map(([k, v]) => `<li>${esc(k)}: <code>${esc(v)}</code></li>`).join("");
  const send = S.app?.smartpad_sending;
  const num = (v) => esc(String(v ?? "").split(" ")[0]);
  $("#checklist-sum").textContent = `SmartPad: ${want["Cartesian stiffness (K diagonal)"] ?? ""} · damping ${num(want["Damping ratio (D0)"])} · elbow ${num(want["Null-space (elbow) stiffness"])} · ${e.launch_file}`;
  const sending = !send && S.app?.external ? `<strong>Not sending settings now</strong>: a run started outside the dashboard is reporting, and its settings are not known here. If the app asks, choose that run's settings on the SmartPad.`
    : !send ? `<strong>Not sending them now</strong> (see the log): on the SmartPad, tap <strong>Choose manually</strong> and select the settings below.`
    : send.demo ? `Demo: nothing is sent; on the rig the dashboard sends <strong>${esc(send.task)}</strong>'s settings.`
    : `Sending <strong>${esc(send.task)}</strong>'s settings to the cabinet (<code>${esc(send.to)}</code>) every second.`;
  S.checklistSig = checklistSig();
  $("#checklist").innerHTML = `
    <li>Once per session, if it is not running: start <code>LbrImpedanceControlServer</code> on the SmartPad. The dashboard sends it this task's settings: check them in its one dialog and tap <strong>Use</strong>. If it says nothing arrived, tap <strong>Try again</strong>; to choose by hand, tap <strong>Choose manually</strong> and select these.<ul>${sp}</ul><span class="muted small">${sending}</span><br><span class="small">${appLine(S.app?.smartpad_app)}</span></li>
    <li>Press <strong>Start</strong>. If the app holds other settings, tap <strong>Use</strong> on the SmartPad and the run starts by itself.</li>
    <li>For visual cues over Wi-Fi, first connect this computer to <code>KUKA_NEOPIXEL</code>.</li>
    <li>Runs <code>ros2 launch sinthlab_bringup ${esc(e.launch_file)}</code>. Recordings are saved to <code>YYYYMMDD_&lt;subject&gt;_${esc(e.task_slug)}_HHMMSS/</code>.</li>`;
}

// ---------------------------------------------------------------- controls + status
function renderControls() {
  const a = S.app; if (!a) return;
  const r = a.runner, s = statusLive();
  const mine = r.state === "running", stopping = r.state === "stopping";
  const external = a.external;
  const rk = runningKey(), pending = a.pending_start;

  $("#btn-start").disabled = mine || stopping || external;
  $("#btn-start").textContent = "▶ Start";
  $("#btn-start").title = rk && rk !== S.selected ? `Stop ${expLabel(rk)} first` : `Start ${expLabel(S.selected)}`;
  $("#btn-start").classList.toggle("hidden", mine || stopping || !!pending);
  $("#btn-stop").classList.toggle("hidden", !(mine || stopping || pending));
  const paused = !!(s && s.paused);
  $("#btn-pause").classList.toggle("hidden", !mine);
  $("#btn-pause").disabled = !s || stopping;
  $("#btn-pause").textContent = paused ? "▶ Resume" : "⏸ Pause";
  $("#btn-pause").classList.toggle("primary", paused);
  const showStatus = !!(s || r.state !== "idle");
  if (showStatus === $("#status-card").classList.contains("hidden")) {
    $("#status-card").classList.toggle("hidden", !showStatus);
    $("#arm-card").classList.toggle("hidden", !showStatus);
    liveToggled(false);
  }
  $("#checklist-card").classList.toggle("hidden", !!(s || r.state !== "idle"));
  $("#btn-stop").disabled = !mine && !pending;
  $("#btn-stop").textContent = pending ? "■ Cancel start" : a.stopping_now ? "■ Parking… (press to skip)" : "■ Stop";
  $("#btn-validate").disabled = !a.data_folder;

  // pills
  const pr = $("#pill-ros");
  if (a.ros.demo) { pr.className = "pill warn"; pr.textContent = "DEMO"; }
  else if (a.ros.available) { pr.className = "pill ok"; pr.textContent = "ROS ✓"; }
  else { pr.className = "pill err"; pr.textContent = "ROS ✗"; }
  const rb = a.robot, pp = $("#pill-robot");
  if (rb.lbr_state_hz) { pp.className = rb.session_state === "COMMANDING_ACTIVE" ? "pill ok" : "pill warn";
    pp.textContent = `${rb.session_state ?? "FRI ?"} · ${rb.lbr_state_hz} Hz`; }
  else { pp.className = "pill"; pp.textContent = "Robot: no state"; }
  const pl = $("#pill-run");
  pl.title = pending ? pending.message : "Experiment state";
  if (stopping) { pl.className = "pill warn"; pl.textContent = "Stopping…"; }
  else if (s && s.phase === "park_mismatch") { pl.className = "pill warn"; pl.textContent = `Refused · ${expLabel(s.experiment)}`; }
  else if (s && s.held && s.paused && s.pause_note === "calibrated") { pl.className = "pill pause"; pl.textContent = `Calibrated, waiting · ${expLabel(s.experiment)}`; }
  else if (s && s.held && s.paused) { pl.className = "pill pause"; pl.textContent = `Paused · ${expLabel(s.experiment)}`; }
  else if (s && s.held) { pl.className = "pill pause"; pl.textContent = `Parked · ${expLabel(s.experiment)}`; }
  else if (s) { pl.className = "pill run"; pl.textContent = `${external ? "External · " : ""}${expLabel(s.experiment)} · trial ${s.trial}`; }
  else if (mine) { pl.className = "pill warn"; pl.textContent = `Starting ${exp(r.experiment)?.label ?? ""}…`; }
  else if (pending) { pl.className = "pill warn"; pl.textContent = `Waiting for the SmartPad · ${pending.task}`; }
  else { pl.className = "pill"; pl.textContent = r.exit_code != null ? `Idle (last exit ${r.exit_code})` : "Idle"; }

  // banner
  const bn = $("#banner");
  let msg = "", cls = "banner";
  if (a.ros.demo) { msg = "Demo mode simulates the experiment without connecting to the robot."; cls += " demo"; }
  else if (!a.ros.available) msg = `ROS is not available: ${a.ros.reason} Start and Stop are available. Live edits and robot status require ROS.`;
  if (external) msg = `${exp(s.experiment)?.label ?? s.experiment} is running from a terminal (${s.node}). You can edit live settings here. To stop the experiment, press Ctrl-C in its terminal.`;
  if (s && s.phase === "safety_trip") { msg = "Safety abort. The runaway monitor tripped. The arm is moving to the park pose."; }
  if (s && s.held && s.paused && s.pause_note === "calibrated") { msg = "Calibrated: the force reading was measured at the start pose with nobody touching it. Bring the monkey in, then press Resume to start the first trial."; cls = "banner ok"; }
  if (s && s.held && s.paused && s.pause_note === "calibration_failed") { msg = "Calibration failed: the force reading at the start pose was not steady, or not valid throughout the hold (someone touched the apple, the arm had not settled, or the robot state dropped out). Keep clear of it and press Resume to try again. The log has the reason."; }
  if (s && s.phase === "tare_calibration" && !s.held) { msg = "Calibrating: the arm goes to the start pose and holds still for a few seconds. Keep clear of the apple."; }
  if (s && s.phase === "park_mismatch") { msg = `First move refused: ${s.phase_arg}.`; }
  if (s && s.phase === "early_touch") { msg = "Early touch. The apple moved before the go cue. The trial ends without reward. The arm parks and waits before the next trial."; }
  bn.className = msg ? cls : "banner hidden"; bn.textContent = msg;

  // run info
  const rows = [];
  if (r.experiment) rows.push(["Experiment", expLabel(r.experiment)]);
  if (r.started_at && r.state !== "idle") rows.push(["Elapsed", fmtDur(Date.now() / 1000 - r.started_at)]);
  if (r.params_file) rows.push(["Params", r.params_file.split("/").slice(-2).join("/")]);
  if (a.data_folder) rows.push(["Data", a.data_folder.split("/").slice(-2).join("/")]);
  if (r.log_path) rows.push(["Log file", r.log_path.split("/").slice(-2).join("/")]);
  if (r.state === "idle" && r.exit_code != null) rows.push(["Exit code", r.exit_code]);
  $("#run-info").innerHTML = rows.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("");
  $("#run-card").classList.toggle("hidden", !rows.length);
  renderRewardBar();
  $("#log-path").textContent = r.log_path ? `Full log: ${r.log_path}` : "";

  renderStatus();
}
function fmtDur(sec) {
  sec = Math.max(0, Math.floor(sec));
  const h = Math.floor(sec / 3600), m = Math.floor(sec / 60) % 60, s = sec % 60;
  return h ? `${h}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}` : `${m}:${String(s).padStart(2, "0")}`;
}
// The run bar while a run goes: how long, and the juice given so far (from the run monitor's trials).
function renderRunStats() {
  // The Session view's experiment clock ticks with every status poll.
  document.querySelectorAll(".exp-clock[data-t0]").forEach((c) => {
    const t1 = c.dataset.t1 ? Number(c.dataset.t1) : Date.now() / 1000;
    c.textContent = fmtDur(t1 - Number(c.dataset.t0));
  });
  const a = S.app, el = $("#run-stats"); if (!a || !el) return;
  const r = a.runner, on = r.state !== "idle" && r.started_at;
  if (!on) { el.innerHTML = ""; return; }
  const j = SV.view === "monitor" && sessionKey() !== "reach_map" ? null : SV.juice;
  el.innerHTML = `<span class="k">⏱</span>${fmtDur(Date.now() / 1000 - r.started_at)}` +
    (j && j.state !== "none" ? ` · <span class="k">juice</span>${esc(juiceText(j))}${j.rate ? ` <span class="k">${fmtMl(j.rate)}/h</span>` : ""}` : "");
}
function renderStatus() {
  renderRunStats();
  const s = statusLive();
  $("#st-trial").textContent = s ? s.trial || "–" : "–";
  const phaseName = s ? (s.held && !["park_mismatch", "tare_saved", "tare_not_saved"].includes(s.phase) ? (s.paused ? (s.pause_note ? `paused_${s.pause_note}` : "paused_held") : "stopped") : s.phase) : null;
  const text = s ? ((PHASE_TEXT_BY_EXP[s.experiment] || {})[phaseName] ?? PHASE_TEXT[phaseName] ?? phaseName) : "Not running";
  $("#st-phase").textContent = text;
  $("#st-phase-t").textContent = s ? `${Math.max(0, (Date.now() / 1000 - s.phase_t)).toFixed(0)} s` : "–";

  const key = s ? s.experiment : S.selected;
  const steps = stepsFor(key);
  let cur = s ? s.phase : null;
  if (cur === "timeout" || cur === "safety_trip" || (cur === "response_timeout" && key === "maze")) cur = "goal";
  if (cur === "reach_wrong") cur = "reach";
  if (cur === "cue_off" || cur === "maze_route") cur = "armed";
  if (cur === "dead_end") cur = "maze_branch";
  if (cur === "choice_unrewarded") cur = "choice";
  if (cur === "early_touch" || cur === "response_timeout") cur = "trial_end";
  if (cur === "cue_snap" || cur === "freeze") cur = "trial_end";   // they follow the snap's trial_end
  if (cur === "quiet_end" && key === "restricted_plane") cur = "cue_go";
  let idx = steps.indexOf(cur);
  if (idx < 0 && s) {   // a cue/ack token: keep the last real step highlighted
    const last = [...S.events].reverse().find((e) => steps.includes(e.phase));
    idx = last ? steps.indexOf(last.phase) : -1;
  }
  $("#steps").innerHTML = steps.map((st, i) =>
    `<li class="${!s ? "" : i < idx ? "done" : i === idx ? "now" : ""}">${esc(STEP_LABEL[st] || st)}</li>`).join("");

  renderSmartpadReport(s);

  const pend = s && s.pending ? Object.entries(s.pending) : [];
  const pe = $("#pending");
  if (pend.length) {
    pe.classList.remove("hidden");
    pe.innerHTML = `<strong>Changes queued for trial ${s.trial + 1}</strong> · ` +
      pend.map(([k, v]) => `<code>${esc(k)}</code> = ${esc(JSON.stringify(v))}`).join(", ");
  } else pe.classList.add("hidden");
}
// What the SmartPad app reports it is running with (helpers/smartpad_link.py), against the checklist.
function renderSmartpadReport(s) {
  const box = $("#smartpad-report"), e = exp(s ? s.experiment : S.selected);
  const r = s && s.smartpad;
  if (!r) { box.className = "sp-report"; box.innerHTML = "SmartPad report: shown once the experiment is running."; return; }
  if (!r.received) {
    box.className = "sp-report warn";
    box.innerHTML = `<strong>SmartPad report unavailable.</strong> ${esc(r.reason)}. Trial records show these settings as unavailable.`;
    return;
  }
  const g = r.settings, want = e ? smartpadOf(e.key) : {};
  const num = (v) => parseFloat(String(v));
  const diffs = [];
  if (want["Cartesian stiffness (K diagonal)"] && g.stiffness_profile !== want["Cartesian stiffness (K diagonal)"])
    diffs.push(`stiffness “${g.stiffness_profile}”, checklist says “${want["Cartesian stiffness (K diagonal)"]}”`);
  if (want["Damping ratio (D0)"] && Math.abs(num(g.damping) - num(want["Damping ratio (D0)"])) > 1e-6)
    diffs.push(`damping ${g.damping}, checklist says ${num(want["Damping ratio (D0)"])}`);
  if (want["Null-space (elbow) stiffness"] && Math.abs(num(g.nullspace_stiffness) - num(want["Null-space (elbow) stiffness"])) > 1e-6)
    diffs.push(`elbow ${g.nullspace_stiffness}, checklist says ${num(want["Null-space (elbow) stiffness"])}`);
  const park = { elbow_neg: "Elbow negative", elbow_pos: "Elbow positive" }[g.park];
  if (g.park && want["Park pose"] && !(park && want["Park pose"].startsWith(park)))
    diffs.push(`park ${g.park}, checklist says “${want["Park pose"]}”`);
  box.className = `sp-report ${diffs.length ? "warn" : "ok"}`;
  const how = g.source === "dashboard" ? `, sent by the dashboard${g.task ? ` for ${esc(g.task)}` : ""}`
    : g.source === "smartpad" ? ", chosen on the SmartPad" : "";
  box.innerHTML = `<strong>Reported SmartPad settings</strong> ${esc(g.stiffness_profile)} <code>[${(g.stiffness || []).join(", ")}]</code>, ` +
    `damping ${esc(g.damping)}, elbow ${esc(g.nullspace_stiffness)}${g.park ? `, park ${esc(g.park)}` : ""}${how}` +
    (diffs.length ? `<br><strong>Differs from the checklist:</strong> ${diffs.map(esc).join("; ")}.` : ". These settings match the checklist.");
}
function noteEvent(s) {
  if (!s || s.phase_t === S.lastPhaseT) return;
  S.lastPhaseT = s.phase_t;
  S.events.push({ t: s.phase_t, trial: s.trial, phase: s.phase, arg: s.phase_arg });
  if (S.events.length > 300) S.events.shift();
  const li = document.createElement("li");
  const d = new Date(s.phase_t * 1000);
  li.innerHTML = `<span>${d.toLocaleTimeString([], { hour12: false })}.${String(d.getMilliseconds()).padStart(3, "0")}</span>
    <span class="muted">#${esc(s.trial)}</span>
    <span><span class="ev-tok">${esc(s.phase)}</span>${s.phase_arg != null ? ` <span class="muted">${esc(JSON.stringify(s.phase_arg))}</span>` : ""}</span>`;
  const list = $("#events");
  list.prepend(li);
  while (list.children.length > 200) list.lastChild.remove();
  $("#ev-count").textContent = `(${S.events.length})`;
}

// ---------------------------------------------------------------- hover help
// Every parameter name, group heading and Fixed row carries data-tip="<id>"; the popup content is
// built from the YAML's own documentation (description on the key's line, notes above it).
const TIPS = new Map();
let tipSeq = 0;
function tipId(html) { const id = `t${++tipSeq}`; TIPS.set(id, html); return id; }
function tipBlock(label, text, cls = "") { return text ? `<div class="tip-sec ${cls}"><div class="tip-label">${esc(label)}</div><div class="tip-text">${esc(text)}</div></div>` : ""; }
// YAML notes: prose paragraphs wrap; indented lines (tables, diagrams) keep their columns.
function notesBlock(text) {
  if (!text) return "";
  const lines = text.split("\n").map((l) => l === "" ? `<div class="gap"></div>`
    : `<div class="${/^\s/.test(l) ? "pre" : "prose"}">${esc(l)}</div>`).join("");
  return `<div class="tip-sec"><div class="tip-label">Notes (from the YAML)</div><div class="tip-notes">${lines}</div></div>`;
}
function paramTip(p, groups) {
  const parent = p.name.includes(".") ? p.name.slice(0, p.name.lastIndexOf(".")) : null;
  const pg = parent && groups[parent] && parent !== p.group ? groups[parent] : null;
  const meta = [p.type, `YAML default ${fmtVal(p.default)}`, p.limits ? `range ${p.limits[0]}–${p.limits[1]}` : null,
    p.choices ? `one of ${p.choices.join(" | ")}` : null, p.tier === "live" ? "LIVE: can change while running" : "per-run: locked once started"]
    .filter(Boolean).join(" · ");
  return `<div class="tip-name">${esc(p.name)}</div>` +
    (p.help ? `<div class="tip-desc">${esc(p.help)}</div>` : `<div class="tip-desc muted">No description in the YAML.</div>`) +
    `<div class="tip-meta">${esc(meta)}</div>` +
    (pg && pg.help ? tipBlock(`Block ${parent}`, pg.help) : "") +
    notesBlock(p.notes) +
    tipBlock("Caution", p.caution, "caution") +
    (p.linked && p.linked.length ? tipBlock("Linked", `Editing this also sets ${p.linked.join(", ")}`, "linked") : "");
}
function groupTip(name, g) {
  if (!g) return null;
  return `<div class="tip-name">${esc(name)}</div>` + (g.help ? `<div class="tip-desc">${esc(g.help)}</div>` : "") + notesBlock(g.notes);
}
function rowTip(r, source) {
  return `<div class="tip-name">${esc(r.name)}</div>` + (r.help ? `<div class="tip-desc">${esc(r.help)}</div>` : "") +
    `<div class="tip-meta">${esc(source)}</div>` + notesBlock(r.notes);
}
function showTip(el) {
  const html = TIPS.get(el.dataset.tip); if (!html) return;
  const tip = $("#tip"); tip.innerHTML = html; tip.classList.add("on");
  const r = el.getBoundingClientRect(), w = tip.offsetWidth, h = tip.offsetHeight;
  let x = Math.min(r.left, innerWidth - w - 12), y = r.bottom + 6;
  if (y + h > innerHeight - 8) y = Math.max(8, r.top - h - 6);
  tip.style.left = `${Math.max(8, x)}px`; tip.style.top = `${y}px`;
}
function hideTip() { $("#tip").classList.remove("on"); }
function wireTips() {
  const find = (e) => e.target.closest && e.target.closest("[data-tip]");
  document.addEventListener("mouseover", (e) => { const el = find(e); if (el) showTip(el); });
  document.addEventListener("mouseout", (e) => { const el = find(e); if (el && !el.contains(e.relatedTarget)) hideTip(); });
  document.addEventListener("focusin", (e) => { const el = find(e); if (el) showTip(el); });
  document.addEventListener("focusout", hideTip);
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") hideTip(); });
  addEventListener("scroll", hideTip, true);
}

// ---------------------------------------------------------------- parameters
async function loadParams(key, force = false) {
  if (!S.params[key] || force) {
    try { S.params[key] = await api(`/api/params/${key}`); }
    catch (e) { toast(`Could not load parameters: ${e.message}`, "err"); return; }
  }
  S.renderSig = ""; renderParams();
  if (key === S.selected) renderChecklist();
}
function paramMode() { return isRunningSelected() ? "running" : "idle"; }

function renderParams(force = false) {
  const data = S.params[S.selected]; if (!data) return;
  const mode = paramMode(), s = statusLive();
  const liveVals = mode === "running" && s ? s.live : null, pending = mode === "running" && s ? s.pending : null;
  const layered = data.params.some((p) => p.layer !== "other");      // has a Task view
  const profiled = data.params.some((p) => p.layer === "profile");   // the monkey's profile applies (not Navin's tasks)
  const view = !layered ? "all" : S.pview === "monkey" && !profiled ? "task" : S.pview;
  const sig = JSON.stringify([S.selected, S.tab, view, S.profSig, mode, liveVals, pending, S.paramFilter, reportedStiffness(), data.params.map((p) => [p.value, p.edited, p.saved_live])]);
  if (!force && sig === S.renderSig) return;
  if (!force && $("#params").contains(document.activeElement) && document.activeElement.tagName !== "BUTTON") {
    S.renderDeferred = true; return;           // do not yank an input out from under the cursor
  }
  S.renderSig = sig; S.renderDeferred = false;

  // Hide the paradigm itself (the card's tabs choose it) and parameters of another paradigm -- while a
  // live paradigm switch waits, those of the paradigm coming next, so they can be set before it starts.
  const para = paradigmOf(S.selected, true);
  const shown = data.params.filter((p) => !p.hidden && (!p.paradigm_only || p.paradigm_only.includes(para)));
  const counts = { live: 0, run: 0, task: 0, profile: 0 };
  const isReward = (p) => layered && REWARD_ROWS.includes(p.name);   // the pulses (and gap) on every Task view
  shown.forEach((p) => { counts[p.tier]++; if (p.layer !== "other") counts[p.layer]++; if (isReward(p)) counts.task++; });
  $("#n-live").textContent = counts.live; $("#n-run").textContent = counts.run;
  $("#n-task").textContent = layered ? counts.task : ""; $("#n-monkey").textContent = profiled ? counts.profile : "";
  $("#n-fixed").textContent = data.fixed.reduce((n, sec) => n + sec.rows.length, 0);
  document.querySelectorAll(".tab[data-pview]").forEach((t) => {
    const on = t.dataset.pview === view;
    t.classList.toggle("active", on); t.setAttribute("aria-selected", String(on));
    t.disabled = (!layered && t.dataset.pview !== "all") || (!profiled && t.dataset.pview === "monkey");
    t.title = t.disabled ? (t.dataset.pview === "monkey" ? "The monkey's profile applies to the free-move tasks only: this one keeps its own settings"
                                                          : "See All settings") : "";
  });
  $("#all-tabs").classList.toggle("hidden", view !== "all");
  document.querySelectorAll(".tab[data-tab]").forEach((t) => t.classList.toggle("active", t.dataset.tab === S.tab));
  $("#tab-help").textContent = TAB_HELP[view === "all" ? S.tab : view][mode];
  $("#tab-help").classList.toggle("hidden", view === "task");
  $("#btn-reset-edits").disabled = mode === "running" || !data.params.some((p) => p.edited);
  renderProfileBar(view, layered);

  const f = S.paramFilter.toLowerCase();
  const inView = (p) => view === "all" ? p.tier === S.tab : view === "task" ? p.layer === "task" || isReward(p) : p.layer === "profile";
  const rows = shown.filter((p) => inView(p) && (!f || p.name.toLowerCase().includes(f) || (p.help || "").toLowerCase().includes(f)));
  const root = $("#params"); root.innerHTML = ""; TIPS.clear(); hideTip();
  S.curView = view; root.classList.toggle("compact", view !== "all");
  renderRewardBar();
  const groups = data.groups || {};
  if (view === "monkey") {
    // Grouped by the profile's sections (feel, reach, pacing, reward), in the profile's order.
    const sections = (S.prof && S.prof.layout.sections) || [];
    const order = new Map(sections.flatMap((sec) => sec.fields.map((fl, i) => [fl.name, i])));
    for (const sec of sections) {
      const ps = rows.filter((p) => (p.profile_field || "").startsWith(sec.key + "."))
        .sort((a, b) => (order.get(a.profile_field) ?? 99) - (order.get(b.profile_field) ?? 99));
      if (!ps.length) continue;
      const box = document.createElement("div"); box.className = "group";
      box.innerHTML = `<h3 class="section" title="${esc(sec.help)}">${esc(sec.label)}</h3>`;
      for (const p of ps) box.appendChild(paramRow(p, mode, liveVals, pending, groups));
      root.appendChild(box);
    }
  } else {
    if (view === "task") {          // the valve time is in the run bar; the pulses (and their gap) here
      const ps = REWARD_ROWS.slice(1).map((n) => rows.find((p) => p.name === n)).filter(Boolean);
      const cnt = ps.find((p) => p.name === "reward_pulse.count");
      const count = cnt ? Number(liveVals && cnt.name in liveVals ? liveVals[cnt.name] : cnt.value) : 1;
      if (ps.length) {
        const box = document.createElement("div"); box.className = "group";
        box.innerHTML = `<h3 class="section">Reward</h3>`;
        for (const p of ps) if (p.name !== "reward_pulse.gap_ms" || count > 1) box.appendChild(paramRow(p, mode, liveVals, pending, groups));
        root.appendChild(box);
      }
    }
    const byGroup = new Map();
    // The Task view groups by plain heading, so blocks that share one (two "Pull" blocks) show as one.
    const gkey = (p) => (view === "task" ? GROUP_LABEL[p.group] || p.group : p.group);
    for (const p of rows.filter((x) => !(view === "task" && isReward(x)))) { const k = gkey(p); if (!byGroup.has(k)) byGroup.set(k, []); byGroup.get(k).push(p); }
    for (const [g, ps] of byGroup) {
      const box = document.createElement("div"); box.className = "group";
      const gt = groupTip(g, groups[g]);
      const gdesc = groups[g] && groups[g].help;
      box.innerHTML = view === "task" ? `<h3 class="section">${esc(g)}</h3>`
        : `<h3${gt ? ` data-tip="${tipId(gt)}" tabindex="0"` : ""}>${esc(g)}${gdesc ? `<span class="gdesc"> — ${esc(gdesc)}</span>` : ""}</h3>`;
      if (view === "task" && ps.some((p) => p.name === "maze.turns")) box.appendChild(mazePreview(mode));
      for (const p of ps) box.appendChild(paramRow(p, mode, liveVals, pending, groups));
      root.appendChild(box);
    }
  }
  if (view === "all" && S.tab === "fixed") {
    for (const sec of data.fixed) {
      const rowsF = sec.rows.filter((r) => !f || r.name.toLowerCase().includes(f));
      if (!rowsF.length) continue;
      const box = document.createElement("div"); box.className = "group fixed-section";
      box.innerHTML = `<h3>${esc(sec.title)}</h3><div class="src">${esc(sec.source)}</div>` +
        rowsF.map((r) => `<div class="param"><div class="name" tabindex="0" data-tip="${tipId(rowTip(r, sec.source))}">${esc(r.name)}</div><div class="ro">${esc(fmtVal(r.value))}</div>` +
          (r.help ? `<div class="help">${esc(r.help)}</div>` : "") + `</div>`).join("");
      root.appendChild(box);
    }
  }
  if (!root.children.length) root.innerHTML = `<p class="muted">${view === "task" && !f ? "This task has no additional settings in this view." : `No settings${f ? " match the filter" : ""}.`}</p>`;
}
// The generated maze (maze_gen): drawn on its Task view from the server (helpers/maze_gen.py builds it, so the drawing
// is the maze the node holds the arm to), as the monkey sees it, with New maze (a random seed) and Today's maze.
function mazePreview(mode) {
  const box = document.createElement("div"); box.className = "maze-preview";
  box.innerHTML = `<div class="maze-svg muted small">Drawing the maze…</div><div class="maze-cap small muted"></div>` +
    `<div class="maze-actions"><button class="btn small" data-maze="new">New maze</button>` +
    `<button class="btn small" data-maze="today">Today's maze</button></div>`;
  const when = mode === "running" ? "from the next trial" : "for the next run";
  box.querySelector('[data-maze="new"]').title = `Draw a different maze ${when} (a random maze number)`;
  box.querySelector('[data-maze="today"]').title = `Back to today's maze for this monkey ${when} (maze number 0)`;
  box.querySelector('[data-maze="new"]').onclick = () => setParam("maze.seed", 100000 + Math.floor(Math.random() * 900000));
  box.querySelector('[data-maze="today"]').onclick = () => setParam("maze.seed", 0);
  api(`/api/maze/${S.selected}`).then((m) => {
    const svg = box.querySelector(".maze-svg"), cap = box.querySelector(".maze-cap");
    if (!m.maze) { svg.className = "maze-svg small warn"; svg.textContent = m.error || "No maze"; return; }
    const d = m.maze;
    svg.className = "maze-svg"; svg.innerHTML = mazeSvg(d);
    box.querySelector('[data-maze="today"]').disabled = d.todays;
    cap.textContent = [`Route ${(d.route_len_m * 100).toFixed(0)} cm`, `${d.turns} turn${d.turns === 1 ? "" : "s"}`,
      `${d.forks} fork${d.forks === 1 ? "" : "s"}`, d.radius > 0 ? `corners ${(d.radius * 100).toFixed(1)} cm` : "sharp corners",
      ...((d.rooms || []).length ? ["room at the forks"] : []),
      `maze ${d.seed}${d.todays ? " (today's)" : ""}`].join(" · ") + (m.pending ? " · from the next trial" : "");
  }).catch((e) => { box.querySelector(".maze-svg").textContent = `Could not draw the maze: ${e.message}`; });
  return box;
}
function mazeSvg(d) {
  const m = 0.015, { left, right, depth } = d.area, w = left + right + 2 * m, h = depth + 2 * m;
  const X = (a) => (a + left + m).toFixed(4), Y = (b) => (-b + m).toFixed(4);
  const dots = [];
  for (let a = -Math.floor(left / d.cell + 1e-9) * d.cell; a <= right + 1e-9; a += d.cell)
    for (let b = 0; b >= -depth - 1e-9; b -= d.cell) dots.push(`<circle class="mz-dot" cx="${X(a)}" cy="${Y(b)}" r="0.0012"/>`);
  const edges = d.edges.map((e) => `<polyline class="${e.path ? "mz-dead" : "mz-route"}" points="${e.pts.map(([a, b]) => `${X(a)},${Y(b)}`).join(" ")}"/>`);
  const rooms = (d.rooms || []).map((pts) => `<polygon class="mz-play" points="${pts.map(([a, b]) => `${X(a)},${Y(b)}`).join(" ")}"/>`);
  const nodes = d.nodes.map((n) => {
    const [a, b] = n.p;
    if (n.kind === "start") return `<circle class="mz-start" cx="${X(a)}" cy="${Y(b)}" r="0.005"/><text class="mz-lab" x="${X(a)}" y="${Y(b + 0.009)}">start</text>`;
    if (n.kind === "goal") return `<circle class="mz-goal" cx="${X(a)}" cy="${Y(b)}" r="0.006"/><text class="mz-lab" x="${X(a)}" y="${Y(b - 0.014)}">goal</text>`;
    if (n.kind === "dead_end") return `<circle class="mz-end" cx="${X(a)}" cy="${Y(b)}" r="0.003"/>`;
    return "";
  });
  const bar = `<line class="mz-bar" x1="${X(-left)}" y1="${Y(-depth - m * 0.55)}" x2="${X(-left + 0.05)}" y2="${Y(-depth - m * 0.55)}"/>` +
    `<text class="mz-lab" x="${X(-left + 0.025)}" y="${Y(-depth - m * 0.3)}">5 cm</text>`;
  return `<svg viewBox="0 0 ${w.toFixed(4)} ${h.toFixed(4)}" role="img" aria-label="The maze, as the monkey sees it: the start at the top, the goal and the dead ends">` +
    `<rect class="mz-area" x="${X(-left)}" y="${Y(0)}" width="${(left + right).toFixed(4)}" height="${depth.toFixed(4)}"/>` +
    dots.join("") + rooms.join("") + edges.join("") + nodes.join("") + bar + `</svg>`;
}
function fmtVal(v) { return Array.isArray(v) ? `[${v.join(", ")}]` : typeof v === "object" && v !== null ? JSON.stringify(v) : String(v); }

function paramRow(p, mode, liveVals, pending, groups = {}) {
  const row = document.createElement("div"); row.className = "param";
  const isLiveRunning = p.tier === "live" && mode === "running";
  const locked = (p.tier === "run" && mode === "running") || !!p.read_only;   // read_only: never edited here
  if (locked) row.classList.add("locked");
  const value = isLiveRunning && liveVals && p.name in liveVals ? liveVals[p.name] : p.value;
  const pend = isLiveRunning && pending && p.name in pending;
  // The group heading already carries the prefix; show the rest (full name on hover).
  const short = p.group !== "general" && p.name.startsWith(p.group + ".") ? p.name.slice(p.group.length + 1) : p.name;
  const who = curSubject();
  const offProfile = p.layer === "profile" && hasProfile() && !p.edited && fmtVal(value) !== fmtVal(p.default);
  const compact = S.curView !== "all";     // Task and Monkey views: plain names, no descriptions (the tooltip has them)
  const friendly = compact && p.profile_field;
  const label = friendly ? profileLabel(p.profile_field) : compact && p.label ? p.label : short;
  const profileEdit = p.layer === "profile" && hasProfile();
  const editTitle = p.saved_live ? `Saved for ${who}'s next run of this task. Profile or default value: ${fmtVal(p.default)}.`
    : profileEdit ? `Unsaved edit. ${who}'s profile value is ${fmtVal(p.default)}.` : "Edited for the next run";
  const editLabel = profileEdit && !p.saved_live ? "unsaved edit" : "edited";
  row.innerHTML = `<div class="name" tabindex="0" data-tip="${tipId(paramTip(p, groups))}">${esc(label)}${p.edited ? `<span class="badge edited" title="${esc(editTitle)}">${editLabel}</span>` : ""}${offProfile ? `<span class="badge profile" title="${esc(who)}'s profile value is ${esc(fmtVal(p.default))}. Select Save to profile to keep this edit.">differs from profile</span>` : ""}${p.immediate ? '<span class="badge now" title="Applies from the next move, including within the current trial">next move</span>' : ""}${pend ? `<span class="badge pending">next trial → ${esc(fmtVal(pending[p.name]))}</span>` : ""}</div>`;
  const ctl = document.createElement("div"); ctl.className = "ctl";
  {
    const commit = async (v) => {
      if (isLiveRunning) {
        const r = await act(() => api("/api/live", { name: p.name, value: v }), `${p.name}`);
        if (!r) renderParams(true);        // rejected: put the control back to the real value
      } else {
        const r = await act(() => api(`/api/params/${S.selected}`, { name: p.name, value: v }));
        await loadParams(S.selected, true);
        if (r) toast(`${p.name} = ${fmtVal(r.value)} for the next run` +
                     (p.linked && p.linked.length ? ` (and ${p.linked.length} linked)` : ""), "ok");
      }
    };
    // Task and Monkey views: a rail's -Y / down end is shown and typed as a distance (0.15, not -0.15).
    if (compact && p.name === "free_move.rail_min_m") {
      const raw = commit;
      p = { ...p, limits: p.limits ? [-p.limits[1], -p.limits[0]] : null, step: null };
      buildControl(ctl, p, -Number(value), (v) => raw(-Number(v)), locked);
      if (!locked && !isLiveRunning && p.edited) {
        const rv = document.createElement("button"); rv.className = "revert"; rv.textContent = "↺";
        rv.title = `Back to ${hasProfile() ? `${curSubject()}'s profile` : "the default"} (${fmtVal(-Number(p.default))})`;
        rv.onclick = () => raw(p.default); ctl.appendChild(rv);
      }
      if (p.limits) { const d = document.createElement("span"); d.className = "default"; d.textContent = `${p.limits[0]}–${p.limits[1]}`; ctl.appendChild(d); }
      row.appendChild(ctl);
      if (p.profile_note) { const h = document.createElement("div"); h.className = "help pnote"; h.textContent = `ⓘ ${p.profile_note}`; row.appendChild(h); }
      return row;
    }
    // The felt stiffness can go up to the stiffness the SmartPad app reports running, not the YAML base.
    const rep = isLiveRunning && p.name === "resistance.stiffness_n_per_m" && p.limits ? reportedStiffness() : null;
    if (rep) p = { ...p, limits: [p.limits[0], Math.min(rep, 5000)] };
    buildControl(ctl, p, value, commit, locked);
    if (!locked && !isLiveRunning && p.edited) {
      const rv = document.createElement("button"); rv.className = "revert";
      rv.title = p.layer === "profile" && hasProfile() ? `Back to ${curSubject()}'s profile (${fmtVal(p.default)})` : `Back to the default (${fmtVal(p.default)})`;
      rv.textContent = "↺"; rv.onclick = () => commit(p.default); ctl.appendChild(rv);
    }
    if (p.name === "reward_pulse.pulse_ms" && !locked) {        // roll the reward back (or up) in small steps
      for (const dv of [-REWARD_STEP_MS, REWARD_STEP_MS]) {
        const sb = document.createElement("button"); sb.className = "btn small step";
        sb.textContent = dv < 0 ? `−${REWARD_STEP_MS}` : `+${REWARD_STEP_MS}`;
        sb.title = `${dv < 0 ? "Less" : "More"} juice: ${dv < 0 ? "−" : "+"}${REWARD_STEP_MS} ms valve time${isLiveRunning ? ", from the next trial" : ", for the next run"}`;
        sb.onclick = () => commit(Math.max(p.limits ? p.limits[0] : 10, Number(value) + dv));
        ctl.appendChild(sb);
      }
    }
    if (p.limits) { const d = document.createElement("span"); d.className = "default"; d.textContent = `${p.limits[0]}–${p.limits[1]}`; ctl.appendChild(d); }
  }
  row.appendChild(ctl);
  if (p.help && !compact) { const h = document.createElement("div"); h.className = "help"; h.textContent = p.help; row.appendChild(h); }
  if (p.profile_note) { const h = document.createElement("div"); h.className = "help pnote"; h.textContent = `ⓘ ${p.profile_note}`; row.appendChild(h); }
  if (p.caution && !compact) { const h = document.createElement("div"); h.className = "help caution"; h.textContent = `⚠ ${p.caution}`; row.appendChild(h); }
  if (p.linked && p.linked.length) {
    const h = document.createElement("div"); h.className = "help linked";
    h.textContent = `🔗 This edit also updates ${p.linked.join(", ")}`; row.appendChild(h);
  }
  if (p.name === "move_to_start.target_joint_position" && !locked && !isLiveRunning) row.appendChild(startHeightRow());
  return row;
}

// The run bar's reward: the valve time (and pulses) in effect, mL per reward, -10 / +10 ms, and a popover to set
// it by volume or save it to the monkey's profile. Live while the experiment runs (from the next trial).
function renderRewardBar() {
  const box = $("#reward-bar"), d = S.params[S.selected];
  const par = (n) => d && d.params.find((x) => x.name === n);
  if (!par("reward_pulse.pulse_ms")) { box.className = "rb-reward none"; box.innerHTML = ""; return; }
  if (box.contains(document.activeElement) && document.activeElement.tagName === "INPUT") return;   // typing in the popover
  box.className = "rb-reward";
  const running = isRunningSelected(), s = statusLive();
  const val = (n) => { const q = par(n); if (!q) return undefined; return running && s && s.live && n in s.live ? s.live[n] : q.value; };
  const next = (n) => (running && s && s.pending && n in s.pending ? s.pending[n] : undefined);
  const ms = Number(val("reward_pulse.pulse_ms")), n = Number(val("reward_pulse.count") ?? 1), gap = val("reward_pulse.gap_ms");
  const nx = next("reward_pulse.pulse_ms"), vol = rewardVolume(ms, n, gap);
  const fmt = (m, k) => (k > 1 ? `${k} × ${m} ms` : `${m} ms`);
  const prof = (S.prof && S.prof.profile) || null, who = curSubject(), layered = d.params.some((x) => x.layer === "profile");
  const own = prof && (prof.reward_by_task || {})[S.selected];
  const pv = prof && layered ? { ms: (own && own["reward.pulse_ms"]) ?? prof.values["reward.pulse_ms"], n: (own && own["reward.count"]) ?? prof.values["reward.count"] } : null;
  const off = pv && (Number(pv.ms) !== Number(nx ?? ms) || Number(pv.n) !== n);
  const volTxt = vol.ml == null ? `<span class="muted small" title="${esc(vol.note)}">Volume unavailable</span>`
    : `<span class="ml ${vol.status}" title="${esc(`${vol.status}${vol.note ? `: ${vol.note}` : ""}${S.cal ? ` · calibration ${S.cal.set}` : ""}`)}">≈ ${fmtMl(vol.ml)}${vol.status === "extrapolated" || vol.note ? " ⚠" : ""}</span>`;
  box.innerHTML = `<div class="rb-lab">Reward${running ? " · live" : ""}</div>
    <div class="rw"><span class="big">${esc(fmt(ms, n))}</span>${volTxt}${nx !== undefined ? `<span class="nxt">→ ${esc(nx)} ms next trial</span>` : ""}
      <button class="btn small step" data-d="-${REWARD_STEP_MS}" title="Decrease valve time by ${REWARD_STEP_MS} ms${running ? ", from the next trial" : ", for the next run"}">−${REWARD_STEP_MS}</button>
      <button class="btn small step" data-d="${REWARD_STEP_MS}" title="Increase valve time by ${REWARD_STEP_MS} ms${running ? ", from the next trial" : ", for the next run"}">+${REWARD_STEP_MS}</button>
      <button class="btn small" id="rw-more" title="Set reward volume or save it to the profile">mL…</button></div>
    <div class="rb-sub">${pv ? `${esc(who)}'s profile${own ? ` (this task)` : ""}: ${esc(fmt(pv.ms, pv.n))}${off ? " · differs" : ""}` : layered && who && who !== "test" ? "no profile" : "&nbsp;"}</div>` +
    (S.rewardPop ? `<div class="pop">
      ${S.cal && S.cal.profiles.length ? `<div class="row"><label>Set by volume <input type="number" id="rw-ml" step="0.05" min="0.3" max="5" value="${vol.ml != null ? vol.ml.toFixed(2) : ""}"> mL per reward</label><button class="btn small" id="rw-set">Set</button></div>
        ${vol.note ? `<div class="row warn-text">⚠ ${esc(vol.note)}</div>` : ""}<div class="row muted">Calibration ${esc(S.cal.set)} (±10 %)</div>` : `<div class="row muted">No reward calibration found.</div>`}
      ${off ? `<div class="row"><button class="btn small" id="rw-save">Save to ${esc(who)}'s profile…</button></div>` : ""}
      <div class="row muted">Set the pulse count and gap in the Task tab.</div></div>` : "");
  box.querySelectorAll(".step").forEach((b) => b.onclick = () => setParam("reward_pulse.pulse_ms", Math.max(10, Number(nx ?? ms) + Number(b.dataset.d))));
  $("#rw-more").onclick = () => { S.rewardPop = !S.rewardPop; renderRewardBar(); if (S.rewardPop) $("#rw-ml")?.focus(); };
  const set = $("#rw-set");
  if (set) set.onclick = async () => {
    let w; try { w = await api(`/api/reward/width?ml=${encodeURIComponent($("#rw-ml").value)}&count=${n}`); } catch (e) { toast(e.message, "err"); return; }
    const r = await setParam("reward_pulse.pulse_ms", w.ms);
    if (r) { toast(`${fmtMl(w.ml)} per reward = ${n > 1 ? `${n} × ` : ""}${w.ms} ms${w.status === "extrapolated" ? " (extrapolated)" : ""}`, "ok"); S.rewardPop = false; renderRewardBar(); }
  };
  const sv = $("#rw-save");
  if (sv) sv.onclick = () => { S.rewardPop = false; renderRewardBar(); openSaveDialog(true); };
}

// The start pose from a height above the ground: the floor's reference point (apple bottom or base edge)
// is put there by moving the end effector straight up or down from the current start (kinematics.py).
function startHeightRow() {
  const sh = (S.params[S.selected] || {}).start_height || {};
  const box = document.createElement("div"); box.className = "help start-height";
  if (!sh.available) { box.textContent = `Start height: ${sh.reason || "unavailable"}`; return box; }
  const ref = sh.reference.replace("_", " ");
  box.innerHTML = `Height of the ${esc(ref)} <input type="number" step="0.005" min="${sh.floor_m}" ` +
    `value="${sh.height_m}"> m above the ground <button>Solve</button> ` +
    `<span class="default">now ${sh.height_m.toFixed(3)} m · floor ${Number(sh.floor_m).toFixed(3)} m</span>`;
  const inp = box.querySelector("input");
  box.querySelector("button").onclick = async () => {
    const r = await act(() => api(`/api/start_height/${S.selected}`, { height_m: Number(inp.value) }), "Start pose updated");
    if (r) await loadParams(S.selected, true);
  };
  return box;
}

function buildControl(ctl, p, value, commit, disabled) {
  if (p.type === "bool") {
    const lab = document.createElement("label"); lab.className = "switch";
    lab.innerHTML = `<input type="checkbox" ${value ? "checked" : ""} ${disabled ? "disabled" : ""} aria-label="${esc(p.name)}"><span></span>`;
    lab.querySelector("input").onchange = (e) => commit(e.target.checked);
    ctl.appendChild(lab);
    const t = document.createElement("span"); t.className = "default"; t.textContent = value ? "on" : "off"; ctl.appendChild(t);
    return;
  }
  if (p.choices) {
    const sel = document.createElement("select"); sel.disabled = disabled; sel.setAttribute("aria-label", p.name);
    for (const c of p.choices) { const o = document.createElement("option"); o.value = o.textContent = c; if (c === String(value)) o.selected = true; sel.appendChild(o); }
    sel.onchange = () => commit(sel.value);
    ctl.appendChild(sel); return;
  }
  if (p.name.startsWith("visual_cue.colours.") && Array.isArray(value)) {
    const [r, g, b, w = 0] = value.map(Number);
    const sw = document.createElement("span"); sw.className = "swatch";
    sw.style.background = `rgb(${Math.min(255, r + w)}, ${Math.min(255, g + w)}, ${Math.min(255, b + w)})`;
    sw.title = "Approximate: the ring's white LED is shown as added white";
    const pick = document.createElement("input"); pick.type = "color"; pick.disabled = disabled;
    pick.value = "#" + [r, g, b].map((x) => x.toString(16).padStart(2, "0")).join("");
    pick.onchange = () => { const h = pick.value; commit([1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16)).concat(value.length > 3 ? [w] : [])); };
    ctl.append(sw, pick);
  }
  const numeric = p.type === "int" || p.type === "float";
  // A parameter with a step (live_params.STEPS) gets a slider next to its text box. The slider moves in
  // steps and commits when released; the text box takes any value within the limits.
  if (numeric && p.step && p.limits && !Array.isArray(value)) {
    const sl = document.createElement("input");
    sl.type = "range"; sl.className = "slider"; sl.disabled = disabled; sl.setAttribute("aria-label", `${p.name} slider`);
    sl.min = p.limits[0]; sl.max = p.limits[1]; sl.step = p.step; sl.value = value;
    const box = document.createElement("input");
    box.type = "number"; box.className = "slider-box"; box.disabled = disabled; box.setAttribute("aria-label", p.name);
    box.min = p.limits[0]; box.max = p.limits[1]; box.step = "any"; box.value = String(value);
    sl.oninput = () => { box.value = sl.value; };          // follow while dragging
    sl.onchange = () => commit(sl.value);                   // commit on release
    box.onkeydown = (e) => { if (e.key === "Escape") { box.value = String(value); box.blur(); } };
    box.onchange = () => { sl.value = box.value; commit(box.value); };
    box.onblur = () => { if (S.renderDeferred) setTimeout(() => renderParams(), 0); };
    ctl.append(sl, box);
    return;
  }
  const inp = document.createElement("input");
  inp.type = numeric ? "number" : "text"; inp.disabled = disabled; inp.setAttribute("aria-label", p.name);
  if (numeric) { inp.step = p.type === "int" ? "1" : "any"; if (p.limits) { inp.min = p.limits[0]; inp.max = p.limits[1]; } }
  inp.value = Array.isArray(value) ? `[${value.join(", ")}]` : String(value);
  inp.onkeydown = (e) => { if (e.key === "Escape") { inp.value = Array.isArray(value) ? `[${value.join(", ")}]` : String(value); inp.blur(); } };
  inp.onchange = () => commit(inp.value);
  inp.onblur = () => { if (S.renderDeferred) setTimeout(() => renderParams(), 0); };
  ctl.appendChild(inp);
}

// ---------------------------------------------------------------- the monkey and its profile
// One monkey at a time (the server holds it). Its profile sets the feel, reach, pacing and reward of every
// free-move task; a task's own few settings are its Task view; Save to profile keeps what was tuned today.
function curSubject() { return (S.app && S.app.subject) || ""; }
function hasProfile() { return !!(S.app && S.app.profile); }
function profileLabel(field) {
  for (const sec of (S.prof && S.prof.layout.sections) || []) {
    const f = sec.fields.find((x) => x.name === field);
    if (f) return f.label;
  }
  return field;
}
async function loadProfile() {
  try { S.prof = await api("/api/profile"); } catch (e) { toast(`Could not load the profile: ${e.message}`, "err"); }
  renderMonkey();
}
function renderMonkey() {
  const sel = $("#monkey"), pr = S.prof; if (!pr) return;
  const cur = curSubject();
  const names = new Set(pr.names);
  const opts = cur ? [] : [`<option value="">Choose the monkey…</option>`];   // only until one is chosen
  if (pr.names.length) opts.push(`<optgroup label="Profiles">${pr.names.map((n) => `<option value="${esc(n)}">${esc(n)}</option>`).join("")}</optgroup>`);
  const others = pr.recent.filter((n) => !names.has(n) && n !== "test");
  if (others.length) opts.push(`<optgroup label="No profile yet">${others.map((n) => `<option value="${esc(n)}">${esc(n)}</option>`).join("")}</optgroup>`);
  opts.push(`<option value="test">test (no animal)</option>`, `<option value="__new">New monkey…</option>`);
  if (cur && !names.has(cur) && !others.includes(cur) && cur !== "test") opts.unshift(`<option value="${esc(cur)}">${esc(cur)}</option>`);
  sel.innerHTML = opts.join(""); sel.value = cur;
  sel.disabled = !!(S.app && S.app.runner.state !== "idle");
  sel.title = sel.disabled ? "Fixed while an experiment runs" : "";
  const info = $("#monkey-info");
  const p = pr.profile;
  info.title = "";
  if (!cur) info.textContent = "Select a monkey";
  else if (cur === "test") info.textContent = "Test run uses task defaults";
  else if (p) { info.textContent = `profile v${p.version} · ${p.updated.slice(0, 16)}`;
    info.title = "This profile applies to pre-training tasks, Color Rule, and N-Choice."; }
  else {
    info.innerHTML = `no profile <button class="btn small" id="btn-profile-create" title="Create ${esc(cur)}'s profile from ${esc(exp(S.selected)?.label || "this task")}'s settings">Create</button>`;
    $("#btn-profile-create").onclick = () => createProfileFromTask();
  }
  $("#btn-profile").disabled = !cur || cur === "test";
}
// Changing the monkey with edits made today: say which, and keep or clear them (or don't change).
function editsSummary() {
  const names = (S.app && S.app.session_edited_names) || {};
  return Object.entries(names).map(([k, ns]) => `${exp(k)?.label || k}: ${ns.join(", ")}`);
}
function askAboutEdits(subject) {
  const lines = editsSummary();
  if (!lines.length) return Promise.resolve(false);
  return new Promise((resolve) => {
    const dlg = $("#switch-dlg");
    $("#switch-dlg-subject").textContent = subject;
    $("#switch-dlg-list").innerHTML = lines.map((l) => `<li>${esc(l)}</li>`).join("");
    dlg.onclose = () => resolve(dlg.returnValue === "clear" ? true : dlg.returnValue === "keep" ? false : null);
    dlg.returnValue = ""; dlg.showModal();
  });
}
async function selectSubject(subject) {
  if (!subject) { renderMonkey(); return false; }                   // the placeholder: a run needs a monkey
  if (subject === "__new") {
    const id = (prompt("Enter an ID for the new monkey. Use letters, numbers, underscores, or hyphens.") || "").trim();
    if (!id) { renderMonkey(); return; }
    const clear = await askAboutEdits(id);
    if (clear === null) { renderMonkey(); return; }
    const r = await act(() => api("/api/subject", { subject: id, clear_edits: clear }));
    if (r && !r.profile) await act(() => api("/api/profile/save", { values: {}, note: "created" }), `${id}'s profile created from the defaults`);
    store.set("subject", id);
    return;
  }
  if (subject && subject !== curSubject()) {
    const clear = await askAboutEdits(subject);
    if (clear === null) { renderMonkey(); return false; }           // not changed
    const r = await act(() => api("/api/subject", { subject, clear_edits: clear }), `Monkey: ${subject}${clear ? " (today's edits cleared)" : ""}`);
    if (r) { store.set("subject", subject); SV.histSubject = null; } else renderMonkey();
    return !!r;
  }
  const r = await act(() => api("/api/subject", { subject }), `Monkey: ${subject}`);
  if (r) store.set("subject", subject); else renderMonkey();
}
async function createProfileFromTask() {
  const e = exp(S.selected);
  if (!confirm(`Create ${curSubject()}'s profile from ${e.label}'s current settings?`)) return;
  await act(() => api("/api/profile/save", { exp: S.selected, from_task: true, note: `created from ${e.label}` }), `${curSubject()}'s profile created`);
}
// The bar above the Monkey view: whose profile, and Save to profile.
function renderProfileBar(view, layered) {
  const bar = $("#profile-bar");
  if (view !== "monkey" || !layered) { bar.classList.add("hidden"); return; }
  bar.classList.remove("hidden");
  const cur = curSubject(), e = exp(S.selected);
  if (!cur) { bar.innerHTML = `<span class="grow">Select a monkey to load its profile. ${esc(e.label)} is using task defaults.</span>`; return; }
  if (cur === "test") { bar.innerHTML = `<span class="grow">Test run using ${esc(e.label)} defaults.</span>`; return; }
  if (!hasProfile()) {
    bar.innerHTML = `<span class="grow">${esc(cur)} has no profile. ${esc(e.label)} is using task defaults.</span><button class="btn small" id="pb-create">Create profile</button>`;
    $("#pb-create").onclick = () => createProfileFromTask();
    return;
  }
  bar.innerHTML = `<span class="grow"><strong>${esc(cur)}</strong>'s profile v${S.app.profile.version} for ${esc(e.label)}</span>` +
    `<button class="btn small" id="pb-save" title="Save these settings to ${esc(cur)}'s profile">Save to ${esc(cur)}'s profile…</button>`;
  $("#pb-save").onclick = () => openSaveDialog();
}
async function openSaveDialog(rewardOnly = false) {
  const key = runningKey() === S.selected ? runningKey() : S.selected, e = exp(key);
  let d;
  try { d = await api(`/api/profile/diff?exp=${encodeURIComponent(key)}`); } catch (err) { toast(err.message, "err"); return; }
  if (rewardOnly) d.rows = d.rows.filter((r) => r.reward);
  if (!d.rows.length) { toast(`${e.label} settings already match ${d.subject}'s profile.`, "ok"); return; }
  $("#save-dlg-subject").textContent = d.subject;
  $("#save-dlg-sub").textContent = `These ${e.label} settings differ from the profile. Select the changes to save for future runs. You can save reward settings for this task only.`;
  $("#save-rows").innerHTML = `<tr><th></th><th>Setting</th><th>Profile</th><th>Task value</th><th>Apply to</th></tr>` + d.rows.map((r, i) =>
    `<tr><td><input type="checkbox" id="sv${i}" checked aria-label="Save ${esc(r.label)}"></td><td><label for="sv${i}">${esc(r.label)}</label></td>` +
    `<td class="v">${esc(fmtVal(r.profile))}</td><td class="v">${esc(fmtVal(r.task))}</td><td>` +
    (r.reward ? `<select id="svs${i}" aria-label="Scope"><option value="all"${r.task_only_now ? "" : " selected"}>All tasks using this profile</option><option value="task"${r.task_only_now ? " selected" : ""}>${esc(e.label)} only</option></select>` : "All tasks using this profile") +
    `</td></tr>`).join("");
  $("#save-note").value = "";
  $("#save-form").onsubmit = async (ev) => {
    ev.preventDefault();
    const values = {}, taskOnly = {};
    d.rows.forEach((r, i) => {
      if (!$(`#sv${i}`).checked) return;
      if (r.reward && $(`#svs${i}`).value === "task") taskOnly[r.field] = r.task; else values[r.field] = r.task;
    });
    if (!Object.keys(values).length && !Object.keys(taskOnly).length) { $("#save-dlg").close(); return; }
    $("#save-dlg").close();
    await act(() => api("/api/profile/save", { exp: key, values, task_only: taskOnly, note: $("#save-note").value.trim() }),
              `Saved to ${d.subject}'s profile`);
  };
  $("#save-dlg").showModal();
}
async function openProfileDialog() {
  await loadProfile();
  const pr = S.prof, cur = curSubject(); if (!pr || !cur || cur === "test") return;
  const vals = (pr.profile && pr.profile.values) || {};
  $("#profile-dlg-subject").textContent = cur;
  $("#profile-dlg-sub").textContent = pr.profile
    ? `Version ${pr.profile.version}, saved ${pr.profile.updated}. Profile changes apply the next time you start a task that uses profiles.`
    : "These are the task defaults. Save to create the profile.";
  $("#profile-fields").innerHTML = pr.layout.sections.map((sec) => `<fieldset><legend>${esc(sec.label)}</legend><p class="pf-help">${esc(sec.help)}</p>` +
    sec.fields.map((f) => {
      const v = vals[f.name], id = `pf-${f.name.replace(".", "-")}`;
      const ctl = typeof v === "boolean"
        ? `<input type="checkbox" id="${id}" data-field="${esc(f.name)}" ${v ? "checked" : ""}>`
        : `<input type="number" id="${id}" data-field="${esc(f.name)}" step="any" value="${esc(v ?? "")}"${f.limits.length ? ` min="${f.limits[0]}" max="${f.limits[1]}"` : ""}>`;
      return `<div class="pf"><label for="${id}">${esc(f.label)}</label>${ctl}<div class="pf-sub">${esc(f.help)}${f.limits.length ? ` (${f.limits[0]}–${f.limits[1]})` : ""}</div></div>`;
    }).join("") + `</fieldset>`).join("");
  document.querySelectorAll("#profile-fields [data-field]").forEach((inp) => inp.oninput = inp.onchange = () => {
    const v = vals[inp.dataset.field];
    const now = inp.type === "checkbox" ? inp.checked : Number(inp.value);
    inp.closest(".pf").classList.toggle("changed", inp.type === "checkbox" ? now !== v : Number(v) !== now);
  });
  const byTask = (pr.profile && pr.profile.reward_by_task) || {};
  const bt = Object.entries(byTask);
  $("#profile-by-task").innerHTML = bt.length ? `<div class="by-task"><strong>Task-specific rewards</strong><ul>` + bt.map(([t, d]) =>
    `<li>${esc(exp(t)?.label || t)}: ${Object.entries(d).map(([n, v]) => `${esc(profileLabel(n))} ${esc(fmtVal(v))}`).join(", ")} ` +
    `<button type="button" class="btn small" data-clear="${esc(t)}">Restore profile reward</button></li>`).join("") + `</ul></div>` : "";
  document.querySelectorAll("#profile-by-task [data-clear]").forEach((b) => b.onclick = async () => {
    const t = b.dataset.clear;
    await act(() => api("/api/profile/save", { exp: t, task_only: Object.fromEntries(Object.keys(byTask[t]).map((n) => [n, null])),
                                                note: `${exp(t)?.label || t}: back to the profile's reward` }), "Saved");
    openProfileDialog();
  });
  $("#profile-changes").innerHTML = pr.changes.length ? pr.changes.map((c) => {
    const parts = Object.entries(c.changes || {}).map(([n, [a, b]]) => `${profileLabel(n)} ${fmtVal(a)} → ${fmtVal(b)}`);
    for (const [t, ch] of Object.entries(c.reward_by_task || {}))
      parts.push(...Object.entries(ch).map(([n, [a, b]]) => `${exp(t)?.label || t}: ${profileLabel(n)} ${a == null ? "profile's" : fmtVal(a)} → ${b == null ? "profile's" : fmtVal(b)}`));
    return `<li><strong>v${c.version}</strong> ${esc(c.time)}, from ${esc(c.by)}${c.note ? ` (${esc(c.note)})` : ""}: ${esc(parts.join("; ") || "created")}</li>`;
  }).join("") : `<li class="muted">No changes yet.</li>`;
  $("#profile-note").value = "";
  $("#profile-form").onsubmit = async (ev) => {
    ev.preventDefault();
    const values = {};
    document.querySelectorAll("#profile-fields [data-field]").forEach((inp) => {
      const v = vals[inp.dataset.field], now = inp.type === "checkbox" ? inp.checked : Number(inp.value);
      if (inp.type === "checkbox" ? now !== v : Number(v) !== now) values[inp.dataset.field] = now;
    });
    if (!Object.keys(values).length && pr.profile) { $("#profile-dlg").close(); return; }
    const r = await act(() => api("/api/profile/save", { values, note: $("#profile-note").value.trim() }), `${cur}'s profile saved`);
    if (r) $("#profile-dlg").close();
  };
  $("#profile-dlg").showModal();
}

// ---------------------------------------------------------------- log
function levelShown(l) {
  if (S.logLevel === "all") return true;
  if (S.logLevel === "warn") return l === "warn" || l === "error";
  if (S.logLevel === "error") return l === "error";
  if (S.logLevel === "gui") return l === "gui" || l === "cmd";
  return true;
}
function logEl(e) {
  const div = document.createElement("div");
  div.className = `l ${e.level}`;
  const d = new Date(e.t * 1000);
  let text = esc(e.text);
  if (S.logFilter) {
    const re = new RegExp(S.logFilter.replace(/[.*+?^${}()|[\]\\]/g, "\\$&"), "gi");
    text = text.replace(re, (m) => `<mark>${m}</mark>`);
  }
  div.innerHTML = `<span class="ts">${d.toLocaleTimeString([], { hour12: false })}</span>${text}`;
  return div;
}
function logMatches(e) { return levelShown(e.level) && (!S.logFilter || e.text.toLowerCase().includes(S.logFilter.toLowerCase())); }
function logStrip(e) {
  const last = $("#log-last"); if (!last) return;
  last.className = `log-last ${e.level}`;
  last.textContent = `${new Date(e.t * 1000).toLocaleTimeString([], { hour12: false })}  ${e.text}`;
  if ((e.level === "warn" || e.level === "error") && $("#log-drawer").classList.contains("hidden")) {
    S.warnCount++;
  }
  const w = $("#log-warns"); w.textContent = `Warnings ${S.warnCount}`; w.classList.toggle("has", S.warnCount > 0);
}
function openLog(open = true, level = null) {
  const d = $("#log-drawer");
  d.classList.toggle("hidden", !open);
  $("#log-toggle").textContent = open ? "Close log ▾" : "Open log ▴";
  if (level) document.querySelector(`#log-levels button[data-level="${level}"]`)?.click();
  if (open) { S.warnCount = 0; $("#log-warns").textContent = "Warnings 0"; $("#log-warns").classList.remove("has"); const b = $("#log"); b.scrollTop = b.scrollHeight; }
}
function appendLog(e) {
  if (e.seq <= S.lastSeq) return;
  S.lastSeq = e.seq;
  S.logs.push(e); if (S.logs.length > 5000) S.logs.shift();
  logStrip(e);
  if (!logMatches(e)) return;
  const box = $("#log");
  box.appendChild(logEl(e));
  while (box.children.length > 3000) box.firstChild.remove();
  if ($("#log-follow").checked) box.scrollTop = box.scrollHeight;
}
function rerenderLog() {
  const box = $("#log"); box.innerHTML = "";
  const frag = document.createDocumentFragment();
  S.logs.filter(logMatches).slice(-3000).forEach((e) => frag.appendChild(logEl(e)));
  box.appendChild(frag);
  if ($("#log-follow").checked) box.scrollTop = box.scrollHeight;
}

// ---------------------------------------------------------------- the live view card
// The same drawing as /live.html (live_view.js), in the trial card (shown while a run goes), open unless folded
// with its heading (remembered). Made when first shown; fed by the event stream's "live" messages (15 Hz),
// or polled with ?nostream.
const LV = { view: null, version: null, poll: null };
async function liveLoad() {
  if (!LV.view) return;
  try {
    const m = await api("/api/live_view");
    LV.view.setGeometry(m.geometry); LV.version = m.geometry ? m.geometry.version : null;
    LV.view.setLive(m.live);
    $("#live-sub").textContent = m.geometry ? "Live position and trial bounds" : "No experiment running";
  } catch { /* the next message retries */ }
}
function liveShown() { return $("#live-card").open && !$("#arm-card").classList.contains("hidden"); }
function onLive(l) {
  if (!LV.view || !liveShown()) return;
  if ((l.version ?? null) !== LV.version || (l.experiment && !LV.view.geom) || (!l.experiment && LV.view.geom)) liveLoad();
  else LV.view.setLive(l);
}
function liveToggled(remember = true) {
  if (remember) store.set("liveOpen", $("#live-card").open);
  const open = liveShown();
  if (open && !LV.view) LV.view = new LiveView({ front: $("#cv-front"), top: $("#cv-top") }, $("#live-status"));
  if (open) liveLoad();
  clearInterval(LV.poll); LV.poll = null;
  if (open && new URLSearchParams(location.search).has("nostream")) LV.poll = setInterval(liveLoad, 500);
}

// ---------------------------------------------------------------- wiring
function onState(a) {
  const prevKey = runningKey();
  const wasIdle = !S.app || S.app.runner.state === "idle";
  const editsChanged = JSON.stringify([S.app?.edited_names, S.app?.session_edited_names]) !==
    JSON.stringify([a.edited_names, a.session_edited_names]);
  S.app = a;
  noteEvent(statusLive());
  const psig = `${a.subject}|${a.profile ? a.profile.version : ""}`;
  if (psig !== S.profSig || wasIdle !== (a.runner.state === "idle")) {   // the monkey, its profile, or a run starting / ending
    const changed = psig !== S.profSig;
    S.profSig = psig;
    if (changed) { S.params = {}; loadProfile(); loadParams(S.selected, true).then(() => { renderExperiments(); }); refreshSession(true); }
    else { renderMonkey(); if (a.runner.state === "idle") { S.params = {}; loadParams(S.selected, true); } }
  } else if (editsChanged) {
    loadParams(S.selected, true);
  }
  const key = runningKey();
  // When an experiment starts (here or in a terminal), show it: its Live tab is what you need.
  if (key && key !== prevKey && key !== S.selected) { select(key); return; }
  renderControls();
  sessionOnState();
  if (!key && a.smartpad_sending?.key !== S.selected && Date.now() - (S.selectPosted || 0) > 5000) postSelected();
  if (checklistSig() !== S.checklistSig) renderChecklist();
  // The paradigm tabs follow a live switch (the rails): re-render when the running or waiting one changes.
  const para = key ? JSON.stringify(runningParadigm(key)) : null;
  if (key !== prevKey || para !== S.paradigmSig || editsChanged) renderExperiments();
  S.paradigmSig = para;
  renderParams();
}
function connect() {
  // ?nostream: poll instead of streaming -- for a proxy that breaks Server-Sent Events, and for
  // headless screenshots (an open stream never lets a headless browser go idle).
  if (new URLSearchParams(location.search).has("nostream")) {
    setInterval(async () => {
      try { onState(await api("/api/state")); (await api("/api/logs")).forEach(appendLog); } catch { /* retry */ }
    }, 1000);
    return;
  }
  const es = new EventSource("/api/events");
  es.onopen = () => { if (S.app) renderControls(); };
  es.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === "log") appendLog(m.data);
    else if (m.type === "state") onState(m.data);
    else if (m.type === "live") onLive(m.data);
  };
  es.onerror = () => { $("#pill-run").className = "pill err"; $("#pill-run").textContent = "Dashboard disconnected"; };
}

// ---------------------------------------------------------------- the session card
// Run monitor (mock-up D): this run's trials.csv as it grows, or the last run between runs.
// Today vs recent (mock-up E): the selected experiment's key settings across the subject's last sessions
// (sessions.csv), today's values beside them, and the last session at a glance.
const OUTCOME_CLASS = {
  reach: "success", choice: "success", snap: "success", goal: "success", session_end: "success", forage_done: "success",
  probe_end: "none",
  choice_unrewarded: "unrewarded", reach_wrong: "wrong",
  response_timeout: "none", timeout: "none", early_touch: "early",
  go_cue_failed: "abort", safety_trip: "abort", smartpad_mismatch: "abort", stop_requested: "abort", paused: "abort",
};
const OUTCOME_LABEL = { success: "Correct / done", unrewarded: "Chose, not paid", wrong: "Wrong direction",
  none: "No response", early: "Early touch", abort: "Aborted (safety)", stop: "Stopped or paused" };
const SV = { view: null, userView: false, data: null, hist: null, lastTrial: null, lastFetch: 0, busy: false };

function sessionKey() { return runningKey() || S.selected; }
function pct(n, d) { return d ? `${Math.round(100 * n / d)}%` : "–"; }
const num = (v) => (v === "" || v == null ? NaN : Number(v));

function chooseSessionView() {
  // Run while a run goes, and after it ends (SV.ranKey) until another task or tab is chosen; else history.
  if (!SV.userView) SV.view = runningKey() || SV.ranKey === sessionKey() || sessionKey() === "reach_map" ? "monitor" : "history";
  document.querySelectorAll(".session-card .tab").forEach((t) => {
    const on = t.dataset.view === SV.view;
    t.classList.toggle("active", on); t.setAttribute("aria-selected", String(on));
  });
}

async function refreshSession(force = false) {
  chooseSessionView();
  const key = sessionKey();
  if (!key || SV.busy) return;
  const now = Date.now();
  if (!force && now - SV.lastFetch < 1500) return;
  SV.busy = true; SV.lastFetch = now;
  try {
    const rk = runningKey();
    if (rk && !(SV.view === "monitor" && key !== "reach_map")) SV.data = await api(`/api/run/trials?exp=${encodeURIComponent(rk)}`);
    if (SV.view === "monitor" && key === "reach_map") SV.map = await api("/api/reach_map");
    else if (SV.view === "monitor") SV.data = await api(`/api/run/trials?exp=${encodeURIComponent(key)}`);
    else {
      const hist = await api(`/api/history?exp=${encodeURIComponent(key)}&subject=${encodeURIComponent(histSubject())}`);
      if (!force && JSON.stringify(hist) === JSON.stringify(SV.hist)) return;
      SV.hist = hist;
    }
  } catch (e) { /* shown as empty */ }
  finally { SV.busy = false; }
  SV.juice = runningKey() && SV.data ? juiceOf(SV.data) : null;
  renderRunStats();
  renderSession();
}

// Called on every status update: refetch the trials when a trial ends.
function sessionOnState() {
  const s = statusLive(), rk = runningKey();
  if (rk !== SV.runKey) {                  // a run started or ended: back to the default view, which is Run
    if (rk || SV.runKey) SV.userView = false;
    if (SV.runKey && !rk) SV.ranKey = SV.runKey;
    SV.runKey = rk;
  }
  const t = s ? `${s.experiment}:${s.trial}:${["trial_end", "recover_start"].includes(s.phase)}` : null;
  const viewWas = SV.view;
  chooseSessionView();
  if (t !== SV.lastTrial || SV.view !== viewWas) {
    SV.lastTrial = t; refreshSession(true);
    setTimeout(() => refreshSession(true), 2500);   // again once the finished trial's row is written
  }
  // While a run goes, keep its progress current (a trial's row is written as it ends).
  else if (rk && Date.now() - SV.lastFetch > 4000) refreshSession(true);
  else if (!rk && SV.view === "history" && Date.now() - SV.lastFetch > 5000 &&
           document.activeElement?.id !== "hist-subject") refreshSession();
}

function renderSession() {
  if (SV.view === "monitor" && sessionKey() === "reach_map") renderReachMap();
  else if (SV.view === "monitor") renderMonitor(); else renderHistory();
}

// ---------------------------------------------------------------- the Reach Map view
// Where the hand went (frontal plane, as the monkey sees it: right is +Y), each movement's farthest point,
// the comfortable-reach outline (the percentile per direction) and the farthest one, the box (the arm's
// limit), the horizontal tasks' rail height; then the four profile values, now vs this map, to save.
const REACH_DIRS = [["reach.left_m", "Left", ""], ["reach.right_m", "Right", ""],
                    ["reach.down_m", "Down", "on the vertical rail"], ["reach.up_m", "Up", "on the vertical rail"]];
function cm(v) { return v == null ? "–" : `${(v * 100).toFixed(1)} cm`; }
function reachSvg(d) {
  const box = d.box || [-0.2, 0.2, -0.1, 0.1], pad = 0.025;
  const x0 = Math.min(box[0], -0.05) - pad, x1 = Math.max(box[1], 0.05) + pad;
  const y0 = Math.min(box[2], -0.05) - pad, y1 = Math.max(box[3], d.horizontal_dz || 0, 0.05) + pad;
  const W = 600, sc = W / (x1 - x0), H = Math.round((y1 - y0) * sc);
  const X = (a) => ((a - x0) * sc).toFixed(1), Y = (b) => ((y1 - b) * sc).toFixed(1);
  const poly = (key) => {
    const rows = d.rows; if (rows.some((r) => r[key] == null)) {
      return rows.map((r, i) => { const n = rows[(i + 1) % rows.length]; if (r[key] == null || n[key] == null) return "";
        const p = [r, n].map((q) => [q[key] * Math.cos(q.deg * Math.PI / 180), q[key] * Math.sin(q.deg * Math.PI / 180)]);
        return `M${X(p[0][0])},${Y(p[0][1])}L${X(p[1][0])},${Y(p[1][1])}`; }).join("");
    }
    return rows.map((r, i) => `${i ? "L" : "M"}${X(r[key] * Math.cos(r.deg * Math.PI / 180))},${Y(r[key] * Math.sin(r.deg * Math.PI / 180))}`).join("") + "Z";
  };
  const pr = d.proposal, cur = d.profile_reach, dz = d.horizontal_dz || 0;
  // All four at the map's start: left and right are measured there (5 cm below the horizontal rail).
  const at = { "reach.left_m": (v) => [-v, 0], "reach.right_m": (v) => [v, 0], "reach.down_m": (v) => [0, -v], "reach.up_m": (v) => [0, v] };
  const marks = (vals, cls) => Object.entries(at).map(([k, f]) => vals && vals[k] != null ? (([a, b]) => `<circle class="${cls}" cx="${X(a)}" cy="${Y(b)}" r="5"/>`)(f(vals[k])) : "").join("");
  const propVals = Object.fromEntries(Object.entries(pr).map(([k, v]) => [k, v.value]));
  return `<svg class="reach-svg" viewBox="0 0 ${W} ${H}" role="img" aria-label="Reach map showing the arm trajectory and reach by direction">
    <rect class="rm-box" x="${X(box[0])}" y="${Y(box[3])}" width="${((box[1] - box[0]) * sc).toFixed(1)}" height="${((box[3] - box[2]) * sc).toFixed(1)}"/>
    <line class="rm-rail" x1="${X(x0)}" x2="${X(x1)}" y1="${Y(dz)}" y2="${Y(dz)}"/><text class="rm-label" x="${X(x0) * 1 + 4}" y="${Y(dz) - 4}">horizontal tasks' rail</text>
    <line class="rm-rail" x1="${X(0)}" x2="${X(0)}" y1="${Y(y1)}" y2="${Y(y0)}"/>
    <g class="rm-pts">${d.points.map(([a, b]) => `<circle cx="${X(a)}" cy="${Y(b)}" r="1.2"/>`).join("")}</g>
    <g class="rm-reach">${d.reaches.map(([a, b]) => `<circle cx="${X(a)}" cy="${Y(b)}" r="2.6"/>`).join("")}</g>
    <path class="rm-far" d="${poly("farthest_m")}"/><path class="rm-comf" d="${poly("comfortable_m")}"/>
    ${d.rows.filter((r) => r.arm_limited).map((r) => `<circle class="rm-limited" cx="${X(r.comfortable_m * Math.cos(r.deg * Math.PI / 180))}" cy="${Y(r.comfortable_m * Math.sin(r.deg * Math.PI / 180))}" r="6"/>`).join("")}
    ${marks(cur, "rm-cur")}${marks(propVals, "rm-prop")}
    <path class="rm-start" d="M${X(-0.006)},${Y(0)}H${X(0.006)}M${X(0)},${Y(-0.006)}V${Y(0.006)}"/>
    <text class="rm-label" x="${W - 4}" y="${H - 6}" text-anchor="end">Box marks the workspace limit. +Y is to the subject’s right.</text>
  </svg>`;
}
function renderReachMap() {
  const box = $("#session-view"), d = SV.map;
  $("#session-sub").textContent = d && d.run ? `${d.running ? "running" : "last run"}: ${d.run}${d.run_subject ? ` · ${d.run_subject}` : ""}` : "";
  if (d && d.running && (!d.run || !d.n_movements)) {
    box.innerHTML = `<p class="empty">Waiting for the first recorded movements from ${esc(d.run_subject || d.subject || "this session")}.</p>`;
    return;
  }
  if (!d || !d.run) { box.innerHTML = `<p class="empty">Start Reach Map to record movements.</p>`; return; }
  const enough = d.rows.filter((r) => r.comfortable_m != null).length;
  const tiles = [["Monkey", esc(d.run_subject || "?")], ["Movements", d.n_movements], ["Mapped", `${d.minutes} <small>min</small>`],
                 ["Directions", `${enough}/${d.sectors} <small>with ≥5 movements</small>`]];
  const who = d.subject, mine = !!d.run_subject && d.run_subject === who, canSave = who && who !== "test" && mine;
  const saveWhy = !who || who === "test" ? "Select a monkey to save the map" : !d.run_subject ? "This recording has no subject ID"
    : !mine ? `Select ${d.run_subject} to save these reach values` : "";
  const rows = REACH_DIRS.map(([k, label, where], i) => {
    const p = d.proposal[k], now = d.profile_reach ? d.profile_reach[k] : null;
    const usable = p.value != null;
    const note = !usable ? p.why : p.arm_limited ? "Reach limited by the workspace boundary" : p.why || where;
    return `<tr><td><input type="checkbox" id="rmv${i}" ${usable && !p.arm_limited ? "checked" : ""} ${usable && canSave ? "" : "disabled"} aria-label="Save ${label}"></td>
      <td><label for="rmv${i}">${label}</label></td><td class="v">${cm(now)}</td><td class="v"><strong>${cm(p.value)}</strong></td>
      <td class="small ${p.arm_limited ? "warn" : "muted"}">${esc(note)}</td></tr>`;
  }).join("");
  box.innerHTML = `<div class="tiles">${tiles.map(([k, v]) => `<div class="tile"><div class="k">${k}</div><div class="v">${v}</div></div>`).join("")}</div>
    ${reachSvg(d)}
    <div class="rm-legend small"><span class="lg comf"></span>comfortable reach (${d.percentile}th percentile by direction)
      <span class="lg far"></span>farthest <span class="lg reach"></span>farthest point of each movement
      <span class="lg prop"></span>proposed reach <span class="lg cur"></span>current profile</div>
    <table class="save-rows rm-table"><tr><th></th><th>Reach</th><th>Current profile</th><th>Proposed reach</th><th></th></tr>${rows}</table>
    <div class="row-actions"><button class="btn small" id="rm-save" ${canSave ? "" : "disabled"}>${canSave ? `Save selected values to ${esc(who)}'s profile` : esc(saveWhy)}</button>
      <span class="muted small">Horizontal rail height relative to the map start: ${(d.horizontal_dz * 100).toFixed(1)} cm (${esc(d.horizontal_dz_how)}).</span></div>
    <details class="rm-sectors"><summary class="small">Reach by direction</summary><table class="save-rows"><tr><th>Direction</th><th>Movements</th><th>Comfortable</th><th>Farthest</th><th>Box</th></tr>
      ${d.rows.map((r) => `<tr><td>${esc(r.name)}</td><td>${r.n}</td><td class="v">${cm(r.comfortable_m)}${r.arm_limited ? " ⚠" : ""}</td><td class="v">${cm(r.farthest_m)}</td><td class="v">${cm(r.wall_m)}</td></tr>`).join("")}</table></details>`;
  const b = $("#rm-save");
  if (b) b.onclick = async () => {
    const values = {};
    REACH_DIRS.forEach(([k], i) => { if ($(`#rmv${i}`).checked) values[k] = d.proposal[k].value; });
    if (!Object.keys(values).length) { toast("Select at least one direction.", "err"); return; }
    if (!confirm(`Save ${Object.entries(values).map(([k, v]) => `${k.slice(6, -2)} ${cm(v)}`).join(", ")} to ${who}'s reach? The rail tasks use these values in future runs.`)) return;
    await act(() => api("/api/profile/save", { exp: "reach_map", values, reach_map_run: d.run, note: `Reach Map ${d.run}` }), `Saved to ${who}'s reach`);
    refreshSession(true);
  };
}

// Juice: each reward commanded, through the valve calibration (juice.js: unknown, subtotal or total).
function juiceOf(d) { return juiceTotal(d, S.cal, Date.now() / 1000); }
// Operator stops stay in the trial strip but are excluded from performance metrics.
const SESSION_TASKS = ["free_move", "restricted_move_horizontal", "restricted_move_vertical", "reach_map"];
const LAST_N = 20;
const isOperatorStop = (r) => r.outcome === "stop_requested" || r.outcome === "paused";
// A Foraging probe: nothing to complete or reward (run_summary._is_probe). Older rows have no probe column.
const isProbe = (r) => String(r.probe) === "1" || r.outcome === "probe_end";
const median = (xs) => { const v = xs.filter(Number.isFinite).sort((a, b) => a - b); if (!v.length) return NaN;
  const m = v.length >> 1; return v.length % 2 ? v[m] : (v[m - 1] + v[m]) / 2; };
const fmtS = (x) => (Number.isFinite(x) ? (x >= 100 ? `${Math.round(x)} s` : `${x.toFixed(1)} s`) : "–");
function paradigmLabel(key, value) {
  // trials.csv may hold the tab's key or a plain name for it (the Color Rule's "no rail", Foraging's "plane")
  const v = String(value ?? "").toLowerCase();
  const pr = (exp(key)?.paradigms || []).find((x) => x.key === String(value) || x.label.toLowerCase() === v);
  return pr ? pr.label : String(value || "");
}
function renderMonitor() {
  const box = $("#session-view"), d = SV.data, key = (d && d.experiment) || sessionKey();
  const all = (d && d.rows) || [];
  $("#session-sub").textContent = d && d.run ? `${d.running ? "running" : "last run"}: ${d.run}` : "";
  if (!all.length) {
    box.innerHTML = `<p class="empty">No trials yet${d && d.run ? " in this run" : ` for ${esc(exp(sessionKey())?.label || "")}`}.</p>`;
    return;
  }
  if (!d.running && d.summary) { renderRunSummary(d, key, all); return; }
  const rows = all.filter((r) => !isOperatorStop(r) && !isProbe(r));   // the monkey's trials, as the run summary counts them
  const probes = all.filter((r) => !isOperatorStop(r) && isProbe(r)).length;
  const last = all[all.length - 1], session = SESSION_TASKS.includes(key);
  const recent = rows.slice(-LAST_N);
  const rewarded = recent.filter((r) => num(r.n_rewards) > 0).length;
  const juice = juiceOf(d);
  const latency = median(rows.slice(-10).map((r) => num(r.outcome_latency_s)));
  const misses = rows.filter((r) => ["response_timeout", "timeout", "early_touch"].includes(r.outcome)).length;
  // The experiment clock: from the run's first trial (not Start: the pre-task calibration and bringing the
  // monkey in come before it), ticking while the run goes (renderRunStats), else to its last trial's end.
  const t0 = num(all[0].t_start), tEnd = d.running ? NaN : num(last.t_end);
  const clock = Number.isFinite(t0)
    ? `<span class="exp-clock" data-t0="${t0}"${d.running ? "" : ` data-t1="${Number.isFinite(tEnd) ? tEnd : t0}"`}>${
      fmtDur((d.running ? Date.now() / 1000 : (Number.isFinite(tEnd) ? tEnd : t0)) - t0)}</span>` : "–";
  const row1 = [
    ["Experiment time", clock, "", "Since the first trial started (a finished run: its first trial to its last)"],
    [session ? "Sessions" : "Trials", rows.length, "", probes ? `Not counting ${probes} probe${probes === 1 ? "" : "s"}` : ""],
    session ? ["Rewards", rows.reduce((sum, r) => sum + (num(r.n_rewards) || 0), 0)]
            : ["Rewarded · last 20", recent.length ? `${rewarded}/${recent.length}` : "–"],
    ["Juice", esc(juiceText(juice)) || "–", "", juiceText(juice, true)],
    [session ? "Session length" : "Time to outcome", fmtS(latency), "", "Median of the last 10, from go cue to outcome"],
    ["Misses", misses, misses ? "warn" : "", "No response or early touch"],
  ];
  const row2 = [];
  if (key === "n_choice") {
    if (last.n_options || last.paradigm) row2.push(["Options", esc(last.n_options || last.paradigm)]);
  } else if (key.startsWith("restricted_move_")) {
    row2.push(["Rail", esc(exp(key)?.variant || "–")]);
  } else if (last.paradigm) row2.push(["Mode", esc(paradigmLabel(key, last.paradigm))]);
  if (key === "move_horizontal" || key === "move_vertical" || key === "move_rails") {
    // Rails (switchable): the rail of the last trial, and the side bias on that rail only.
    const rail = key === "move_rails" ? (last.rail || "horizontal") : key === "move_horizontal" ? "horizontal" : "vertical";
    const end = rail === "horizontal" ? "left" : "up";
    if (key === "move_rails") row2.push(["Rail", rail === "horizontal" ? "Horizontal" : "Vertical"]);
    const reaches = rows.filter((r) => r.chosen_end && (key !== "move_rails" || r.rail === rail)).slice(-LAST_N);
    row2.push([`${end === "left" ? "Left" : "Up"} reaches · last 20`, pct(reaches.filter((r) => r.chosen_end === end).length, reaches.length)]);
    if (last.paradigm === "cued" || last.paradigm === "retry") {
      // The first end reached is the choice in both cued modes (can correct: before any correction).
      const cued = rows.filter((r) => r.paradigm === last.paradigm && ["0", "1"].includes(String(r.first_correct))).slice(-LAST_N);
      row2.push(["First choice correct · last 20", pct(cued.filter((r) => String(r.first_correct) === "1").length, cued.length)]);
    }
  } else if (key === "colour_rule") {
    row2.push(["Block", esc(last.block || "–")]);
    if (last.mapping) row2.push(["Mapping", esc(last.mapping)]);
    const accuracy = num(last.window_pct);
    row2.push(["Criterion window", Number.isFinite(accuracy) ? `${Math.round(accuracy)}%` : "–"]);
  } else if (key === "n_choice") {
    const choices = rows.filter((r) => ["0", "1"].includes(String(r.chose_best))).slice(-LAST_N);
    row2.push(["Chose best · last 20", pct(choices.filter((r) => String(r.chose_best) === "1").length, choices.length)]);
  } else if (key === "forage") {
    const searched = rows.filter((r) => ["0", "1"].includes(String(r.all_found)));
    const lastS = searched[searched.length - 1];
    row2.push(["Zones found · last trial", lastS ? `${lastS.n_found}/${lastS.n_zones}` : "–"]);
    row2.push(["Time to all · last 5", fmtS(median(searched.slice(-5).map((r) => num(r.t_all_s))))]);
    row2.push(["Warm-zone cue", last.warm_brightness === "" || last.warm_brightness == null ? "–"
      : num(last.warm_brightness) > 0 ? `${Math.round(100 * num(last.warm_brightness))}%` : "off"]);
  } else if (key === "chained_reach") {
    // The two things to watch: getting round the corner, and taking the cued way there. The tab as now only:
    // Felt L cannot fail, so trials from it would inflate the figures after a switch to Felt T or Free.
    const tab = rows.filter((r) => r.paradigm === last.paradigm);
    const past = tab.filter((r) => ["0", "1"].includes(String(r.corner))).slice(-LAST_N);
    row2.push(["Corner reached · last 20", pct(past.filter((r) => String(r.corner) === "1").length, past.length)]);
    const done = tab.filter((r) => ["0", "1"].includes(String(r.correct))).slice(-LAST_N);
    row2.push(["Goal · last 20", pct(done.filter((r) => String(r.correct) === "1").length, done.length)]);
  } else if (key === "move_free") {
    // Cued: accuracy on standard and perturbed trials apart, the comparison the perturbations are for.
    if (last.paradigm === "cued") {
      const reached = rows.filter((r) => ["0", "1"].includes(String(r.correct)));
      const acc = (rs) => { const t = rs.slice(-LAST_N); return pct(t.filter((r) => String(r.correct) === "1").length, t.length); };
      row2.push(["Standard · last 20", acc(reached.filter((r) => String(r.perturbed) !== "1"))]);
      if (reached.some((r) => r.perturbation)) row2.push(["Perturbed · last 20", acc(reached.filter((r) => String(r.perturbed) === "1"))]);
    }
    row2.push(["Grip time", fmtS(median(rows.slice(-10).map((r) => num(r.grip_s)))), "", "Median of the last 10, from the go cue"]);
  } else if (key === "free_move") {
    const moves = rows.reduce((sum, r) => sum + (num(r.n_movements) || 0), 0);
    const long = rows.reduce((sum, r) => sum + (num(r.n_long_moves) || 0), 0);
    row2.push(["Long moves", moves ? `${long}/${moves}` : "–"]);
    const longest = Math.max(0, ...rows.map((r) => num(r.max_length_m)).filter(Number.isFinite));
    row2.push(["Longest move", longest ? `${(longest * 100).toFixed(0)} cm` : "–"]);
  }
  box.innerHTML = monitorTiles(row1, "row1") + (row2.length ? monitorTiles(row2, "row2") : "") + outcomeStrip(all, key, 120);
}
const monitorTiles = (row, cls) => `<div class="tiles ${cls}">${row.map(([label, value, state = "", hint = ""]) =>
  `<div class="tile ${state}"${hint ? ` title="${esc(hint)}"` : ""}><div class="k">${label}</div><div class="v">${value}</div></div>`).join("")}</div>`;

// The trial strip, in segments by Color Rule block, or wherever the mode changed: the last `limit` trials
// (every trial with none). With `withCounts`, the legend gives how many trials ended each way.
function outcomeStrip(all, key, limit = 0, withCounts = false) {
  const shown = limit ? all.slice(-limit) : all;
  const modes = new Set(all.map((r) => r.paradigm).filter(Boolean));
  const groups = [];
  for (const r of shown) {
    const g = r.block && r.mapping ? `B${r.block} · ${r.mapping}` : modes.size > 1 ? paradigmLabel(key, r.paradigm) : "";
    if (!groups.length || groups[groups.length - 1].label !== g) groups.push({ label: g, rows: [] });
    groups[groups.length - 1].rows.push(r);
  }
  const cls = (r) => (isOperatorStop(r) ? "stop" : OUTCOME_CLASS[r.outcome] || "none");
  const title = (r) => [`Trial ${r.trial}: ${r.outcome || "no outcome"}`, r.paradigm && paradigmLabel(key, r.paradigm),
    r.cue_colour && `cue ${r.cue_colour}`, r.target && !["either", "any"].includes(r.target) && `cued ${r.target}`, r.chosen_end && `reached ${r.chosen_end}`,
    r.perturbation && (String(r.perturbed) === "1" ? `${r.perturbation} ${r.perturb_angle_deg}°` : `${r.perturbation} not delivered`),
    r.choice && `chose ${r.choice}${r.p_chosen !== "" && r.p_chosen != null ? ` (p ${r.p_chosen})` : ""}`,
    r.outcome_latency_s && `${num(r.outcome_latency_s).toFixed(1)} s`, String(r.reversal) === "1" && "first trial after a reversal"].filter(Boolean).join(" · ");
  const strip = groups.map((g) => `<div class="blk">${g.label ? `<span class="blk-l">${esc(g.label)}</span>` : ""}<div class="cells">` +
    g.rows.map((r) => `<span class="cell o-${cls(r)}" title="${esc(title(r))}"></span>`).join("") + "</div></div>").join("");
  const counts = {};
  all.forEach((r) => { const k = cls(r); counts[k] = (counts[k] || 0) + 1; });
  const present = Object.keys(OUTCOME_LABEL).filter((k) => counts[k]);
  const legend = present.map((k) => `<span><i class="o-${k}"></i>${OUTCOME_LABEL[k]}${withCounts ? ` <b>${counts[k]}</b>` : ""}</span>`).join("");
  return `<div class="legend">${legend}</div><div class="strip" aria-label="Trial outcomes, oldest to newest">${strip}</div>`;
}

// After a run: the whole run (run_summary.py on the server), laid out for the session notes.
function renderRunSummary(d, key, all) {
  const sm = d.summary, session = SESSION_TASKS.includes(key);
  const frac = (n, of) => (of ? `${Math.round(100 * n / of)}% <small>${n}/${of}</small>` : "–");
  const thirds = (xs) => `${xs.map((x) => (x == null ? "–" : x)).join("/")}%`;
  const juice = juiceOf(d), juiceNote = juiceText(juice, true);
  const t0 = num(all[0].t_start), t1 = num(all[all.length - 1].t_end);
  const row1 = [
    ["Completed", frac(sm.completed, sm.trials), "", `${session ? "Sessions" : "Trials"} that ended in a response, right or wrong, of all ${session ? "sessions" : "trials"} (Stop and Pause left out)`],
  ];
  if (sm.correct) row1.push([sm.correct.label, frac(sm.correct.n, sm.correct.of), "", sm.correct.hint]);
  row1.push([session ? "Sessions" : "Trials", sm.trials],
    ["Experiment time", Number.isFinite(t0) && Number.isFinite(t1) ? fmtDur(t1 - t0) : "–", "", "The run's first trial to its last"],
    ["Juice", esc(juiceText(juice)) || "–", "", juiceNote],
    [session ? "Session length" : "Time to outcome", fmtS(sm.latency_s ?? NaN), "", "Median over the run, from the go cue to the outcome"]);
  const row2 = [];
  if (sm.modes.length === 1) row2.push(["Mode", esc(sm.modes[0])]);         // several: the strip labels each
  sm.details.forEach(([label, value, hint]) => row2.push([esc(label), value && typeof value === "object" ? frac(value.n, value.of) : esc(value), "", hint]));
  if (sm.by_third) {
    row2.push(["Completed by third", thirds(sm.by_third.completed), "", "First, middle and last third of the run"]);
    if (sm.by_third.correct) row2.push([`${esc(sm.correct ? sm.correct.label : "Correct")} by third`, thirds(sm.by_third.correct), "", "First, middle and last third of the run"]);
  }
  const notes = [...sm.notes, juiceNote && `juice ${juiceNote}`].filter(Boolean).join(" · ");
  $("#session-view").innerHTML = `<div class="sum-head"><span class="muted small">Whole run</span>` +
    `<button class="btn small" id="copy-summary" title="${esc(notes)}">Copy summary</button></div>` +
    monitorTiles(row1, "row1") + (row2.length ? monitorTiles(row2, "row2 sum") : "") + outcomeStrip(all, key, 0, true);
  $("#copy-summary").onclick = () => copyText(notes).then(() => toast("Summary copied", "ok"), () => toast("Could not copy: select the text in the button's tooltip", "err"));
}
// The clipboard API needs a secure page (localhost); over plain http from another computer, fall back.
function copyText(text) {
  if (navigator.clipboard && window.isSecureContext) return navigator.clipboard.writeText(text);
  return new Promise((ok, fail) => {
    const ta = document.createElement("textarea");
    ta.value = text; ta.setAttribute("readonly", ""); ta.style.position = "fixed"; ta.style.opacity = "0";
    document.body.appendChild(ta); ta.select();
    try { document.execCommand("copy") ? ok() : fail(); } catch (e) { fail(e); } finally { ta.remove(); }
  });
}

// Values as sessions.csv writes them (Python str / json.dumps) and as the dashboard holds them: compare loosely.
function normVal(v) {
  if (Array.isArray(v)) return JSON.stringify(v).replace(/\s+/g, "");
  const t = String(v ?? "").trim().replace(/\s+/g, "");
  if (/^(true|false)$/i.test(t)) return t.toLowerCase();
  const n = Number(t);
  return t !== "" && Number.isFinite(n) ? String(n) : t.replace(/^"(.*)"$/, "$1");
}
function parseVal(t) {
  const x = String(t).trim();
  if (/^(true|false)$/i.test(x)) return x.toLowerCase() === "true";
  try { return JSON.parse(x); } catch { return x; }
}

// Today vs recent looks up any subject's sessions without changing the monkey being run.
function histSubject() { return SV.histSubject || curSubject() || store.get("subject", ""); }
function renderHistory() {
  const box = $("#session-view"), h = SV.hist;
  const key = sessionKey(), label = exp(key)?.label || key;
  const subject = histSubject(), other = !!curSubject() && subject !== curSubject();
  const running = !!runningKey(), sessions = (h && h.sessions) || [];
  $("#session-sub").textContent = h ? `${label}${subject ? ` · ${subject}` : ""}` : "";
  const sameWhy = running ? "Stop the run to change per-run settings" : !sessions.length ? "No earlier session to copy"
    : other ? `Select ${subject} in the Monkey menu to copy these settings` : "";
  const tools = `<div class="hist-tools"><label for="hist-subject" class="small">Subject ID</label>
    <input id="hist-subject" list="hist-subjects" value="${esc(subject)}" size="10" spellcheck="false" title="View session history for this subject">
    <datalist id="hist-subjects">${((h && h.subjects) || []).map((x) => `<option value="${esc(x)}"></option>`).join("")}</datalist>
    ${other ? `<button class="btn small" id="hist-back">Back to ${esc(curSubject())}</button>` : ""}
    <button class="btn small" id="hist-same" ${sameWhy ? `disabled title="${esc(sameWhy)}"` : ""}>Use last session’s settings</button></div>`;
  if (!h) { box.innerHTML = tools + `<p class="empty">Loading…</p>`; wireHistory(); return; }
  const sess = h.sessions || [];
  if (!sess.length) {
    box.innerHTML = tools + `<p class="empty">No earlier ${esc(label)} sessions${subject ? ` for ${esc(subject)}` : ""}.</p>`;
    wireHistory(); return;
  }
  const lastS = sess[sess.length - 1];
  const head = sess.map((x) => `<th>${esc(x.date)} ${esc(x.start)}</th>`).join("");
  const nChanged = h.settings.filter((st) => st.history.length && st.history[st.history.length - 1] !== "" &&
    normVal(st.history[st.history.length - 1]) !== normVal(st.today)).length;
  const body = h.settings.map((st, i) => {
    const prev = st.history[st.history.length - 1];
    const changed = prev !== "" && prev != null && normVal(prev) !== normVal(st.today);
    const cells = st.history.map((v, j) => `<td class="v">${v === "" ? "–" :
      running || other ? esc(v) : `<button class="use" data-i="${i}" data-j="${j}" title="Use ${esc(v)} today">${esc(v)}</button>`}</td>`).join("");
    const today = Array.isArray(st.today) ? JSON.stringify(st.today) : String(st.today);
    return `<tr class="${changed ? "changed" : ""}"><td title="${esc(st.help || "")}">${esc(st.name)}</td>${cells}` +
      `<td class="v today">${esc(today)}${changed ? " ●" : ""}</td></tr>`;
  }).join("");
  const glance = [["Trials", lastS.n_trials], ["Success", lastS.success_pct !== "" ? `${lastS.success_pct}%` : "–"],
    ["Rewards", `${lastS.n_rewards} <small>${(num(lastS.reward_ms) / 1000 || 0).toFixed(1)} s valve</small>`],
    ["Duration", lastS.duration_min !== "" ? `${lastS.duration_min} min` : "–"]];
  const common = new Set(["run", "date", "start", "duration_min", "subject", "experiment", "paradigms", "n_trials", "n_success",
    "success_pct", "n_rewards", "reward_ms", "settings", "changed", "git_sha"]);
  Object.entries(lastS).forEach(([k, v]) => { if (!common.has(k) && v !== "" && v != null) glance.push([k.replace(/_/g, " "), esc(v)]); });
  box.innerHTML = tools +
    `<h3>Last session <span class="muted small">${esc(lastS.date)} ${esc(lastS.start)} · ${esc(lastS.paradigms || "")}</span></h3>` +
    `<div class="tiles">${glance.map(([k, v]) => `<div class="tile"><div class="k">${esc(k)}</div><div class="v">${v}</div></div>`).join("")}</div>` +
    (lastS.changed ? `<p class="muted small">Changed during that session: ${esc(lastS.changed)}</p>` : "") +
    `<h3>Settings <span class="muted small">${nChanged ? `${nChanged} differ from last session (●)` : "same as last session"}` +
    `${running || other ? "" : " · Select a previous value to use it in the next run"}</span></h3>` +
    `<div class="hist-wrap"><table class="hist"><thead><tr><th>Setting</th>${head}<th>Today</th></tr></thead><tbody>${body}</tbody></table></div>`;
  wireHistory();
}

function wireHistory() {
  const inp = $("#hist-subject");
  if (inp) inp.onchange = () => { SV.histSubject = inp.value.trim() || null; refreshSession(true); };   // look up only
  const back = $("#hist-back");
  if (back) back.onclick = () => { SV.histSubject = null; refreshSession(true); };
  const h = SV.hist;
  const apply = async (pairs) => {
    for (const [name, val] of pairs) await act(() => api(`/api/params/${sessionKey()}`, { name, value: parseVal(val) }));
    await loadParams(sessionKey(), true); renderExperiments(); renderControls();
    toast(pairs.length ? `${pairs.length} ${pairs.length === 1 ? "setting copied" : "settings copied"} for the next run` : "Already the same as last session", "ok");
    refreshSession(true);
  };
  const same = $("#hist-same");
  if (same && h) same.onclick = () => apply(h.settings.filter((st) => {
    const prev = st.history[st.history.length - 1];
    return prev !== "" && prev != null && normVal(prev) !== normVal(st.today);
  }).map((st) => [st.name, st.history[st.history.length - 1]]));
  document.querySelectorAll("table.hist button.use").forEach((b) => b.onclick = () => {
    const st = h.settings[Number(b.dataset.i)];
    apply([[st.name, st.history[Number(b.dataset.j)]]]);
  });
}

document.querySelectorAll(".session-card .tab").forEach((t) => t.onclick = () => {
  SV.view = t.dataset.view; SV.userView = true; refreshSession(true);
});

// ---------------------------------------------------------------- Start: ask who is being run
async function openStartDialog() {
  const dlg = $("#start-dlg"), inp = $("#start-subject");
  $("#start-dlg-exp").textContent = expLabel(S.selected);
  inp.value = curSubject() || store.get("subject", "");
  checkStartSubject();
  const e = exp(S.selected);
  $("#start-dlg-profile").innerHTML = !curSubject() ? "The subject ID is saved with each trial. Use <code>test</code> for a run without an animal."
    : hasProfile() && e && e.node === "free_move_orchestrator" ? `The run will use ${esc(curSubject())}'s profile v${S.app.profile.version} and any pending edits. If you enter a different ID, review that monkey’s settings before starting.`
    : "The subject ID is saved with each trial. If you enter a different ID, review that monkey’s settings before starting.";
  try {
    const subjects = await api("/api/subjects");
    $("#start-subjects").innerHTML = subjects.map((x) => `<option value="${esc(x)}"></option>`).join("");
  } catch { /* no history yet */ }
  dlg.showModal();
  inp.focus(); inp.select();
}
// Our wording instead of the browser's, on the trimmed ID that Start sends (server.py check_subject).
function checkStartSubject() {
  const v = $("#start-subject").value.trim();
  $("#start-subject").setCustomValidity(!v ? "Type the monkey's ID, or test for a run without an animal"
    : /^[A-Za-z0-9][A-Za-z0-9_-]{0,31}$/.test(v) ? "" : "Start with a letter or digit, then letters, digits, _ and - only (up to 32)");
}
$("#start-subject").oninput = checkStartSubject;
$("#start-cancel").onclick = () => $("#start-dlg").close();
$("#start-form").onsubmit = async (ev) => {
  ev.preventDefault();
  const subject = $("#start-subject").value.trim();
  if (!$("#start-subject").checkValidity()) return $("#start-subject").reportValidity();
  $("#start-dlg").close();
  if (subject !== curSubject()) {           // another monkey: load it (and its profile) first, for a look before Start
    if (await selectSubject(subject)) toast(`${subject} selected. Review the settings, then press Start again.`, "ok");
    return;
  }
  store.set("subject", subject);
  await act(() => api("/api/start", { experiment: S.selected, subject }), `Starting (subject ${subject})`);
};

async function init() {
  S.experiments = await api("/api/experiments");
  S.groups = await api("/api/groups");
  if (!exp(S.selected)) S.selected = S.experiments[0].key;
  S.group = exp(S.selected).group;
  (await api("/api/logs")).forEach(appendLog);
  S.app = await api("/api/state");
  // The monkey this browser last chose, unless the dashboard already has one (another tab, or a run).
  if (!S.app.subject && store.get("subject", "") && S.app.runner.state === "idle") {
    try { await api("/api/subject", { subject: store.get("subject", "") }); S.app = await api("/api/state"); } catch { /* an old ID */ }
  }
  S.profSig = `${S.app.subject}|${S.app.profile ? S.app.profile.version : ""}`;
  await loadProfile();
  try { S.cal = await api("/api/reward/calibration"); } catch { S.cal = null; }
  if (runningKey()) S.selected = runningKey();     // open on whatever is running
  postSelected();
  renderExperiments(); renderChecklist();
  await loadParams(S.selected);
  renderExperiments();          // the paradigm tabs need the parameters
  renderControls();
  refreshSession(true);
  connect();
  wireTips();
  // ?hover=<parameter name>: open that parameter's help, e.g. to link someone to it.
  const hv = new URLSearchParams(location.search).get("hover");
  if (hv) setTimeout(() => {
    const p = S.params[S.selected]?.params.find((x) => x.name === hv);
    if (p) { S.tab = p.tier; S.pview = "all"; renderParams(true); }
    const el = [...document.querySelectorAll("#params .name[data-tip]")].find((n) => TIPS.get(n.dataset.tip)?.includes(`>${esc(hv)}<`));
    if (el) {
      const r = el.getBoundingClientRect();
      if (r.top < 0 || r.bottom > innerHeight) el.scrollIntoView({ block: "center" });
      showTip(el);
    }
  }, 300);

  $("#btn-start").onclick = openStartDialog;
  $("#btn-stop").onclick = () => {
    if (S.app?.pending_start) return act(() => api("/api/cancel_start", {}), "Start cancelled");
    const q = S.app && S.app.stopping_now
      ? "Skip parking and stop the launch now? The FRI session will close at the arm’s current position."
      : "End the current trial and stop the run? The trial is saved as stop_requested. The arm moves to park before the launch stops.";
    if (confirm(q)) act(() => api("/api/stop", {}), "Stopping");
  };
  $("#btn-pause").onclick = () => {
    const paused = !!(statusLive() && statusLive().paused);
    act(() => api(paused ? "/api/resume" : "/api/pause", {}).then((r) => ({ ...r, message: "" })),
        paused ? "Resuming: the next trial starts" : "Pausing: the trial ends, the arm parks and waits for Resume");
  };
  $("#btn-validate").onclick = () => act(() => api("/api/validate", {}), "Validating recording. See the log for details.");
  $("#btn-reset-edits").onclick = async () => { await act(() => api(`/api/params/${S.selected}/reset`, {}), "Edits cleared"); loadParams(S.selected, true); };
  document.querySelectorAll(".tab[data-tab]").forEach((t) => t.onclick = () => { S.tab = t.dataset.tab; store.set("tab", S.tab); renderParams(true); });
  document.querySelectorAll(".tab[data-pview]").forEach((t) => t.onclick = () => { S.pview = t.dataset.pview; store.set("pview", S.pview); renderParams(true); });
  $("#monkey").onchange = (e) => selectSubject(e.target.value);
  $("#btn-profile").onclick = () => openProfileDialog();
  $("#profile-cancel").onclick = () => $("#profile-dlg").close();
  $("#save-cancel").onclick = () => $("#save-dlg").close();
  $("#param-filter").oninput = (e) => { S.paramFilter = e.target.value; renderParams(true); };
  document.querySelectorAll("#log-levels button").forEach((b) => b.onclick = () => {
    S.logLevel = b.dataset.level;
    document.querySelectorAll("#log-levels button").forEach((x) => x.classList.toggle("on", x === b));
    rerenderLog();
  });
  $("#log-filter").oninput = (e) => { S.logFilter = e.target.value; rerenderLog(); };
  $("#btn-log-clear").onclick = () => { $("#log").innerHTML = ""; };
  $("#log-toggle").onclick = () => openLog($("#log-drawer").classList.contains("hidden"));
  $("#live-card").open = store.get("liveOpen", true);
  $("#live-card").addEventListener("toggle", () => liveToggled());
  $("#log-warns").onclick = () => openLog(true, "warn");
  $("#btn-log-tall").onclick = () => $("#log-drawer").classList.toggle("tall");
  // Close the reward popover with a click elsewhere.
  document.addEventListener("click", (ev) => { if (S.rewardPop && !$("#reward-bar").contains(ev.target)) { S.rewardPop = false; renderRewardBar(); } });
  setInterval(() => { if (S.app) renderStatus(); }, 1000);
}
init().catch((e) => toast(`Dashboard failed to load: ${e.message}`, "err"));
