"use strict";
// The dashboard's state (S), what follows from it (the running task, its paradigm), and small helpers every part
// of the page uses. Loaded after common.js, before the other dashboard scripts (index.html).

// The reward: on every task's front page (Task view), first, since it is the setting changed most over
// training (started large, rolled back). Also in the Monkey view, with the rest of the profile.
const REWARD_ROWS = ["reward_pulse.pulse_ms", "reward_pulse.count", "reward_pulse.gap_ms"];
const REWARD_STEP_MS = 10;

const store = {
  get(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private window */ } },
};

const S = {
  experiments: [], groups: [], group: "", selected: new URLSearchParams(location.search).get("exp") || store.get("exp", "free_move"),
  tab: new URLSearchParams(location.search).get("tab") || store.get("tab", "live"),   // ?exp=maze_gen&tab=run
  // The settings view: task (today's few), monkey (the profile's, as this task uses them) or all (Live / Per-run / Fixed).
  pview: new URLSearchParams(location.search).get("view") || store.get("pview", "task"),
  prof: null, profSig: null,      // /api/profile: the monkey, its profile, the layout, the change log
  cal: null,                      // /api/reward/calibration: the valve calibration, for mL per reward
  rewardPop: false, warnCount: 0, curView: "task",
  text: null,                     // /api/trial_text: the words for steps, phases and outcomes (trial_text.py)
  params: {}, app: null, events: [], lastPhaseT: null, logs: [], lastSeq: 0,
  logLevel: "all", logFilter: "", paramFilter: "", renderSig: "", renderDeferred: false,
};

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
function runningKey() {
  const a = S.app; if (!a) return null;
  if (a.runner.state !== "idle" && a.runner.experiment) return a.runner.experiment;
  const s = statusLive(); return s ? s.experiment : null;
}
function isRunningSelected() { return runningKey() === S.selected; }
function exp(key) { return S.experiments.find((e) => e.key === key); }
// Paradigm experiments (the cards' tabs): the run's paradigm is the experiment's paradigm_param
// (`centre_out.target`, `long_move.reward`, `free_reach.cue`, ...).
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
  return exp(key)?.steps || [];
}

function fmtDur(sec) {
  sec = Math.max(0, Math.floor(sec));
  const h = Math.floor(sec / 3600), m = Math.floor(sec / 60) % 60, s = sec % 60;
  return h ? `${h}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}` : `${m}:${String(s).padStart(2, "0")}`;
}

function fmtVal(v) { return Array.isArray(v) ? `[${v.join(", ")}]` : typeof v === "object" && v !== null ? JSON.stringify(v) : String(v); }
