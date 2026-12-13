"use strict";
// KUKA Experiment Control: the dashboard page (index.html). Talks only to server.py (same origin). This file holds
// the live view card, the state stream, the Start dialog and start-up; the other parts are in the scripts index.html
// loads before it (common.js, state.js, task_picker.js, status.js, params.js, ...).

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
function liveShown() {
  return $("#live-card").open && !$("#arm-card").classList.contains("hidden") && !$("#live-card").classList.contains("hidden");
}
// The view card: the live view while a run goes; the Maze's design (maze.js) before Start, folded to one line during
// the run (rig results 2026-12-07, follow-up 8). `running`: a run is under way.
function viewCard(running) {
  const maze = mazeApplies();
  $("#arm-card").classList.toggle("hidden", !running && !maze);
  $("#live-card").classList.toggle("hidden", !running);
  $("#maze-card").classList.toggle("hidden", !maze);
  // Open before Start, folded once it runs. Not tied to `maze`: the params reload at Stop, and the call that sees the
  // run end may come before they are back.
  if (running !== MZ.running) $("#maze-card").open = !running;
  MZ.running = running;
}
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
    // A run ended: reload the settings, then redraw the card, whose paradigm tabs need them (they vanished until
    // the next click, rig results 2026-12-07 follow-up 15).
    else { renderMonkey(); if (a.runner.state === "idle") { S.params = {}; loadParams(S.selected, true).then(renderExperiments); } }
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
  es.onerror = () => { $("#pill-run").className = "pill err"; $("#pill-run").textContent = "Dashboard disconnected"; setLamp("err", "Dashboard disconnected"); };
}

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
  S.text = await api("/api/trial_text");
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
  $("#btn-park").onclick = () => act(() => api("/api/park_now", {}), "Park now: the trial ends and the arm parks");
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
