"use strict";
// The run bar's task step: the task menu, a card's variant and paradigm chips, selecting a task, and the
// Before you start checklist (the SmartPad app's settings for the selected task).

// ---------------------------------------------------------------- experiments list
// Cards: an experiment is a card of its own, unless it shares one (Experiment.card: Cued Reaches holds a
// horizontal, a vertical, a switchable and a free experiment). A card with several shows a variant row (Rail)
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
  // The run bar's task picker: one drop-down of cards, grouped by training stage (the GROUPS in the menu), then
  // chips for the card's variant (Rail: Horizontal / Vertical) and the selected experiment's paradigm. A profile
  // task (the Reach Map) is selected from Profile…: the drop-down then shows its name but does not list it.
  const box = $("#task-picker"), rk = runningKey(), sel = exp(S.selected);
  const selCard = sel ? (sel.card || sel.key) : null;
  const cards = S.groups.map((g) => ({ g, cs: cardsOf(g.key) }));
  const menu = cards.filter(({ g }) => g.menu), profileSel = cards.some(({ g, cs }) => !g.menu && cs.some((c) => c.key === selCard));
  box.innerHTML = `<select id="task-select" aria-label="Task"${rk ? ` disabled title="Stop ${esc(expLabel(rk))} to change the task"` : ""}>` +
    (profileSel ? `<option value="${esc(selCard)}" hidden selected>${esc(sel.label)}${sel.key === rk ? " ●" : ""}</option>` : "") + menu.map(({ g, cs }) =>
    `<optgroup label="${esc(g.label)}">` + cs.map((c) => `<option value="${esc(c.key)}"${c.key === selCard ? " selected" : ""}>` +
      `${esc(c.label)}${c.members.some((m) => m.key === rk) ? " ●" : ""}</option>`).join("") + `</optgroup>`).join("") + `</select>`;
  $("#task-select").onchange = (ev) => {
    const c = cards.flatMap((x) => x.cs).find((x) => x.key === ev.target.value); if (!c) return;
    const target = c.members.find((m) => m.key === rk) || c.members.find((m) => m.key === store.get(`variant.${c.key}`)) || c.members[0];
    select(target.key);
  };
  const card = cards.flatMap((x) => x.cs).find((x) => x.key === selCard);
  if (card && card.members.length > 1) {          // each variant is its own experiment: fixed while one of them runs
    const locked = card.members.some((m) => m.key === rk);
    const row = document.createElement("span"); row.className = "chips variants"; row.setAttribute("role", "tablist"); row.setAttribute("aria-label", `${card.label} rail`);
    for (const m of card.members) {
      const t = document.createElement("button"); const on = m.key === sel.key;
      t.className = `chip${on ? " on" : ""}`; t.textContent = m.variant || m.label; t.setAttribute("role", "tab"); t.setAttribute("aria-selected", String(on));
      t.disabled = locked && !on; t.title = locked ? "Fixed for this run. Stop to change it." : `${card.label}: ${m.variant || m.label}`;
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
  // The paradigm chips (the rails: either / cued / one end only; Cued Reaches Free: any direction / cued). They set the
  // paradigm parameter for the next run. While that experiment runs they are locked -- unless the parameter is
  // live (the rails, the Reach Map's reward): then they switch it from the next trial, and the one waiting is marked.
  if (!(e.paradigms || []).length || e.paradigm_tabs === false || !S.params[e.key]) return;   // or a Task setting
  const running = rk === e.key, live = running && paradigmIsLive(e.key);
  const run = running ? runningParadigm(e.key) : { now: null, next: null };
  const cur = paradigmOf(e.key), locked = running && !live;
  // On a line of their own, under the task and its variants (style.css .chips.paradigms).
  const row = document.createElement("span"); row.className = "chips paradigms"; row.setAttribute("role", "tablist"); row.setAttribute("aria-label", `${e.label} paradigm`);
  for (const pr of e.paradigms) {
    const t = document.createElement("button");
    const isNext = pr.key === run.next;
    t.className = `chip${pr.key === cur ? " on" : ""}${isNext ? " next" : ""}`; t.setAttribute("role", "tab");
    t.setAttribute("aria-selected", String(pr.key === cur));
    t.textContent = pr.label + (isNext ? " · next trial" : "");
    t.disabled = locked && pr.key !== cur;
    t.title = locked ? "Fixed for this run. Stop to change it."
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
  const doing = p.paused ? "move paused, waiting for Start on the SmartPad"
    : { waiting: "waiting for Start", parking: "moving to park", asking: "showing a dialog", running: "serving a run",
        starting: "starting up", ending: "ending (idle limit)" }[p.state] ?? p.state;
  const park = { elbow_neg: "elbow-negative park", elbow_pos: "elbow-positive park" }[p.park];
  return `SmartPad app: ${esc(doing)}, holds <strong>${esc(p.profile)}</strong>${park ? ` at the ${park}` : ""}${p.task ? ` (${esc(p.task)})` : ""}, ${Number(p.runs) || 0} run${Number(p.runs) === 1 ? "" : "s"} so far.`;
}
function checklistSig() {
  const p = S.app?.smartpad_app;
  return JSON.stringify([S.selected, smartpadOf(S.selected), S.app?.smartpad_sending, !!S.app?.external,
    p && [p.alive, p.keep_alive, p.state, p.profile, p.park, p.task, p.runs, p.paused]]);
}
// Wi-Fi is the fallback route to the cue board; serial (RS-422) is the normal one and needs no step here.
function cueOverWifi(key) {
  const ps = S.params[key]?.params || [], val = (n) => ps.find((p) => p.name === n)?.value;
  return val("visual_cue.enabled") !== false && val("visual_cue.trigger") === "wifi";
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
${cueOverWifi(e.key) ? `<li>This task's visual cues go over Wi-Fi (<code>visual_cue.trigger: wifi</code>): first connect this computer to <code>KUKA_NEOPIXEL</code>.</li>` : ""}
    <li>Runs <code>ros2 launch sinthlab_bringup ${esc(e.launch_file)}</code>. Recordings are saved to <code>YYYYMMDD_&lt;subject&gt;_${esc(e.task_slug)}_HHMMSS/</code>.</li>`;
}
