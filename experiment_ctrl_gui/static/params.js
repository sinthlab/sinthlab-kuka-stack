"use strict";
// The settings card: the Task, Monkey and All settings views, each setting's row and control, and the hover help
// built from the YAML's own documentation.

// Task view group headings.
const GROUP_LABEL = { general: "Session", centre_out: "Choice", rule: "Color Rule", n_choice: "Choices", long_move: "Movements",
                      reach_map: "Reach map", free_move: "Geometry", reward_pulse: "Reward",
                      free_reach: "Reach", perturb: "Perturbations", grip: "Grip",
                      forage: "Environment", warm: "Warm-zone cue", probe: "Probe trials", chain: "Chain",
                      hard_end: "Hard end", ring_cue: "Go cue", force_release: "After the outcome", maze: "Maze" };
// Settings the Task view shows under another block's heading, beside the settings they go with: a probe's length
// is in the forage block but belongs with the probe trials (rig results follow-up 6). They come last in that group.
const TASK_GROUP = { "forage.probe_sec": "probe" };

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
const START_POSE_KEY = "move_to_start.target_joint_position";   // experiments.START_POSE
// "waiting": this task's Start waits for Use on the SmartPad (server.py check_not_waiting): every setting is locked.
function paramMode() { return isRunningSelected() ? "running" : S.app?.pending_start?.key === S.selected ? "waiting" : "idle"; }
const WAITING_HELP = "This task's Start is waiting for Use on the SmartPad: its settings are locked until it starts. Cancel start to change them.";

function renderParams(force = false) {
  const data = S.params[S.selected]; if (!data) return;
  renderMazeCard();                 // the Maze's design, in the view card (maze.js)
  const mode = paramMode(), s = statusLive();
  const liveVals = mode === "running" && s ? s.live : null, pending = mode === "running" && s ? s.pending : null;
  const layered = data.params.some((p) => p.layer !== "other");      // has a Task view
  const profiled = data.params.some((p) => p.layer === "profile");   // the monkey's profile applies to this task
  const view = !layered ? "all" : S.pview === "monkey" && !profiled ? "task" : S.pview;
  const sig = JSON.stringify([S.selected, S.tab, view, S.profSig, mode, liveVals, pending, S.paramFilter, rewardWarning(), data.params.map((p) => [p.value, p.edited, p.saved_live])]);
  if (!force && sig === S.renderSig) return;
  // A switch, or a drop-down just chosen from, has no text to lose: draw at once (it may show or hide a row) and give
  // it the focus back.
  const onSwitch = document.activeElement?.closest?.("#params .switch, #params select[data-chosen]") ? document.activeElement.getAttribute("aria-label") : null;
  if (!force && !onSwitch && $("#params").contains(document.activeElement) && document.activeElement.tagName !== "BUTTON") {
    S.renderDeferred = true; syncRewardRows(); return;           // do not yank an input out from under the cursor
  }
  S.renderSig = sig; S.renderDeferred = false;

  // Hide the paradigm itself (the card's tabs choose it) and parameters of another paradigm -- while a
  // live paradigm switch waits, those of the paradigm coming next, so they can be set before it starts.
  const para = paradigmOf(S.selected, true);
  // On the Task view, also those whose shown_when does not hold (a switch that is off, another schedule), by the values
  // waiting for the next trial if any. A condition on a setting this tab does not have does not count.
  const valueOf = (name) => (pending && name in pending ? pending : liveVals && name in liveVals ? liveVals : null)?.[name]
    ?? data.params.find((p) => p.name === name)?.value;
  const inTab = (name) => { const only = data.params.find((p) => p.name === name)?.paradigm_only; return !only || only.includes(para); };
  const switchedOff = (p) => Object.entries(p.shown_when || {}).some(([name, want]) => inTab(name) && valueOf(name) !== want);
  const shown = data.params.filter((p) => !p.hidden && (!p.paradigm_only || p.paradigm_only.includes(para)));
  const counts = { live: 0, run: 0, task: 0, profile: 0 };
  const isReward = (p) => layered && REWARD_ROWS.includes(p.name);   // the pulses (and gap) on every Task view
  shown.forEach((p) => { counts[p.tier]++; if (p.layer !== "other" && !switchedOff(p)) counts[p.layer]++; if (isReward(p)) counts.task++; });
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
  $("#tab-help").textContent = mode === "waiting" ? WAITING_HELP : TAB_HELP[view === "all" ? S.tab : view][mode];
  $("#tab-help").classList.toggle("hidden", view === "task" && mode !== "waiting");
  $("#btn-reset-edits").disabled = mode !== "idle" || !data.params.some((p) => p.edited);
  renderProfileBar(view, layered);

  const f = S.paramFilter.toLowerCase();
  const inView = (p) => view === "all" ? p.tier === S.tab : view === "task" ? (p.layer === "task" && !switchedOff(p)) || isReward(p) : p.layer === "profile";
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
      if (ps.length) {
        const box = document.createElement("div"); box.className = "group";
        box.innerHTML = `<h3 class="section">Reward</h3>`;
        for (const p of ps) box.appendChild(paramRow(p, mode, liveVals, pending, groups));   // the gap: syncRewardRows
        root.appendChild(box);
      }
    }
    const byGroup = new Map();
    // The Task view groups by plain heading, so blocks that share one (two "Pull" blocks) show as one.
    const moved = (p) => view === "task" && p.name in TASK_GROUP;
    const gkey = (p) => { const g = moved(p) ? TASK_GROUP[p.name] : p.group; return view === "task" ? GROUP_LABEL[g] || g : g; };
    const listed = rows.filter((x) => !(view === "task" && isReward(x)));
    for (const p of [...listed.filter((x) => !moved(x)), ...listed.filter(moved)]) { const k = gkey(p); if (!byGroup.has(k)) byGroup.set(k, []); byGroup.get(k).push(p); }
    for (const [g, ps] of byGroup) {
      const box = document.createElement("div"); box.className = "group";
      const gt = groupTip(g, groups[g]);
      const gdesc = groups[g] && groups[g].help;
      box.innerHTML = view === "task" ? `<h3 class="section">${esc(g)}</h3>`
        : `<h3${gt ? ` data-tip="${tipId(gt)}" tabindex="0"` : ""}>${esc(g)}${gdesc ? `<span class="gdesc"> · ${esc(gdesc)}</span>` : ""}</h3>`;
      for (const p of ps) box.appendChild(paramRow(p, mode, liveVals, pending, groups));
      root.appendChild(box);
    }
    // The start height on the Task view, for the tasks with a start pose and a floor; per-run, so not while
    // this task runs or its Start waits for Use (the server refuses it then too).
    const hasStart = data.params.some((p) => p.name === START_POSE_KEY);
    if (view === "task" && hasStart && mode === "idle" && (!f || "start height".includes(f))) {
      const box = document.createElement("div"); box.className = "group";
      box.innerHTML = `<h3 class="section">Start pose</h3>`;
      box.appendChild(startHeightParam());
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
  const back = onSwitch && root.querySelector(`[aria-label="${CSS.escape(onSwitch)}"]`);
  if (back) { back.focus({ preventScroll: true }); if (back.tagName === "SELECT") back.dataset.chosen = "1"; }
  syncRewardRows();
}

// A setting's value from the next trial (or run): the change waiting for it, else the value in force, else the
// settings' own. `s`: the running task's status, or null.
function nextValue(p, s) {
  return s?.pending && p.name in s.pending ? s.pending[p.name] : s?.live && p.name in s.live ? s.live[p.name] : p.value;
}
// The server's long-reward warning (helpers/reward_timing.py): the running task's, else the one for the next run.
function rewardWarning() {
  return (paramMode() === "running" ? S.app?.reward_warning : S.params[S.selected]?.reward_warning) || "";
}
// The gap's row on the Task view, shown once the next trial's reward has more than one pulse (so both can be set for
// the same trial), and the long-reward warning under the pulses. Apart from renderParams, which waits while a field
// has the cursor: the pulses have just been typed in one.
function syncRewardRows() {
  const at = (n) => $("#params").querySelector(`.param[data-param="${n}"]`);
  const gap = at("reward_pulse.gap_ms"), count = at("reward_pulse.count");
  const p = S.params[S.selected]?.params.find((x) => x.name === "reward_pulse.count");
  const burst = !p || Number(nextValue(p, paramMode() === "running" ? statusLive() : null)) > 1;
  gap?.classList.toggle("hidden", S.curView === "task" && !burst);
  $("#reward-warning")?.remove();
  const row = gap && !gap.classList.contains("hidden") ? gap : count, text = rewardWarning();
  if (!row || !text) return;
  const w = document.createElement("div"); w.className = "help caution"; w.id = "reward-warning"; w.textContent = `⚠ ${text}`;
  row.appendChild(w);
}

// A refused edit: draw the settings again at once, so the field shows the value in force, not the refused one. The
// usual redraw waits while a field has focus, and that may be the field the refused value was typed in, or the
// next one the user moved to; focus goes back to it. Text already typed in that next field is carried over, and
// commits as usual on Enter or leaving the field (the browser fires no change for a value set by script).
// Focus can also sit on a part with no aria-label (a row's name, which shows its tip): find it again by its row's
// setting and its place among the row's focusable parts.
const ROW_FOCUSABLE = "input, select, button, textarea, [tabindex]";
function putBackRefused(name) {
  const el = document.activeElement, at = el?.getAttribute("aria-label");
  const row = el?.closest?.("#params .param[data-param]");
  const spot = row && { param: row.dataset.param, i: [...row.querySelectorAll(ROW_FOCUSABLE)].indexOf(el) };
  const typed = at && at !== name && el.tagName === "INPUT" && /^(text|number)$/.test(el.type) ? el.value : null;
  renderParams(true);
  const again = spot && $("#params").querySelector(`.param[data-param="${CSS.escape(spot.param)}"]`);
  const now = (at && $("#params").querySelector(`[aria-label="${CSS.escape(at)}"]`))
    || (again && spot.i >= 0 && again.querySelectorAll(ROW_FOCUSABLE)[spot.i]);
  if (!now) return;
  now.focus();
  if (typed === null || typed === now.value || now.disabled) return;
  const shown = now.value; let sent = false;
  now.value = typed;
  const send = () => { if (!sent && now.value !== shown) { sent = true; now.dispatchEvent(new Event("change")); } };
  now.addEventListener("change", () => { sent = true; });
  now.addEventListener("blur", send, { once: true });
  now.addEventListener("keydown", (e) => { if (e.key === "Enter") send(); });
}
function paramRow(p, mode, liveVals, pending, groups = {}) {
  const row = document.createElement("div"); row.className = "param"; row.dataset.param = p.name;
  const isLiveRunning = p.tier === "live" && mode === "running";
  const locked = (p.tier === "run" && mode === "running") || mode === "waiting" || !!p.read_only;   // read_only: never edited here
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
        if (!r) putBackRefused(p.name);
      } else {
        const r = await act(() => api(`/api/params/${S.selected}`, { name: p.name, value: v }));
        await loadParams(S.selected, true);
        if (!r) putBackRefused(p.name);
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
  if (p.name === START_POSE_KEY && !locked && !isLiveRunning) row.appendChild(startHeightRow());
  return row;
}

// The start pose from a height above the ground: the floor's reference point (apple bottom or base edge)
// is put there by moving the end effector straight up or down from the current start (kinematics.py).
// Under All settings it sits below move_to_start.target_joint_position; the Task view has it as a row of its
// own (startHeightParam), so it can be found without All settings and the filter (rig results follow-up 12).
function startHeightRow() {
  const sh = (S.params[S.selected] || {}).start_height || {};
  const box = document.createElement("div"); box.className = "help start-height";
  if (!sh.available) { box.textContent = `Start height: ${sh.reason || "unavailable"}`; return box; }
  const ref = sh.reference.replace("_", " ");
  box.innerHTML = `Height of the ${esc(ref)} <input type="number" step="0.005" min="${sh.floor_m}" ` +
    `value="${sh.height_m}"> m above the ground <button>Solve</button> ` +
    `<span class="default">now ${sh.height_m.toFixed(3)} m · floor ${Number(sh.floor_m).toFixed(3)} m</span>`;
  const inp = box.querySelector("input");
  box.querySelector("button").onclick = () => solveStartHeight(inp.value);
  return box;
}

function startHeightParam() {
  const sh = (S.params[S.selected] || {}).start_height || {};
  const ref = (sh.reference || "apple_bottom").replace("_", " ");
  const row = document.createElement("div"); row.className = "param";
  const tip = `<div class="tip-name">Start height</div><div class="tip-desc">The height of the ${esc(ref)} above the ground at the ` +
    `start pose. Solve moves the start straight up or down to put it there: a per-run edit of ${esc(START_POSE_KEY)}, ` +
    `which All settings shows.</div>`;
  row.innerHTML = `<div class="name" tabindex="0" data-tip="${tipId(tip)}">Start height [m]</div>`;
  const ctl = document.createElement("div"); ctl.className = "ctl";
  if (!sh.available) ctl.innerHTML = `<span class="default">${esc(sh.reason || "unavailable")}</span>`;
  else {
    ctl.innerHTML = `<input type="number" step="0.005" min="${sh.floor_m}" value="${sh.height_m}" aria-label="Start height">` +
      `<button class="btn small">Solve</button><span class="default">floor ${Number(sh.floor_m).toFixed(3)}</span>`;
    const inp = ctl.querySelector("input");
    ctl.querySelector("button").onclick = () => solveStartHeight(inp.value);
    inp.onkeydown = (e) => { if (e.key === "Enter") solveStartHeight(inp.value); };
  }
  row.appendChild(ctl);
  return row;
}

async function solveStartHeight(value) {
  const r = await act(() => api(`/api/start_height/${S.selected}`, { height_m: Number(value) }), "Start pose updated");
  if (r) await loadParams(S.selected, true);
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
  if (p.choices && Array.isArray(value)) {        // a list of some of the choices (chain.first): a check box each
    const on = new Set(value.map(String));
    const box = document.createElement("span"); box.className = "checks";
    box.innerHTML = p.choices.map((c) => `<label class="check"><input type="checkbox" value="${esc(c)}" ${on.has(c) ? "checked" : ""} ` +
      `${disabled ? "disabled" : ""} aria-label="${esc(p.name)} ${esc(c)}">${esc(c)}</label>`).join("");
    box.onchange = (e) => {
      const picked = [...box.querySelectorAll("input:checked")].map((i) => i.value);
      if (!picked.length) { e.target.checked = true; toast(`${p.label || p.name}: keep at least one`, "err"); return; }
      commit(picked);
    };
    ctl.appendChild(box); return;
  }
  if (p.choices) {
    const sel = document.createElement("select"); sel.disabled = disabled; sel.setAttribute("aria-label", p.name);
    for (const c of p.choices) { const o = document.createElement("option"); o.value = o.textContent = c; if (c === String(value)) o.selected = true; sel.appendChild(o); }
    // Chosen from: redraws may replace it, until it is touched again (an open list must not be drawn away).
    sel.onchange = () => { sel.dataset.chosen = "1"; commit(sel.value); };
    sel.onpointerdown = sel.onkeydown = () => { delete sel.dataset.chosen; };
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
