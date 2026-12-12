"use strict";
// The session card's Run view: the run monitor's tiles during a run, the end-of-run summary, the outcome strip.

// Juice: each reward commanded, through the valve calibration (juice.js: unknown, subtotal or total).
function juiceOf(d) { return juiceTotal(d, S.cal, Date.now() / 1000); }
// The numbers (what each counts) come from the server: helpers/run_stats.py, the same definitions as sessions.csv
// and the end-of-run summary. During a run, d.live holds them over each number's window (the last 20 trials it
// counts, ...); the tiles below only lay them out, beside what the last trial says about now (mode, block, ...).
// A session task (Experiment.unit "session") runs one free-movement session per trial.
const isSessionTask = (key) => exp(key)?.unit === "session";
const fmtS = (x) => (Number.isFinite(x) ? (x >= 100 ? `${Math.round(x)} s` : `${x.toFixed(1)} s`) : "–");
const statValue = (v) => (v && typeof v === "object" ? pct(v.n, v.of) : esc(v ?? "–"));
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
  const lv = d.live || { misses: {}, rewarded: {}, details: [] };
  const last = all[all.length - 1], session = isSessionTask(key);
  const juice = juiceOf(d);
  const misses = (lv.misses["no response"] || 0) + (lv.misses["early touch"] || 0);
  // The experiment clock: from the run's first trial (not Start: the pre-task calibration and bringing the
  // monkey in come before it), ticking while the run goes (renderRunStats), else to its last trial's end.
  const t0 = num(all[0].t_start), tEnd = d.running ? NaN : num(last.t_end);
  const clock = Number.isFinite(t0)
    ? `<span class="exp-clock" data-t0="${t0}"${d.running ? "" : ` data-t1="${Number.isFinite(tEnd) ? tEnd : t0}"`}>${
      fmtDur((d.running ? Date.now() / 1000 : (Number.isFinite(tEnd) ? tEnd : t0)) - t0)}</span>` : "–";
  const row1 = [
    ["Experiment time", clock, "", "Since the first trial started (a finished run: its first trial to its last)"],
    [session ? "Sessions" : "Trials", lv.trials ?? "–", "", lv.probes ? `Not counting ${lv.probes} probe${lv.probes === 1 ? "" : "s"}` : ""],
    session ? ["Rewards", lv.rewards ?? "–"]
            : ["Rewarded · last 20", lv.rewarded.of ? `${lv.rewarded.n}/${lv.rewarded.of}` : "–"],
    ["Juice", esc(juiceText(juice)) || "–", "", juiceText(juice, true)],
    [session ? "Session length" : "Time to outcome", fmtS(lv.latency_s ?? NaN), "", "Median of the last 10 completed, from the go cue to the outcome"],
    ["Misses", misses, misses ? "warn" : "", "No response or early touch"],
  ];
  // Now: what the last trial ran.
  const row2 = [];
  if (key === "n_choice") {
    if (last.n_options || last.paradigm) row2.push(["Options", esc(last.n_options || last.paradigm)]);
  } else if (last.paradigm) row2.push(["Mode", esc(paradigmLabel(key, last.paradigm))]);
  if (key === "move_rails") row2.push(["Rail", (last.rail || "horizontal") === "horizontal" ? "Horizontal" : "Vertical"]);
  if (key === "colour_rule") {
    row2.push(["Block", esc(last.block || "–")]);
    if (last.mapping) row2.push(["Mapping", esc(last.mapping)]);
    const accuracy = num(last.window_pct);
    row2.push(["Criterion window", Number.isFinite(accuracy) ? `${Math.round(accuracy)}%` : "–"]);
  } else if (key === "forage") {
    const searched = all.filter((r) => ["0", "1"].includes(String(r.all_found)));
    const lastS = searched[searched.length - 1];
    row2.push(["Zones found · last trial", lastS ? `${lastS.n_found}/${lastS.n_zones}` : "–"]);
    row2.push(["Warm-zone cue", last.warm_brightness === "" || last.warm_brightness == null ? "–"
      : num(last.warm_brightness) > 0 ? `${Math.round(100 * num(last.warm_brightness))}%` : "off"]);
  }
  // How he is doing: the task's right answer and its own numbers, each over its window.
  if (lv.correct) row2.push([esc(lv.correct.label), pct(lv.correct.n, lv.correct.of), "", lv.correct.hint]);
  (lv.details || []).forEach(([label, value, hint]) => row2.push([esc(label), statValue(value), "", hint]));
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
  const T = S.text, cls = (r) => T.outcome_class[r.outcome] || "none";      // trial_text.py: run_stats' groups
  const title = (r) => [`Trial ${r.trial}: ${r.outcome || "no outcome"}`, r.paradigm && paradigmLabel(key, r.paradigm),
    r.cue_colour && `cue ${r.cue_colour}`, r.target && !["either", "any"].includes(r.target) && `cued ${r.target}`, r.chosen_end && `reached ${r.chosen_end}`,
    r.perturbation && (String(r.perturbed) === "1" ? `${r.perturbation} ${r.perturb_angle_deg}°` : `${r.perturbation} not delivered`),
    r.choice && `chose ${r.choice}${r.p_chosen !== "" && r.p_chosen != null ? ` (p ${r.p_chosen})` : ""}`,
    r.outcome_latency_s && `${num(r.outcome_latency_s).toFixed(1)} s`, String(r.reversal) === "1" && "first trial after a reversal"].filter(Boolean).join(" · ");
  const strip = groups.map((g) => `<div class="blk">${g.label ? `<span class="blk-l">${esc(g.label)}</span>` : ""}<div class="cells">` +
    g.rows.map((r) => `<span class="cell o-${cls(r)}" title="${esc(title(r))}"></span>`).join("") + "</div></div>").join("");
  const counts = {};
  all.forEach((r) => { const k = cls(r); counts[k] = (counts[k] || 0) + 1; });
  const present = Object.keys(T.outcome_label).filter((k) => counts[k]);
  const legend = present.map((k) => `<span title="${esc(T.outcome_hint[k] || "")}"><i class="o-${k}"></i>${esc(T.outcome_label[k])}${withCounts ? ` <b>${counts[k]}</b>` : ""}</span>`).join("");
  return `<div class="legend">${legend}</div><div class="strip" aria-label="Trial outcomes, oldest to newest">${strip}</div>`;
}

// After a run: the whole run (run_summary.py on the server), laid out for the session notes.
function renderRunSummary(d, key, all) {
  const sm = d.summary, session = isSessionTask(key);
  const frac = (n, of) => (of ? `${Math.round(100 * n / of)}% <small>${n}/${of}</small>` : "–");
  const thirds = (xs) => `${xs.map((x) => (x == null ? "–" : x)).join("/")}%`;
  const juice = juiceOf(d), juiceNote = juiceText(juice, true);
  const t0 = num(all[0].t_start), t1 = num(all[all.length - 1].t_end);
  const row1 = [
    ["Completed", frac(sm.completed, sm.counted), "", `${session ? "Sessions" : "Trials"} that ended in a response, right or wrong, of all ${session ? "sessions" : "trials"} that were not aborted (Stop, Pause and probes left out)`],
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
