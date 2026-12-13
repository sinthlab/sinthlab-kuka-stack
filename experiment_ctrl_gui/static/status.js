"use strict";
// The run bar's buttons, lamp and status pills, the banner, and the status card (trial, phase, step strip, the
// SmartPad's report). The words for steps and phases come from the server (S.text, GET /api/trial_text).

// ---------------------------------------------------------------- controls + status
// The run lamp at the left of the run bar: one colour and symbol per state (style.css .run-lamp).
function setLamp(kind, text) {
  const l = $("#run-lamp");
  l.className = `run-lamp ${kind}`; l.textContent = { run: "▶", pause: "❚❚", warn: "…", err: "!", idle: "" }[kind];
  l.title = text; l.setAttribute("aria-label", `Run state: ${text}`);
}
// Why the go cue was not confirmed: the status's phase_arg for go_cue_failed. A sentence (helpers/cue_failures
// go_cue_reason, #91): what failed and at which stage, then ": " and what to check. Before #91 a bare token ("visual").
function goCueReason(arg) {
  const full = String(arg || "").trim(), at = full.indexOf(": ");
  const hint = at < 0 ? "" : full.slice(at + 2).replace(/\.$/, "");
  return { short: at < 0 ? full : full.slice(0, at), hint: hint && hint[0].toUpperCase() + hint.slice(1), full };
}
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
  $("#btn-park").classList.toggle("hidden", !mine);
  $("#btn-park").disabled = !s || !!s.held;
  const showStatus = !!(s || r.state !== "idle");
  if (showStatus === $("#status-card").classList.contains("hidden")) {
    $("#status-card").classList.toggle("hidden", !showStatus);
    viewCard(showStatus);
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
  else if (s && s.phase === "arm_lost") { pl.className = "pill err"; pl.textContent = `Arm lost · ${expLabel(s.experiment)}`; }
  else if (s && s.phase === "park_mismatch") { pl.className = "pill warn"; pl.textContent = `Refused · ${expLabel(s.experiment)}`; }
  else if (s && s.held && s.paused && s.pause_note === "calibrated") { pl.className = "pill pause"; pl.textContent = `Calibrated, waiting · ${expLabel(s.experiment)}`; }
  else if (s && s.held && s.paused) { pl.className = "pill pause"; pl.textContent = `Paused · ${expLabel(s.experiment)}`; }
  else if (s && s.held) { pl.className = "pill pause"; pl.textContent = `Parked · ${expLabel(s.experiment)}`; }
  else if (s) { pl.className = "pill run"; pl.textContent = `${external ? "External · " : ""}${expLabel(s.experiment)} · trial ${s.trial}`; }
  else if (mine) { pl.className = "pill warn"; pl.textContent = `Starting ${exp(r.experiment)?.label ?? ""}…`; }
  else if (pending) { pl.className = "pill warn"; pl.textContent = `Waiting for the SmartPad · ${pending.task}`; }
  else if (r.exit_failed) {          // until the next Start
    pl.className = "pill err";
    pl.textContent = r.forced ? `Last launch did not stop cleanly (needed ${r.forced})` : `Last launch failed (exit ${r.exit_code})`;
  }
  else { pl.className = "pill"; pl.textContent = r.exit_code != null ? `Idle (last exit ${r.exit_code})` : "Idle"; }
  const fault = (!a.ros.available && !a.ros.demo) || pl.classList.contains("err")
    || (s && ["safety_trip", "park_mismatch", "arm_lost"].includes(s.phase));
  // The SmartPad app's own move (start-up, settling, a park) waits for Start on the SmartPad (server.py _smartpad_app).
  const sp = a.smartpad_app, spPaused = !!(sp && sp.alive && sp.paused);
  const pausedText = spPaused ? `SmartPad: motion paused${sp.mode && sp.mode !== "unknown" ? ` (${sp.mode})` : ""}. `
    + (sp.press || "Hold the enabling switch and press Start on the SmartPad.") : "";
  const lampText = !a.ros.available && !a.ros.demo ? `ROS not available · ${pl.textContent}` : pl.textContent;
  setLamp(fault ? "err" : spPaused ? "warn" : pl.classList.contains("run") ? "run" : pl.classList.contains("pause") ? "pause"
    : pl.classList.contains("warn") ? "warn" : "idle",
    spPaused ? (fault ? `${lampText} · ${pausedText}` : pausedText) : lampText);     // a fault keeps its own text first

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
  if (s && s.phase === "arm_lost") { msg = `ROS lost control of the arm (${s.phase_arg}). The launch is ending so the SmartPad app holds the arm. Clear the space around it, then choose Move to park on the SmartPad.`; }
  if (s && s.phase === "go_cue_failed") {
    const why = goCueReason(s.phase_arg);
    msg = `Go cue not confirmed${why.short ? `: ${why.short}` : ""}.${why.hint ? ` ${why.hint}.` : ""} Press Stop to end the run.`;
  }
  if (s && s.phase === "early_touch") { msg = "Early touch. The apple moved before the go cue. The trial ends without reward. The arm parks and waits before the next trial."; }
  // Nothing moves until Start, so the paused sentence comes before every other message; after a fault's, which stays.
  if (spPaused) { if (fault && msg) msg = `${msg} ${pausedText}`; else { msg = pausedText; cls = "banner paused"; } }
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
  const phaseName = s ? (s.held && !["park_mismatch", "tare_saved", "tare_not_saved", "arm_lost"].includes(s.phase) ? (s.paused ? (s.pause_note ? `paused_${s.pause_note}` : "paused_held") : "stopped") : s.phase) : null;
  const text = s ? ((S.text.phases_by_task[s.experiment] || {})[phaseName] ?? S.text.phases[phaseName] ?? phaseName) : "Not running";
  const goFail = s && phaseName === "go_cue_failed" && s.phase_arg ? goCueReason(s.phase_arg) : null;
  $("#st-phase").textContent = goFail ? `Go cue not confirmed: ${goFail.short}` : text;
  $("#st-phase").title = goFail ? goFail.full : "";
  $("#st-phase-t").textContent = s ? `${Math.max(0, (Date.now() / 1000 - s.phase_t)).toFixed(0)} s` : "–";

  const key = s ? s.experiment : S.selected;
  const steps = stepsFor(key);
  const cur = s ? S.text.step_of[s.phase] ?? s.phase : null;     // a phase shown as another step (a wrong reach: reach)
  let idx = steps.indexOf(cur);
  if (idx < 0 && s) {   // a cue/ack token: keep the last real step highlighted
    const last = [...S.events].reverse().find((e) => steps.includes(e.phase));
    idx = last ? steps.indexOf(last.phase) : -1;
  }
  $("#steps").innerHTML = steps.map((st, i) =>
    `<li class="${!s ? "" : i < idx ? "done" : i === idx ? "now" : ""}">${esc(S.text.steps[st] || st)}</li>`).join("");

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
