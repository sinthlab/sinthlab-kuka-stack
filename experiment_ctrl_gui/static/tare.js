// The standalone tare calibration (experiment_ctrl_gui/tare.py): the selected task's saved calibration, its age,
// and Calibrate, which runs the task's own launch alone with the chair empty, and Calibrate all, which does that once
// per start pose and stiffness profile the tasks use. In the run bar's Set-up step, for the tasks that have the
// calibration (the free-move tasks); during a run the buttons stay, greyed, so the bar keeps its shape. The step is ticked while the tare needs nothing before
// Start (valid, off, measured at Start, or not used), and during a run. Uses S, act and statusLive (state.js) and $, esc and api (common.js).
const TARE = { key: null, data: null, busy: false };

function tareIdle() {
  const a = S.app;
  return !!a && a.runner.state === "idle" && !statusLive() && !a.external;
}

function renderTare() {
  const card = $("#tare-card"), d = TARE.data;
  const show = !!(d && d.applies && TARE.key === S.selected && tareIdle());
  const num = $("#num-setup"), running = !!(S.app && S.app.runner.state !== "idle");
  if (running || (d && TARE.key === S.selected)) {   // a run under way got past the set-up
    const done = running || !d.applies || !d.enabled || d.valid || d.source === "here";
    num.classList.toggle("done", done); num.textContent = done ? "✓" : "2";
  }
  const busyRun = !!S.app && !tareIdle();
  card.classList.toggle("hidden", !show && !busyRun);
  if (!show) {
    if (busyRun) {
      const cal = TARE.busy || (statusLive() && statusLive().phase === "tare_calibration");
      $("#tare-text").innerHTML = `<span class="muted">${cal ? "Calibrating…" : "Fixed during the run"}</span>`;
      card.title = "The tare in use was set at Start; Calibrate works again once the run has stopped.";
      $("#btn-calibrate").disabled = $("#btn-calibrate-all").disabled = true;
    }
    return;
  }
  const rec = d.record;
  let text, hint = "";
  if (!d.enabled) text = `<span class="muted">Calibration off</span>`, hint = "Off: each trial's quiet window measures the tare. ";
  else if (d.valid) text = `Last calibrated <span class="ok">${esc(rec.ago)}</span>`;
  else if (d.source === "here") text = `<span class="muted">Calibrates at Start</span>`;
  else {
    text = `<span class="warn">${rec ? `Last calibrated ${esc(rec.ago)}: too old` : "Not calibrated at this pose"}</span>`;
    hint = d.source === "saved" ? "Calibrate with the chair empty before Start. " : "Start will calibrate in the run. ";
  }
  $("#tare-text").innerHTML = text;
  card.title = "The tare: the force the sensor reads with nothing touching the apple. " + hint + (rec ? `Measured ${rec.measured_at} by ${rec.by}: tare ${rec.tare_n.join(", ")} N. ` : "")
    + `Valid ${d.max_age_h} h, under ${d.profile}.`
    + (d.shared_with.length ? ` Also serves ${d.shared_with.join(", ")}.` : "");
  $("#btn-calibrate").disabled = TARE.busy || !d.enabled;
  const all = $("#btn-calibrate-all");
  all.disabled = TARE.busy || d.all_running || !d.all.length;
  // Greyed because there is nothing to do: say so on the button, not only on hover (rig results follow-up 11).
  all.textContent = d.all.length ? "Calibrate all" : "All calibrated";
  all.title = d.all.length ? `One launch per start pose: ${d.all.join("; ")}`
    : `Every start pose was calibrated in the last ${d.fresh_min} min`;
}

async function refreshTare() {
  const key = S.selected;
  if (!key || !tareIdle()) { renderTare(); return; }
  try {
    TARE.data = await api(`/api/tare?exp=${encodeURIComponent(key)}`);
    TARE.key = key;
  } catch { TARE.data = null; }
  renderTare();
}

$("#btn-calibrate").onclick = async () => {
  const label = (S.experiments.find((e) => e.key === S.selected) || {}).label || S.selected;
  if (!confirm(`Calibrate the tare at ${label}'s start pose?\n\nThe chair must be empty. The dashboard sends this task's settings to the SmartPad app: tap Use if it asks. The arm moves to the start pose, holds still for about 4 s untouched, parks, and the launch ends by itself.`)) return;
  TARE.busy = true; renderTare();
  await act(() => api("/api/tare/calibrate", { experiment: S.selected }), "Calibrating");
  TARE.busy = false; refreshTare();
};

$("#btn-calibrate-all").onclick = async () => {
  const all = (TARE.data && TARE.data.all) || [];
  if (!confirm(`Calibrate all: ${all.length} launch${all.length === 1 ? "" : "es"}, one per start pose.\n\n`
    + all.map((t, i) => `${i + 1}. ${t}`).join("\n")
    + `\n\nThe chair must be empty throughout. The SmartPad app stays alive between launches: tap Use when it asks for another stiffness profile. `
    + `Each launch moves the arm to its start pose, holds about 4 s untouched, parks and ends; the next starts by itself. `
    + `Stop ends the sequence.`)) return;
  TARE.busy = true; renderTare();
  await act(() => api("/api/tare/calibrate_all", {}), "Calibrating all");
  TARE.busy = false; refreshTare();
};

setInterval(refreshTare, 3000);
refreshTare();
