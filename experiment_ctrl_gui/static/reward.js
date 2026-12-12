"use strict";
// The run bar's reward step: valve time, mL per reward, -10 / +10 ms and the volume popover.

// mL per reward, from the valve calibration (juice.js holds the sums, and fmtMl).
function rewardVolume(ms, count = 1, gap = null) { return rewardVolumeFrom(S.cal, ms, count, gap); }

// The run bar's reward: the valve time (and pulses) in effect, mL per reward, -10 / +10 ms, and a popover to set
// it by volume or save it to the monkey's profile. Live while the experiment runs (from the next trial).
function renderRewardBar() {
  const box = $("#reward-bar"), d = S.params[S.selected];
  const par = (n) => d && d.params.find((x) => x.name === n);
  if (!par("reward_pulse.pulse_ms")) { box.className = "rb-step rb-reward none"; box.innerHTML = ""; return; }
  if (box.contains(document.activeElement) && document.activeElement.tagName === "INPUT") return;   // typing in the popover
  box.className = "rb-step rb-reward";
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
  box.innerHTML = `<div class="rb-lab"><span class="step-num">4</span>Reward${running ? " · live" : ""}</div>
    <div class="rw"><span class="big">${esc(fmt(ms, n))}</span>${volTxt}
      <button class="btn small step" data-d="-${REWARD_STEP_MS}" title="Decrease valve time by ${REWARD_STEP_MS} ms${running ? ", from the next trial" : ", for the next run"}">−${REWARD_STEP_MS}</button>
      <button class="btn small step" data-d="${REWARD_STEP_MS}" title="Increase valve time by ${REWARD_STEP_MS} ms${running ? ", from the next trial" : ", for the next run"}">+${REWARD_STEP_MS}</button>
      <button class="btn small" id="rw-more" title="Set reward volume or save it to the profile">mL…</button></div>
    ${nx !== undefined ? `<div class="rb-sub nxt">→ ${esc(fmt(nx, n))} from the next trial</div>` : ""}<div class="rb-sub${nx !== undefined ? " hidden" : ""}">${pv ? `${esc(who)}'s profile${own ? ` (this task)` : ""}: ${esc(fmt(pv.ms, pv.n))}${off ? " · differs" : ""}` : layered && who && who !== "test" ? "no profile" : "&nbsp;"}</div>` +
    (S.rewardPop ? `<div class="pop">
      ${S.cal && S.cal.profiles.length ? `<div class="row"><label>Set by volume <input type="number" id="rw-ml" step="0.05" min="0.3" max="5" value="${vol.ml != null ? vol.ml.toFixed(2) : ""}"> mL per reward</label><button class="btn small" id="rw-set">Set</button></div>
        ${vol.note ? `<div class="row warn-text">⚠ ${esc(vol.note)}</div>` : ""}<div class="row muted">Calibration ${esc(S.cal.set)} (±10 %)</div>` : `<div class="row muted">No reward calibration found.</div>`}
      ${off ? `<div class="row"><button class="btn small" id="rw-save">Save to ${esc(who)}'s profile…</button></div>` : ""}
      <div class="row muted">Set the pulse count and gap in the Task tab.</div></div>` : "");
  box.querySelectorAll(".step").forEach((b) => b.onclick = () => setParam("reward_pulse.pulse_ms", Math.max(10, Number(nx ?? ms) + Number(b.dataset.d))));
  $("#rw-more").onclick = () => { S.rewardPop = !S.rewardPop; renderRewardBar(); if (S.rewardPop) $("#rw-ml")?.focus(); };
  if (paramMode() === "waiting") box.querySelectorAll(".step, #rw-set").forEach((x) => { x.disabled = true; x.title = WAITING_HELP; });
  const set = $("#rw-set");
  if (set) set.onclick = async () => {
    let w; try { w = await api(`/api/reward/width?ml=${encodeURIComponent($("#rw-ml").value)}&count=${n}`); } catch (e) { toast(e.message, "err"); return; }
    const r = await setParam("reward_pulse.pulse_ms", w.ms);
    if (r) { toast(`${fmtMl(w.ml)} per reward = ${n > 1 ? `${n} × ` : ""}${w.ms} ms${w.status === "extrapolated" ? " (extrapolated)" : ""}`, "ok"); S.rewardPop = false; renderRewardBar(); }
  };
  const sv = $("#rw-save");
  if (sv) sv.onclick = () => { S.rewardPop = false; renderRewardBar(); openSaveDialog(true); };
}
