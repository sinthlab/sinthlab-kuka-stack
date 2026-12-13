"use strict";
// The session card's Session history view: today's settings against the subject's last sessions.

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
  // The run's numbers as sessions.csv keeps them (helpers/run_stats.py: the same as the end-of-run summary).
  // A row written before they were (not yet rebuilt by analysis/outcome_tables.py) shows "–".
  const pctOf = (v) => (v !== "" && v != null ? `${v}%` : "–");
  const glance = [["Trials", lastS.n_monkey_trials ?? "–"], ["Completed", pctOf(lastS.pct_completed)]];
  if (lastS.pct_right !== "" && lastS.pct_right != null) glance.push(["Correct", pctOf(lastS.pct_right)]);
  glance.push(["Rewards", `${lastS.n_rewards} <small>${(num(lastS.reward_ms) / 1000 || 0).toFixed(1)} s valve</small>`],
    ["Duration", lastS.duration_min !== "" ? `${lastS.duration_min} min` : "–"]);
  // Then the task's own columns. The old common ones (before 2026-12) are left out too.
  const common = new Set([...(h.common_columns || []), "n_trials", "n_success", "success_pct"]);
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
    // Settings that go together (Foraging's zone count and radius) can be refused in one order and fit in the
    // other, so a refused one is tried again once the rest are in, while that lets another through.
    let left = pairs, why = {};
    for (let progress = true; left.length && progress;) {
      const refused = [];
      for (const [name, val] of left) {
        try {
          const r = await api(`/api/params/${sessionKey()}`, { name, value: parseVal(val) });
          if (r?.warning) toast(r.warning, "err");
        }
        catch (e) { refused.push([name, val]); why[name] = e.message; }
      }
      progress = refused.length < left.length;
      left = refused;
    }
    await loadParams(sessionKey(), true); renderExperiments(); renderControls();
    const n = pairs.length - left.length, copied = `${n} ${n === 1 ? "setting copied" : "settings copied"} for the next run`;
    if (!pairs.length) toast("Already the same as last session", "ok");
    else if (!left.length) toast(copied, "ok");
    else toast(`${copied}; ${left.length} refused: ${left.map(([name]) => `${name} (${why[name]})`).join("; ")}`, "err");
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
