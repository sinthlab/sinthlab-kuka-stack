"use strict";
// The run bar's monkey step: the monkey, its profile, Save to profile and the profile dialog.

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
  $("#num-monkey").classList.toggle("done", !!cur); $("#num-monkey").textContent = cur ? "✓" : "1";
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
// The profile tasks (experiments.PROFILE: the Reach Map, run once or twice per animal), under the profile's Reach
// section rather than in the task menu: when it last set the reach, and a button that selects it (Start runs it).
function profileTasks(pr) {
  const leg = [...document.querySelectorAll("#profile-fields legend")].find((l) => l.textContent === "Reach");
  if (!leg) return;
  const groups = S.groups.filter((g) => !g.menu).map((g) => g.key), rk = runningKey(), map = pr.profile && pr.profile.reach_map;
  for (const e of S.experiments.filter((x) => groups.includes(x.group))) {
    const row = document.createElement("div"); row.className = "pf-tasks";
    const b = document.createElement("button"); b.type = "button"; b.className = "btn small";
    b.textContent = `Run the ${e.label}…`; b.disabled = !!rk;
    b.title = rk ? `Stop ${expLabel(rk)} first` : `${e.summary} Selects ${e.label}; press Start to run it.`;
    b.onclick = () => { $("#profile-dlg").close(); select(e.key); };
    const when = document.createElement("span");
    when.textContent = e.key !== "reach_map" ? "" : map ? `Last set from the ${e.label} on ${map.saved || "?"} (${map.n_movements ?? "?"} movements).`
      : `Not yet measured with the ${e.label}.`;
    row.append(b, when);
    leg.parentElement.querySelector(".pf-help").after(row);
  }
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
  profileTasks(pr);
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
