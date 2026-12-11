"use strict";
// The generated maze's drawing on its Task view.

// The generated maze (maze_gen): drawn on its Task view from the server (helpers/maze_gen.py builds it, so the drawing
// is the maze the node holds the arm to), as the monkey sees it, with New maze (a random seed) and Today's maze.
function mazePreview(mode) {
  const box = document.createElement("div"); box.className = "maze-preview";
  box.innerHTML = `<div class="maze-svg muted small">Drawing the maze…</div><div class="maze-cap small muted"></div>` +
    `<div class="maze-actions"><button class="btn small" data-maze="new">New maze</button>` +
    `<button class="btn small" data-maze="today">Today's maze</button></div>`;
  const when = mode === "running" ? "from the next trial" : "for the next run";
  box.querySelector('[data-maze="new"]').title = `Draw a different maze ${when} (a random maze number)`;
  box.querySelector('[data-maze="today"]').title = `Back to today's maze for this monkey ${when} (maze number 0)`;
  box.querySelector('[data-maze="new"]').onclick = () => setParam("maze.seed", 100000 + Math.floor(Math.random() * 900000));
  box.querySelector('[data-maze="today"]').onclick = () => setParam("maze.seed", 0);
  box.querySelector('[data-maze="new"]').disabled = mode === "waiting";      // a Start waits for Use: settings locked
  api(`/api/maze/${S.selected}`).then((m) => {
    const svg = box.querySelector(".maze-svg"), cap = box.querySelector(".maze-cap");
    if (!m.maze) { svg.className = "maze-svg small warn"; svg.textContent = m.error || "No maze"; return; }
    const d = m.maze;
    svg.className = "maze-svg"; svg.innerHTML = mazeSvg(d);
    box.querySelector('[data-maze="today"]').disabled = d.todays || mode === "waiting";
    cap.textContent = [`Route ${(d.route_len_m * 100).toFixed(0)} cm`, `${d.turns} turn${d.turns === 1 ? "" : "s"}`,
      `${d.forks} fork${d.forks === 1 ? "" : "s"}`, d.radius > 0 ? `corners ${(d.radius * 100).toFixed(1)} cm` : "sharp corners",
      ...((d.rooms || []).length ? ["room at the forks"] : []),
      `maze ${d.seed}${d.todays ? " (today's)" : ""}`].join(" · ") + (m.pending ? " · from the next trial" : "");
  }).catch((e) => { box.querySelector(".maze-svg").textContent = `Could not draw the maze: ${e.message}`; });
  return box;
}
function mazeSvg(d) {
  const m = 0.015, { left, right, depth } = d.area, w = left + right + 2 * m, h = depth + 2 * m;
  const X = (a) => (a + left + m).toFixed(4), Y = (b) => (-b + m).toFixed(4);
  const dots = [];
  for (let a = -Math.floor(left / d.cell + 1e-9) * d.cell; a <= right + 1e-9; a += d.cell)
    for (let b = 0; b >= -depth - 1e-9; b -= d.cell) dots.push(`<circle class="mz-dot" cx="${X(a)}" cy="${Y(b)}" r="0.0012"/>`);
  const edges = d.edges.map((e) => `<polyline class="${e.path ? "mz-dead" : "mz-route"}" points="${e.pts.map(([a, b]) => `${X(a)},${Y(b)}`).join(" ")}"/>`);
  const rooms = (d.rooms || []).map((pts) => `<polygon class="mz-play" points="${pts.map(([a, b]) => `${X(a)},${Y(b)}`).join(" ")}"/>`);
  const nodes = d.nodes.map((n) => {
    const [a, b] = n.p;
    if (n.kind === "start") return `<circle class="mz-start" cx="${X(a)}" cy="${Y(b)}" r="0.005"/><text class="mz-lab" x="${X(a)}" y="${Y(b + 0.009)}">start</text>`;
    if (n.kind === "goal") return `<circle class="mz-goal" cx="${X(a)}" cy="${Y(b)}" r="0.006"/><text class="mz-lab" x="${X(a)}" y="${Y(b - 0.014)}">goal</text>`;
    if (n.kind === "dead_end") return `<circle class="mz-end" cx="${X(a)}" cy="${Y(b)}" r="0.003"/>`;
    return "";
  });
  const bar = `<line class="mz-bar" x1="${X(-left)}" y1="${Y(-depth - m * 0.55)}" x2="${X(-left + 0.05)}" y2="${Y(-depth - m * 0.55)}"/>` +
    `<text class="mz-lab" x="${X(-left + 0.025)}" y="${Y(-depth - m * 0.3)}">5 cm</text>`;
  return `<svg viewBox="0 0 ${w.toFixed(4)} ${h.toFixed(4)}" role="img" aria-label="The maze, as the monkey sees it: the start at the top, the goal and the dead ends">` +
    `<rect class="mz-area" x="${X(-left)}" y="${Y(0)}" width="${(left + right).toFixed(4)}" height="${depth.toFixed(4)}"/>` +
    dots.join("") + rooms.join("") + edges.join("") + nodes.join("") + bar + `</svg>`;
}
