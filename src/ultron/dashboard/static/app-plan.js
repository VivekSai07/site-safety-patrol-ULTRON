// The site plan: the robot's map (occupancy grid) when it has sent one, else the round's site outline.
// The plan does not move under the mouse; zoom, fit and "bigger" are buttons. Robot tools (goal, no-go
// lines) use the pointer on the plan while they are switched on.

const Z = {k: 1, ox: 0, oy: 0, kFit: 1, key: ''};   // pixels per metre, offset of the plan's top-left in pixels
let frame = {b: [0, 0, 12, 9]};                       // world bounds of what is drawn (x0, y0, x1, y1), metres, y up

function svgEl(tag, attrs, text) {
  const node = document.createElementNS(SVGNS, tag);
  for (const [k, v] of Object.entries(attrs || {})) if (v !== null && v !== undefined) node.setAttribute(k, v);
  if (text !== undefined) node.textContent = text;
  return node;
}
const fullMap = () => document.body.classList.contains('full-map');
const narrow = () => innerWidth <= 760;

// What to draw for the round on screen.
function planModel() {
  const round = shownRound();
  const m = round && round.mission;
  const live = !!(round && round.live);
  const L = A.live;
  let b;
  const g = round && round.grid;
  if (g) b = [g.origin[0], g.origin[1], g.origin[0] + g.width * g.resolution, g.origin[1] + g.height * g.resolution];
  else if (m && m.map && m.map.bounds) b = m.map.bounds;
  else {
    const pts = [...((round && round.trail) || []), ...((round && round.records) || []).map(r => r.position).filter(Boolean)];
    b = pts.length ? [Math.min(...pts.map(p => p[0])) - 1, Math.min(...pts.map(p => p[1])) - 1, Math.max(...pts.map(p => p[0])) + 1, Math.max(...pts.map(p => p[1])) + 1] : [0, 0, 12, 9];
  }
  const ask = A.view.tab === 'ask' && typeof askPins === 'function' ? {pins: askPins(), path: askPath()} : {pins: [], path: []};
  if (!g && !(m && m.map && m.map.bounds) && ask.pins.length) {   // no floor plan: make room for the answer's objects
    const pts = [...ask.pins.map(p => p.pos), ...ask.path, ...((round && round.trail) || [])];
    b = [Math.min(...pts.map(p => p[0])) - 1, Math.min(...pts.map(p => p[1])) - 1, Math.max(...pts.map(p => p[0])) + 1, Math.max(...pts.map(p => p[1])) + 1];
  }
  const pins = ((round && round.records) || []).filter(r => r.position).map(r => ({asset: r.asset_id, status: r.status, pos: r.position,
    open: live && !!openAlert(r.asset_id)}));
  return {round, key: `${round ? round.id : '-'}|${b.map(v => v.toFixed(2)).join(',')}`, b, grid: g, gridHref: round && round.gridHref,
    keepouts: !g && m && m.map ? m.map.keepouts || [] : [], zone: !g && !!(m && m.map && m.map.bounds), base: m && m.map && m.map.base,
    trail: (round && round.trail) || [], pins, robot: live && L.pose ? L.pose : null, goal: live ? L.goal : null,
    fence: live && L.fence ? L.fence : null, objects: ((round && round.objects) || []).filter(c => c.position), ask};
}

function freeArea() {
  const r = $('map').getBoundingClientRect();
  // Layout edge of the sidebar, not its on-screen box: right after "restore" the sidebar is still sliding
  // back in (CSS transform), and getBoundingClientRect() would report it off screen.
  const side = $('side');
  const L = narrow() || fullMap() ? 20 : side.offsetLeft + side.offsetWidth + 32;
  return {r, L, R: narrow() ? 64 : 76, T: narrow() ? 56 : 80, B: 40};
}
function fit() {
  const b = frame.b, W = b[2] - b[0], H = b[3] - b[1];
  const {r, L, R, T, B} = freeArea(), cw = Math.max(40, r.width - L - R), ch = Math.max(40, r.height - T - B);
  Z.k = Z.kFit = Math.max(4, Math.min(cw / W, ch / H));
  Z.ox = L + (cw - W * Z.k) / 2; Z.oy = T + (ch - H * Z.k) / 2;
}
let fitQueued = false;
function fitSoon() { Z.key = ''; if (!fitQueued) { fitQueued = true; requestAnimationFrame(() => { fitQueued = false; draw(); }); } }
function zoomBy(f) {
  const {r, L, R, T, B} = freeArea();
  let sx = L + (r.width - L - R) / 2, sy = T + (r.height - T - B) / 2;
  const sel = A.view.ladder && planModel().pins.find(p => p.asset === A.view.ladder);
  if (sel) { const [x, y] = P(sel.pos[0], sel.pos[1]); sx = Z.ox + x * Z.k; sy = Z.oy + y * Z.k; }
  const nk = Math.max(Z.kFit * 0.6, Math.min(Z.kFit * 8, Z.k * f));
  Z.ox = sx - (sx - Z.ox) * nk / Z.k; Z.oy = sy - (sy - Z.oy) * nk / Z.k; Z.k = nk;
  draw();
}
function showOnPlan(asset) {
  const pin = planModel().pins.find(p => p.asset === asset);
  if (!pin) return;
  if (narrow()) $('map').scrollIntoView({behavior: 'smooth', block: 'start'});
  const {r, L, R, T, B} = freeArea(), [x, y] = P(pin.pos[0], pin.pos[1]);
  Z.k = Math.max(Z.k, Z.kFit * 1.6);
  Z.ox = L + (r.width - L - R) / 2 - x * Z.k; Z.oy = T + (r.height - T - B) / 2 - y * Z.k;
  draw();
}
function showPoint(pos) {
  if (narrow()) $('map').scrollIntoView({behavior: 'smooth', block: 'start'});
  const {r, L, R, T, B} = freeArea(), [x, y] = P(pos[0], pos[1]);
  Z.k = Math.max(Z.k, Z.kFit * 1.6);
  Z.ox = L + (r.width - L - R) / 2 - x * Z.k; Z.oy = T + (r.height - T - B) / 2 - y * Z.k;
  draw();
}
// World (metres, y up) -> plan units (metres from the top-left of the bounds, y down)
const P = (x, y) => [x - frame.b[0], frame.b[3] - y];

function draw() {
  const svg = $('map');
  const M = planModel();
  frame = {b: M.b};
  if (M.key !== Z.key) { Z.key = M.key; fit(); }
  const r = svg.getBoundingClientRect();
  if (!r.width || !r.height) return;
  const k = Z.k, u = n => n / k, W = M.b[2] - M.b[0], H = M.b[3] - M.b[1];
  svg.setAttribute('viewBox', `${-Z.ox / k} ${-Z.oy / k} ${r.width / k} ${r.height / k}`);
  const at = (x, y, sc = 1) => `translate(${x} ${y}) scale(${u(sc)})`;   // children drawn in screen pixels
  const out = [];
  if (M.gridHref) out.push(svgEl('image', {class: 'floor-img', href: M.gridHref, x: 0, y: 0, width: W, height: H, preserveAspectRatio: 'none'}));
  else if (M.zone) out.push(svgEl('rect', {x: 0, y: 0, width: W, height: H, rx: u(10), fill: 'var(--floor)', stroke: 'var(--wall)', 'stroke-width': u(5)}));
  for (const [a, b, c, d] of M.keepouts) { const [x, y] = P(a, d); out.push(svgEl('rect', {x, y, width: c - a, height: d - b, rx: u(4), fill: 'var(--keepout)'})); }
  if (M.fence && M.fence.polygon) out.push(svgEl('polygon', {points: M.fence.polygon.map(([x, y]) => P(x, y).join(',')).join(' '), fill: 'none',
    stroke: 'var(--nogo)', 'stroke-width': u(2.5), 'stroke-dasharray': `${u(8)} ${u(6)}`}));
  if (M.trail.length > 1) out.push(svgEl('polyline', {points: M.trail.map(([x, y]) => P(x, y).join(',')).join(' '), fill: 'none',
    stroke: 'var(--blue)', 'stroke-width': u(4), 'stroke-linejoin': 'round', 'stroke-linecap': 'round', opacity: '.35'}));
  // no-go lines, numbered so a warning in the Robot tab can be matched to one
  const lines = (M.fence && M.fence.lines) || [];
  lines.forEach((line, i) => {
    const hot = A.tool === 'delete' && A.hover === i;
    out.push(noGo(line, u, hot ? 7 : 4, A.tool === 'delete' && !hot ? '.7' : '1'));
    const [[x0, y0], [x1, y1]] = line, n = Math.hypot(x1 - x0, y1 - y0) || 1;
    const [lx, ly] = P((x0 + x1) / 2 - 0.35 * (y1 - y0) / n, (y0 + y1) / 2 + 0.35 * (x1 - x0) / n);
    out.push(svgEl('text', {class: 'line-no', transform: at(lx, ly), 'text-anchor': 'middle', 'dominant-baseline': 'central'}, String(i + 1)));
  });
  for (const [x, y] of A.loose) { const [px, py] = P(x, y); out.push(svgEl('circle', {cx: px, cy: py, r: u(12), fill: 'none', stroke: 'var(--amber)', 'stroke-width': u(3)})); }
  if (A.drawing) {
    const draft = A.cursor ? A.drawing.concat([A.cursor]) : A.drawing;
    if (draft.length) out.push(noGo(draft, u, 4, '.6'));
  }
  if (M.base) { const [bx, by] = P(M.base[0], M.base[1]); out.push(svgEl('text', {class: 'plan-label', transform: at(bx, by), y: 34, 'text-anchor': 'middle'}, t('plan.start'))); }
  for (const c of M.objects) {
    const [x, y] = P(c.position[0], c.position[1]);
    out.push(svgEl('rect', {transform: `${at(x, y)} rotate(45)`, x: -5, y: -5, width: 10, height: 10, rx: 2, fill: 'var(--text-2)', opacity: '.7', 'aria-hidden': 'true'}));
  }
  // Ask tab: the newest answer's objects (and the latest patrol's path, what it covered)
  if (M.ask.path.length > 1) out.push(svgEl('polyline', {points: M.ask.path.map(([x, y]) => P(x, y).join(',')).join(' '), fill: 'none',
    stroke: 'var(--text-2)', 'stroke-width': u(2.5), 'stroke-dasharray': `${u(6)} ${u(5)}`, 'stroke-linejoin': 'round', opacity: '.55'}));
  for (const p of M.ask.pins.slice().sort((a, b) => (a.id === A.ask.focus) - (b.id === A.ask.focus))) {
    const [x, y] = P(p.pos[0], p.pos[1]), focus = p.id === A.ask.focus;
    const g = svgEl('g', {class: 'pin', tabindex: '0', role: 'button', 'aria-label': p.id, transform: at(x, y, focus ? 1.25 : 1)});
    g.append(svgEl('circle', {class: 'pin-ring', r: 15, fill: '#fff', stroke: focus ? 'var(--blue)' : 'none', 'stroke-width': 3}));
    g.append(svgEl('rect', {x: -10, y: -10, width: 20, height: 20, rx: 5,
      fill: `var(--${p.open ? 'amber' : p.deciding ? 'green' : 'text-2'})`}));
    const lw = p.id.length * 7.2 + 14;
    g.append(svgEl('rect', {class: 'pin-label-bg', x: -lw / 2, y: 20, width: lw, height: 22, rx: 11}));
    g.append(svgEl('text', {class: 'pin-label', y: 35, 'text-anchor': 'middle'}, p.id));
    const go = () => { if (!A.tool) focusObject(p.id); };
    g.addEventListener('click', e => { e.stopPropagation(); go(); });
    g.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); go(); } });
    out.push(g);
  }
  // ladder pins; a label is left out where it would sit on top of another (the selected one wins)
  const sel = A.view.ladder;
  const pins = M.pins.slice().sort((a, b) => (b.asset === sel) - (a.asset === sel) || (ORDER[a.status] ?? 9) - (ORDER[b.status] ?? 9));
  const placed = [];
  const pinNodes = pins.map(p => {
    const [x, y] = P(p.pos[0], p.pos[1]), sx = Z.ox + x * k, sy = Z.oy + y * k;
    const label = ladderName(p.asset), lw = label.length * 7.2 + 16;
    const clash = placed.some(q => Math.abs(q[0] - sx) < (q[2] + lw) / 2 + 6 && Math.abs(q[1] - sy) < 28);
    if (!clash) placed.push([sx, sy, lw]);
    const selected = p.asset === sel;
    const g = svgEl('g', {class: 'pin', tabindex: '0', role: 'button', 'aria-label': `${label}, ${t(`st.${p.status}`)}`, transform: at(x, y, selected ? 1.25 : 1)});
    g.append(svgEl('circle', {class: 'pin-ring', r: 17, fill: '#fff', stroke: selected ? 'var(--blue)' : 'none', 'stroke-width': selected ? 3 : 0}));
    g.append(svgEl('circle', {r: 14, fill: `var(--${{FLAGGED: 'red', MANUAL_REVIEW: 'amber', AUTOMATED_PASS: 'green'}[p.status] || 'blue'})`}));
    g.append(glyph(p.status));
    if (p.open) g.append(svgEl('circle', {cx: 12, cy: -12, r: 6, fill: 'var(--red)', stroke: '#fff', 'stroke-width': 2}));
    if (!clash || selected) {
      g.append(svgEl('rect', {class: 'pin-label-bg', x: -lw / 2, y: 22, width: lw, height: 22, rx: 11}));
      g.append(svgEl('text', {class: 'pin-label', y: 37, 'text-anchor': 'middle'}, label));
    }
    const go = () => { if (!A.tool) nav({ladder: p.asset}); };
    g.addEventListener('click', e => { e.stopPropagation(); go(); });
    g.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); go(); } });
    return {g, selected};
  });
  for (const {g, selected} of pinNodes.reverse()) if (!selected) out.push(g);   // selected drawn last, on top
  for (const {g, selected} of pinNodes) if (selected) out.push(g);
  if (M.robot) {
    const [x, y] = P(M.robot.x, M.robot.y), deg = -M.robot.yaw * 180 / Math.PI;
    const g = svgEl('g', {class: 'pin', transform: at(x, y), 'aria-label': t('plan.robot'), role: 'img'});
    g.append(svgEl('circle', {r: 24, fill: 'var(--blue)', opacity: '.15'}));
    const head = svgEl('g', {transform: `rotate(${deg})`}); head.append(svgEl('path', {d: 'M15 -6 L25 0 L15 6 Z', fill: 'var(--blue)'})); g.append(head);
    g.append(svgEl('circle', {r: 15, fill: '#fff'})); g.append(svgEl('circle', {r: 12.5, fill: 'var(--blue)'}));
    const bot = svgEl('g', {transform: 'translate(-8 -8) scale(.667)', fill: 'none', stroke: '#fff', 'stroke-width': 2.4, 'stroke-linecap': 'round', 'stroke-linejoin': 'round'});
    bot.append(svgEl('path', {d: 'M12 8V4H8'}), svgEl('rect', {width: 16, height: 12, x: 4, y: 8, rx: 2}), svgEl('path', {d: 'M15 13v2M9 13v2'}));
    g.append(bot);
    out.push(g);
  }
  const done = M.goal && ['SUCCEEDED', 'REJECTED', 'FAILED', 'CANCELED'].includes(M.goal.status);
  const preview = A.live && A.live.grid && A.live.grid.source === 'live_slam';  // goals are refused on it
  if (M.goal && !done && !preview) { const [x, y] = P(M.goal.x, M.goal.y); out.push(goalMark(x, y, M.goal.yaw, at, '1')); }
  if (A.drag) { const [x, y] = P(A.drag.x, A.drag.y); out.push(goalMark(x, y, A.drag.yaw, at, '.6')); }
  svg.replaceChildren(...out);
  svg.classList.toggle('tool', !!A.tool);
  svg.classList.toggle('over-line', A.tool === 'delete' && A.hover !== null);
}
function glyph(status) {
  const d = {FLAGGED: 'M-4.5 -4.5 L4.5 4.5 M4.5 -4.5 L-4.5 4.5', AUTOMATED_PASS: 'M-5 0 L-1.5 3.5 L5 -3', MANUAL_REVIEW: 'M0 -5 V1.5 M0 5 V5'}[status];
  if (d) return svgEl('path', {d, stroke: '#fff', 'stroke-width': 2.6, fill: 'none', 'stroke-linecap': 'round', 'stroke-linejoin': 'round'});
  const g = svgEl('g', {fill: '#fff'});   // being checked: three dots
  for (const cx of [-5, 0, 5]) g.append(svgEl('circle', {cx, cy: 0, r: 1.8}));
  return g;
}
function noGo(line, u, width, opacity) {
  const g = svgEl('g', {stroke: 'var(--nogo)', fill: 'var(--nogo)', opacity});
  g.append(svgEl('polyline', {points: line.map(([x, y]) => P(x, y).join(',')).join(' '), fill: 'none', 'stroke-width': u(width), 'stroke-linecap': 'round', 'stroke-linejoin': 'round'}));
  for (const [x, y] of [line[0], line[line.length - 1]]) { const [px, py] = P(x, y); g.append(svgEl('circle', {cx: px, cy: py, r: u(4), 'stroke-width': 0})); }
  return g;
}
function goalMark(x, y, yaw, at, opacity) {
  const g = svgEl('g', {transform: `${at(x, y)} rotate(${-yaw * 180 / Math.PI})`, opacity});
  g.append(svgEl('circle', {r: 9, fill: 'none', stroke: 'var(--blue)', 'stroke-width': 3}));
  g.append(svgEl('path', {d: 'M9 0 H30 M22 -7 L30 0 L22 7', fill: 'none', stroke: 'var(--blue)', 'stroke-width': 3, 'stroke-linecap': 'round', 'stroke-linejoin': 'round'}));
  return g;
}

// ----- Robot tools on the plan -----
function planPoint(event) {  // screen -> world metres
  const svg = $('map'), pt = svg.createSVGPoint();
  pt.x = event.clientX; pt.y = event.clientY;
  const p = pt.matrixTransform(svg.getScreenCTM().inverse());
  return [p.x + frame.b[0], frame.b[3] - p.y];
}
function setTool(tool) {
  if (tool && A.view.round && pastShown()) nav({round: null, tab: 'robot'});
  A.tool = tool; A.drawing = tool === 'line' ? [] : null; A.cursor = null; A.drag = null; A.hover = null;
  const hint = $('tool-hint');
  hint.hidden = !tool;
  if (tool) $('tool-text').textContent = t({goal: 'c.goal.hint', line: 'c.block.hint', delete: 'c.unblock.hint'}[tool]);
  $('tool-done').hidden = tool !== 'line';
  scheduleRender();
}
async function putLines(lines) {
  const L = A.live, polygon = L.fence && L.fence.polygon;
  const response = lines.length || polygon
    ? await fetch('/api/fence', {method: 'PUT', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(Object.assign({frame_id: (L.fence && L.fence.frame_id) || 'map'}, polygon ? {polygon} : {}, lines.length ? {lines} : {}))}).catch(() => null)
    : await fetch('/api/fence', {method: 'DELETE'}).catch(() => null);
  if (response && response.ok) {
    L.fence = response.status === 204 ? null : await response.json();
    checkWalls();
    return true;
  }
  let detail = '';
  if (response) {
    const body = await response.json().catch(() => ({}));
    detail = Array.isArray(body.detail) ? body.detail.map(d => d.msg).join('; ') : body.detail || `HTTP ${response.status}`;
  }
  toast(`${t('c.line.failed')}${detail ? ` (${detail})` : ''}`);
  return false;
}
async function finishLine() {
  const line = A.drawing;
  setTool(null);
  if (!line || line.length < 2) { toast(t('c.line.short')); return; }
  const rounded = line.map(([x, y]) => [Math.round(x * 100) / 100, Math.round(y * 100) / 100]);
  if (await putLines(((A.live.fence && A.live.fence.lines) || []).concat([rounded]))) toast(t('c.line.saved'));
  scheduleRender();
}
async function clearLines() {
  if (!confirm(t('c.clear.confirm'))) return;
  if (await putLines([])) toast(t('c.lines.removed'));
  setTool(null);
}
const LINE_PICK = 0.3;   // metres
function lineAt([x, y]) {
  let best = null, bestD = Math.max(LINE_PICK, 14 / Z.k);
  (((A.live && A.live.fence) || {}).lines || []).forEach((line, i) => {
    for (let k = 1; k < line.length; k++) {
      const [x0, y0] = line[k - 1], [x1, y1] = line[k], dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
      const s = l2 ? Math.max(0, Math.min(1, ((x - x0) * dx + (y - y0) * dy) / l2)) : 0;
      const d = Math.hypot(x - x0 - s * dx, y - y0 - s * dy);
      if (d <= bestD) { best = i; bestD = d; }
    }
  });
  return best;
}
function initTools() {
  const map = $('map');
  map.addEventListener('pointerdown', async e => {
    if (!A.tool || !A.live) return;
    e.preventDefault();
    const p = planPoint(e);
    if (A.tool === 'goal') {
      try { map.setPointerCapture(e.pointerId); } catch (err) { /* drag still works without capture */ }
      // the map revision on screen now: the server checks the goal against this one, not a newer one
      const g = A.live.grid || {};
      A.drag = {x: p[0], y: p[1], yaw: 0, map_id: g.map_id, map_version: g.map_version, grid_stamp_ns: g.grid_stamp_ns};
      draw(); return;
    }
    if (A.tool === 'delete') {
      const i = lineAt(p);
      if (i === null || !confirm(t('c.unblock.confirm', {n: i + 1}))) return;
      const lines = A.live.fence.lines.filter((_, k) => k !== i);
      A.hover = null;
      if (await putLines(lines)) toast(t('c.line.removed', {n: i + 1}));
      if (!lines.length) setTool(null);
      scheduleRender();
      return;
    }
    if (A.tool === 'line') {
      const last = A.drawing[A.drawing.length - 1];
      const near = last && Math.hypot(p[0] - last[0], p[1] - last[1]) < Math.max(0.15, 10 / Z.k);
      if (near && A.drawing.length >= 2) { finishLine(); return; }   // a tap on the last point ends the line
      if (!near) A.drawing.push(p);
      draw();
    }
  });
  map.addEventListener('pointermove', e => {
    if (!A.tool) return;
    const p = planPoint(e);
    if (A.drag) { const dx = p[0] - A.drag.x, dy = p[1] - A.drag.y; if (Math.hypot(dx, dy) > 0.05) A.drag.yaw = Math.atan2(dy, dx); draw(); }
    else if (A.tool === 'line') { A.cursor = p; draw(); }
    else if (A.tool === 'delete') { const i = lineAt(p); if (i !== A.hover) { A.hover = i; draw(); } }
  });
  map.addEventListener('pointerup', async () => {
    if (A.tool !== 'goal' || !A.drag) return;
    const d = A.drag, goal = {x: d.x, y: d.y, yaw: d.yaw, frame_id: 'map', map_id: d.map_id, map_version: d.map_version,
      grid_stamp_ns: d.grid_stamp_ns};
    setTool(null);
    const response = await fetch('/api/goal', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(goal)}).catch(() => null);
    if (response && response.ok) A.live.goal = await response.json();
    else {  // 409 exploring / pausing: say why, the operator can pause the explorer first
      const detail = response ? (await response.json().catch(() => ({}))).detail : '';
      const known = detail === 'exploring' || detail === 'pausing';
      toast(known ? t(`c.refused.${detail}`) : String(detail || '').startsWith('LIVE_MAP_PREVIEW') ? t('c.goal.livemap') : t('c.goal.failed'));
    }
    scheduleRender();
  });
  map.addEventListener('pointercancel', () => { A.drag = null; draw(); });
  map.addEventListener('dblclick', e => { if (A.tool === 'line') { e.preventDefault(); finishLine(); } });
  map.addEventListener('pointerleave', () => { if (A.cursor || A.hover !== null) { A.cursor = null; A.hover = null; draw(); } });
  $('tool-cancel').addEventListener('click', () => setTool(null));
  $('tool-done').addEventListener('click', () => finishLine());
}

// Wall check: a line end with no mapped wall within WALL_REACH along the line lets the robot slip past.
// Reads the map PNG's pixels (free 254, unknown 205, occupied <= 89, row 0 = top).
const WALL_REACH = 0.35;
function loadWall() {
  const g = A.live && A.live.grid;
  if (!g) { A.wall = null; checkWalls(); return; }
  if (A.wall && A.wall.seq === g.seq) return;
  const img = new Image();
  img.onload = () => {
    if (!A.live.grid || A.live.grid.seq !== g.seq) return;
    const canvas = document.createElement('canvas');
    canvas.width = img.naturalWidth; canvas.height = img.naturalHeight;
    const ctx = canvas.getContext('2d');
    ctx.drawImage(img, 0, 0);
    A.wall = {seq: g.seq, width: canvas.width, height: canvas.height, data: ctx.getImageData(0, 0, canvas.width, canvas.height).data,
      resolution: g.resolution, origin: g.origin};
    checkWalls(); scheduleRender();
  };
  img.src = `/api/map.png?v=${g.seq}`;
}
function occupied(x, y) {
  const w = A.wall, col = Math.floor((x - w.origin[0]) / w.resolution), row = w.height - 1 - Math.floor((y - w.origin[1]) / w.resolution);
  if (col < 0 || row < 0 || col >= w.width || row >= w.height) return false;
  return w.data[4 * (row * w.width + col)] <= 89;
}
function checkWalls() {
  const lines = ((A.live && A.live.fence) || {}).lines || [];
  A.loose = [];
  if (!A.wall) return;
  lines.forEach((line, i) => {
    for (const [end, from] of [[line[0], line[1]], [line[line.length - 1], line[line.length - 2]]]) {
      const dx = end[0] - from[0], dy = end[1] - from[1], n = Math.hypot(dx, dy) || 1, step = A.wall.resolution / 2;
      let anchored = false;
      for (let s = -WALL_REACH; s <= WALL_REACH && !anchored; s += step) anchored = occupied(end[0] + s * dx / n, end[1] + s * dy / n);
      if (!anchored) A.loose.push([end[0], end[1], i + 1]);
    }
  });
}
