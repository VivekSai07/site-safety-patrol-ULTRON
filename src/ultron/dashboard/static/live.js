// Live page: loads the current mission, then follows the server's event stream.
const S = {mission: null, inspections: new Map(), confirmed: new Map(), photos: new Map(), order: [], alerts: new Map(),
  events: [], pose: null, trail: [], checklist: [], history: {}, clock: null,
  grid: null, goal: null, goalsEnabled: false, picking: false, drag: null, frame: null, exploration: null, fence: null,
  drawing: null, cursor: null, deleting: false, hover: null, wall: null, loose: []};  // drawing: [[x, y], ...] of a no-cross line in progress
const $ = id => document.getElementById(id);
const SVG = 'http://www.w3.org/2000/svg';
const DOT = {FLAGGED: 'var(--flag-dot)', MANUAL_REVIEW: 'var(--rev-dot)', AUTOMATED_PASS: 'var(--pass-dot)', INSPECTING: 'var(--live-dot)'};

function svg(tag, attrs, style) {
  const node = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, v);
  if (style) node.setAttribute('style', style);
  return node;
}

function noteEvent(e) {
  if (!e.asset_id) return;
  if (e.type === 'LADDER_CONFIRMED') {
    if (!S.confirmed.has(e.asset_id)) S.order.push(e.asset_id);
    S.confirmed.set(e.asset_id, e);
  }
  if (e.type === 'EVIDENCE_CAPTURED') S.photos.set(e.asset_id, (S.photos.get(e.asset_id) || 0) + 1);
}

async function loadHistory() {
  if (S.mission) S.history = await getJSON(`/api/sites/${encodeURIComponent(S.mission.site_id)}/ladders`).catch(() => ({}));
}

async function load() {
  const live = await getJSON('/api/live');
  S.mission = live.mission;
  S.grid = live.grid; S.goal = live.goal; S.goalsEnabled = !!live.goals_enabled;
  S.exploration = live.exploration; S.fence = live.fence;
  loadWall(); checkWalls();
  S.inspections = new Map((live.inspections || []).map(i => [i.asset_id, i]));
  S.alerts = new Map((live.alerts || []).map(a => [a.id, a]));
  S.confirmed = new Map(); S.photos = new Map(); S.order = [];
  for (const e of live.events || []) noteEvent(e);
  for (const i of live.inspections || []) if (!S.order.includes(i.asset_id)) S.order.push(i.asset_id);
  S.events = (live.events || []).slice().reverse();
  S.pose = live.pose;
  S.trail = live.trail || [];
  S.clock = S.pose ? S.pose.time : (live.events || []).reduce((m, e) => Math.max(m, e.time), 0);
  await loadHistory();
  for (const cam of Object.keys(live.cameras || {})) showFrame(cam);
  render();
}

const statusOf = asset => (S.inspections.get(asset) || {}).status || 'INSPECTING';

function render() {
  const m = S.mission;
  $('site').textContent = m ? m.site_id : '–';
  $('sim-badge').hidden = !(m && m.synthetic);
  const running = m && m.status === 'RUNNING';
  $('live-chip').className = `live-chip${running ? '' : ' idle'}`;
  $('live-chip').textContent = running ? t('live') : m ? t('ended') : t('no_mission');
  $('mission-clock').textContent = m ? `${m.id} · ${mmss(S.clock)}` : '';
  renderBanner(); renderSteps(); renderNow(); renderLadders(); renderMap(); renderAlerts(); renderRobot(); renderLog();
}

async function ack(id) {
  const response = await fetch(`/api/alerts/${id}/ack?by=dashboard`, {method: 'POST'});
  if (response.ok) { const alert = await response.json(); S.alerts.set(alert.id, alert); render(); }
}

function renderBanner() {
  const open = [...S.alerts.values()].filter(a => a.severity === 'critical' && !a.acked_at).sort((a, b) => b.id - a.id);
  fill($('banner'), open.map(a => el('div', {class: 'item', role: 'alert'},
    el('strong', {}, `${a.asset_id || t('robot')} · ${a.rule === 'FLAGGED' ? t('status.FLAGGED') : t('robot')} — ${t(`action.${a.rule === 'FLAGGED' ? 'FLAGGED' : 'ROBOT'}`)}`),
    el('button', {onclick: () => ack(a.id)}, t('ack')))));
}

function renderSteps() {
  const ended = S.mission && S.mission.status !== 'RUNNING';
  const steps = S.order.map(asset => {
    const rec = S.inspections.get(asset);
    const status = statusOf(asset);
    return el('li', {class: status}, el('span', {class: 'id mono'}, asset), el('strong', {style: 'font-size:12.5px'}, t(`status.${status}`)),
      el('span', {class: 'sub mono'}, rec && rec.time !== null && rec.time !== undefined ? mmss(rec.time) : t('photos', {n: S.photos.get(asset) || 0})));
  });
  steps.push(el('li', {class: ended ? 'AUTOMATED_PASS' : 'WAIT'}, el('span', {class: 'id'}, t('home')),
    el('strong', {style: 'font-size:12.5px'}, ended ? t('home.done') : t('home.next'))));
  fill($('steps'), steps);
}

function groupResults(asset) {
  const rec = S.inspections.get(asset);
  if (rec) return Object.fromEntries(GROUP_KEYS.map(k => [k, (rec.checklist || {})[k] || 'N_A']));
  const ascent = SIM_ASCENT[((S.confirmed.get(asset) || {}).data || {}).ladder_type];
  return Object.fromEntries(GROUP_KEYS.map(k => [k, k === 'spreiz' && ascent === 'Anlegeleiter' ? 'N_A' : 'PENDING']));
}

function renderNow() {
  const asset = S.order[S.order.length - 1];
  $('now').hidden = !asset;
  if (!asset) return;
  const rec = S.inspections.get(asset);
  const results = groupResults(asset);
  const relevant = GROUP_KEYS.filter(k => results[k] !== 'N_A');
  const done = relevant.filter(k => results[k] !== 'PENDING').length;
  const ascent = rec ? ascentLabel(rec) : t(`asc.${SIM_ASCENT[((S.confirmed.get(asset) || {}).data || {}).ladder_type] || 'Sonstige'}`);
  $('now-label').textContent = rec ? t('last') : t('now');
  $('now-title').textContent = `${asset} · ${ascent}`;
  $('now-count').textContent = rec ? t(`status.${rec.status}`) : `${t('photos', {n: S.photos.get(asset) || 0})} · ${t('result_pending')}`;
  $('now-bar').style.width = `${relevant.length ? Math.round(100 * done / relevant.length) : 0}%`;
  fill($('now-groups'), GROUP_KEYS.map(k => el('div', {class: 'group'}, el('strong', {}, t(`group.${k}`)), resultPill(results[k]))));
}

function renderLadders() {
  const site = S.mission && S.mission.site_id;
  fill($('ladders'), S.order.map(asset => {
    const rec = S.inspections.get(asset);
    const status = statusOf(asset);
    const past = (S.history[asset] || []).filter(h => !rec || h.mission_id !== rec.mission_id);
    const trend = [...past.map(h => h.status), status];
    const first = trend.length - Math.min(5, trend.length);
    return el('article', {class: `ladder edge-${status}`},
      el('div', {class: 'row'},
        rec ? el('button', {class: 'link mono', style: 'font-size:15px', onclick: () => openLadder($('ladder'), rec, S.checklist, site)}, asset)
          : el('strong', {class: 'mono', style: 'font-size:15px'}, asset),
        statusPill(status)),
      el('span', {class: 'sub'}, rec ? ascentLabel(rec) : t('result_pending')),
      rec ? el('span', {}, reasonText(rec)) : null,
      el('div', {class: 'row'},
        el('div', {class: 'trend'}, trend.slice(-5).map((s, i) => el('span', {class: `s-${s}`, title: t(`status.${s}`)}, String(first + i + 1)))),
        rec ? el('a', {href: reportUrl(site, rec), target: '_blank', style: 'font-weight:600'}, t('report')) : null));
  }));
}

function renderAlerts() {
  const alerts = [...S.alerts.values()].filter(a => a.severity !== 'info').sort((a, b) => b.id - a.id);
  if (!alerts.length) { fill($('alerts'), el('p', {class: 'empty', style: 'margin:0'}, t('alerts.none'))); return; }
  fill($('alerts'), alerts.map(a => {
    const ladderRule = a.rule === 'FLAGGED' || a.rule === 'MANUAL_REVIEW';
    return el('div', {class: 'alert-row'},
      el('div', {style: 'display:flex;gap:8px;align-items:center;flex-wrap:wrap'},
        el('span', {class: `pill ${ladderRule ? 's-' + a.rule : 'sev-critical'}`}, ladderRule ? t(`status.${a.rule}`) : t('robot')),
        el('strong', {class: 'mono'}, a.asset_id || ''),
        el('span', {class: 'sub'}, `→ ${(a.recipients || []).map(r => t(`role.${r.role}`)).join(', ')}`)),
      a.acked_at ? el('span', {class: 'pill acked'}, t('acked')) : el('button', {class: 'warn', onclick: () => ack(a.id)}, t('ack')));
  }));
}

function renderRobot() {
  const p = S.pose;
  const items = [[t('robot.state'), p && p.state ? p.state.replaceAll('_', ' ').toLowerCase() : '–'],
    [t('robot.pos'), p ? `${p.x.toFixed(1)} / ${p.y.toFixed(1)} m` : '–'],
    [t('robot.mode'), S.mission ? (S.mission.synthetic ? t('mode.auto_sim') : t('mode.auto')) : '–'],
    [t('robot.takeovers'), String(S.events.filter(e => e.type === 'OPERATOR_INTERVENTION').length)]];
  fill($('robot'), items.map(([k, v]) => el('div', {}, el('span', {}, k), el('strong', {}, v))));
}

function renderLog() {
  const shown = S.events.filter(e => e.type !== 'PATROL_WAYPOINT' && e.type !== 'ROUTE_RESUME').slice(0, 60);
  fill($('log'), shown.map(e => {
    const label = t(`ev.${e.type}`);
    return el('li', {}, el('time', {class: 'mono'}, mmss(e.time)),
      el('span', {}, label === `ev.${e.type}` ? e.type.toLowerCase() : label, e.asset_id ? el('span', {class: 'mono'}, ` ${e.asset_id}`) : null));
  }));
}

// World (map frame, metres, y up) <-> SVG user units (y down). The occupancy grid, when the robot
// side has sent one, defines the extent; otherwise the mission's site map does.
function mapBounds() {
  const g = S.grid, m = S.mission;
  if (g) return [g.origin[0], g.origin[1], g.origin[0] + g.width * g.resolution, g.origin[1] + g.height * g.resolution];
  return (m && m.map && m.map.bounds) || [0, 0, 12, 9];
}

function arrow(x, y, yaw, length, style) {
  const tip = [x + length * Math.cos(yaw), y - length * Math.sin(yaw)];
  const g = svg('g', {}, style);
  g.append(svg('line', {x1: x, y1: y, x2: tip[0], y2: tip[1], 'stroke-width': 0.08, 'stroke-linecap': 'round'}));
  g.append(svg('circle', {cx: x, cy: y, r: 0.12, 'stroke-width': 0}));
  const a = 0.5, s = 0.25;  // head: two short strokes back from the tip
  for (const d of [a, -a]) g.append(svg('line', {x1: tip[0], y1: tip[1], x2: tip[0] - s * Math.cos(yaw + d), y2: tip[1] + s * Math.sin(yaw + d), 'stroke-width': 0.08, 'stroke-linecap': 'round'}));
  return g;
}

function renderMap() {
  const map = $('map');
  const m = S.mission;
  const b = mapBounds();
  const pad = S.grid ? 0 : 0.4, w = b[2] - b[0] + 2 * pad, h = b[3] - b[1] + 2 * pad;
  const X = x => x - b[0] + pad, Y = y => b[3] + pad - y;
  S.frame = {b, pad, grid: S.grid};
  map.setAttribute('viewBox', `0 0 ${w} ${h}`);
  map.replaceChildren();
  if (S.grid) {
    map.append(svg('image', {href: `/api/map.png?v=${S.grid.seq}`, x: 0, y: 0, width: w, height: h, preserveAspectRatio: 'none'}));
  } else {
    map.append(svg('rect', {x: X(b[0]), y: Y(b[3]), width: b[2] - b[0], height: b[3] - b[1], 'stroke-width': 0.04}, 'fill: var(--surface); stroke: var(--map-line)'));
  }
  if (S.fence && S.fence.polygon) {  // an older room outline: one closed no-cross line
    map.append(svg('polygon', {points: S.fence.polygon.map(([x, y]) => `${X(x)},${Y(y)}`).join(' '), fill: 'none', 'stroke-width': 0.05, 'stroke-dasharray': '0.15 0.1'}, 'stroke: var(--accent)'));
  }
  const lines = (S.fence && S.fence.lines) || [];
  lines.forEach((line, i) => {
    const hot = S.deleting && S.hover === i;
    map.append(noCross(line, X, Y, hot ? 'opacity: 1' : S.deleting ? 'opacity: .75' : '', hot ? 0.16 : 0.08));
    // number beside the middle of its first segment, off the line, so a wall warning can be matched to it
    const [[x0, y0], [x1, y1]] = line, n = Math.hypot(x1 - x0, y1 - y0) || 1;
    const lx = (x0 + x1) / 2 - 0.3 * (y1 - y0) / n, ly = (y0 + y1) / 2 + 0.3 * (x1 - x0) / n;
    const label = svg('text', {x: X(lx), y: Y(ly), 'text-anchor': 'middle', 'dominant-baseline': 'central', 'font-size': 0.32,
      'font-weight': 700, 'stroke-width': 0.08, 'paint-order': 'stroke'}, 'fill: var(--line-nocross); stroke: var(--surface)');
    label.textContent = String(i + 1);
    map.append(label);
  });
  for (const [x, y] of S.loose) map.append(svg('circle', {cx: X(x), cy: Y(y), r: 0.3, fill: 'none', 'stroke-width': 0.07}, 'stroke: var(--line-loose)'));
  if (S.drawing) {
    const draft = S.cursor ? S.drawing.concat([S.cursor]) : S.drawing;
    if (draft.length) map.append(noCross(draft, X, Y, 'opacity: .6'));
  }
  for (const k of (!S.grid && m && m.map && m.map.keepouts) || []) {
    map.append(svg('rect', {x: X(k[0]), y: Y(k[3]), width: k[2] - k[0], height: k[3] - k[1], 'stroke-width': 0.03, 'stroke-dasharray': '0.1 0.08'}, 'fill: var(--hatch); stroke: var(--muted)'));
  }
  const base = m && m.map && m.map.base;
  if (base) map.append(svg('rect', {x: X(base[0]) - 0.2, y: Y(base[1]) - 0.2, width: 0.4, height: 0.4, 'stroke-width': 0.05}, 'fill: var(--surface); stroke: var(--ink)'));
  if (S.trail.length > 1) {
    map.append(svg('polyline', {points: S.trail.map(([x, y]) => `${X(x)},${Y(y)}`).join(' '), fill: 'none', 'stroke-width': 0.06, 'stroke-linejoin': 'round'}, 'stroke: var(--live-dot); opacity: .85'));
  }
  for (const asset of S.order) {
    const rec = S.inspections.get(asset);
    const conf = S.confirmed.get(asset);
    const pos = rec ? rec.position : conf && conf.data && conf.data.position;
    if (!pos) continue;
    const status = statusOf(asset);
    const cx = X(pos[0]), cy = Y(pos[1]), r = 0.22;
    const fillStyle = `fill: ${DOT[status]}; stroke: var(--surface)`;
    const g = svg('g', {}, rec ? 'cursor: pointer' : '');
    if (status === 'FLAGGED') g.append(svg('rect', {x: cx - r, y: cy - r, width: 2 * r, height: 2 * r, 'stroke-width': 0.06}, fillStyle));
    else if (status === 'MANUAL_REVIEW') g.append(svg('rect', {x: cx - r, y: cy - r, width: 2 * r, height: 2 * r, 'stroke-width': 0.06, transform: `rotate(45 ${cx} ${cy})`}, fillStyle));
    else g.append(svg('circle', {cx, cy, r, 'stroke-width': 0.06}, fillStyle));
    const label = svg('text', {x: cx, y: cy - 0.36, 'text-anchor': 'middle', 'font-size': 0.3, 'font-weight': 700, 'stroke-width': 0.08, 'paint-order': 'stroke'}, 'fill: var(--ink); stroke: var(--surface)');
    label.textContent = asset;
    g.append(label);
    if (rec) g.addEventListener('click', () => openLadder($('ladder'), rec, S.checklist, m.site_id));
    map.append(g);
  }
  if (S.pose) {
    const robot = svg('g', {transform: `translate(${X(S.pose.x)} ${Y(S.pose.y)}) rotate(${-S.pose.yaw * 180 / Math.PI})`});
    robot.append(svg('rect', {x: -0.35, y: -0.2, width: 0.7, height: 0.4, rx: 0.08, 'stroke-width': 0.08}, 'fill: var(--surface); stroke: var(--live-dot)'));
    robot.append(svg('path', {d: 'M0.18,-0.12 L0.42,0 L0.18,0.12 Z'}, 'fill: var(--live-dot)'));
    map.append(robot);
  }
  const done = S.goal && ['SUCCEEDED', 'REJECTED', 'FAILED', 'CANCELED'].includes(S.goal.status);
  if (S.goal && !done) map.append(arrow(X(S.goal.x), Y(S.goal.y), S.goal.yaw, 0.7, 'stroke: var(--accent); fill: var(--accent)'));
  if (S.drag) map.append(arrow(S.drag.sx, S.drag.sy, S.drag.yaw, 0.7, 'stroke: var(--accent); fill: var(--accent); opacity: .6'));
  map.classList.toggle('picking', S.picking || !!S.drawing);
  map.classList.toggle('deleting', S.deleting);
  map.classList.toggle('over-line', S.deleting && S.hover !== null);
  $('map-info').textContent = `${(b[2] - b[0]).toFixed(1)} × ${(b[3] - b[1]).toFixed(1)} m`;
  $('goal-btn').hidden = !S.goalsEnabled || S.grid?.source === 'live_slam';
  $('goal-btn').setAttribute('aria-pressed', String(S.picking));
  $('line-btn').hidden = !(S.goalsEnabled || S.grid);
  $('line-btn').setAttribute('aria-pressed', String(!!S.drawing));
  $('line-clear-btn').hidden = $('line-btn').hidden || !lines.length;
  $('line-delete-btn').hidden = $('line-btn').hidden || !lines.length;
  $('line-delete-btn').setAttribute('aria-pressed', String(S.deleting));
  renderExplore();
  const ex = S.exploration && S.exploration.state !== 'IDLE' ? t(`explore.${S.exploration.state}`) : '';
  const goal = S.goal ? `${t(`goal.${S.goal.status}`)} · ${S.goal.x.toFixed(1)} / ${S.goal.y.toFixed(1)} m${S.goal.detail ? ` · ${S.goal.detail}` : ''}` : '';
  const loose = looseNote();
  $('goal-info').textContent = S.exploreNote ? S.exploreNote : S.drawing ? t('line.hint') : S.deleting ? t('line.delete_hint')
    : S.picking ? t('goal.pick')
    : [loose, ex, goal].filter(Boolean).join(' · ');
}

// Exploration (m-explore-ros2 through the ROS bridge): one button starts and finishes mapping, one pauses
// and resumes it, so the operator can set goals by hand in between. Only the bridge confirms each step.
const EXPLORE_MAIN = {IDLE: 'start', MAPPED: 'start', FAILED: 'start', STARTING: 'finish', EXPLORING: 'finish',
  PAUSING: 'finish', PAUSED: 'finish', RESUMING: 'finish', FINISHING: 'finish'};
function renderExplore() {
  const state = (S.exploration || {}).state || 'IDLE';
  const main = $('explore-btn'), pause = $('explore-pause-btn');
  main.hidden = pause.hidden = !S.goalsEnabled;  // live mode only, like Set goal
  main.dataset.action = EXPLORE_MAIN[state];
  main.dataset.i18n = `explore.${EXPLORE_MAIN[state]}`;
  main.textContent = t(main.dataset.i18n);
  main.disabled = state === 'FINISHING';
  pause.dataset.action = state === 'PAUSED' ? 'resume' : 'pause';
  pause.dataset.i18n = `explore.${pause.dataset.action}`;
  pause.textContent = t(pause.dataset.i18n);
  pause.hidden = pause.hidden || !['EXPLORING', 'PAUSED'].includes(state);
}

function initExplore() {
  for (const id of ['explore-btn', 'explore-pause-btn']) $(id).addEventListener('click', async () => {
    const response = await fetch('/api/exploration', {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action: $(id).dataset.action, by: 'operator'})}).catch(() => null);
    if (response && response.ok) S.exploration = await response.json();
    else {  // e.g. a goal is underway, or another request came first
      const detail = response ? (await response.json().catch(() => ({}))).detail : '';
      S.exploreNote = `${t('explore.refused')}${detail ? `: ${detail}` : ''}`;
      clearTimeout(S.exploreTimer);
      S.exploreTimer = setTimeout(() => { S.exploreNote = ''; scheduleRender(); }, 4000);
    }
    scheduleRender();
  });
}

// 2D Goal Pose, as in RViz: press "Set goal", press on the map for the position, drag toward the
// heading, release to send. One goal per button press; Escape cancels picking.
function svgPoint(event) {
  const pt = $('map').createSVGPoint();
  pt.x = event.clientX; pt.y = event.clientY;
  return pt.matrixTransform($('map').getScreenCTM().inverse());
}

function initGoalPicking() {
  const map = $('map');
  $('goal-btn').addEventListener('click', () => { S.picking = !S.picking; S.drag = null; scheduleRender(); });
  document.addEventListener('keydown', e => { if (e.key === 'Escape' && S.picking) { S.picking = false; S.drag = null; scheduleRender(); } });
  map.addEventListener('pointerdown', e => {
    if (!S.picking || !S.frame || S.frame.grid?.source === 'live_slam') return;
    e.preventDefault();
    map.setPointerCapture(e.pointerId);
    const p = svgPoint(e);
    const {b, pad, grid} = S.frame;
    S.drag = {sx: p.x, sy: p.y, x: p.x + b[0] - pad, y: b[3] + pad - p.y,
      yaw: 0, map_id: grid?.map_id, map_version: grid?.map_version,
      grid_stamp_ns: grid?.grid_stamp_ns};
    scheduleRender();
  });
  map.addEventListener('pointermove', e => {
    if (!S.drag) return;
    const p = svgPoint(e), dx = p.x - S.drag.sx, dy = S.drag.sy - p.y;  // flip y: SVG down, map up
    if (Math.hypot(dx, dy) > 0.05) S.drag.yaw = Math.atan2(dy, dx);
    scheduleRender();
  });
  map.addEventListener('pointerup', async () => {
    if (!S.drag) return;
    const {x, y, yaw, map_id, map_version, grid_stamp_ns} = S.drag;
    const goal = {x, y, yaw, map_id, map_version, grid_stamp_ns, frame_id: 'map'};
    S.drag = null; S.picking = false;
    const response = await fetch('/api/goal', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(goal)}).catch(() => null);
    if (response && response.ok) S.goal = await response.json();
    else {  // 409 exploring / pausing: say why, the operator can pause the explorer first
      const detail = response ? (await response.json().catch(() => ({}))).detail : '';
      S.exploreNote = detail === 'exploring' || detail === 'pausing' ? t(`goal.refused.${detail}`) : t('goal.failed');
      clearTimeout(S.exploreTimer);
      S.exploreTimer = setTimeout(() => { S.exploreNote = ''; scheduleRender(); }, 4000);
    }
    scheduleRender();
  });
  map.addEventListener('pointercancel', () => { S.drag = null; scheduleRender(); });
}

// No-cross lines (a door, floor-to-ceiling glass): press "No-cross line", click points on the map
// across the opening, overshooting into both walls; double-click, Enter or a click on the last point
// finishes. The bridge draws them into the explorer's map as walls and the pipeline sends no goal past
// them; goals set here by the operator may cross them (that is the operator's call).
function noCross(line, X, Y, style, width = 0.08) {
  const g = svg('g', {}, `stroke: var(--line-nocross); fill: var(--line-nocross); ${style}`);
  g.append(svg('polyline', {points: line.map(([x, y]) => `${X(x)},${Y(y)}`).join(' '), fill: 'none', 'stroke-width': width,
    'stroke-linecap': 'round', 'stroke-linejoin': 'round'}));
  for (const [x, y] of [line[0], line[line.length - 1]]) g.append(svg('circle', {cx: X(x), cy: Y(y), r: 0.07, 'stroke-width': 0}));
  return g;
}

function looseNote() {
  const numbers = [...new Set(S.loose.map(p => p[2]))];
  return numbers.map(n => t('line.loose', {n})).join(' · ');
}

function mapPoint(event) {  // SVG user units -> map frame (metres)
  const p = svgPoint(event), {b, pad} = S.frame;
  return [p.x + b[0] - pad, b[3] + pad - p.y];
}

function note(text) {
  S.exploreNote = text;
  clearTimeout(S.exploreTimer);
  S.exploreTimer = setTimeout(() => { S.exploreNote = ''; scheduleRender(); }, 4000);
}

async function putLines(lines) {
  const polygon = S.fence && S.fence.polygon;
  const response = lines.length || polygon
    ? await fetch('/api/fence', {method: 'PUT', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(Object.assign({frame_id: (S.fence && S.fence.frame_id) || 'map'}, polygon ? {polygon} : {},
          lines.length ? {lines} : {}))}).catch(() => null)
    : await fetch('/api/fence', {method: 'DELETE'}).catch(() => null);
  if (response && response.ok) {
    S.fence = response.status === 204 ? null : await response.json();
    checkWalls();
    return true;
  }
  let detail = '';
  if (response) {
    const body = await response.json().catch(() => ({}));
    detail = Array.isArray(body.detail) ? body.detail.map(d => d.msg).join('; ') : body.detail || `HTTP ${response.status}`;
  }
  note(`${t('line.failed')}${detail ? `: ${detail}` : ''}`);
  return false;
}

async function finishLine() {
  const line = S.drawing;
  S.drawing = null; S.cursor = null;
  if (!line || line.length < 2) { note(t('line.short')); scheduleRender(); return; }
  const rounded = line.map(([x, y]) => [Math.round(x * 100) / 100, Math.round(y * 100) / 100]);
  await putLines(((S.fence && S.fence.lines) || []).concat([rounded]));
  scheduleRender();
}

// The line (index) within LINE_PICK metres of a map point, nearest first; null if none.
const LINE_PICK = 0.3;
function lineAt([x, y]) {
  let best = null, bestD = LINE_PICK;
  ((S.fence && S.fence.lines) || []).forEach((line, i) => {
    for (let k = 1; k < line.length; k++) {
      const [x0, y0] = line[k - 1], [x1, y1] = line[k], dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
      const u = l2 ? Math.max(0, Math.min(1, ((x - x0) * dx + (y - y0) * dy) / l2)) : 0;
      const d = Math.hypot(x - x0 - u * dx, y - y0 - u * dy);
      if (d <= bestD) { best = i; bestD = d; }
    }
  });
  return best;
}

function leaveModes() { S.picking = false; S.drag = null; S.drawing = null; S.cursor = null; S.deleting = false; S.hover = null; }

function initLineDrawing() {
  const map = $('map');
  // Goal, draw and delete are one tool at a time: pressing one leaves the others.
  $('line-btn').addEventListener('click', () => { const on = !S.drawing; leaveModes(); if (on) S.drawing = []; scheduleRender(); });
  $('line-delete-btn').addEventListener('click', () => { const on = !S.deleting; leaveModes(); S.deleting = on; scheduleRender(); });
  $('goal-btn').addEventListener('click', () => { S.drawing = null; S.cursor = null; S.deleting = false; S.hover = null; });
  $('line-clear-btn').addEventListener('click', async () => {
    if (!confirm(t('line.confirm'))) return;
    if (await putLines([])) note(t('line.cleared'));
    scheduleRender();
  });
  document.addEventListener('keydown', e => {
    if (S.deleting && e.key === 'Escape') { leaveModes(); scheduleRender(); return; }
    if (!S.drawing) return;
    if (e.key === 'Escape') { S.drawing = null; S.cursor = null; scheduleRender(); }
    else if (e.key === 'Enter') { e.preventDefault(); finishLine(); }
    else if (e.key === 'Backspace') { e.preventDefault(); S.drawing.pop(); scheduleRender(); }
  });
  map.addEventListener('pointerdown', async e => {
    if (S.deleting) {  // remove the line under the pointer, one at a time
      e.preventDefault();
      const i = lineAt(mapPoint(e));
      if (i === null || !confirm(t('line.delete_confirm', {n: i + 1}))) return;
      const lines = S.fence.lines.filter((_, k) => k !== i);
      S.hover = null;
      if (await putLines(lines)) note(t('line.deleted', {n: i + 1}));
      if (!lines.length) S.deleting = false;
      scheduleRender();
      return;
    }
    if (!S.drawing) return;
    e.preventDefault();
    const p = mapPoint(e), last = S.drawing[S.drawing.length - 1];
    const near = last && Math.hypot(p[0] - last[0], p[1] - last[1]) < 0.15;
    if (near && S.drawing.length >= 2) { finishLine(); return; }  // a click on the last point (or a double-click) ends it
    if (!near) S.drawing.push(p);
    scheduleRender();
  });
  map.addEventListener('dblclick', e => { if (S.drawing) { e.preventDefault(); finishLine(); } });
  map.addEventListener('pointermove', e => {
    if (S.drawing) { S.cursor = mapPoint(e); scheduleRender(); }
    else if (S.deleting) { const i = lineAt(mapPoint(e)); if (i !== S.hover) { S.hover = i; scheduleRender(); } }
  });
  map.addEventListener('pointerleave', () => { if (S.drawing || S.hover !== null) { S.cursor = null; S.hover = null; scheduleRender(); } });
}

// Wall check: a line end with no mapped wall within WALL_REACH along the line (either way) lets the
// robot slip past it. Reads the map PNG's pixels (free 254, unknown 205, occupied <= 89, row 0 = top).
const WALL_REACH = 0.35;
function loadWall() {
  const g = S.grid;
  if (!g) { S.wall = null; checkWalls(); return; }
  if (S.wall && S.wall.seq === g.seq) return;
  const img = new Image();
  img.onload = () => {
    if (!S.grid || S.grid.seq !== g.seq) return;
    const canvas = document.createElement('canvas');
    canvas.width = img.naturalWidth; canvas.height = img.naturalHeight;
    const ctx = canvas.getContext('2d');
    ctx.drawImage(img, 0, 0);
    S.wall = {seq: g.seq, width: canvas.width, height: canvas.height, data: ctx.getImageData(0, 0, canvas.width, canvas.height).data,
      resolution: g.resolution, origin: g.origin};
    checkWalls(); scheduleRender();
  };
  img.src = `/api/map.png?v=${g.seq}`;
}

function occupied(x, y) {
  const w = S.wall, col = Math.floor((x - w.origin[0]) / w.resolution), row = w.height - 1 - Math.floor((y - w.origin[1]) / w.resolution);
  if (col < 0 || row < 0 || col >= w.width || row >= w.height) return false;
  return w.data[4 * (row * w.width + col)] <= 89;
}

function checkWalls() {
  const lines = (S.fence && S.fence.lines) || [];
  S.loose = [];
  if (!S.wall) return;
  lines.forEach((line, i) => {
    for (const [end, from] of [[line[0], line[1]], [line[line.length - 1], line[line.length - 2]]]) {
      const dx = end[0] - from[0], dy = end[1] - from[1], n = Math.hypot(dx, dy) || 1;
      const step = S.wall.resolution / 2;
      let anchored = false;
      for (let s = -WALL_REACH; s <= WALL_REACH && !anchored; s += step) anchored = occupied(end[0] + s * dx / n, end[1] + s * dy / n);
      if (!anchored) S.loose.push([end[0], end[1], i + 1]);
    }
  });
}

// Camera frames: fetch the newest JPEG when told one exists; never queue old frames.
const camBusy = {};
function showFrame(camera) {
  const box = $(`cam-${camera}`);
  if (!box || camBusy[camera]) return;
  camBusy[camera] = true;
  let img = box.querySelector('img');
  if (!img) { img = el('img', {alt: t(camera === 'front_depth' ? 'cam.depth' : 'cam.front')}); box.removeAttribute('data-i18n'); box.replaceChildren(img); }
  img.onload = img.onerror = () => { camBusy[camera] = false; };
  img.src = `/api/cameras/${camera}/latest.jpg?t=${Date.now()}`;
}

let queued = false;
function scheduleRender() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(() => { queued = false; render(); });
}

function connect() {
  const source = new EventSource('/api/stream');
  const on = (kind, fn) => source.addEventListener(kind, msg => fn(JSON.parse(msg.data)));
  const mine = x => S.mission && x.mission_id === S.mission.id;
  on('mission', m => { if (!S.mission || m.id !== S.mission.id || m.status !== S.mission.status) load(); });
  on('event', e => { if (!mine(e)) return; S.events.unshift(e); noteEvent(e); S.clock = Math.max(S.clock || 0, e.time); scheduleRender(); });
  on('inspection', i => {
    if (!mine(i)) return;
    S.inspections.set(i.asset_id, i);
    if (!S.order.includes(i.asset_id)) S.order.push(i.asset_id);
    loadHistory().then(scheduleRender);
  });
  on('alert', a => { if (mine(a)) { S.alerts.set(a.id, a); scheduleRender(); } });
  on('pose', p => { if (!mine(p)) return; S.pose = p; S.trail.push([p.x, p.y]); S.clock = Math.max(S.clock || 0, p.time); scheduleRender(); });
  on('frame', f => { if (mine(f)) showFrame(f.camera); });
  on('map', g => { S.grid = g; loadWall(); scheduleRender(); });
  on('goal', g => { if (!S.goal || g.seq >= S.goal.seq) { S.goal = g; scheduleRender(); } });
  on('exploration', x => { S.exploration = x; scheduleRender(); });
  on('fence', f => { S.fence = f; checkWalls(); scheduleRender(); });
  source.onerror = () => { $('live-chip').className = 'live-chip idle'; $('live-chip').textContent = '…'; };
  source.onopen = () => load();
}

(async () => {
  initChrome(render);
  initGoalPicking();
  initLineDrawing();
  initExplore();
  S.checklist = await getJSON('/api/checklist');
  await load();
  connect();
})();
