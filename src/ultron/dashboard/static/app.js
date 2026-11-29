// ULTRON dashboard: state, data loading and the sidebar (Ladders, Robot, History; Ask in app-ask.js).
// The plan is drawn in app-plan.js; routing, the live stream and start-up are in app-main.js.
// All text reaches the page through textContent (h() below); nothing from the server is parsed as HTML.

const $ = id => document.getElementById(id);
const $$ = q => [...document.querySelectorAll(q)];
const enc = encodeURIComponent;
const SVGNS = 'http://www.w3.org/2000/svg';

function h(tag, attrs, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs || {})) {
    if (value === null || value === undefined || value === false) continue;
    if (key === 'class') node.className = value;
    else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
    else node.setAttribute(key, value === true ? '' : value);
  }
  for (const child of children.flat()) {
    if (child === null || child === undefined || child === false) continue;
    node.append(child instanceof Node ? child : document.createTextNode(String(child)));
  }
  return node;
}
function icon(name, cls) {
  const s = document.createElementNS(SVGNS, 'svg');
  s.setAttribute('class', `i${cls ? ' ' + cls : ''}`);
  s.setAttribute('aria-hidden', 'true');
  const use = document.createElementNS(SVGNS, 'use');
  use.setAttribute('href', `#i-${name}`);
  s.append(use);
  return s;
}
async function getJSON(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url}: HTTP ${response.status}`);
  return response.json();
}

// ----- State -----
const A = {
  sites: [], site: null, checklist: [],
  live: null,            // from /api/live and the stream (see app-main.js)
  connected: null,       // null until the stream first opens or fails
  rounds: [],            // missions of the site, newest first, each with its inspections
  roundData: {},         // mission id -> {route, summary, checks} (history round view)
  hist: {},              // asset id -> [{mission_id, status, ...}] oldest first
  ladderDetail: {},      // asset id -> /api/sites/{site}/ladders/{id}, for a ladder not in the shown round
  view: {tab: 'ladders', round: null, ladder: null},
  photoIx: 0, openFolds: new Set(), busy: new Set(), error: null,
  tool: null, drawing: null, cursor: null, drag: null, hover: null, wall: null, loose: [],
};

const GROUPS = ['holme', 'sprossen', 'spreiz', 'beschlag', 'fuesse', 'zubehoer', 'kennzeichnung'];
const ORDER = {FLAGGED: 0, MANUAL_REVIEW: 1, INSPECTING: 2, AUTOMATED_PASS: 3};
const STATUS_ICON = {FLAGGED: 'x', MANUAL_REVIEW: 'alert', AUTOMATED_PASS: 'check', INSPECTING: 'eye'};
const RES_ICON = {OK: 'check', DEFECT: 'x', UNKNOWN: 'alert', NOT_CHECKED: 'hand', PENDING: 'clock'};

// ----- Words -----
const locale = () => (LANG === 'de' ? 'de-DE' : 'en-GB');
const clock = date => date.toLocaleTimeString(locale(), {hour: '2-digit', minute: '2-digit', hour12: false});
const sameDay = (a, b) => a.toDateString() === b.toDateString();
function dayLabel(date) {
  const now = new Date(), y = new Date(now); y.setDate(now.getDate() - 1);
  if (sameDay(date, now)) return t('today');
  if (sameDay(date, y)) return t('yesterday');
  return date.toLocaleDateString(locale(), {day: 'numeric', month: 'short'});
}
function daySentence(date) {  // "heute" / "am 28. Nov." ; "today" / "on 28 Nov"
  const label = dayLabel(date);
  if (label === t('today') || label === t('yesterday')) return label.toLowerCase();
  return (LANG === 'de' ? 'am ' : 'on ') + label;
}
const startOf = m => new Date(m.started);
// Wall-clock time of a moment in a round: start + robot seconds. A simulated round can run faster than real
// time, so the sum is capped at the round's end; on a real robot it always falls inside the round anyway.
const at = (m, seconds) => {
  const ms = new Date(m.started).getTime() + (seconds || 0) * 1000;
  return new Date(m.ended ? Math.min(ms, new Date(m.ended).getTime()) : ms);
};
function minutes(m) {
  const end = m.ended ? new Date(m.ended) : new Date();
  return Math.max(1, Math.round((end - new Date(m.started)) / 60000));
}
function ladderName(id) {
  const m = /(\d+)$/.exec(id || '');
  return m ? t('ladder', {n: parseInt(m[1], 10)}) : String(id || '');
}
function kindOf(rec) {
  const ascent = (rec.ladder || {}).ascent_type;
  if (ascent) return t(`asc.${ascent}`);
  const key = `kind.${rec.ladder_type}`;
  return t(key) === key ? t('ladder.kind') : t(key);
}
function joinWords(keys, prefix) {
  const words = keys.map(k => t(prefix + k));
  return words.length < 2 ? words.join('') : `${words.slice(0, -1).join(', ')} ${t('and')} ${words[words.length - 1]}`;
}
const stickerOf = rec => (rec.ladder || {}).sticker_status || rec.label_status || null;
// What to do, in one or two plain sentences, built from the structured result (not the robot's English text).
function verdictText(rec) {
  const items = rec.checklist || {};
  const defects = GROUPS.filter(k => items[k] === 'DEFECT'), unseen = GROUPS.filter(k => items[k] === 'UNKNOWN');
  const parts = [];
  if (stickerOf(rec) === 'OVERDUE') parts.push(t('say.sticker'));
  if (rec.status === 'FLAGGED') parts.push(defects.length ? t('say.FLAGGED.parts', {x: joinWords(defects, 'g.')}) : t('say.FLAGGED'));
  else if (rec.status === 'MANUAL_REVIEW') parts.push(unseen.length ? t('say.MANUAL_REVIEW.parts', {x: joinWords(unseen, 'gs.')}) : t('say.MANUAL_REVIEW'));
  else if (rec.status === 'AUTOMATED_PASS') parts.push(t('say.AUTOMATED_PASS'));
  else parts.push(t('say.INSPECTING'));
  return parts.join(' ');
}
const mediaUrl = (missionId, photoId) => `/media/${enc(missionId)}/${enc(photoId)}.jpg`;
const reportUrl = (site, rec) => `/api/sites/${enc(site)}/ladders/${enc(rec.asset_id)}/report.pdf?mission=${enc(rec.mission_id)}`;

// ----- Rounds -----
const liveHere = () => !!(A.live && A.live.mission && A.live.mission.site_id === A.site);
const liveId = () => (liveHere() ? A.live.mission.id : null);

// The live round's ladders in the order the robot found them; a found ladder without a result yet is INSPECTING.
function liveRecords() {
  const L = A.live;
  return L.order.map(asset => L.inspections.get(asset) || Object.assign({asset_id: asset, mission_id: L.mission.id, status: 'INSPECTING',
    ladder_type: ((L.confirmed.get(asset) || {}).data || {}).ladder_type, position: ((L.confirmed.get(asset) || {}).data || {}).position}));
}

// One shape for every round the app shows: the live one, the site's latest one, or one opened in History.
function roundModel(id) {
  if (id && id === liveId()) {
    const L = A.live;
    return {id, mission: L.mission, records: liveRecords(), live: true, trail: L.trail, grid: L.grid,
      gridHref: L.grid ? `/api/map.png?v=${L.grid.seq}` : null, objects: (A.roundData[id] || {}).checks || []};
  }
  const m = A.rounds.find(r => r.id === id);
  if (!m) return null;
  const data = A.roundData[id] || {};
  const route = data.route;
  return {id, mission: m, records: m.inspections || [], live: false, loaded: !!data.route || !!data.failed,
    trail: route ? route.poses.map(p => [p[1], p[2]]) : [], grid: route && route.grid,
    gridHref: route && route.grid ? `/api/missions/${enc(id)}/map.png` : null, objects: data.checks || []};
}
// The round on screen: one opened in History, else the live one, else the site's newest.
function shownRoundId() {
  if (A.view.round) return A.view.round;
  if (liveHere()) return A.live.mission.id;
  return A.rounds.length ? A.rounds[0].id : null;
}
const shownRound = () => { const id = shownRoundId(); return id ? roundModel(id) : null; };
const pastShown = () => !!A.view.round && A.view.round !== (liveId() || (A.rounds[0] || {}).id);
const sortRecords = list => list.slice().sort((a, b) => (ORDER[a.status] ?? 9) - (ORDER[b.status] ?? 9) || String(a.asset_id).localeCompare(String(b.asset_id)));

async function loadRoundData(id) {
  if (!id || A.roundData[id] && !A.roundData[id].stale) return;
  const [route, summary, checks] = await Promise.all([
    getJSON(`/api/missions/${enc(id)}/route`).catch(() => null),
    getJSON(`/api/missions/${enc(id)}/site-summary`).catch(() => null),
    getJSON(`/api/missions/${enc(id)}/site-checks`).catch(() => [])]);
  A.roundData[id] = {route, summary, checks, failed: !route && !summary};
}

// ----- Alerts (live round only) -----
function openAlert(asset) {
  if (!A.live) return null;
  return [...A.live.alerts.values()].filter(a => a.asset_id === asset && a.severity === 'critical' && !a.acked_at
    && (a.rule === 'FLAGGED' || a.rule === 'MANUAL_REVIEW')).sort((a, b) => b.id - a.id)[0] || null;
}
function ackedAlert(asset) {
  if (!A.live) return null;
  return [...A.live.alerts.values()].find(a => a.asset_id === asset && a.severity === 'critical' && a.acked_at) || null;
}
const robotAlerts = () => (A.live ? [...A.live.alerts.values()].filter(a => a.severity === 'critical' && !a.acked_at
  && !(a.asset_id && (a.rule === 'FLAGGED' || a.rule === 'MANUAL_REVIEW'))) : []);
async function ack(alert) {
  if (A.busy.has(alert.id)) return;
  A.busy.add(alert.id); renderSide();
  const response = await fetch(`/api/alerts/${enc(alert.id)}/ack?by=dashboard`, {method: 'POST'}).catch(() => null);
  A.busy.delete(alert.id);
  if (response && response.ok) { const a = await response.json(); A.live.alerts.set(a.id, a); }
  else toast(t('act.failed'));
  scheduleRender();
}

// ----- Sidebar -----
let sideKey = '';
function renderSide() {
  const body = $('body'), v = A.view;
  const key = `${v.tab}|${v.round}|${v.ladder}`;
  const scroll = key === sideKey ? body.scrollTop : 0;
  sideKey = key;
  let content;
  if (A.error && !A.live) content = errorBox(A.error);
  else if (!A.live) content = h('p', {class: 'empty'}, t('mode.loading'));
  else if (v.tab === 'ask') { askView(body); return; }
  else if (v.tab === 'robot') content = robotView();
  else if (v.ladder) content = ladderView(v.ladder);
  else if (v.tab === 'history') content = v.round ? roundView(v.round) : roundsView();
  else content = laddersView();
  body.replaceChildren(...[content].flat());
  body.scrollTop = scroll;
}
const errorBox = text => h('div', {class: 'empty'}, text, h('br'), h('button', {type: 'button', onclick: () => location.reload()}, t('err.retry')));

function ladderItem(rec, round) {
  const status = rec.status, open = round && round.live ? openAlert(rec.asset_id) : null;
  return h('li', {}, h('button', {type: 'button', class: 'item', onclick: () => nav({ladder: rec.asset_id})},
    h('span', {class: `avatar a-${status}`}, icon(STATUS_ICON[status])),
    h('span', {},
      h('span', {class: 'name'}, ladderName(rec.asset_id)),
      h('span', {class: `state s-${status}`}, t(`st.${status}`)),
      h('span', {class: 'sub'}, kindOf(rec)),
      open ? h('span', {class: 'open-flag'}, icon('ban'), t(`open.${open.rule}`)) : null),
    h('span', {class: 'when'}, rec.time !== undefined && rec.time !== null && round ? clock(at(round.mission, rec.time)) : '')));
}

function laddersView() {
  const round = shownRound();
  if (!round) return h('p', {class: 'empty'}, t('list.noround'));
  const m = round.mission, records = sortRecords(round.records);
  const decided = records.filter(r => r.status !== 'INSPECTING'), bad = records.filter(r => r.status === 'FLAGGED').length;
  const running = m.status === 'RUNNING';
  const summary = h('p', {class: 'summary'},
    running ? t('list.running', {t: clock(startOf(m))}) : t('list.summary', {d: dayLabel(startOf(m)), t: clock(startOf(m))}), ' ',
    decided.length ? (decided.length === 1 ? t('list.count1') : t('list.count', {n: decided.length})) : '', ' ',
    bad ? h('b', {}, bad === 1 ? t('list.bad1') : t('list.bad', {n: bad})) : '');
  if (!records.length) return [summary, h('p', {class: 'empty'}, t('list.empty'))];
  return [summary, h('ul', {class: 'list'}, records.map(r => ladderItem(r, round)))];
}

// The record to show for a ladder: from the shown round, else its newest inspection on the site.
function recordFor(asset) {
  const round = shownRound();
  const rec = round && round.records.find(r => r.asset_id === asset);
  if (rec) return {rec, round};
  const detail = A.ladderDetail[asset];
  if (detail && detail.inspections && detail.inspections.length) {
    const last = detail.inspections[detail.inspections.length - 1];
    const r = roundModel(last.mission_id) || {mission: A.rounds.find(x => x.id === last.mission_id) || {id: last.mission_id, started: null}, live: false};
    return {rec: last, round: r};
  }
  return null;
}

function ladderView(asset) {
  const found = recordFor(asset);
  const backLabel = A.view.tab === 'history' && A.view.round ? t('back.round', {t: clock(startOf(roundModel(A.view.round).mission))}) : t('back.ladders');
  const back = h('button', {type: 'button', class: 'back', onclick: () => nav({ladder: null})}, icon('back'), backLabel);
  if (!found) {
    if (A.ladderDetail[asset] === undefined) { A.ladderDetail[asset] = null; loadLadderDetail(asset); return [back, h('p', {class: 'empty'}, t('mode.loading'))]; }
    return [back, h('p', {class: 'empty'}, t('err.ladder'))];
  }
  const {rec, round} = found, m = round.mission, status = rec.status;
  const photos = rec.photos || [];
  const ix = Math.min(A.photoIx, Math.max(0, photos.length - 1)), ph = photos[ix];
  const when = m && m.started ? t('checked.at', {d: daySentence(at(m, rec.time)), t: clock(at(m, rec.time))}) : '';
  // this ladder in every round of the site, newest first
  const hist = (A.hist[asset] || []).slice().reverse();
  const idx = hist.findIndex(e => e.mission_id === rec.mission_id);
  const prev = idx >= 0 ? hist[idx + 1] : hist[0] && hist[0].mission_id !== rec.mission_id ? hist[0] : null;
  const open = round.live ? openAlert(asset) : null, acked = round.live ? ackedAlert(asset) : null;
  const sticker = stickerOf(rec), due = (rec.ladder || {}).sticker_due;

  const head = h('div', {class: 'd-head'}, h('span', {class: `avatar a-${status}`}, icon(STATUS_ICON[status])),
    h('div', {}, h('h2', {}, ladderName(asset)), h('p', {}, [kindOf(rec), t('ladder.tag', {id: asset}), when].filter(Boolean).join(', '))));
  const verdict = h('div', {class: `verdict v-${status}`}, h('h3', {}, t(`title.${status}`)), h('p', {}, verdictText(rec)),
    prev && prev.status !== status && status !== 'INSPECTING' ? h('p', {class: 'was'}, t('was', {x: t(`st.${prev.status}`)})) : null,
    m && m.synthetic ? h('p', {class: 'was'}, t('sim.result')) : null);
  const big = () => view(ladderName(asset), [t('photo'), m && m.started ? `${dayLabel(at(m, rec.time))}, ${clock(at(m, rec.time))}` : ''].filter(Boolean).join(', '), mediaUrl(rec.mission_id, ph.id));
  const photo = ph ? [
    h('div', {class: 'photo', role: 'button', tabindex: '0', 'aria-label': t('photo.big'), onclick: big, onkeydown: e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); big(); } }},
      h('img', {src: mediaUrl(rec.mission_id, ph.id), alt: `${t('photo')}: ${ladderName(asset)}`}),
      h('span', {class: 'cap'}, photos.length > 1 ? t('photo.n', {i: ix + 1, n: photos.length}) : t('photo')),
      h('button', {type: 'button', class: 'expand', 'aria-label': t('photo.big'), title: t('photo.big'), onclick: e => { e.stopPropagation(); big(); }}, icon('max'))),
    photos.length > 1 ? h('div', {class: 'thumbs'}, photos.map((p, n) => h('button', {type: 'button', 'aria-current': String(n === ix), 'aria-label': t('photo.pick', {i: n + 1}),
      onclick: () => { A.photoIx = n; renderSide(); }}, h('img', {src: mediaUrl(rec.mission_id, p.id), alt: '', loading: 'lazy'})))) : null]
    : status === 'INSPECTING' ? null : h('p', {class: 'muted'}, t('photo.none'));

  const tiles = [];
  if (open) {
    const busy = A.busy.has(open.id);
    tiles.push(h('button', {type: 'button', class: 'tile primary', disabled: busy || null, onclick: () => ack(open)},
      icon(open.rule === 'FLAGGED' ? 'ban' : 'check'), t(open.rule === 'FLAGGED' ? 'act.took' : 'act.seen')));
  } else if (acked) {
    tiles.push(h('div', {class: 'tile done'}, icon('check'), t(acked.rule === 'FLAGGED' ? 'act.took.done' : 'act.seen.done')));
  }
  tiles.push(h('button', {type: 'button', class: 'tile', onclick: () => showOnPlan(asset)}, icon('pin'), t('act.show')));
  if (status !== 'INSPECTING' && A.site) tiles.push(h('a', {class: 'tile', href: reportUrl(A.site, rec), target: '_blank', rel: 'noopener'}, icon('file'), t('act.report')));
  if (A.site) tiles.push(h('button', {type: 'button', class: 'tile', onclick: () => openSheet(asset)}, icon('search'), t('act.sheet')));

  const items = rec.checklist || {};
  const groups = (A.checklist.length ? A.checklist.map(g => g.key) : GROUPS).filter(k => status === 'INSPECTING' || (items[k] && items[k] !== 'N_A'));
  const rows = groups.map(k => {
    const r = status === 'INSPECTING' && !items[k] ? 'PENDING' : items[k];
    const known = RES_ICON[r];
    return h('li', {}, h('span', {}, t(`g.${k}`)), h('span', {class: `r r-${known ? r : 'UNKNOWN'}`}, icon(known ? RES_ICON[r] : 'alert'), known ? t(`res.${r}`) : t('res.UNKNOWN')));
  });
  if (sticker) rows.push(h('li', {}, h('span', {}, t('sticker')), h('span', {class: `r ${sticker === 'OVERDUE' ? 'r-DEFECT' : ''}`},
    [t(`sticker.${sticker}`) === `sticker.${sticker}` ? sticker : t(`sticker.${sticker}`), due ? t('sticker.due', {d: due}) : ''].filter(Boolean).join(', '))));

  const over = hist.length > 1 ? h('div', {class: 'block'}, h('h3', {}, t('over.time')), h('ul', {class: 'rows'}, hist.map(e => {
    const rm = A.rounds.find(r => r.id === e.mission_id);
    const label = rm ? `${dayLabel(startOf(rm))}, ${clock(startOf(rm))}` : e.mission_id;
    return h('li', {class: e.mission_id === rec.mission_id ? 'now' : ''}, h('span', {}, label),
      h('span', {class: `r s-${e.status}`}, icon(STATUS_ICON[e.status] || 'alert'), t(`st.${e.status}`)));
  }))) : null;

  return [back, h('div', {class: 'detail'}, head, verdict, photo, h('div', {class: 'tiles'}, tiles), over,
    rows.length ? h('div', {class: 'block'}, h('h3', {}, t('looked')), h('ul', {class: 'rows'}, rows)) : null)];
}
// Full inspection sheet, as on the old ladder page: every checklist group and item, one column per round,
// five rounds per sheet (the paper form's columns), and the take-out proposal when a round flagged the ladder.
const SHEET_COLS = 5;
const SHEET = {asset: null, detail: null, n: null};
function sheetCell(rec, key) {
  if (!rec) return h('td', {});
  const r = (rec.checklist || {})[key];
  if (!r) return h('td', {class: 'na'}, '–');
  if (r === 'N_A') return h('td', {class: 'na'}, t('res.N_A'));
  const known = RES_ICON[r];
  return h('td', {}, h('span', {class: `r r-${known ? r : 'UNKNOWN'}`}, icon(known ? RES_ICON[r] : 'alert'), t(known ? `res.${r}` : 'res.UNKNOWN')));
}
async function openSheet(asset) {
  lastFocus = document.activeElement;
  Object.assign(SHEET, {asset, detail: null, n: null});
  $('s-title').textContent = `${ladderName(asset)} · ${t('sheet.title')}`;
  $('sheet').hidden = false; $('s-done').focus();
  renderSheet();
  const detail = await getJSON(`/api/sites/${enc(A.site)}/ladders/${enc(asset)}`).catch(() => false);
  if (SHEET.asset === asset) { SHEET.detail = detail; renderSheet(); }
}
function closeSheet() { $('sheet').hidden = true; SHEET.asset = null; if (lastFocus) lastFocus.focus(); }
function renderSheet() {
  const body = $('s-body'), d = SHEET.detail;
  if (d === null) { body.replaceChildren(h('p', {class: 'muted'}, t('mode.loading'))); return; }
  if (!d || !d.sheets.length) { body.replaceChildren(h('p', {class: 'muted'}, t('err.ladder'))); return; }
  const n = SHEET.n && SHEET.n <= d.sheets.length ? SHEET.n : d.sheets.length, sheet = d.sheets[n - 1];
  const cols = d.inspections.slice(sheet.first - 1, sheet.last);
  const padded = [...cols, ...Array(SHEET_COLS - cols.length).fill(null)];
  const de = LANG === 'de';
  const colHead = (r, i) => {
    const rm = r && A.rounds.find(x => x.id === r.mission_id);
    return h('th', {scope: 'col'}, String(sheet.first + i),
      r ? h('span', {class: 'sub'}, rm ? `${dayLabel(startOf(rm))}, ${clock(startOf(rm))}` : r.mission_id) : null);
  };
  const rows = [];
  for (const g of A.checklist) {
    rows.push(h('tr', {class: 'grp'}, h('th', {scope: 'row'}, de ? g.de : `${g.de.split('.')[0]}. ${g.en}`), padded.map(r => sheetCell(r, g.key))));
    for (const it of g.items) rows.push(h('tr', {}, h('th', {scope: 'row', class: 'sheet-item'}, de ? it.de : it.en), padded.map(r => sheetCell(r, it.key))));
  }
  rows.push(h('tr', {class: 'grp'}, h('th', {scope: 'row'}, t('sheet.result')), padded.map(r => h('td', {},
    r && r.status === 'FLAGGED' ? h('span', {class: 'r r-DEFECT'}, icon('ban'), t('sheet.proposal')) : null))));
  const pick = d.sheets.length > 1 ? h('span', {class: 'sheet-pick'}, d.sheets.map(s => h('button', {type: 'button', 'aria-pressed': String(s.sheet === n),
    onclick: () => { SHEET.n = s.sheet; renderSheet(); }}, String(s.sheet)))) : null;
  body.replaceChildren(
    h('div', {class: 'sheet-meta'}, h('span', {}, t('sheet.of', {n, a: sheet.first, b: sheet.first + SHEET_COLS - 1})), pick,
      h('span', {}, t('sheet.release')), h('a', {href: sheet.url, target: '_blank', rel: 'noopener'}, icon('file'), t('sheet.pdf'))),
    h('table', {class: 'nsheet'}, h('thead', {}, h('tr', {}, h('th', {scope: 'col'}, t('sheet.item')), padded.map(colHead))), h('tbody', {}, rows)));
}
async function loadLadderDetail(asset) {
  if (!A.site) return;
  A.ladderDetail[asset] = await getJSON(`/api/sites/${enc(A.site)}/ladders/${enc(asset)}`).catch(() => false);
  scheduleRender();
}

// ----- Robot tab -----
function robotState() {
  const L = A.live, m = L && L.mission;
  if (!liveHere()) return t('robot.none');
  if (m.status !== 'RUNNING') return m.ended ? t('rs.done', {t: clock(new Date(m.ended))}) : t('rs.base');
  const s = ((L.pose || {}).state || '').toUpperCase();
  if (s.startsWith('RETURN')) return t('rs.return');
  if (s.includes('INSPECT')) return t('rs.inspect');
  if (['IDLE', 'AT_BASE', 'DOCKED', 'BASE_REACHED'].includes(s)) return t('rs.base');
  return t('rs.round');
}
const camUrl = cam => `/api/cameras/${enc(cam)}/latest.jpg?v=${(A.live && A.live.camSeq[cam]) || 0}`;
function camBox(cam, label, bigLabel, caption, note) {
  const has = !!(A.live && liveHere() && A.live.cameras[cam]);
  const open = () => { if (has) view(label, note(), camUrl(cam)); };
  return h('div', {class: 'photo', id: `cam-${cam}`, role: has ? 'button' : null, tabindex: has ? '0' : null, 'aria-label': has ? bigLabel : null,
    onclick: open, onkeydown: e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); open(); } }},
    has ? h('img', {src: camUrl(cam), alt: label}) : h('span', {class: 'wait'}, t('robot.cam.wait')),
    has ? h('span', {class: 'cap'}, caption) : null,
    has ? h('button', {type: 'button', class: 'expand', 'aria-label': bigLabel, title: bigLabel, onclick: e => { e.stopPropagation(); open(); }}, icon('max')) : null);
}
function robotView() {
  const L = A.live;
  const camTime = () => clock(L && L.mission && L.mission.status !== 'RUNNING' && L.mission.ended ? new Date(L.mission.ended) : new Date());
  const head = h('div', {class: 'd-head'}, h('span', {class: 'avatar a-robot'}, icon('bot')),
    h('div', {}, h('h2', {}, t('robot.name')), h('p', {id: 'rs-state'}, robotState())));
  const alerts = robotAlerts().map(a => h('div', {class: 'note warn', role: 'alert'}, h('b', {}, t('robot.alert')), h('br'), a.message || a.title || '',
    h('button', {type: 'button', class: 'note-act', disabled: A.busy.has(a.id) || null, onclick: () => ack(a)}, t('robot.alert.ack'))));
  const cams = [
    h('div', {class: 'block'}, h('h3', {}, t('robot.sees')),
      camBox('front_rgb', t('robot.sees'), t('robot.cam.big'), t('robot.cam.note', {t: camTime()}), () => t('robot.cam.note', {t: camTime()}))),
    h('div', {class: 'block'}, h('h3', {}, t('robot.depth')),
      camBox('front_depth', t('robot.depth'), t('robot.depth.big'), t('robot.depth.cap'), () => t('robot.depth.note')),
      h('div', {style: 'margin-top:8px'}, h('div', {class: 'legend-bar'}),
        h('div', {class: 'legend-row'}, h('span', {}, t('robot.depth.near')), h('span', {}, t('robot.depth.far')))))];
  return h('div', {class: 'detail'}, head, alerts, cams, h('div', {class: 'block'}, h('h3', {}, t('robot.control')), controlsView()));
}

// Robot controls, enabled exactly as before: goals and exploration in live mode (goals_enabled),
// no-go lines also whenever the robot side has sent a map.
const EXPLORE_MAIN = {IDLE: 'start', MAPPED: 'start', FAILED: 'start', STARTING: 'finish', EXPLORING: 'finish',
  PAUSING: 'finish', PAUSED: 'finish', RESUMING: 'finish', FINISHING: 'finish'};
function controlsView() {
  const L = A.live;
  const goals = !!(L && L.goalsEnabled), lines = !!(L && (L.goalsEnabled || L.grid));
  if (!goals && !lines) {
    const rec = L && L.mission && L.mission.synthetic && L.mission.status !== 'RUNNING';
    return h('p', {class: 'note'}, t(rec ? 'robot.off.rec' : 'robot.off'));
  }
  const out = [];
  if (goals && L.grid && L.grid.source === 'live_slam') {  // a map still being built: no goals on it
    out.push(h('p', {class: 'note'}, t('c.goal.livemap')));
  } else if (goals) {
    const g = L.goal;
    out.push(h('button', {type: 'button', class: 'ctrl', 'aria-pressed': String(A.tool === 'goal'), onclick: () => setTool(A.tool === 'goal' ? null : 'goal')},
      icon('send'), h('div', {}, t('c.goal'), h('span', {}, t('c.goal.sub')))));
    if (g) out.push(h('p', {class: 'state-line'}, h('b', {}, t(`goal.${g.status}`)), g.detail ? ` ${g.detail}` : ''));
  }
  if (lines) {
    const fence = (L.fence && L.fence.lines) || [];
    out.push(h('button', {type: 'button', class: 'ctrl', 'aria-pressed': String(A.tool === 'line'), onclick: () => setTool(A.tool === 'line' ? null : 'line')},
      icon('ban'), h('div', {}, t('c.block'), h('span', {}, t('c.block.sub')))));
    if (fence.length) {
      out.push(h('p', {class: 'state-line'}, fence.length === 1 ? t('c.lines1') : t('c.lines', {n: fence.length})));
      out.push(h('div', {class: 'ctrl-row'},
        h('button', {type: 'button', class: 'ctrl', 'aria-pressed': String(A.tool === 'delete'), onclick: () => setTool(A.tool === 'delete' ? null : 'delete')},
          icon('eraser'), h('div', {}, t('c.unblock'))),
        h('button', {type: 'button', class: 'ctrl', onclick: clearLines}, icon('x'), h('div', {}, t('c.clear')))));
    }
    for (const n of [...new Set(A.loose.map(p => p[2]))]) out.push(h('p', {class: 'note warn'}, t('c.line.loose', {n})));
  }
  if (goals) {
    const state = (L.exploration || {}).state || 'IDLE', main = EXPLORE_MAIN[state] || 'start';
    out.push(h('button', {type: 'button', class: 'ctrl', disabled: state === 'FINISHING' || null, onclick: () => explore(main)},
      icon(main === 'start' ? 'search' : 'stop'), h('div', {}, t(`c.explore.${main}`), main === 'start' ? h('span', {}, t('c.explore.start.sub')) : null)));
    if (['EXPLORING', 'PAUSED'].includes(state)) {
      const act = state === 'PAUSED' ? 'resume' : 'pause';
      out.push(h('button', {type: 'button', class: 'ctrl', onclick: () => explore(act)}, icon(act === 'pause' ? 'pause' : 'play'), h('div', {}, t(`c.explore.${act}`))));
    }
    if (state !== 'IDLE') out.push(h('p', {class: 'state-line'}, h('b', {}, t(`ex.${state}`))));
  }
  return h('div', {class: 'controls'}, out);
}
async function explore(action) {
  const response = await fetch('/api/exploration', {method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({action, by: 'operator'})}).catch(() => null);
  if (response && response.ok) A.live.exploration = await response.json();
  else {  // e.g. a goal is underway, or another request came first
    const detail = response ? (await response.json().catch(() => ({}))).detail : '';
    toast(`${t('c.refused')}${detail ? `: ${detail}` : ''}`);
  }
  scheduleRender();
}

// ----- History tab -----
function chips(records) {
  return ['FLAGGED', 'MANUAL_REVIEW', 'INSPECTING', 'AUTOMATED_PASS'].map(s => [s, records.filter(r => r.status === s).length]).filter(([, n]) => n)
    .map(([s, n]) => h('span', {}, h('i', {class: `a-${s}`}), `${n} ${t(`st.${s}`)}`));
}
function recordsOf(m) { const r = roundModel(m.id); return r ? r.records : m.inspections || []; }
function roundsView() {
  if (!A.rounds.length) return h('p', {class: 'empty'}, t('h.empty'));
  const newest = A.rounds[0].id;
  return [h('p', {class: 'summary'}, t('h.intro')), h('ul', {class: 'list'}, A.rounds.map(m => {
    const recs = recordsOf(m).filter(r => r.status !== 'INSPECTING');
    return h('li', {}, h('button', {type: 'button', class: 'item', onclick: () => nav({round: m.id})},
      h('span', {class: 'avatar a-round'}, icon('clock')),
      h('span', {}, h('span', {class: 'name'}, `${dayLabel(startOf(m))}, ${clock(startOf(m))}`),
        h('span', {class: 'sub'}, recs.length ? (recs.length === 1 ? t('h.took1', {m: minutes(m)}) : t('h.took', {n: recs.length, m: minutes(m)})) : t('h.none')),
        h('span', {class: 'chips'}, chips(recordsOf(m)))),
      h('span', {class: 'when'}, m.status === 'RUNNING' ? h('span', {class: 'latest'}, t('h.running')) : m.id === newest ? h('span', {class: 'latest'}, t('h.latest')) : '')));
  }))];
}
function fold(key, title, extra, body, openByDefault) {
  if (openByDefault && !A.openFolds.has(`seen:${key}`)) { A.openFolds.add(`seen:${key}`); A.openFolds.add(key); }
  return h('details', {class: 'fold', open: A.openFolds.has(key) || null,
    ontoggle: e => { if (e.target.open) A.openFolds.add(key); else A.openFolds.delete(key); }},
    h('summary', {}, icon('chev', 'chev'), h('span', {}, title), extra), h('div', {class: 'fold-b'}, body));
}
function roundView(id) {
  const round = roundModel(id);
  const back = h('button', {type: 'button', class: 'back', onclick: () => nav({round: null})}, icon('back'), t('h.back'));
  if (!round) return [back, h('p', {class: 'empty'}, t('err.round'))];
  const data = A.roundData[id];
  if (!data) { loadRoundData(id).then(() => { scheduleRender(); fitSoon(); }); }
  const m = round.mission, recs = sortRecords(round.records);
  const decided = recs.filter(r => r.status !== 'INSPECTING');
  const head = h('div', {class: 'd-head'}, h('span', {class: 'avatar a-round'}, icon('clock')),
    h('div', {}, h('h2', {}, `${dayLabel(startOf(m))}, ${clock(startOf(m))}`),
      h('p', {}, (decided.length === 1 ? t('h.took1', {m: minutes(m)}) : t('h.took', {n: decided.length, m: minutes(m)})) + '. '
        + (m.status === 'RUNNING' ? t('h.round.run') : t('h.round.done')))));
  const e = enc(id);
  const files = fold('files', t('h.files'), null, h('div', {class: 'files'},
    [[`/api/missions/${e}/export.csv`, 'h.f.ladders'], [`/api/missions/${e}/site-checks.csv`, 'h.f.checks'],
     [`/api/missions/${e}/objects.csv`, 'h.f.objects'], [`/api/missions/${e}/export.json`, 'h.f.all']]
      .map(([href, key]) => h('a', {href, download: ''}, icon('download'), t(key)))));
  const parts = [back, h('div', {class: 'detail'}, head, h('div', {class: 'chips', style: 'padding:0 4px'}, chips(recs)),
    h('div', {class: 'block'}, h('h3', {}, t('h.ladders')), recs.length ? h('ul', {class: 'list'}, recs.map(r => ladderItem(r, round))) : h('p', {class: 'muted'}, t('h.none'))),
    files, data ? otherChecklists(id, data) : h('p', {class: 'muted'}, t('mode.loading')), data ? foundThings(id, data) : null)];
  return parts;
}
const ANS_ICON = {ja: 'check', nein: 'x', offen: 'alert', nicht_gefunden: 'minus', kein_detektor: 'minus', person: 'hand'};
function answer(a) { return h('span', {class: `r r-${a}`}, icon(ANS_ICON[a] || 'minus'), t(`ans.${a}`)); }
function otherChecklists(id, data) {
  const lists = (data.summary && data.summary.checklists) || [];
  if (!lists.length) return h('p', {class: 'muted'}, t('h.other.none'));
  return h('div', {class: 'block'}, h('h3', {}, t('h.other')), h('div', {style: 'display:flex;flex-direction:column;gap:8px'}, lists.map(c => {
    const robot = c.rows.filter(r => r.mode !== 'person'), person = c.rows.filter(r => r.mode === 'person');
    const text = r => (LANG === 'de' ? r.text : r.english || r.text);
    return fold(`cl:${id}:${c.key}`, LANG === 'de' ? c.title : c.english, h('span', {class: 'ans'}, answer(c.headline)), [
      robot.length ? h('ul', {class: 'rows'}, robot.map(r => h('li', {}, h('span', {}, text(r), r.remark ? h('span', {class: 'muted', style: 'display:block'}, r.remark) : null), answer(r.answer))))
        : h('p', {class: 'muted'}, t('h.person.all')),
      person.length && robot.length ? h('p', {class: 'muted'}, t('h.person', {n: person.length})) : null], ['nein', 'offen'].includes(c.headline));
  })));
}
function foundThings(id, data) {
  const checks = data.checks || [], missing = ((data.summary && data.summary.presence) || []).filter(p => !p.found);
  const kind = k => (t(`kind.${k}`) === `kind.${k}` ? k : t(`kind.${k}`));
  const cards = checks.map(c => {
    const photo = (c.photos || [])[0];
    const big = () => view(kind(c.kind), c.verified ? t('h.confirmed') : t('h.unconfirmed'), mediaUrl(id, photo));
    return h('div', {class: 'obj'},
      photo ? h('button', {type: 'button', class: 'photo', 'aria-label': `${kind(c.kind)}: ${t('photo.big')}`, onclick: big}, h('img', {src: mediaUrl(id, photo), alt: kind(c.kind), loading: 'lazy'}))
        : h('div', {class: 'no-photo'}, t('photo.none')),
      h('div', {class: 't'}, h('b', {}, kind(c.kind)), h('span', {}, c.verified ? t('h.confirmed') : t('h.unconfirmed'))));
  });
  const n = checks.length;
  return fold(`found:${id}`, t('h.found'), h('span', {class: 'ans muted'}, String(n)), [
    n ? h('div', {class: 'objects'}, cards) : h('p', {class: 'muted'}, t('h.found.none')),
    missing.length ? h('p', {class: 'muted'}, `${t('h.notfound')} `, missing.map(p => kind(p.kind) + (p.detector ? '' : ` (${t('h.nodetector')})`)).join(', ')) : null]);
}

// ----- Viewer (expanded photo or camera) and short notes -----
let lastFocus = null;
function view(title, note, src) {
  lastFocus = document.activeElement;
  $('v-title').textContent = title; $('v-note').textContent = note || ''; $('v-img').src = src; $('v-img').alt = title;
  $('viewer').hidden = false; $('v-done').focus();
}
function closeView() { $('viewer').hidden = true; $('v-img').removeAttribute('src'); if (lastFocus) lastFocus.focus(); }
let toastTimer = null;
function toast(text) {
  $('toast').textContent = text; $('toast').hidden = false;
  clearTimeout(toastTimer); toastTimer = setTimeout(() => { $('toast').hidden = true; }, 4500);
}
