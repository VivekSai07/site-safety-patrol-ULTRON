// Start-up, routing (one page for /, /history, /patrol, /ladder), the live stream and the header controls.

// ----- Routing -----
// /                       Ladders (the live or newest round)        /?tab=robot  Robot   /?tab=ask  Ask
// /history                History                                    /patrol?mission=ID (or ?id=)  that round
// /ladder?site=S&id=ID    that ladder's detail                       ?site=S on any of them picks the site
function readUrl() {
  const q = new URLSearchParams(location.search), path = location.pathname.replace(/\/+$/, '') || '/';
  const v = {tab: 'ladders', round: null, ladder: null};
  if (path === '/history') v.tab = 'history';
  else if (path === '/patrol') { v.tab = 'history'; v.round = q.get('mission') || q.get('id'); }
  else if (path === '/ladder') { v.ladder = q.get('id'); if (q.get('mission')) { v.tab = 'history'; v.round = q.get('mission'); } }
  else if (['robot', 'history', 'ask'].includes(q.get('tab'))) v.tab = q.get('tab');
  return {view: v, site: q.get('site')};
}
function urlOf(v) {
  const q = new URLSearchParams();
  if (A.site && A.sites.length > 1) q.set('site', A.site);
  let path = '/';
  if (v.ladder) { path = '/ladder'; q.set('site', A.site || ''); q.set('id', v.ladder); if (v.tab === 'history' && v.round) q.set('mission', v.round); }
  else if (v.tab === 'history' && v.round) { path = '/patrol'; q.set('mission', v.round); }
  else if (v.tab === 'history') path = '/history';
  else if (v.tab === 'robot' || v.tab === 'ask') q.set('tab', v.tab);
  const s = q.toString();
  return s ? `${path}?${s}` : path;
}
// Change what is shown. {ladder: null} closes a ladder, {round: null} closes a round, {tab} switches tab.
function nav(change, replace) {
  const v = Object.assign({}, A.view, change);
  if ('tab' in change && !('round' in change)) v.round = null;
  if ('tab' in change && !('ladder' in change)) v.ladder = null;
  if (v.tab !== 'history') v.round = null;
  if (change.round) v.tab = 'history';
  const roundChanged = v.round !== A.view.round;
  if (v.ladder !== A.view.ladder) A.photoIx = 0;
  A.view = v;
  const url = urlOf(v);
  if (url !== location.pathname + location.search) history[replace ? 'replaceState' : 'pushState'](null, '', url);
  if (roundChanged) { Z.key = ''; if (v.round) loadRoundData(v.round).then(() => { scheduleRender(); fitSoon(); }); }
  render();
}
addEventListener('popstate', () => {
  const {view, site} = readUrl();
  if (site && site !== A.site && A.sites.includes(site)) { A.site = site; loadSite().then(render); }
  const roundChanged = view.round !== A.view.round;
  A.view = view;
  if (roundChanged) { Z.key = ''; if (view.round) loadRoundData(view.round).then(scheduleRender); }
  render();
});

// ----- Rendering -----
let queued = false, drawQueued = false;
function scheduleRender() { if (queued) return; queued = true; requestAnimationFrame(() => { queued = false; render(); }); }
function scheduleDraw() { if (drawQueued) return; drawQueued = true; requestAnimationFrame(() => { drawQueued = false; draw(); }); }
function render() {
  renderChrome();
  renderSide();
  draw();
}
function modeOf() {
  if (A.connected === false) return ['offline', t('mode.offline')];
  if (!A.live) return ['loading', t('mode.loading')];
  const m = A.live.mission;
  if (!m) return ['idle', t('mode.none')];
  if (m.status === 'RUNNING') return m.synthetic ? ['sim', t('mode.sim')] : ['live', t('mode.live')];
  return ['idle', m.ended ? t(m.synthetic ? 'mode.done.sim' : 'mode.done', {t: clock(new Date(m.ended))}) : t('mode.none')];
}
function renderChrome() {
  const [mode, text] = modeOf();
  document.body.dataset.mode = mode;
  $('mode-text').textContent = text;
  $$('.tabs button').forEach(b => b.setAttribute('aria-selected', String(b.dataset.tab === A.view.tab)));
  $$('[data-lang]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.lang === LANG)));
  const past = pastShown() && !A.view.ladder ? roundModel(A.view.round) : A.view.ladder && A.view.round && pastShown() ? roundModel(A.view.round) : null;
  $('past').hidden = !past;
  if (past) $('past-text').textContent = t('past', {d: dayLabel(startOf(past.mission)), t: clock(startOf(past.mission))});
  const pick = $('site-pick');
  pick.hidden = A.sites.length < 2;
  $('site-name').textContent = A.sites.length < 2 ? (A.site || '') : '';
  if (!pick.hidden && pick.options.length !== A.sites.length) pick.replaceChildren(...A.sites.map(s => h('option', {value: s}, s)));
  if (!pick.hidden) pick.value = A.site;
  const full = fullMap();
  const fb = $('full');
  fb.setAttribute('aria-label', t(full ? 'plan.small' : 'plan.big')); fb.title = t(full ? 'plan.small' : 'plan.big');
  fb.firstElementChild.firstElementChild.setAttribute('href', full ? '#i-min' : '#i-max');
  document.title = `ULTRON ${t('tab.' + A.view.tab)}`;
}

// ----- Live state (/api/live, then the stream) -----
function noteEvent(e) {
  if (!e.asset_id || e.type !== 'LADDER_CONFIRMED') return;
  const L = A.live;
  if (!L.confirmed.has(e.asset_id) && !L.order.includes(e.asset_id)) L.order.push(e.asset_id);
  L.confirmed.set(e.asset_id, e);
}
async function loadLive() {
  const live = await getJSON('/api/live');
  const prev = A.live;
  A.live = {mission: live.mission, grid: live.grid, goal: live.goal, goalsEnabled: !!live.goals_enabled,
    exploration: live.exploration, fence: live.fence, pose: live.pose || null, trail: live.trail || [],
    inspections: new Map((live.inspections || []).map(i => [i.asset_id, i])), alerts: new Map((live.alerts || []).map(a => [a.id, a])),
    events: live.events || [], confirmed: new Map(), order: [], cameras: live.cameras || {},
    camSeq: Object.fromEntries(Object.entries(live.cameras || {}).map(([c, f]) => [c, f.seq])), camBusy: {}};
  for (const e of A.live.events) noteEvent(e);
  for (const i of live.inspections || []) if (!A.live.order.includes(i.asset_id)) A.live.order.push(i.asset_id);
  if (!A.site && live.mission) A.site = live.mission.site_id;
  if (prev && prev.mission && live.mission && prev.mission.id !== live.mission.id) Z.key = '';
  loadWall(); checkWalls();
}
async function loadSite() {
  if (!A.site) { A.rounds = []; A.hist = {}; return; }
  const list = await getJSON(`/api/missions?site_id=${enc(A.site)}`).catch(() => []);
  A.rounds = await Promise.all(list.slice(0, 40).map(m => getJSON(`/api/missions/${enc(m.id)}`).catch(() => Object.assign({inspections: []}, m))));
  A.hist = await getJSON(`/api/sites/${enc(A.site)}/ladders`).catch(() => ({}));
  const shown = shownRoundId();
  if (shown && !A.roundData[shown]) loadRoundData(shown).then(() => { scheduleRender(); fitSoon(); });
}
let siteTimer = null;
function refreshSiteSoon() { clearTimeout(siteTimer); siteTimer = setTimeout(() => loadSite().then(scheduleRender), 800); }

// Camera frames: fetch the newest JPEG when told one exists; never queue old frames.
function showFrame(cam) {
  const L = A.live;
  const box = $(`cam-${cam}`);
  if (!box) return;
  const img = box.querySelector('img');
  if (!img) { renderSide(); return; }   // first frame: build the picture
  if (L.camBusy[cam]) return;
  L.camBusy[cam] = true;
  const next = new Image();
  next.onload = () => { img.src = next.src; L.camBusy[cam] = false; };
  next.onerror = () => { L.camBusy[cam] = false; };
  next.src = camUrl(cam);
  if (!$('viewer').hidden && $('v-img').src.includes(`/api/cameras/${cam}/`)) $('v-img').src = next.src;
}

function connect() {
  const source = new EventSource('/api/stream');
  const on = (kind, fn) => source.addEventListener(kind, msg => { try { fn(JSON.parse(msg.data)); } catch (e) { /* a malformed message changes nothing */ } });
  const mine = x => A.live && A.live.mission && x && x.mission_id === A.live.mission.id;
  on('mission', m => {
    if (!A.live || !A.live.mission || m.id !== A.live.mission.id || m.status !== A.live.mission.status) loadLive().then(() => { refreshSiteSoon(); scheduleRender(); });
  });
  on('event', e => { if (!mine(e)) return; A.live.events.push(e); noteEvent(e); if (e.type === 'LADDER_CONFIRMED') scheduleRender(); });
  on('inspection', i => {
    if (!mine(i)) return;
    A.live.inspections.set(i.asset_id, i);
    if (!A.live.order.includes(i.asset_id)) A.live.order.push(i.asset_id);
    refreshSiteSoon(); scheduleRender();
  });
  on('alert', a => { if (mine(a)) { A.live.alerts.set(a.id, a); scheduleRender(); } });
  on('pose', p => {
    if (!mine(p)) return;
    A.live.pose = p; A.live.trail.push([p.x, p.y]);
    scheduleDraw();
    const s = $('rs-state'); if (s) s.textContent = robotState();
  });
  on('frame', f => {
    if (!mine(f)) return;
    const first = !A.live.cameras[f.camera];
    A.live.cameras[f.camera] = {seq: f.seq}; A.live.camSeq[f.camera] = f.seq;
    if (first && A.view.tab === 'robot') renderSide(); else showFrame(f.camera);
  });
  on('map', g => { if (A.live) { A.live.grid = g; loadWall(); scheduleRender(); } });
  on('goal', g => { if (A.live && (!A.live.goal || g.seq >= A.live.goal.seq)) { A.live.goal = g; scheduleRender(); } });
  on('exploration', x => { if (A.live) { A.live.exploration = x; scheduleRender(); } });
  on('fence', f => { if (A.live) { A.live.fence = f; checkWalls(); scheduleRender(); } });
  source.onerror = () => { if (A.connected !== false) { A.connected = false; renderChrome(); } };
  source.onopen = () => {
    const wasDown = A.connected === false;
    A.connected = true;
    loadLive().then(() => { if (wasDown) refreshSiteSoon(); scheduleRender(); }).catch(() => { A.connected = false; renderChrome(); });
  };
}

// ----- Header, tabs, plan buttons, keys -----
function initChrome() {
  applyI18n();
  $$('[data-lang]').forEach(b => b.addEventListener('click', () => { setLang(b.dataset.lang); render(); }));
  $('theme').addEventListener('click', () => { toggleTheme(); render(); });
  $$('.tabs button').forEach(b => b.addEventListener('click', () => nav({tab: b.dataset.tab, round: null, ladder: null})));
  // arrow keys move between tabs, as tab lists do
  $('side').querySelector('.tabs').addEventListener('keydown', e => {
    if (e.key !== 'ArrowRight' && e.key !== 'ArrowLeft') return;
    const tabs = $$('.tabs button'), i = tabs.findIndex(b => b.dataset.tab === A.view.tab);
    const next = tabs[(i + (e.key === 'ArrowRight' ? 1 : tabs.length - 1)) % tabs.length];
    nav({tab: next.dataset.tab, round: null, ladder: null}); next.focus();
  });
  $('site-pick').addEventListener('change', e => { A.site = e.target.value; A.roundData = {}; A.ladderDetail = {}; Z.key = '';
    nav({round: null, ladder: null}); loadSite().then(render); });
  $('past-back').addEventListener('click', () => nav({tab: 'ladders', round: null, ladder: null}));
  $('full').addEventListener('click', () => { document.body.classList.toggle('full-map'); Z.key = ''; render(); });
  $('z-in').addEventListener('click', () => zoomBy(1.3));
  $('z-out').addEventListener('click', () => zoomBy(1 / 1.3));
  $('z-fit').addEventListener('click', () => { Z.key = ''; draw(); });
  $('v-done').addEventListener('click', closeView);
  $('s-done').addEventListener('click', closeSheet);
  $('sheet').addEventListener('click', e => { if (e.target === $('sheet')) closeSheet(); });
  addEventListener('keydown', e => {
    if (e.target.closest && e.target.closest('input, select, textarea')) return;
    if (A.tool === 'line' && A.drawing) {
      if (e.key === 'Enter') { e.preventDefault(); finishLine(); return; }
      if (e.key === 'Backspace') { e.preventDefault(); A.drawing.pop(); draw(); return; }
    }
    if (e.key !== 'Escape') return;
    if (!$('sheet').hidden) closeSheet();
    else if (!$('viewer').hidden) closeView();
    else if (A.tool) setTool(null);
    else if (fullMap()) { document.body.classList.remove('full-map'); Z.key = ''; render(); }
    else if (A.view.ladder) nav({ladder: null});
    else if (A.view.round) nav({round: null});
  });
  addEventListener('resize', () => { Z.key = ''; scheduleDraw(); });
  initTools();
}

// ----- Start -----
(async () => {
  initChrome();
  const url = readUrl();
  A.view = url.view;
  render();
  try {
    const [sites, checklist] = await Promise.all([getJSON('/api/sites'), getJSON('/api/checklist').catch(() => [])]);
    A.sites = sites; A.checklist = checklist;
    await loadLive();
    if (url.site && sites.includes(url.site)) A.site = url.site;
    if (!A.site) A.site = sites[0] || null;
    await loadSite();
    if (A.view.round) await loadRoundData(A.view.round);
    A.error = null;
  } catch (error) {
    A.error = t('err.load');
  }
  history.replaceState(null, '', urlOf(A.view));
  render();
  if (document.fonts) document.fonts.ready.then(() => { Z.key = ''; draw(); });
  connect();
})();
