// Ask tab: questions to the site's memory (POST /api/ask), answered with the robot's own photos.
// The panel is built once and kept: the sidebar re-renders on every live update, and a rebuilt
// text box would lose what is being typed. Only the conversation part is redrawn, when it changes.

A.ask = {thread: [], busy: false, memory: null, version: 0, drawn: -1, panel: null, focus: null,
  first: new URLSearchParams(location.search).get('q')};   // /?tab=ask&q=...: asked on opening (read before start-up rewrites the URL)

const ASK_SUGGEST = {
  de: ['Ist die Baustelle gegen Feuer gesichert?', 'Gibt es Vorkehrungen für Verletzungen von Arbeitern?', 'Was hat sich seit der letzten Runde geändert?'],
  en: ['Is the site safe against fire?', 'Are there safety measures for worker injuries?', 'What changed since the last patrol?'],
};
const COVER_ICON = {covered: 'check', open: 'alert', partly: 'alert', not_covered: 'x', unknown: 'minus'};

async function loadMemory() {
  try { A.ask.memory = await getJSON('/api/memory'); } catch (e) { A.ask.memory = null; }
  A.ask.version++;
  scheduleRender();
}

async function askQuestion(text) {
  text = (text || '').trim();
  if (!text || A.ask.busy) return;
  const entry = {q: text, a: null, error: null};
  A.ask.thread.push(entry); A.ask.busy = true; A.ask.version++;
  scheduleRender();
  try {
    const response = await fetch('/api/ask', {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({question: text, site: A.site})});
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    entry.a = await response.json();
    A.ask.focus = null;
  } catch (e) {
    entry.error = String(e.message || e);
  }
  A.ask.busy = false; A.ask.version++;
  loadMemory();
  scheduleRender(); fitSoon();
}

// Evidence of the newest answer, as plan pins (app-plan.js draws them on the Ask tab).
function askPins() {
  const last = [...A.ask.thread].reverse().find(e => e.a);
  if (!last) return [];
  return last.a.evidence.filter(o => o.position).map(o => ({id: o.id, kind: o.kind, pos: o.position, deciding: o.deciding,
    open: !o.present || !!(o.checklist && o.checklist.open && o.checklist.open.length), state: o.latest_patrol_state}));
}
function askPath() {
  const last = [...A.ask.thread].reverse().find(e => e.a);
  return (last && last.a.path) || [];
}

function askView(body) {
  if (!A.ask.panel) {
    buildAskPanel();
    if (A.ask.first) { const q = A.ask.first; A.ask.first = null; setTimeout(() => askQuestion(q), 0); }
  }
  if (A.ask.memory === null && !A.ask.loading) { A.ask.loading = true; loadMemory(); }
  if (A.ask.drawn !== A.ask.version || A.ask.lang !== LANG) { drawThread(); A.ask.drawn = A.ask.version; A.ask.lang = LANG; }
  if (body.firstChild !== A.ask.panel || body.childNodes.length !== 1) body.replaceChildren(A.ask.panel);
}

function buildAskPanel() {
  const input = h('textarea', {id: 'ask-input', rows: '2', maxlength: '500', 'aria-label': t('ask.label'),
    onkeydown: e => { if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); send(); } }});
  const send = () => { const v = input.value; input.value = ''; askQuestion(v); };
  A.ask.input = input;
  A.ask.thread_el = h('div', {class: 'ask-thread', 'aria-live': 'polite'});
  A.ask.head = h('p', {class: 'summary ask-head'});
  A.ask.chips = h('div', {class: 'ask-chips'});
  A.ask.sendBtn = h('button', {type: 'button', class: 'ask-send', onclick: send}, icon('send'));
  A.ask.panel = h('div', {class: 'ask'}, A.ask.head, A.ask.thread_el, A.ask.chips,
    h('div', {class: 'ask-box'}, input, A.ask.sendBtn));
}

function drawThread() {
  const mem = A.ask.memory;
  const maps = (mem && mem.maps) || [];
  const patrols = maps.reduce((n, m) => n + m.patrols, 0), objects = maps.reduce((n, m) => n + m.objects, 0);
  A.ask.head.textContent = !mem ? t('ask.intro') : maps.length ? t('ask.memory', {p: patrols, o: objects}) : t('ask.nomemory');
  A.ask.input.placeholder = t('ask.placeholder');
  A.ask.input.setAttribute('aria-label', t('ask.label'));
  A.ask.sendBtn.setAttribute('aria-label', t('ask.send'));
  A.ask.sendBtn.disabled = A.ask.busy;
  A.ask.chips.replaceChildren(...ASK_SUGGEST[LANG === 'de' ? 'de' : 'en'].map(q =>
    h('button', {type: 'button', class: 'ask-chip', disabled: A.ask.busy || null, onclick: () => askQuestion(q)}, q)));
  A.ask.thread_el.replaceChildren(...A.ask.thread.map(entry => [
    h('div', {class: 'ask-q'}, entry.q),
    entry.a ? answerCard(entry.a) : entry.error ? h('div', {class: 'empty'}, t('ask.failed'), ' ', h('span', {class: 'muted'}, entry.error))
      : h('div', {class: 'ask-a ask-wait'}, h('span', {class: 'dots'}, h('i'), h('i'), h('i')), t('ask.thinking')),
  ]).flat());
  const last = A.ask.thread_el.lastElementChild;
  if (last) requestAnimationFrame(() => last.scrollIntoView({block: 'nearest'}));
}

function kindName(k) { return k === 'ladder' ? t('ladder.kind') : t(`kind.${k}`) === `kind.${k}` ? k : t(`kind.${k}`); }
function where(p) { return p ? `${p[0].toFixed(1)} / ${p[1].toFixed(1)} m` : ''; }

function answerCard(a) {
  const cover = a.coverage ? h('span', {class: `ask-cover c-${a.coverage}`}, icon(COVER_ICON[a.coverage] || 'minus'), t(`ask.cover.${a.coverage}`)) : null;
  const points = a.points.length ? h('ul', {class: 'ask-points'}, a.points.map(p => h('li', {},
    p.objects.length ? h('button', {type: 'button', class: 'ask-point', onclick: () => focusObject(p.objects[0])}, p.text) : h('span', {}, p.text)))) : null;
  const cards = a.evidence.length ? h('div', {class: 'objects ask-evidence'}, a.evidence.map(o => evidenceCard(o))) : null;
  const meta = h('p', {class: 'muted ask-meta'}, t('ask.source', {p: a.patrols.length, by: a.by === 'template' ? t('ask.by.template') : a.by}));
  return h('div', {class: 'ask-a'}, cover, h('p', {class: 'ask-text'}, a.answer), points, cards, meta);
}

function evidenceCard(o) {
  const photo = o.photos[0];
  const title = `${kindName(o.kind)} ${o.id}`;
  const seen = o.first_patrol ? t('ask.seen', {f: o.first_patrol.patrol, l: (o.last_patrol || o.first_patrol).patrol}) : '';
  const open = o.checklist && o.checklist.open && o.checklist.open.length ? o.checklist.open : [];
  const openRows = open.map(code => (o.checklist.rows || []).find(r => r.code === code) || {code});
  const state = !o.present ? t('ask.state.moved') : o.latest_patrol_state && o.latest_patrol_state !== 'seen' ? t(`ask.state.${o.latest_patrol_state}`) : '';
  return h('div', {class: `obj ask-obj${A.ask.focus === o.id ? ' focus' : ''}${o.deciding ? '' : ' context'}`, 'data-id': o.id},
    photo ? h('button', {type: 'button', class: 'photo', 'aria-label': `${title}: ${t('photo.big')}`,
      onclick: () => view(title, [where(o.position), seen].filter(Boolean).join(' · '), photo.url)},
      h('img', {src: photo.url, alt: title, loading: 'lazy'}), h('span', {class: 'cap'}, o.id)) : h('div', {class: 'no-photo'}, t('photo.none')),
    h('div', {class: 't'},
      h('b', {}, title),
      h('span', {}, where(o.position)),
      seen ? h('span', {class: 'muted'}, seen) : null,
      state ? h('span', {class: 'ask-state'}, state) : null,
      openRows.map(r => h('span', {class: 'ask-open'}, icon('alert'), h('span', {}, `${r.code}${r.remark ? ': ' + r.remark : ''} `,
        r.url ? h('button', {type: 'button', class: 'linkish', onclick: () => view(`${o.id} ${r.code}`, r.text || '', r.url)}, t('ask.evidence')) : null))),
      h('button', {type: 'button', class: 'linkish', onclick: () => focusObject(o.id)}, icon('pin'), t('ask.onplan'))));
}

function focusObject(id) {
  A.ask.focus = id; A.ask.version++;
  const pin = askPins().find(p => p.id === id);
  if (pin) showPoint(pin.pos);
  scheduleRender();
}
