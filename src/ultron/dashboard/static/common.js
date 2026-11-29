// Shared DOM helpers. All text goes through textContent (no HTML injection) and t() (German/English).
function el(tag, attrs, ...children) {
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

const SIM_ASCENT = {LEANING_SINGLE: 'Anlegeleiter', A_FRAME_STEPLADDER: 'Stehleiter'};
const GROUP_KEYS = ['holme', 'sprossen', 'spreiz', 'beschlag', 'fuesse', 'zubehoer', 'kennzeichnung'];

// Site checklist answers (nesseler's other checklists): the robot's ja/nein/offen, and why there is none.
const ANSWER_CLASS = {ja: 'r-OK', nein: 'r-DEFECT', offen: 'r-UNKNOWN', nicht_gefunden: 'r-N_A', kein_detektor: 'r-N_A', person: 'r-NOT_CHECKED'};
function answerPill(answer, label) { return el('span', {class: `pill ${ANSWER_CLASS[answer] || 'r-N_A'}`}, label || t(`ans.${answer}`)); }
function statusPill(status) { return el('span', {class: `pill s-${status}`}, t(`status.${status}`)); }
function resultPill(result, label) { return el('span', {class: `pill r-${result || 'N_A'}`}, label || (result ? t(`result.${result}`) : '–')); }
function mmss(seconds) {
  if (seconds === null || seconds === undefined) return '–';
  const s = Math.max(0, Math.floor(seconds));
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}
function ascentOf(record) { return (record.ladder || {}).ascent_type || SIM_ASCENT[record.ladder_type] || null; }
function ascentLabel(record) { const a = ascentOf(record); return a ? t(`asc.${a}`) : record.ladder_type; }
function groupNames(keys) { return keys.map(k => t(`group.${k}`)).join(', '); }

// Short, translated reason built from the structured result instead of the robot's English sentence.
function reasonText(record) {
  if (componentWorkflow(record)) return record.reason;
  const items = record.checklist || {};
  const defects = GROUP_KEYS.filter(k => items[k] === 'DEFECT');
  const unseen = GROUP_KEYS.filter(k => items[k] === 'UNKNOWN');
  const sticker = (record.ladder || {}).sticker_status || record.label_status;
  const parts = [];
  if (defects.length) parts.push(t('reason.defect', {x: groupNames(defects)}));
  if (sticker === 'OVERDUE') parts.push(t('reason.sticker'));
  if (record.status === 'MANUAL_REVIEW' && unseen.length) parts.push(t('reason.unseen', {x: groupNames(unseen)}));
  if (!parts.length && record.status === 'AUTOMATED_PASS') parts.push(t('reason.clear'));
  return parts.length ? parts.join(' · ') : record.reason;
}

async function getJSON(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url}: HTTP ${response.status}`);
  return response.json();
}
function fill(node, ...children) { node.replaceChildren(...children.flat().filter(c => c !== null && c !== undefined)); }

function reportUrl(site, record) {
  return `/api/sites/${encodeURIComponent(site)}/ladders/${record.asset_id}/report.pdf?mission=${encodeURIComponent(record.mission_id)}`;
}

function componentWorkflow(record) {
  const workflow = record.inspection_metadata?.workflow;
  return workflow?.kind === 'component_inspection' ? workflow : null;
}

function inspectionScope(record) {
  const de = LANG === 'de';
  const workflow = componentWorkflow(record);
  if (workflow) {
    const count = workflow.section_count ?? GROUP_KEYS.filter(key => workflow.sections?.[key]?.length).length;
    const scope = de ? `Komponentennachweis · ${count} von ${GROUP_KEYS.length} Prüfabschnitten mit Fotos`
      : `Component evidence · ${count} of ${GROUP_KEYS.length} sections with photos`;
    return el('div', {class: 'sub'}, [scope, workflow.model, workflow.reasoning_effort].filter(Boolean).join(' · '));
  }
  if (record.assessment_source) {
    const cells = record.view_coverage?.accepted_cells || 0;
    return el('div', {class: 'sub'}, `${record.assessment_source} · 360°: ${cells}/24 (${de ? 'Blickwinkel, keine Sicherheitsfreigabe' : 'view sampling, not safety certification'})`);
  }
  return null;
}

// An open row of a component inspection says why it is open: seen in part without a finding, not captured, or unclear.
function inspectionResult(record, key) {
  const result = record.checklist?.[key];
  if (result !== 'UNKNOWN' || !componentWorkflow(record)) return resultPill(result);
  const de = LANG === 'de';
  const seen = record.criterion_details?.[key]?.visible_part;
  if (seen === 'NO_DEFECT_SEEN') return el('span', {class: 'pill r-PARTIAL'}, de ? 'Teilweise · ohne Befund' : 'Partial · no finding');
  if (seen === 'NOT_VISIBLE' || seen === 'NOT_ASSESSED') return resultPill(result, de ? 'Nicht erfasst' : 'Not captured');
  return resultPill(result, de ? 'Offen' : 'Unresolved');
}

function photoUrl(mission, id) {
  return `/media/${encodeURIComponent(mission)}/${encodeURIComponent(id)}.jpg`;
}

function evidenceLinks(record, ids) {
  if (!Array.isArray(ids) || !ids.length) return [];
  const index = new Map((record.photos || []).map((p, i) => [p.id, `F${i + 1}`]));
  return ids.filter(id => index.has(id)).map(id =>
    el('a', {href: photoUrl(record.mission_id, id), target: '_blank', rel: 'noopener', title: id}, index.get(id)));
}

function criterionEvidence(record, key) {
  const de = LANG === 'de';
  const links = evidenceLinks(record, record.item_photos?.[key]);
  const prior = record.retained_findings?.[key];
  for (const photo of prior?.photos || []) {
    links.push(el('a', {href: photoUrl(prior.mission_id, photo.photo_id), target: '_blank', rel: 'noopener'},
      `${de ? 'Früher' : 'Prior'} ${prior.mission_id}`));
  }
  return links.length ? el('div', {class: 'mono sub', style: 'display:flex;gap:8px;flex-wrap:wrap'}, links) : null;
}

function criterionNotes(record, key) {
  const detail = record.criterion_details?.[key];
  if (!detail) return null;
  const de = LANG === 'de';
  const coverage = (de ? {NONE: 'Keine', PARTIAL: 'Teilweise', SUFFICIENT: 'Ausreichend'}
    : {NONE: 'None', PARTIAL: 'Partial', SUFFICIENT: 'Sufficient'})[detail.coverage];
  return el('div', {class: 'sub', style: 'display:grid;gap:4px;overflow-wrap:anywhere'},
    detail.observation ? el('div', {}, el('strong', {}, de ? 'Beobachtung' : 'Observation'), ' · ', detail.observation) : null,
    coverage ? el('div', {}, el('strong', {}, de ? 'Sichtabdeckung' : 'Visual coverage'), ' · ', coverage) : null,
    detail.reason ? el('div', {}, detail.reason) : null,
    detail.missing_evidence?.length ? el('div', {}, el('strong', {}, de ? 'Benötigter Nachweis' : 'Evidence needed'),
      el('ul', {style: 'margin:2px 0;padding-left:18px'}, detail.missing_evidence.map(text => el('li', {}, text)))) : null,
    Number.isFinite(detail.confidence) ? el('div', {}, `${de ? 'Modellwert (unkalibriert)' : 'Model score (uncalibrated)'} · ${detail.confidence.toFixed(2)}`) : null);
}

// Ladder detail dialog: nesseler checklist, evidence photos, report link.
function openLadder(dialog, record, checklist, site) {
  const de = LANG === 'de';
  const rows = [];
  for (const group of checklist) {
    rows.push(el('tr', {}, el('td', {class: 'grp'}, de ? group.de : group.en, criterionNotes(record, group.key)),
      el('td', {class: 'grp'}, inspectionResult(record, group.key)), el('td', {class: 'grp'}, criterionEvidence(record, group.key))));
    for (const item of group.items) {
      rows.push(el('tr', {}, el('td', {style: 'padding-left:22px'}, de ? item.de : item.en, criterionNotes(record, item.key)),
        el('td', {}, inspectionResult(record, item.key)), el('td', {}, criterionEvidence(record, item.key))));
    }
  }
  const ladder = record.ladder || {};
  fill(dialog, el('div', {class: 'dlg'},
    el('div', {class: 'dlg-head'},
      el('div', {}, el('h2', {style: 'font-size:22px'}, `${record.asset_id} · ${ascentLabel(record)}`),
        el('span', {class: 'sub mono'}, record.position ? `${record.mission_id} · ${record.position[0].toFixed(1)} / ${record.position[1].toFixed(1)} m` : record.mission_id)),
      el('div', {style: 'display:flex;gap:8px;align-items:center;flex-wrap:wrap'}, statusPill(record.status),
        el('a', {class: 'btn primary', href: reportUrl(site, record), target: '_blank'}, `${t('report')} (PDF)`),
        el('button', {onclick: () => dialog.close()}, t('close')))),
    el('div', {class: `reason s-${record.status}`}, reasonText(record)),
    el('div', {class: 'sub'}, `${t('sticker')}: ${ladder.sticker_status || t('not_read')}${ladder.sticker_due ? ` · ${t('due')} ${ladder.sticker_due}` : ''}`),
    inspectionScope(record),
    el('div', {class: 'photos'}, (record.photos || []).map((p, i) => el('figure', {},
      el('img', {src: photoUrl(record.mission_id, p.id), alt: `F${i + 1} ${record.asset_id}`, loading: 'lazy'}),
      el('figcaption', {}, [`F${i + 1}`, p.caption].filter(Boolean).join(' · '))))),
    el('div', {class: 'table-box'}, el('table', {class: 'checklist'},
      el('thead', {}, el('tr', {}, el('th', {}, t('item')), el('th', {}, t('result')), el('th', {}, t('photo')))),
      el('tbody', {}, rows))),
    el('p', {class: 'sub', style: 'margin:0'}, t('person_only'))));
  dialog.showModal();
}
