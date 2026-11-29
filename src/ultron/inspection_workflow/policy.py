"""Validate component observations and derive a conservative, explained dashboard record."""
import copy
from datetime import date
import math
import re

from ..assessment import (dashboard_payload, evidence_bundle_id, photo_upload_plan, rubric,
                          validate_proposal)
from ..protocol.form import LADDER_TYPES, MATERIALS
from .requests import (MASTER_FIELDS, SECTION_KEYS, STAGES, asset_for, confirmed_na, stage_ids, verify_plan)

# Shown to the inspector on the German form, so these are written in German.
REQUIREMENTS = {
    'holme':'Gesamtansicht aller Holme über die volle Länge und Nahaufnahmen der sichtbaren Holmflächen',
    'sprossen':'Jede Sprosse, Stufe und Plattform mit beiden Holmanschlüssen, auch von der Gegenseite',
    'spreiz':'Jeder Spreizgurt bzw. jede Spreizstrebe mit beiden Befestigungspunkten; Funktionsprüfung durch eine Person',
    'beschlag':'Gelenke, Verriegelungen und Befestigungsmittel in Nahaufnahme; Funktion und Schmierung durch eine Person',
    'fuesse':'Jeder Leiterfuß bzw. jede Rolle in Nahaufnahme mit Bodenkontakt; Rutschhemmung durch eine Person',
    'zubehoer':'Bestätigung, welches Zubehör erforderlich ist, und Aufnahmen jeder Zubehörbefestigung',
    'kennzeichnung':'Nahaufnahme der Betriebsanleitung/Piktogramme und getrennt eine lesbare Aufnahme der Prüfplakette',
}
GROUP_DE = {'holme':'Holme','sprossen':'Sprossen/Stufen','spreiz':'Spreizsicherung','beschlag':'Beschlagteile',
            'fuesse':'Füße/Rollen','zubehoer':'Zubehör','kennzeichnung':'Kennzeichnung'}
# What the photos showed of the part they cover, kept apart from the form state so that
# "seen in part, nothing found" is never confused with "not captured" or with a completed row.
VISIBLE_PARTS = ('NO_DEFECT_SEEN','DEFECT_SEEN','UNRESOLVED','NOT_VISIBLE','NOT_APPLICABLE','NOT_ASSESSED')
CRITERIA = {c['key']:c for section in rubric()['sections'] for c in section['criteria']}


def _refs(value, allowed):
    if not isinstance(value,list) or any(not isinstance(v,str) for v in value) or len(value)!=len(set(value)) or not set(value)<=allowed:
        raise ValueError('Invalid or out-of-stage evidence IDs')
    return value


def validate_stage(raw, plan, asset_id, stage):
    verify_plan(plan)
    asset=asset_for(plan,asset_id);allowed=set(stage_ids(asset,stage));answer=copy.deepcopy(raw)
    if not isinstance(answer,dict) or answer.get('bundle_id')!=plan['bundle_id'] or answer.get('asset_id')!=asset_id:
        raise ValueError('Wrong asset or stale component bundle')
    expected={'bundle_id','asset_id','criteria'} if stage in SECTION_KEYS else {'bundle_id','asset_id','master_data','notes'}
    if stage=='label':expected.add('label')
    if set(answer)!=expected:raise ValueError('Unexpected stage fields')
    if stage not in SECTION_KEYS:
        master=answer['master_data']
        if not isinstance(master,dict) or set(master)!=set(MASTER_FIELDS) or not isinstance(answer['notes'],str) or len(answer['notes'])>4000:
            raise ValueError('Invalid master-data response')
        for key,field in master.items():
            if not isinstance(field,dict) or set(field)!={'value','evidence_ids'}:raise ValueError('Invalid master field')
            _refs(field['evidence_ids'],allowed)
            value=field['value']
            if value is not None and (not isinstance(value,str) or not value.strip() or len(value)>4000 or not field['evidence_ids']):
                raise ValueError('Master value requires readable current evidence')
            if key=='ascent_type' and value not in (*LADDER_TYPES,None):raise ValueError('Unknown proposed ladder type')
            if key=='material' and value not in (*MATERIALS,None):raise ValueError('Unknown proposed material')
            if key=='rungs' and value is not None and (not value.isdigit() or not 1<=int(value)<=200):raise ValueError('Invalid rung count')
            if key=='length_m' and value is not None:
                try:number=float(value.replace(',','.'))
                except ValueError:raise ValueError('Length must be a readable metre value') from None
                if not math.isfinite(number) or not 0<number<30:raise ValueError('Invalid printed length')
        if stage=='label':
            label=answer['label']
            if not isinstance(label,dict) or set(label)!={'raw_text','due_date_iso','due_date_explicit','evidence_ids'}:
                raise ValueError('Invalid sticker fields')
            _refs(label['evidence_ids'],allowed)
            if label['raw_text'] is not None and not isinstance(label['raw_text'],str):raise ValueError('Invalid sticker text')
            if label['raw_text'] and not label['evidence_ids']:raise ValueError('Literal sticker text requires current photo evidence')
            if type(label['due_date_explicit']) is not bool:raise ValueError('Invalid explicit date flag')
            due=label['due_date_iso']
            if due is not None:
                if not isinstance(due,str) or not re.fullmatch(r'\d{4}-\d{2}(-\d{2})?',due):raise ValueError('Unsupported date precision')
                date.fromisoformat(due+'-01' if len(due)==7 else due)
                if not label['due_date_explicit'] or not label['raw_text'] or not label['evidence_ids']:
                    raise ValueError('Inspection due date requires explicit readable current evidence')
        return answer
    section=next(s for s in rubric()['sections'] if s['key']==stage)
    given=answer['criteria'];keys={c['key'] for c in section['criteria']}
    if not isinstance(given,dict) or set(given)!=keys:raise ValueError('Each section criterion required exactly once')
    na=set(confirmed_na(asset))
    fields={'state','observation','coverage','reason','missing_evidence','confidence','evidence_ids'}
    for key,item in given.items():
        # An answer validated earlier already carries the derived result; a model response never does.
        seen=item.pop('visible_part',None) if isinstance(item,dict) else None
        if seen not in (None,*VISIBLE_PARTS) or not isinstance(item,dict) or set(item)!=fields:
            raise ValueError('Invalid criterion fields')
        state=item['state'];score=item['confidence'];coverage=item['coverage']
        if state not in ('OK','DEFECT','UNKNOWN','NOT_CHECKED','N_A') or coverage not in ('NONE','PARTIAL','SUFFICIENT'):
            raise ValueError('Invalid state/coverage')
        if isinstance(score,bool) or not isinstance(score,(int,float)) or not math.isfinite(score) or not 0<=score<=1:
            raise ValueError('Invalid model score')
        if not isinstance(item['observation'],str) or len(item['observation'])>4000 or not isinstance(item['reason'],str) or not item['reason'].strip() or len(item['reason'])>3500:
            raise ValueError('Literal observation and reason required')
        if not isinstance(item['missing_evidence'],list) or any(not isinstance(g,str) or not g.strip() for g in item['missing_evidence']):
            raise ValueError('Invalid evidence request')
        _refs(item['evidence_ids'],allowed)
        if coverage!='NONE' and item['observation'].strip() and not item['evidence_ids']:
            raise ValueError('Literal partial observations require current photo evidence')
        if state in ('OK','DEFECT') and (not item['evidence_ids'] or not item['observation'].strip()):
            raise ValueError('Observed findings require a literal observation and current evidence')
        if state=='DEFECT' and coverage=='NONE':raise ValueError('Defect without visible component')
        if key in na and state!='DEFECT':
            item.update(state='N_A',reason='Entfällt laut bestätigtem Leiterprofil: '+asset['confirmed_profile']['verification_source'])
        elif state=='N_A':
            item.update(state='NOT_CHECKED' if CRITERIA[key]['mode']=='person' else 'UNKNOWN',
                        reason='Anwendbarkeit nicht bestätigt. '+item['reason'])
            item['missing_evidence'].append('Bestätigen, dass dieser Punkt bei dieser Leiterbauart entfällt')
        elif CRITERIA[key]['mode']=='person' and state!='DEFECT':
            item['state']='NOT_CHECKED'
        elif state=='NOT_CHECKED':
            item['state']='UNKNOWN'
        elif state=='OK' and coverage!='SUFFICIENT':
            item.update(state='UNKNOWN',reason='Erfasster Teil ohne sichtbaren Befund; Prüfpunkt wegen unvollständiger Abdeckung offen. '+item['reason'])
        if (item['state'] in ('UNKNOWN','NOT_CHECKED') or coverage=='PARTIAL') and not item['missing_evidence']:
            item['missing_evidence']=[REQUIREMENTS[stage]]
        item['visible_part']=('DEFECT_SEEN' if item['state']=='DEFECT' else 'NOT_APPLICABLE' if item['state']=='N_A'
                              else 'NOT_VISIBLE' if coverage=='NONE' else seen if seen in ('NO_DEFECT_SEEN','UNRESOLVED')
                              else 'NO_DEFECT_SEEN' if state=='OK' else 'UNRESOLVED')
    return answer


def parse_response(response, plan, asset_id, stage):
    import json
    if not isinstance(response,dict):raise ValueError('API response is not an object')
    if response.get('status')!='completed':raise ValueError('API stage incomplete')
    output=response.get('output',[])
    if not isinstance(output,list) or any(not isinstance(o,dict) or not isinstance(o.get('content',[]),list) for o in output):
        raise ValueError('Malformed API output envelope')
    content=[c for o in output for c in o.get('content',[])]
    if any(not isinstance(c,dict) for c in content):raise ValueError('Malformed API content')
    if any(c.get('type')=='refusal' for c in content):raise ValueError('API refused stage')
    text=[c.get('text') for c in content if c.get('type')=='output_text']
    if len(text)!=1 or not isinstance(text[0],str):raise ValueError('Expected exactly one structured stage response')
    def unique(pairs):
        result={}
        for key,value in pairs:
            if key in result:raise ValueError('Duplicate JSON key in model response')
            result[key]=value
        return result
    return validate_stage(json.loads(text[0],object_pairs_hook=unique),plan,asset_id,stage)


def assemble(plan, asset_id, stages):
    verify_plan(plan);asset=asset_for(plan,asset_id);findings={}
    accepted={}
    for stage,answer in stages.items():
        accepted[stage]=validate_stage(answer,plan,asset_id,stage)
    missing_stages=[stage for stage in STAGES if stage not in accepted]
    for section in rubric()['sections']:
        stage=section['key'];answer=accepted.get(stage)
        if answer:
            findings.update(answer['criteria'])
            continue
        for criterion in section['criteria']:
            key=criterion['key'];state='NOT_CHECKED' if criterion['mode']=='person' else 'UNKNOWN'
            if key in confirmed_na(asset):state='N_A'
            findings[key]={'state':state,'observation':'','coverage':'NONE',
                           'reason':'Für diesen Abschnitt liegt keine gültige Modellantwort vor',
                           'missing_evidence':[REQUIREMENTS[stage]],'confidence':0.,'evidence_ids':[],
                           'visible_part':'NOT_APPLICABLE' if state=='N_A' else 'NOT_ASSESSED'}
    manifest={'mission_id':plan['mission_id'],'asset_id':asset_id,'synthetic':plan['synthetic'],
              'map_version':plan.get('map_version','unlocalized-recording'),'position':asset.get('position'),
              'ladder_type':(asset.get('confirmed_profile') or {}).get('ascent_type') or 'UNKNOWN',
              'inspection_date':plan['inspection_date'],'verified_not_applicable':confirmed_na(asset),
              'views':[{**v,'same_asset_confirmed':True,'pose_valid':False} for v in asset['views']]}
    master={key:{'value':None,'evidence_ids':[]} for key in MASTER_FIELDS};conflicts=[]
    for stage in ('identity','label'):
        for key,field in accepted.get(stage,{}).get('master_data',{}).items():
            if field['value'] is None:continue
            if master[key]['value'] is not None and master[key]['value']!=field['value']:
                conflicts.append(key);master[key]={'value':None,'evidence_ids':[]}
            elif key not in conflicts:master[key]=copy.deepcopy(field)
    label=accepted.get('label',{}).get('label',{'raw_text':None,'due_date_iso':None,'due_date_explicit':False,'evidence_ids':[]})
    defects=[key for key,item in findings.items() if item['state']=='DEFECT']
    visual=[item for key,item in findings.items() if CRITERIA[key]['mode']=='visual']
    count=lambda state,seen=None:sum(i['state']==state and (seen is None or i['visible_part']==seen) for i in visual)
    partial=count('UNKNOWN','NO_DEFECT_SEEN')
    summary=('Sichtbare Mängel: '+', '.join(f"{GROUP_DE[k.split('.')[0]]} – {CRITERIA[k]['label_de']}" for k in defects)+'. ') if defects else ''
    summary+=(f"Sichtprüfung: {count('OK')} Punkte ohne Befund, {partial} teilweise erfasst ohne sichtbaren Befund, "
              f"{count('UNKNOWN')-partial} offen oder nicht erfasst")
    if count('N_A'):summary+=f", {count('N_A')} entfallen"
    summary+=(f". {sum(i['state']=='NOT_CHECKED' for i in findings.values())} Punkte prüft der Sachkundige vor Ort. "
              'Fehlende Nachweise stehen je Prüfpunkt.')
    if missing_stages:summary+=' Abschnitte ohne gültige Modellantwort: '+', '.join(missing_stages)+'.'
    if conflicts:summary+=' Widersprüchliche Stammdaten prüfen: '+', '.join(conflicts)+'.'
    proposal={'bundle_id':evidence_bundle_id(manifest),'asset_id':asset_id,'criteria':{
        key:{k:item[k] for k in ('state','reason','confidence','evidence_ids')} for key,item in findings.items()},
              'label':label,'summary':summary}
    validate_proposal(proposal,manifest);payload=dashboard_payload(proposal,manifest)
    photos={p['image_id']:p['photo_id'] for p in photo_upload_plan(manifest)}
    by_photo={photo['photo_id']:photo for photo in photo_upload_plan(manifest)}
    for photo in payload['photos']:
        source=by_photo[photo['id']];view=next(v for v in asset['views'] if v['image_id']==source['image_id'])
        scale=view.get('scale') or 1
        photo['caption']=' · '.join(filter(None,(view['image_id'],'Ausschnitt' if view.get('kind')=='crop' else 'Übersicht',
            ', '.join(GROUP_DE.get(k,'Stammdaten' if k=='identity' else 'Plakette') for k in view.get('sections',[])),
            f'{scale:.1f}× vergrößert' if scale>1 else None)))
    payload['criterion_details']={key:{k:item[k] for k in ('reason','confidence','observation','coverage','missing_evidence','visible_part')}
                                 for key,item in findings.items()}
    payload['assessment_source']='COMPONENT_API' if not missing_stages else 'COMPONENT_API_PARTIAL'
    fields={key:{'value':field['value'],'evidence_ids':[photos[i] for i in field['evidence_ids']]} for key,field in master.items()}
    for key in ('location','acquired_date','retired_date','inspector'):
        fields[key]={'value':(asset.get('human_master_data') or {}).get(key),'evidence_ids':[]}
    for key in ('inventory_no','ascent_type','material','manufacturer','article_no'):
        payload['ladder'][key]=master[key]['value']
    payload['ladder']['rungs']=int(master['rungs']['value']) if master['rungs']['value'] else None
    payload['ladder']['length_m']=float(master['length_m']['value'].replace(',','.')) if master['length_m']['value'] else None
    profile=asset.get('confirmed_profile') or None
    if profile:
        for key in ('ascent_type','material'):
            if profile.get(key) and master[key]['value'] and profile[key]!=master[key]['value']:
                conflicts.append(key)
        payload['ladder']['ascent_type']=profile.get('ascent_type') or payload['ladder']['ascent_type']
        payload['ladder']['material']=profile.get('material') or payload['ladder']['material']
    payload['reason']=summary
    sticker=copy.deepcopy(label);sticker['evidence_ids']=[photos[i] for i in label['evidence_ids']]
    payload['inspection_metadata']={'schema_version':1,'workflow':{'kind':'component_inspection',
        'bundle_id':plan['bundle_id'],'model':plan['model'],'reasoning_effort':plan['effort'],
        'inspection_date':plan['inspection_date'],
        'section_count':sum(bool(stage_ids(asset,s)) for s in SECTION_KEYS),'sections':asset['sections'],
        'missing_stages':missing_stages,'stage_notes':{k:v.get('notes','') for k,v in accepted.items() if k in ('identity','label')}},
        'page_one':{'fields':fields,'conflicts':conflicts,'sticker':sticker},
        'profile':{'proposed':{k:master[k]['value'] for k in ('ascent_type','material')},
                   'confirmed':profile,'review_needed':profile is None or bool(conflicts),
                   'reason':'Modellvorschläge begründen keine Anwendbarkeit; das Leiterprofil muss bestätigt werden'}}
    return payload
