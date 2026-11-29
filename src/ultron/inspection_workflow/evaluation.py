"""Compare evidence yield separately from human-labelled visual accuracy."""
from .policy import CRITERIA


def label_template(asset_id):
    return {'asset_id':asset_id,'reviewer':'','provenance':'',
            'instructions':'Label from original current images independently of model predictions. Leave unknown labels null.',
            'rows':{key:{'expected_state':None,'answerable':None,'notes':''} for key in CRITERIA}}


def compare(baseline, candidate, labels=None):
    before=baseline.get('checklist',{});after=candidate.get('checklist',{})
    details=candidate.get('criterion_details',{})
    result={'accuracy':None,'accuracy_note':'No independent human labels; resolved rows measure evidence yield, not correctness.',
            'newly_resolved':[key for key in CRITERIA if after.get(key) in ('OK','DEFECT') and before.get(key) not in ('OK','DEFECT')],
            'useful_observations':sum(bool(d.get('observation','').strip()) for key,d in details.items() if key in CRITERIA),
            'rows_with_actionable_gaps':sum(bool(d.get('missing_evidence')) for key,d in details.items() if key in CRITERIA),
            # Open rows only: seen in part without a finding is progress to report, not a resolved row.
            'open_partial_without_finding':[key for key in CRITERIA if after.get(key)=='UNKNOWN' and details.get(key,{}).get('visible_part')=='NO_DEFECT_SEEN'],
            'open_not_captured':[key for key in CRITERIA if after.get(key)=='UNKNOWN' and details.get(key,{}).get('visible_part') in ('NOT_VISIBLE','NOT_ASSESSED')],
            'rows':{key:{'baseline':before.get(key),'candidate':after.get(key),
                         'observation':details.get(key,{}).get('observation',''),
                         'coverage':details.get(key,{}).get('coverage'),
                         'visible_part':details.get(key,{}).get('visible_part'),
                         'missing_evidence':details.get(key,{}).get('missing_evidence',[])} for key in CRITERIA}}
    if labels and labels.get('reviewer','').strip():
        truth={k:v for k,v in labels.get('rows',{}).items() if k in CRITERIA and v.get('answerable') is True and v.get('expected_state') in ('OK','DEFECT')}
        if truth:
            defects=[k for k,v in truth.items() if v['expected_state']=='DEFECT']
            tp=sum(after.get(k)=='DEFECT' for k in defects)
            result['accuracy']={'labelled_answerable_rows':len(truth),
                'correct_rows':sum(after.get(k)==v['expected_state'] for k,v in truth.items()),
                'false_ok':[k for k in defects if after.get(k)=='OK'],
                'unresolved_defects':[k for k in defects if after.get(k) not in ('OK','DEFECT')],
                'false_alarms':[k for k,v in truth.items() if v['expected_state']=='OK' and after.get(k)=='DEFECT'],
                'defect_recall':tp/len(defects) if defects else None}
            result['accuracy_note']='Applies only to these independently labelled, answerable rows; not general performance.'
    return result
