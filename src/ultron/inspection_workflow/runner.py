"""Bounded component API execution and evidence-first dashboard delivery; no automatic paid retry."""
import fcntl
import hashlib
import json
from pathlib import Path
import time

from ..assessment import _verified_jpeg, photo_upload_plan
from ..assessment_live import DashboardClient, TransportError, load_settings, openai_call
from ..dashboard.models import Inspection
from .policy import assemble, parse_response
from .requests import STAGES, asset_for, build_stage_request, canonical, digest, verify_plan


def _new(path, value):
    with path.open('x') as stream:json.dump(value,stream,indent=2,ensure_ascii=False,allow_nan=False)


def _status(path, value):
    temporary=path.with_suffix('.tmp');temporary.write_bytes(canonical(value));temporary.replace(path)


def _mission_frame(plan):
    return 'unlocalized-component/'+plan['bundle_id']


def _preflight(dashboard, plan, site_id, assets, output, root):
    mission_id=plan['mission_id']
    try:
        code, config=dashboard.get('/api/notify/config')
    except TransportError:
        # Otherwise this reads like a failed model call, although nothing has been sent yet.
        raise RuntimeError(f"Dashboard is not reachable at {getattr(dashboard,'url','its URL')}; start it and rerun. No API call was made.") from None
    if code!=200 or config.get('channels')!=['dashboard']:raise ValueError('Dedicated dashboard-only server required')
    code, schema=dashboard.get('/openapi.json')
    model=schema.get('components',{}).get('schemas',{}).get('Inspection',{})
    if code!=200 or 'inspection_metadata' not in model.get('properties',{}):
        raise ValueError('Dashboard needs current component-inspection code; restart dedicated server')
    code,live=dashboard.get('/api/live');active=live.get('mission') or {}
    if code!=200 or (active.get('status')=='RUNNING' and active.get('id')!=mission_id):
        raise ValueError('Another mission is active; use a dedicated dashboard')
    code,existing=dashboard.get(f'/api/missions/{mission_id}')
    if code==404:return False
    if code!=200 or existing.get('site_id')!=site_id or existing.get('synthetic')!=plan['synthetic'] or existing.get('map_version')!=_mission_frame(plan):
        raise ValueError('Mission ID already belongs to another plan/site/source; choose a fresh mission')
    records={r['asset_id']:r for r in existing.get('inspections',[])}
    for asset in assets:
        record=records.get(asset['asset_id'])
        if record is None:continue
        if record.get('inspection_metadata',{}).get('workflow',{}).get('bundle_id')!=plan['bundle_id']:
            raise ValueError('Existing inspection belongs to a different evidence bundle')
        # Published partial records are immutable. Refuse before spending on newly enabled stages.
        for stage in STAGES:
            directory=output/asset['asset_id']/stage
            if not (directory/'api-attempt.json').exists() and build_stage_request(plan,asset['asset_id'],stage,root) is not None:
                raise ValueError('Partial inspection already published; use a fresh mission for an expanded assessment')
    return True


def _post(dashboard,path,body=None,raw=None,accept=(200,201,204)):
    code,result=dashboard.post(path,body,raw)
    if code not in accept:raise RuntimeError(f'Dashboard rejected operation: HTTP {code}')
    return code,result


def upload_evidence(dashboard, plan, asset, root):
    mission=plan['mission_id'];name=asset['asset_id']
    manifest={'mission_id':mission,'asset_id':name,'views':asset['views']}
    _post(dashboard,'/api/events',{'mission_id':mission,'asset_id':name,'type':'INSPECTION_STARTED','time':0,
                                 'data':{'workflow':plan['version']}})
    for photo in photo_upload_plan(manifest):
        view=next(v for v in asset['views'] if v['image_id']==photo['image_id'])
        data=_verified_jpeg(view,root)
        _post(dashboard,f'/api/missions/{mission}/photos/{photo["photo_id"]}',raw=data,accept=(201,))
        code,served=dashboard.get_binary(f'/media/{mission}/{photo["photo_id"]}.jpg')
        if code!=200 or hashlib.sha256(served).hexdigest()!=photo['sha256']:raise RuntimeError('Served evidence hash mismatch')
        _post(dashboard,f'/api/missions/{mission}/frames/inspection_rgb',raw=data)
def publish_inspection(dashboard, plan, asset, payload, root):
    mission=plan['mission_id'];name=asset['asset_id']
    _post(dashboard,'/api/inspections',payload,accept=(201,409))
    code,record=dashboard.get(f'/api/missions/{mission}')
    stored=next((r for r in record.get('inspections',[]) if r['asset_id']==name),None)
    if code!=200 or stored is None or Inspection(**stored).model_dump(mode='json')!=Inspection(**payload).model_dump(mode='json'):
        raise RuntimeError('Dashboard stored assessment differs from local result')


def run_workflow(plan_path, output, *, send=False, max_paid_calls=9, asset_ids=None,
                 api_call=None, dashboard=None, site_id='b2-recorded-site'):
    """Execute a frozen plan. Injected callables are for tests; normal execution uses only official OpenAI."""
    plan_path=Path(plan_path).resolve();root=plan_path.parent;plan=json.loads(plan_path.read_text());verify_plan(plan)
    if isinstance(max_paid_calls,bool) or not isinstance(max_paid_calls,int) or max_paid_calls<0:raise ValueError('Nonnegative integer paid-call budget required')
    selected=set(asset_ids or [a['asset_id'] for a in plan['assets']])
    if not selected or not selected<=set(a['asset_id'] for a in plan['assets']):raise ValueError('Unknown selected assets')
    assets=[a for a in plan['assets'] if a['asset_id'] in selected]
    # Validate every supplied byte before creating paid-attempt markers or mutating the dashboard.
    for asset in assets:
        for view in asset['views']:_verified_jpeg(view,root)
        for stage in STAGES:build_stage_request(plan,asset['asset_id'],stage,root)
        if send and (asset.get('reviewed') is not True or not asset.get('review_source','').strip()):
            raise ValueError('Caller must review target identity, chosen frames and component crops before sending')
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=True)
    lock=(output/'execution.lock').open('a')
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close();raise RuntimeError('This execution is already running') from None
    try:
        snapshot=output/'plan.json'
        if snapshot.exists():
            if json.loads(snapshot.read_text())!=plan:raise ValueError('Execution belongs to another frozen plan')
        else:_new(snapshot,plan)
        if not send:
            return {'dry_run':True,'bundle_id':plan['bundle_id'],'assets':[a['asset_id'] for a in assets],
                    'available_stage_calls':sum(build_stage_request(plan,a['asset_id'],s,root) is not None for a in assets for s in STAGES),
                    'paid_attempts':len(list(output.glob('*/*/api-attempt.json')))}
        injected=api_call is not None
        mode='INJECTED_TEST' if injected else 'LIVE_OFFICIAL_API'
        execution={'bundle_id':plan['bundle_id'],'transport_mode':mode,'site_id':site_id}
        execution_path=output/'execution.json'
        if execution_path.exists() and json.loads(execution_path.read_text())!=execution:
            raise ValueError('Execution transport/site cannot change; test caches are never live inference')
        for asset in assets:
            for stage in STAGES:
                directory=output/asset['asset_id']/stage;marker=directory/'api-attempt.json';response=directory/'response.json'
                if response.exists() and not marker.exists():raise ValueError('Response has no auditable attempt marker')
                if marker.exists():
                    body=build_stage_request(plan,asset['asset_id'],stage,root)
                    saved=json.loads(marker.read_text());request=directory/'request.json'
                    if body is None or saved.get('bundle_id')!=plan['bundle_id'] or saved.get('request_sha256')!=digest(body) or saved.get('transport_mode')!=mode or not request.exists() or json.loads(request.read_text())!=body:
                        raise ValueError('Cached attempt provenance/request does not match this execution')
        existing_mission=_preflight(dashboard,plan,site_id,assets,output,root) if dashboard else False
        if not execution_path.exists():_new(execution_path,execution)
        if api_call is None:
            settings=load_settings()
            if not settings['key']:raise ValueError('Configure OpenAI credential in the ignored local .env')
            import socket
            if any(not (output/a['asset_id']/s/'api-attempt.json').exists() and build_stage_request(plan,a['asset_id'],s,root) is not None for a in assets for s in STAGES):
                socket.getaddrinfo('api.openai.com',443)
            # Eight high-detail images per stage can outlast the default timeout, and a timeout is a lost paid attempt.
            api_call=lambda body:openai_call(body,settings['key'],timeout=300)
        if dashboard and not existing_mission:
            _post(dashboard,'/api/missions',{'mission_id':plan['mission_id'],'site_id':site_id,
                  'synthetic':plan['synthetic'],'map_version':_mission_frame(plan)},accept=(201,))
        paid_attempts=len(list(output.glob('*/*/api-attempt.json')));results=[];transport_failed=False
        for asset in assets:
            name=asset['asset_id'];folder=output/name;folder.mkdir(exist_ok=True);accepted={};stage_states={}
            if dashboard:upload_evidence(dashboard,plan,asset,root)
            for stage in STAGES:
                body=build_stage_request(plan,name,stage,root);stage_dir=folder/stage;stage_dir.mkdir(exist_ok=True)
                response_path=stage_dir/'response.json';marker=stage_dir/'api-attempt.json';state='NO_EVIDENCE'
                if response_path.exists():state='CACHED_RESPONSE'
                elif marker.exists():state='PRIOR_ATTEMPT_NO_RESPONSE'
                elif body is not None and not transport_failed and paid_attempts<max_paid_calls:
                    request=stage_dir/'request.json'
                    if request.exists():
                        if json.loads(request.read_text())!=body:raise ValueError('Stage request changed before resume')
                    else:_new(request,body)
                    _new(marker,{'bundle_id':plan['bundle_id'],'request_sha256':digest(body),
                                  'model':plan['model'],'effort':plan['effort'],
                                  'transport_mode':'INJECTED_TEST' if injected else 'LIVE_OFFICIAL_API',
                                  'warning':'May be billed on interruption/failure; no automatic retry'})
                    paid_attempts+=1
                    try:
                        response=api_call(body);_new(response_path,response)
                        _new(stage_dir/'usage.json',response.get('usage') or {})
                        state='RESPONSE_RECEIVED'
                    except Exception as error:
                        _new(stage_dir/'failure.json',{'stage':'API_TRANSPORT','error_type':type(error).__name__})
                        state='TRANSPORT_FAILED';transport_failed=True
                elif body is not None:state='TRANSPORT_INHIBITED' if transport_failed else 'BUDGET_EXHAUSTED'
                if response_path.exists():
                    try:
                        accepted[stage]=parse_response(json.loads(response_path.read_text()),plan,name,stage)
                        state='VALIDATED_RESPONSE'
                    except (ValueError,TypeError,KeyError) as error:
                        state='VALIDATION_FAILED'
                        if not (stage_dir/'validation-error.json').exists():
                            _new(stage_dir/'validation-error.json',{'error':str(error)})
                _status(stage_dir/'status.json',{'state':state});stage_states[stage]=state
                if dashboard:
                    _post(dashboard,'/api/events',{'mission_id':plan['mission_id'],'asset_id':name,
                          'type':'COMPONENT_ASSESSED','time':0,'data':{'stage':stage,'state':state}})
            payload=assemble(plan,name,accepted)
            payload['inspection_metadata']['workflow']['stage_states']=stage_states
            payload['inspection_metadata']['workflow']['transport_mode']='INJECTED_TEST' if injected else 'LIVE_OFFICIAL_API'
            payload=Inspection(**payload).model_dump(mode='json')
            # A resumable run may resolve previously unattempted stages locally. Never overwrite
            # an already published record with different content under the same mission/asset ID.
            _status(folder/'inspection.json',payload)
            published=False
            if dashboard:
                publish_inspection(dashboard,plan,asset,payload,root);published=True
            result={'asset_id':name,'status':payload['status'],'all_stages_validated':len(accepted)==len(STAGES),
                    'stages':stage_states,'dashboard_verified':published,
                    'resolved_visual':sum(v in ('OK','DEFECT') for k,v in payload['checklist'].items() if '.' in k)}
            results.append(result);print(json.dumps(result),flush=True)
            if transport_failed:break
        report={'bundle_id':plan['bundle_id'],'transport_mode':'INJECTED_TEST' if injected else 'LIVE_OFFICIAL_API',
                'paid_attempts':paid_attempts,'max_paid_calls':max_paid_calls,'assets':results,
                'accuracy_validated':False,'dashboard_verified':bool(dashboard) and all(r['dashboard_verified'] for r in results)}
        if dashboard:
            status='EVIDENCE_RECORDED_REVIEW_PENDING' if all(r['all_stages_validated'] for r in results) and len(results)==len(assets) else 'ASSESSMENT_INCOMPLETE'
            _post(dashboard,f'/api/missions/{plan["mission_id"]}/end',{'status':status,'summary':report})
            code,closed=dashboard.get(f'/api/missions/{plan["mission_id"]}')
            if code!=200 or closed.get('status')!=status:raise RuntimeError('Mission closure not verified')
        _status(output/'run-status.json',report)
        return report
    finally:
        fcntl.flock(lock,fcntl.LOCK_UN);lock.close()
