import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from ultron.inspection_workflow.requests import freeze_plan, STAGES
from ultron.inspection_workflow.runner import run_workflow
from ultron.inspection_workflow.policy import CRITERIA


class ComponentRunnerTests(unittest.TestCase):
    def prepared(self, directory):
        import hashlib
        root=Path(directory);Image.new('RGB',(64,48),'silver').save(root/'one.jpg')
        asset={'asset_id':'LAD-001','reviewed':True,'review_source':'caller checked frames',
               'views':[{'image_id':'v1','path':'one.jpg','sha256':hashlib.sha256((root/'one.jpg').read_bytes()).hexdigest(),'kind':'overview'}],
               'identity':['v1'],'label':['v1'],'sections':{s:['v1'] for s in STAGES[2:]}}
        plan=freeze_plan({'assets':[asset]},root,mission_id='FOCUSED-1',model='test-model',inspection_date='2026-11-29')
        (root/'plan.json').write_text(json.dumps(plan));return root,plan

    def api(self, calls):
        def respond(body):
            stage=body['text']['format']['name'].removeprefix('ultron_component_');calls.append(stage)
            context=json.loads(body['input'][0]['content'][0]['text'])
            result={k:context[k] for k in ('bundle_id','asset_id')}
            if stage in ('identity','label'):
                from ultron.inspection_workflow.requests import MASTER_FIELDS
                result.update(master_data={k:{'value':None,'evidence_ids':[]} for k in MASTER_FIELDS},notes='Text is unresolved')
                if stage=='identity':result['master_data']['material']={'value':'Aluminium','evidence_ids':['v1']}
                if stage=='label':result['label']={'raw_text':'partly readable','due_date_iso':None,'due_date_explicit':False,'evidence_ids':['v1']}
            else:
                result['criteria']={key:{'state':'UNKNOWN','observation':'Part of the component is visible','coverage':'PARTIAL',
                    'reason':'Far side not shown','missing_evidence':['Opposite-side view'],'confidence':0.5,'evidence_ids':['v1']}
                    for key in CRITERIA if key.split('.')[0]==stage}
            return {'status':'completed','model':'test-model','output':[{'content':[{'type':'output_text','text':json.dumps(result)}]}]}
        return respond

    def test_nine_distinct_stages_resume_without_paid_retries_and_keep_partial_details(self):
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory);calls=[]
            output=root/'execution'
            report=run_workflow(root/'plan.json',output,send=True,max_paid_calls=9,api_call=self.api(calls))
            self.assertEqual(calls,list(STAGES))
            self.assertEqual(report['paid_attempts'],9)
            payload=json.loads((output/'LAD-001'/'inspection.json').read_text())
            self.assertEqual(len(payload['criterion_details']),23)
            self.assertTrue(payload['criterion_details']['holme.verformung']['observation'])
            self.assertTrue(payload['inspection_metadata']['profile']['review_needed'])
            self.assertNotIn('360',payload['reason'])
            run_workflow(root/'plan.json',output,send=True,max_paid_calls=9,api_call=self.api(calls))
            self.assertEqual(len(calls),9)

    def test_budget_and_transport_failure_never_become_successful_model_results(self):
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory);calls=[]
            report=run_workflow(root/'plan.json',root/'limited',send=True,max_paid_calls=1,api_call=self.api(calls))
            self.assertEqual(len(calls),1)
            self.assertFalse(report['assets'][0]['all_stages_validated'])
            self.assertEqual(report['assets'][0]['status'],'MANUAL_REVIEW')
            def failed(body):raise RuntimeError('transport unavailable')
            report=run_workflow(root/'plan.json',root/'failed',send=True,max_paid_calls=9,api_call=failed)
            self.assertEqual(report['paid_attempts'],1)
            self.assertFalse(report['assets'][0]['all_stages_validated'])
            run_workflow(root/'plan.json',root/'failed',send=True,max_paid_calls=1,api_call=failed)
            self.assertEqual(len(list((root/'failed').glob('LAD-*/*/api-attempt.json'))),1)

    def test_no_send_has_no_attempts_and_unreviewed_evidence_blocks_before_calls(self):
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory);calls=[]
            run_workflow(root/'plan.json',root/'dry',max_paid_calls=9,api_call=self.api(calls))
            self.assertFalse(calls)
            self.assertFalse(list((root/'dry').rglob('api-attempt.json')))
            from ultron.inspection_workflow.requests import digest
            plan['assets'][0]['reviewed']=False
            plan['bundle_id']=digest({k:v for k,v in plan.items() if k!='bundle_id'})
            (root/'plan.json').write_text(json.dumps(plan))
            with self.assertRaises(ValueError):run_workflow(root/'plan.json',root/'unreviewed',send=True,max_paid_calls=9,api_call=self.api(calls))
            self.assertFalse(calls)

    def test_injected_cache_cannot_be_relabelled_as_live(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory)
            run_workflow(root/'plan.json',root/'execution',send=True,max_paid_calls=9,api_call=self.api([]))
            with patch('ultron.inspection_workflow.runner.openai_call') as official:
                with self.assertRaises(ValueError):
                    run_workflow(root/'plan.json',root/'execution',send=True,max_paid_calls=9)
                official.assert_not_called()

    def test_unreachable_dashboard_is_named_before_any_attempt(self):
        from ultron.assessment_live import TransportError
        class Down:
            url='http://127.0.0.1:8011'
            def get(self,path):raise TransportError('Network/response failure: URLError')
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory);calls=[]
            with self.assertRaisesRegex(RuntimeError,'Dashboard is not reachable at http://127.0.0.1:8011'):
                run_workflow(root/'plan.json',root/'execution',send=True,max_paid_calls=9,api_call=self.api(calls),dashboard=Down())
            self.assertFalse(calls);self.assertFalse(list((root/'execution').rglob('api-attempt.json')))

    def test_conflicting_dashboard_mission_is_rejected_before_mutation_or_paid_calls(self):
        class Conflict:
            def __init__(self):self.posts=[]
            def get(self,path):
                if path=='/api/notify/config':return 200,{'channels':['dashboard']}
                if path=='/openapi.json':return 200,{'components':{'schemas':{'Inspection':{'properties':{'inspection_metadata':{}}}}}}
                if path=='/api/live':return 200,{'mission':None}
                return 200,{'id':'FOCUSED-1','site_id':'someone-else','synthetic':True,'inspections':[]}
            def post(self,*args):self.posts.append(args);return 409,{}
        with tempfile.TemporaryDirectory() as directory:
            root,plan=self.prepared(directory);dashboard=Conflict();calls=[]
            with self.assertRaises(ValueError):
                run_workflow(root/'plan.json',root/'execution',send=True,max_paid_calls=9,api_call=self.api(calls),dashboard=dashboard)
            self.assertFalse(calls);self.assertFalse(dashboard.posts)
