import copy
import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from ultron.inspection_workflow.requests import apply_review, freeze_plan, build_stage_request, STAGES
from ultron.inspection_workflow.policy import validate_stage, assemble


class ComponentInspectionTests(unittest.TestCase):
    def fixture(self, directory):
        import hashlib
        root = Path(directory)
        Image.new('RGB', (96, 64), 'silver').save(root/'one.jpg')
        view = {'image_id':'v1', 'path':'one.jpg', 'sha256':hashlib.sha256((root/'one.jpg').read_bytes()).hexdigest(),
                'kind':'overview', 'source_message_id':42, 'source_timestamp_ns':123,
                'source_cdr_sha256':'a'*64, 'source_box_xyxy':[0,0,96,64]}
        sections = {key:['v1'] for key in STAGES if key not in ('identity','label')}
        evidence = {'assets':[{'asset_id':'LAD-001','views':[view], 'sections':sections,
                               'identity':['v1'], 'label':['v1']}]}
        return root, evidence

    def answer(self, plan, stage, state='UNKNOWN', coverage='PARTIAL'):
        from ultron.assessment import rubric
        section = next(s for s in rubric()['sections'] if s['key']==stage)
        return {'bundle_id':plan['bundle_id'], 'asset_id':'LAD-001', 'criteria':{
            c['key']:{'state':state, 'observation':'Visible portion of the component', 'coverage':coverage,
                      'reason':'Far surface not resolved', 'missing_evidence':['Opposite-side detail'],
                      'confidence':0.8, 'evidence_ids':['v1']} for c in section['criteria']}}

    def test_stage_routing_is_explicit_and_request_does_not_leak_generation_labels(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            evidence['assets'][0]['sections']['holme']=[]
            plan=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            self.assertIsNone(build_stage_request(plan,'LAD-001','holme',root))
            body=build_stage_request(plan,'LAD-001','sprossen',root)
            self.assertEqual(len([c for c in body['input'][0]['content'] if c['type']=='input_image']),1)
            self.assertNotIn('generation_defect',json.dumps(body))
            self.assertNotIn('localized permanent kink',json.dumps(body))
            self.assertEqual(body['model'],'test-model')
            self.assertEqual(body['text']['format']['schema']['properties']['criteria']['required'],
                             ['sprossen.verformung','sprossen.beschaedigung','sprossen.kanten','sprossen.verbindung','sprossen.abnutzung'])

    def test_pixels_profile_model_and_effort_are_bound_and_traversal_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            q=freeze_plan(evidence,root,mission_id='NEW',model='other',inspection_date='2026-11-29')
            self.assertNotEqual(p['bundle_id'],q['bundle_id'])
            Image.new('RGB',(96,64),'red').save(root/'one.jpg')
            with self.assertRaises(ValueError):build_stage_request(p,'LAD-001','identity',root)
            evidence['assets'][0]['views'][0]['path']='../outside.jpg'
            with self.assertRaises(ValueError):freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')

    def test_partial_observation_is_retained_without_an_unjustified_ok(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme',state='OK')
            answer=validate_stage(raw,p,'LAD-001','holme')
            self.assertEqual(answer['criteria']['holme.verformung']['state'],'UNKNOWN')
            self.assertEqual(answer['criteria']['holme.kanten']['state'],'NOT_CHECKED')
            self.assertEqual(answer['criteria']['holme.verformung']['observation'],raw['criteria']['holme.verformung']['observation'])
            self.assertTrue(answer['criteria']['holme.verformung']['missing_evidence'])

    def test_covered_part_result_separates_clean_partial_views_from_unresolved_and_unseen(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme',state='OK')
            raw['criteria']['holme.beschaedigung']['state']='UNKNOWN'
            raw['criteria']['holme.abnutzung'].update(state='UNKNOWN',coverage='NONE',observation='',evidence_ids=[])
            once=validate_stage(raw,p,'LAD-001','holme')
            details=assemble(p,'LAD-001',{'holme':once})['criterion_details']
            self.assertEqual(details['holme.verformung']['visible_part'],'NO_DEFECT_SEEN')
            self.assertEqual(details['holme.kanten']['visible_part'],'NO_DEFECT_SEEN')
            self.assertEqual(details['holme.beschaedigung']['visible_part'],'UNRESOLVED')
            self.assertEqual(details['holme.abnutzung']['visible_part'],'NOT_VISIBLE')
            self.assertEqual(details['sprossen.verformung']['visible_part'],'NOT_ASSESSED')
            raw['criteria']['holme.verformung']['visible_part']='SAFE'
            with self.assertRaises(ValueError):validate_stage(raw,p,'LAD-001','holme')

    def test_crop_metadata_locates_the_component_inside_the_enlarged_image(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            asset=evidence['assets'][0]
            asset['views'].append({**asset['views'][0],'image_id':'c1','kind':'crop','source_box_xyxy':[10,20,58,52],
                                   'region_box_xyxy':[18,28,50,44],'scale':2,'target_box_xyxy':[4,4,90,60]})
            asset['sections']['fuesse']=['c1','v1']
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29',effort='medium')
            body=build_stage_request(p,'LAD-001','fuesse',root)
            texts=[json.loads(c['text']) for c in body['input'][0]['content'] if c['type']=='input_text']
            self.assertEqual(texts[0]['evidence_scope'],'COMPONENT_VIEWS')
            self.assertEqual(texts[1]['target_box_xyxy'],[16,16,80,48])
            self.assertEqual(texts[1]['enlargement'],2)
            self.assertEqual(texts[1]['source_target_box_xyxy'],[4,4,90,60])
            self.assertEqual(json.loads(build_stage_request(p,'LAD-001','holme',root)['input'][0]['content'][0]['text'])['evidence_scope'],'OVERVIEW_ONLY')
            self.assertGreater(body['max_output_tokens'],build_stage_request(
                freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29'),'LAD-001','fuesse',root)['max_output_tokens'])

    def test_visible_defect_survives_missing_stages_and_partial_coverage(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme');raw['criteria']['holme.beschaedigung']['state']='DEFECT'
            stages={'holme':validate_stage(raw,p,'LAD-001','holme')}
            result=assemble(p,'LAD-001',stages)
            self.assertEqual(result['status'],'FLAGGED')
            self.assertEqual(result['checklist']['holme.beschaedigung'],'DEFECT')
            self.assertEqual(len(result['criterion_details']),23)
            self.assertIsNone(result['position'])
            self.assertFalse(result['safe_to_use'])

    def test_model_proposed_material_never_grants_na_but_confirmed_profile_can(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme');raw['criteria']['holme.schutz']['state']='N_A'
            answer=validate_stage(raw,p,'LAD-001','holme')
            self.assertNotEqual(answer['criteria']['holme.schutz']['state'],'N_A')
            evidence['assets'][0]['confirmed_profile']={'verified':True,'verification_source':'operator review',
                                                       'material':'Aluminium','ascent_type':'Stehleiter'}
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme');raw['criteria']['holme.schutz']['state']='N_A'
            self.assertEqual(validate_stage(raw,p,'LAD-001','holme')['criteria']['holme.schutz']['state'],'N_A')

    def test_review_file_supplies_the_confirmed_profile_without_editing_prepared_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory);before=copy.deepcopy(evidence)
            reviewed=apply_review(evidence,{'LAD-001':{'reviewed':True,'review_source':'operator checked contact sheets',
                'confirmed_profile':{'verified':True,'verification_source':'operator on site','ascent_type':'Anlegeleiter','material':'Holz'},
                'human_master_data':{'inspector':'A. Example'}}})
            self.assertEqual(evidence,before)
            p=freeze_plan(reviewed,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            result=assemble(p,'LAD-001',{})
            self.assertEqual(result['checklist']['spreiz.vollstaendigkeit'],'N_A')
            self.assertNotEqual(result['checklist']['holme.schutz'],'N_A')
            self.assertEqual(result['inspection_metadata']['page_one']['fields']['inspector']['value'],'A. Example')
            for bad in ({'LAD-404':{}},{'LAD-001':{'safe_to_use':True}},{'LAD-001':{'human_master_data':{'inspector':7}}}):
                with self.assertRaises(ValueError):apply_review(evidence,bad)

    def test_duplicate_unknown_and_wrong_stage_evidence_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root,evidence=self.fixture(directory)
            p=freeze_plan(evidence,root,mission_id='NEW',model='test-model',inspection_date='2026-11-29')
            raw=self.answer(p,'holme');raw['criteria']['holme.verformung']['evidence_ids']=['alien']
            with self.assertRaises(ValueError):validate_stage(raw,p,'LAD-001','holme')
            raw=self.answer(p,'holme');raw['bundle_id']='old'
            with self.assertRaises(ValueError):validate_stage(raw,p,'LAD-001','holme')


if __name__=='__main__':unittest.main()
