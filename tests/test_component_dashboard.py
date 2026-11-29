import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import httpx
from PIL import Image
from pydantic import ValidationError
from pypdf import PdfReader
from reportlab.pdfgen.canvas import Canvas

from ultron.dashboard.app import create_app
from ultron.dashboard.models import Inspection
from ultron.dashboard.protocol_pdf import ladder_report


DETAIL = {'reason': 'Rear pad is hidden behind the frame.', 'confidence': 0.4}
RECORD = {
    'mission_id': 'REAL-1', 'asset_id': 'LAD-001', 'ladder_type': 'A_FRAME_STEPLADDER',
    'status': 'MANUAL_REVIEW', 'reason': 'Evidence missing for several visual checks.',
    'checklist': {'fuesse.vollstaendigkeit': 'UNKNOWN'},
    'criterion_details': {'fuesse.vollstaendigkeit': DETAIL},
}


class ComponentInspectionSchemaTest(unittest.TestCase):
    def test_old_payload_can_be_validated_with_optional_fields_empty(self):
        inspection = Inspection.model_validate(RECORD)
        saved = inspection.model_dump(mode='json')
        detail = saved['criterion_details']['fuesse.vollstaendigkeit']
        self.assertEqual(detail, {**DETAIL, 'observation': '', 'coverage': None, 'missing_evidence': [],
                                  'visible_part': None})
        self.assertEqual(saved.get('inspection_metadata'), {})

    def test_rejects_unsupported_evidence_coverage(self):
        with self.assertRaises(ValidationError):
            Inspection.model_validate({**RECORD, 'criterion_details': {
                'fuesse.vollstaendigkeit': {**DETAIL, 'coverage': 'COMPLETE'},
            }})


class ComponentInspectionRouteTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        directory = Path(temp.name)
        self.app = create_app(db_path=str(directory / 'dashboard.sqlite'),
                              media_dir=directory / 'media', channels=[])
        self.addCleanup(self.app.state.store.db.close)
        self.client = httpx.AsyncClient(transport=httpx.ASGITransport(app=self.app), base_url='http://test')
        self.addAsyncCleanup(self.client.aclose)
        started = await self.client.post('/api/missions', json={
            'mission_id': 'REAL-1', 'site_id': 'hall', 'synthetic': False,
        })
        self.assertEqual(started.status_code, 201, started.text)

    async def test_component_metadata_and_row_evidence_survive_ladder_history_read(self):
        photo_id = 'rear-foot-detail'
        detail = {**DETAIL, 'observation': 'A black pad is attached to the near foot.',
                  'coverage': 'PARTIAL', 'missing_evidence': ['Photograph the rear foot from below.'],
                  'visible_part': 'NO_DEFECT_SEEN'}
        metadata = {
            'schema_version': 1,
            'workflow': {'kind': 'component_inspection', 'section_count': 1, 'sections': {'fuesse': [photo_id]}},
            'page_one': {'fields': {'rungs': {'value': 4, 'evidence_ids': [photo_id]},
                                     'manufacturer': {'value': None, 'reason': 'Too small to read.'}}},
            'profile': {'proposed': {'ascent_type': 'Stehleiter'}, 'confirmed': None, 'review_needed': True},
        }
        image = io.BytesIO()
        Image.new('RGB', (16, 16), 'gray').save(image, 'JPEG')
        media = await self.client.post(f'/api/missions/REAL-1/photos/{photo_id}', content=image.getvalue(),
                                       headers={'content-type': 'image/jpeg'})
        self.assertEqual(media.status_code, 201, media.text)

        async def run_inline(function, *args, **kwargs):
            return function(*args, **kwargs)

        with patch('ultron.dashboard.app.asyncio.to_thread', run_inline):
            posted = await self.client.post('/api/inspections', json={
                **RECORD, 'position': None, 'ladder': {'rungs': 4}, 'photos': [{'id': photo_id}],
                'item_photos': {'fuesse.vollstaendigkeit': [photo_id]},
                'criterion_details': {'fuesse.vollstaendigkeit': detail}, 'inspection_metadata': metadata,
            })
        self.assertEqual(posted.status_code, 201, posted.text)
        response = await self.client.get('/api/sites/hall/ladders/LAD-001')
        self.assertEqual(response.status_code, 200)
        saved = response.json()['inspections'][0]
        self.assertEqual(saved['criterion_details']['fuesse.vollstaendigkeit'], detail)
        self.assertEqual(saved['item_photos']['fuesse.vollstaendigkeit'], [photo_id])
        self.assertEqual(saved['inspection_metadata'], metadata)
        self.assertEqual(saved['ladder']['rungs'], 4)
        self.assertIsNone(saved['position'])
        self.assertFalse(saved['safe_to_use'])

    async def test_history_reads_preexisting_json_without_requiring_new_fields(self):
        db = self.app.state.store.db
        with db:
            db.execute('INSERT INTO inspections (mission_id, asset_id, received, payload) VALUES (?, ?, ?, ?)',
                       ('REAL-1', 'LAD-001', '2026-11-29T09:00:00Z', json.dumps(RECORD)))
        response = await self.client.get('/api/sites/hall/ladders/LAD-001')
        self.assertEqual(response.status_code, 200)
        old = response.json()['inspections'][0]
        self.assertEqual(old['criterion_details']['fuesse.vollstaendigkeit'], DETAIL)
        self.assertNotIn('inspection_metadata', old)


class ComponentInspectionPdfTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.template = self.directory / 'template.pdf'
        canvas = Canvas(str(self.template))
        for n in range(3):
            canvas.drawString(40, 50, f'Template {n}')
            canvas.showPage()
        canvas.save()
        self.mission = {'site_id': 'inspection-hall', 'started': '2026-11-29T09:00:00+00:00'}

    def report_pages(self, record):
        data = ladder_report({'REAL-1': self.mission}, [record], self.directory, template=self.template)
        return list(PdfReader(io.BytesIO(data)).pages)

    def report_text(self, record):
        return [p.extract_text() for p in self.report_pages(record)]

    def test_unknown_position_prints_site_without_coordinates(self):
        pages = self.report_text({**RECORD, 'position': None})
        self.assertEqual(len(pages), 4)
        self.assertIn('inspection-hall', pages[0])
        self.assertNotIn('Karte (', pages[0])
        self.assertNotIn('Position (', pages[3])
        self.assertIn('29.11.2026 VP', pages[2])

    def test_caller_master_fields_are_printed_without_completing_the_signature(self):
        pages = self.report_text({**RECORD, 'position': [1.5, -2.0, 0.0], 'inspection_metadata': {
            'schema_version': 1,
            'page_one': {'fields': {'location': {'value': 'West loading bay'},
                                    'acquired_date': {'value': '2021-06-01'},
                                    'retired_date': {'value': '2026-10-15'},
                                    'inspector': {'value': 'A. Example'}}},
        }})
        for value in ('West loading bay', '2021-06-01', '2026-10-15', 'A. Example'):
            self.assertIn(value, pages[0])
        self.assertIn('Position (1.5 / -2.0) m', pages[3])
        self.assertIn('Unterschrift: ______________________', pages[2])

    def test_component_pdf_preserves_row_context_and_late_cited_images(self):
        photo_dir = self.directory / RECORD['mission_id']
        photo_dir.mkdir()
        photos = []
        for n in range(1, 11):
            photo_id = f'view-{n}'
            Image.new('RGB', (24, 16), (n * 20, 0, 90)).save(photo_dir / f'{photo_id}.jpg', 'JPEG')
            photos.append({'id': photo_id, 'caption': f'Evidence view {n}'})

        pages = self.report_pages({**RECORD, 'photos': photos,
            'item_photos': {'fuesse.vollstaendigkeit': ['view-10']},
            'inspection_metadata': {'workflow': {'kind': 'component_inspection', 'inspection_date': '2026-11-24'}},
            'criterion_details': {'fuesse.vollstaendigkeit': {
                **DETAIL, 'observation': 'A black pad is attached to the near foot.', 'coverage': 'PARTIAL',
                'missing_evidence': ['Photograph the rear foot from below.', 'Include the rear pad in focus.'],
                'visible_part': 'NO_DEFECT_SEEN',
            }},
        })
        # The legend explains the mark once; the open row seen in part without a finding uses it once more.
        self.assertEqual(pages[1].extract_text().count('tlw.'), 2)
        self.assertEqual(self.report_text({**RECORD, 'position': None})[1].count('tlw.'), 1)
        self.assertIn('24.11.2026 VP', pages[2].extract_text())
        self.assertNotIn('29.11.2026 VP', pages[2].extract_text())
        text = '\n'.join(p.extract_text() for p in pages[3:-1])
        for expected in ('F10', 'A black pad is attached to the near foot.', 'Teilweise', DETAIL['reason'],
                         'Teilweise erfasst – ohne sichtbaren Befund',
                         'Photograph the rear foot from below.', 'Include the rear pad in focus.'):
            self.assertIn(expected, text)
        self.assertIn('F10: Evidence view 10', pages[-1].extract_text())
        self.assertGreater(len(pages[-1].images), 0)
        self.assertEqual(sum(len(page.images) for page in pages[3:]), len(photos))
