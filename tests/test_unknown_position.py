import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from PIL import Image
from ultron.assessment import dashboard_payload, review_proposal
from ultron.protocol.assess import assess
from ultron.protocol.frames import Frame
from ultron.protocol.publish import inspection_payload
from ultron.protocol.store import Store as ProtocolStore


class UnknownPositionTest(unittest.TestCase):
    def test_protocol_publisher_keeps_unknown_position_and_preserves_measured_positions(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ProtocolStore(directory)
            sheet = store.record(assess({}, 1), [Frame(Image.new('RGB', (32, 24)))], mission='REAL-1')
            inspection = sheet['inspections'][-1]
            payload, _ = inspection_payload(sheet, inspection, 'REAL-1', 0)
            self.assertIsNone(payload['position'])
            sheet['position'] = [1.5, -2.5]
            payload, _ = inspection_payload(sheet, inspection, 'REAL-1', 0)
            self.assertEqual(payload['position'], [1.5, -2.5, 0.0])


class UnknownPositionRoutesTest(unittest.IsolatedAsyncioTestCase):
    async def test_image_only_inspection_survives_dashboard_routes_without_a_map_pin(self):
        import httpx
        from ultron.dashboard.app import create_app
        manifest = {'mission_id': 'REAL-1', 'asset_id': 'LAD-001', 'synthetic': False,
                    'inspection_date': '2026-11-29', 'position': None, 'views': []}
        payload = dashboard_payload(review_proposal(manifest, 'Insufficient views'), manifest)
        async def inline(function, *args, **kwargs):
            return function(*args, **kwargs)
        with tempfile.TemporaryDirectory() as directory:
            app = create_app(db_path=str(Path(directory)/'dashboard.sqlite'),
                             media_dir=Path(directory)/'media', channels=[])
            try:
                async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://test') as client:
                    response = await client.post('/api/missions', json={
                        'mission_id': 'REAL-1', 'site_id': 'real-b2', 'synthetic': False})
                    self.assertEqual(response.status_code, 201)
                    with patch('ultron.dashboard.app.asyncio.to_thread', inline):
                        response = await client.post('/api/inspections', json=payload)
                    self.assertEqual(response.status_code, 201, response.text)
                    state = (await client.get('/api/live')).json()
                    self.assertFalse(state['mission']['synthetic'])
                    self.assertIsNone(state['inspections'][0]['position'])
                    self.assertEqual(state['inspections'][0]['status'], 'MANUAL_REVIEW')
                    self.assertFalse(state['inspections'][0]['safe_to_use'])
            finally:
                app.state.store.db.close()
