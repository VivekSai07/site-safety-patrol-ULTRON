import tempfile
import unittest
from pathlib import Path


class DashboardPreflightTests(unittest.IsolatedAsyncioTestCase):
    async def test_notification_preflight_reports_active_channels_without_recipient_details(self):
        import httpx
        from ultron.dashboard.app import create_app
        class ExternalChannel:
            name = 'ntfy'
        for channels, expected in [([], ['dashboard']), ([ExternalChannel()], ['dashboard', 'ntfy'])]:
            with tempfile.TemporaryDirectory() as directory:
                app = create_app(db_path=str(Path(directory)/'dashboard.sqlite'),
                                 media_dir=Path(directory)/'media', channels=channels)
                try:
                    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://test') as client:
                        response = await client.get('/api/notify/config')
                        self.assertEqual(response.status_code, 200)
                        self.assertEqual(response.json(), {'channels': expected})
                        schema = (await client.get('/openapi.json')).json()
                        position = schema['components']['schemas']['Inspection']['properties']['position']
                        self.assertIn({'type': 'null'}, position['anyOf'])
                finally:
                    app.state.store.db.close()
