"""Unit tests for aiohttp web operator dashboard endpoints and WebSocket stream."""

import asyncio
from pathlib import Path
import sys
import unittest

from aiohttp.test_utils import TestClient, TestServer

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.web_dashboard import DashboardState, create_app  # noqa: E402


class TestWebDashboard(unittest.TestCase):
    def test_http_and_ws_endpoints(self):
        async def _run():
            cmds = []
            st = DashboardState()
            st.battery_soc = 0.87
            st.battery_v = 12.1
            st.mission_state = 'PATROL'
            app = create_app(st, cmds.append)
            async with TestClient(TestServer(app)) as cli:
                r = await cli.get('/')
                self.assertEqual(r.status, 200)
                self.assertIn('Rover Operator Dashboard', await r.text())
                r2 = await cli.get('/api/state')
                js = await r2.json()
                self.assertAlmostEqual(js['battery_soc'], 0.87)
                self.assertEqual(js['mission_state'], 'PATROL')
                r3 = await cli.post('/api/command', json={'command': 'go to kitchen'})
                self.assertEqual(r3.status, 200)
                self.assertEqual(cmds, ['go to kitchen'])
                async with cli.ws_connect('/ws') as ws:
                    msg = await asyncio.wait_for(ws.receive_json(), timeout=2.0)
                    self.assertEqual(msg['mission_state'], 'PATROL')
                    await ws.close()

        asyncio.run(_run())


if __name__ == '__main__':
    unittest.main()
