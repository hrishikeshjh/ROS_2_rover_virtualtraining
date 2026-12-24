"""Lightweight aiohttp HTTP + WebSocket operator dashboard for ros2_rover_virtualtraining."""

import argparse
import asyncio
import base64
import io
import math
import sys
import threading
from typing import Callable, Dict, List, Optional

from aiohttp import web
import numpy as np
from PIL import Image as PILImage


DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>Rover Operator Dashboard</title>
<style>
  :root { --bg: #0f172a; --card: #1e293b; --accent: #0ea5e9; --ok: #10b981; --warn: #f59e0b; --text: #f8fafc; --muted: #94a3b8; }
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; padding: 20px; background: var(--bg); color: var(--text); }
  h1 { margin: 0 0 14px; font-size: 20px; display: flex; align-items: center; gap: 10px; }
  .pill { font-size: 12px; padding: 3px 10px; border-radius: 999px; background: #0369a1; }
  .grid { display: grid; grid-template-columns: 1.2fr 1fr; gap: 16px; }
  .card { background: var(--card); border: 1px solid #334155; border-radius: 12px; padding: 14px; }
  .kpis { display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin-bottom: 16px; }
  .kpi .label { font-size: 11px; color: var(--muted); text-transform: uppercase; }
  .kpi .val { font-size: 20px; font-weight: 700; margin-top: 4px; }
  canvas, img { width: 100%; border-radius: 8px; background: #020617; display: block; }
  .btns { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 10px; }
  button { background: #334155; color: var(--text); border: 1px solid #475569; border-radius: 8px; padding: 8px 12px; cursor: pointer; font-weight: 600; }
  button:hover { background: var(--accent); border-color: var(--accent); }
  .cmdrow { display: flex; gap: 8px; margin-top: 10px; }
  input { flex: 1; padding: 8px 10px; border-radius: 8px; border: 1px solid #475569; background: #0f172a; color: var(--text); }
  #log { font-size: 12px; color: var(--muted); margin-top: 8px; min-height: 18px; }
</style>
</head>
<body>
  <h1>Rover Operator Dashboard <span class="pill" id="conn">connecting...</span></h1>
  <div class="kpis">
    <div class="card kpi"><div class="label">Mission State</div><div class="val" id="mstate">—</div></div>
    <div class="card kpi"><div class="label">Battery SOC</div><div class="val" id="bat">—</div></div>
    <div class="card kpi"><div class="label">Detected People</div><div class="val" id="people">0</div></div>
    <div class="card kpi"><div class="label">Pose (m, deg)</div><div class="val" id="pose">—</div></div>
  </div>
  <div class="grid">
    <div class="card">
      <div style="font-weight:600;margin-bottom:8px;">Occupancy Grid &amp; Live Pose</div>
      <canvas id="mapCanvas" width="478" height="398"></canvas>
      <div class="btns">
        <button onclick="sendCmd('go to kitchen')">Kitchen</button>
        <button onclick="sendCmd('go to study')">Study / Office</button>
        <button onclick="sendCmd('go to bedroom')">Bedroom</button>
        <button onclick="sendCmd('go to living room')">Living Room</button>
        <button onclick="sendCmd('return to the dock')">Charging Dock</button>
      </div>
      <div class="cmdrow">
        <input id="cmdInput" placeholder="e.g. check the kitchen then return to the dock"/>
        <button onclick="sendCmd(document.getElementById('cmdInput').value)">Send</button>
      </div>
      <div id="log"></div>
    </div>
    <div class="card">
      <div style="font-weight:600;margin-bottom:8px;">Front RGB Camera (/camera/image)</div>
      <img id="cam" src="/api/camera.jpg" alt="camera feed"/>
    </div>
  </div>
<script>
let mapMeta = null, mapImg = new Image();
async function loadMap() {
  const r = await fetch('/api/map');
  if (!r.ok) return;
  mapMeta = await r.json();
  mapImg.src = 'data:image/png;base64,' + mapMeta.png_b64;
}
function drawMap(pose) {
  const c = document.getElementById('mapCanvas'), ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  if (mapMeta && mapImg.complete && mapMeta.width > 0) {
    ctx.drawImage(mapImg, 0, 0, c.width, c.height);
    if (pose) {
      const gx = (pose.x - mapMeta.origin_x) / mapMeta.resolution;
      const gy = mapMeta.height - 1 - (pose.y - mapMeta.origin_y) / mapMeta.resolution;
      const px = gx * (c.width / mapMeta.width), py = gy * (c.height / mapMeta.height);
      ctx.fillStyle = '#0ea5e9'; ctx.strokeStyle = '#0f172a'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(px, py, 7, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(px, py);
      ctx.lineTo(px + Math.cos(-pose.yaw) * 16, py + Math.sin(-pose.yaw) * 16);
      ctx.strokeStyle = '#f8fafc'; ctx.stroke();
    }
  }
}
async function sendCmd(cmd) {
  if (!cmd) return;
  const r = await fetch('/api/command', {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({command: cmd})});
  const j = await r.json();
  document.getElementById('log').textContent = 'Sent: ' + (j.command || cmd);
}
function connectWS() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.onopen = () => document.getElementById('conn').textContent = 'live';
  ws.onclose = () => { document.getElementById('conn').textContent = 'reconnecting'; setTimeout(connectWS, 1500); };
  ws.onmessage = (ev) => {
    const s = JSON.parse(ev.data);
    document.getElementById('mstate').textContent = s.mission_state || 'IDLE';
    document.getElementById('bat').textContent = s.battery_soc != null ? `${(s.battery_soc*100).toFixed(1)}% (${s.battery_v.toFixed(1)}V)` : '—';
    document.getElementById('people').textContent = String(s.detected_people);
    document.getElementById('pose').textContent = `${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)}, ${(s.pose.yaw*57.2958).toFixed(0)}°`;
    drawMap(s.pose);
  };
}
setInterval(() => { document.getElementById('cam').src = '/api/camera.jpg?t=' + Date.now(); }, 500);
setInterval(loadMap, 4000);
loadMap(); connectWS();
</script>
</body>
</html>
"""


class DashboardState:
    """Thread-safe shared telemetry snapshot between ROS 2 and aiohttp."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.pose: Dict[str, float] = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.battery_soc: Optional[float] = None
        self.battery_v: float = 0.0
        self.detected_people: int = 0
        self.mission_state: str = 'IDLE'
        self.camera_jpeg: Optional[bytes] = None
        self.map_payload: Optional[Dict[str, object]] = None

    def snapshot(self) -> Dict[str, object]:
        with self._lock:
            return {
                'pose': dict(self.pose),
                'battery_soc': self.battery_soc,
                'battery_v': round(self.battery_v, 2),
                'detected_people': self.detected_people,
                'mission_state': self.mission_state,
                'has_camera': self.camera_jpeg is not None,
                'has_map': self.map_payload is not None,
            }


def create_app(state: DashboardState, command_cb: Callable[[str], None]) -> web.Application:
    app = web.Application()

    async def index(_req):
        return web.Response(text=DASHBOARD_HTML, content_type='text/html')

    async def api_state(_req):
        return web.json_response(state.snapshot())

    async def api_map(_req):
        with state._lock:
            mp = state.map_payload
        if mp is None:
            return web.json_response({'width': 0, 'height': 0, 'png_b64': ''}, status=200)
        return web.json_response(mp)

    async def api_camera(_req):
        with state._lock:
            jpg = state.camera_jpeg
        if jpg is None:
            return web.Response(status=204)
        return web.Response(body=jpg, content_type='image/jpeg')

    async def api_command(req):
        body = await req.json()
        cmd = str(body.get('command', '')).strip()
        if not cmd:
            return web.json_response({'error': 'empty command'}, status=400)
        command_cb(cmd)
        return web.json_response({'ok': True, 'command': cmd})

    async def ws_handler(req):
        ws = web.WebSocketResponse(heartbeat=5.0)
        await ws.prepare(req)
        req.app.setdefault('_ws_clients', set()).add(ws)
        try:
            while not ws.closed:
                await ws.send_json(state.snapshot())
                await asyncio.sleep(0.25)
        except Exception:
            pass
        finally:
            req.app['_ws_clients'].discard(ws)
        return ws

    async def on_shutdown(app):
        for ws in list(app.get('_ws_clients', set())):
            await ws.close()

    app.on_shutdown.append(on_shutdown)

    app.router.add_get('/', index)
    app.router.add_get('/api/state', api_state)
    app.router.add_get('/api/map', api_map)
    app.router.add_get('/api/camera.jpg', api_camera)
    app.router.add_post('/api/command', api_command)
    app.router.add_get('/ws', ws_handler)
    return app


def _encode_map_png(data: List[int], width: int, height: int) -> str:
    arr = np.asarray(data, dtype=np.int16).reshape((height, width))
    rgb = np.full((height, width, 3), 60, dtype=np.uint8)
    rgb[arr == 0] = (230, 236, 245)
    rgb[arr >= 65] = (15, 23, 42)
    rgb = np.flipud(rgb)
    buf = io.BytesIO()
    PILImage.fromarray(rgb, mode='RGB').save(buf, format='PNG')
    return base64.b64encode(buf.getvalue()).decode('ascii')


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseArray
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import BatteryState, Image
    from std_msgs.msg import String

    raw = sys.argv[1:] if argv is None else argv
    p = argparse.ArgumentParser(description='Serve live rover web operator dashboard.')
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=8080)
    args = p.parse_args(rclpy.utilities.remove_ros_args(args=raw))

    state = DashboardState()
    rclpy.init(args=raw)
    node = Node('web_dashboard')
    cmd_pub = node.create_publisher(String, '/semantic_command', 10)

    def _odom_cb(m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with state._lock:
            state.pose = {'x': float(m.pose.pose.position.x), 'y': float(m.pose.pose.position.y), 'yaw': yaw}

    def _bat_cb(m: BatteryState):
        cap, chg = float(m.capacity), float(m.charge)
        soc = min(1.0, max(0.0, chg / cap)) if (cap > 0.0 and 0.0 <= chg <= cap * 1.05) else max(0.0, min(1.0, float(m.percentage)))
        with state._lock:
            state.battery_soc = soc
            state.battery_v = float(m.voltage)

    def _people_cb(m: PoseArray):
        with state._lock:
            state.detected_people = len(m.poses)

    def _state_cb(m: String):
        with state._lock:
            state.mission_state = str(m.data)

    def _cam_cb(m: Image):
        if m.encoding != 'rgb8':
            return
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape((m.height, m.width, 3))
        buf = io.BytesIO()
        PILImage.fromarray(arr, mode='RGB').save(buf, format='JPEG', quality=72)
        with state._lock:
            state.camera_jpeg = buf.getvalue()

    def _map_cb(m: OccupancyGrid):
        payload = {
            'width': int(m.info.width),
            'height': int(m.info.height),
            'resolution': float(m.info.resolution),
            'origin_x': float(m.info.origin.position.x),
            'origin_y': float(m.info.origin.position.y),
            'png_b64': _encode_map_png(list(m.data), m.info.width, m.info.height),
        }
        with state._lock:
            state.map_payload = payload

    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Odometry, '/odometry/filtered', _odom_cb, 10)
    node.create_subscription(BatteryState, '/battery_state', _bat_cb, 10)
    node.create_subscription(PoseArray, '/detected_people', _people_cb, 10)
    node.create_subscription(String, '/mission_state', _state_cb, 10)
    node.create_subscription(Image, '/camera/image', _cam_cb, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/map', _map_cb, map_qos)

    def publish_command(text: str) -> None:
        msg = String()
        msg.data = text
        cmd_pub.publish(msg)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        app = create_app(state, publish_command)
        node.get_logger().info(f'Web operator dashboard listening on http://{args.host}:{args.port}')
        web.run_app(app, host=args.host, port=args.port, print=None)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
