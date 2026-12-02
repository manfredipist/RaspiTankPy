"""Web GUI server: static files + one WebSocket per client.

WebSocket protocol (one connection carries everything):
  client -> robot, JSON text:
    {"t":"drive","th":0.5,"tu":-0.2,"src":"gamepad"}   throttle/turn in [-1, 1], sent at ~20 Hz
    {"t":"stop"}                                         emergency stop, cancels any task
    {"t":"limit","v":0.7}                                speed limit
    {"t":"action","name":"scan360"}                      see Robot.action
    {"t":"action","name":"goto","args":{"target":"A"}}   actions with arguments (navigation...)
    {"t":"video","on":true}                              enable/disable the video stream
    {"t":"ack"}                                          a video frame has been displayed
    {"t":"ping","id":1}                                  -> {"t":"pong","id":1}
  robot -> client:
    JSON text  {"t":"hello",...} once, {"t":"state",...} at server.telemetry_hz, {"t":"result",...}
               {"t":"nav",...} points, plans and the active route, when they change
               a result with "needs_confirm" lists the risks of a route: the GUI asks the user
               and sends the action again with "confirm": true
    binary     0x01 + JPEG                                video frame (max 2 un-acknowledged)
    binary     0x02 + uint32 header length + JSON header + PNG    map image + trail
"""
import asyncio
import json
import logging
import struct
import threading
import time
from pathlib import Path

from aiohttp import WSMsgType, web

from raspi_tank.config import server as server_conf

log = logging.getLogger('Web')

STATIC = Path(__file__).parent / 'static'
VIDEO_MAX_INFLIGHT = 2


def _dumps(obj):
    return json.dumps(obj, separators=(',', ':'))


class Client:
    def __init__(self, ws, peer):
        self.ws = ws
        self.peer = peer
        self.video = True
        self.inflight = 0
        self.last_ack = time.monotonic()
        self.drove = False


class WebServer:
    def __init__(self, robot, host=None, port=None, conf=server_conf):
        self.robot = robot
        self.host = host or conf['host']
        self.port = port or conf['port']
        self.conf = conf
        self.clients = set()
        self._map_force = False
        self.loop = None
        self._thread = None
        self._ready = threading.Event()
        self.app = web.Application(middlewares=[self._no_cache])
        self.app.router.add_get('/', self._index)
        self.app.router.add_get('/ws', self._ws)
        self.app.router.add_get('/api/state', self._api_state)
        self.app.router.add_get('/api/map.png', self._api_map_png)
        self.app.router.add_static('/static', STATIC)
        self.app.on_startup.append(self._on_startup)

    @web.middleware
    async def _no_cache(self, request, handler):
        resp = await handler(request)
        if request.path == '/' or request.path.startswith('/static'):
            resp.headers['Cache-Control'] = 'no-store'    # a new deploy is visible on reload
        return resp

    async def _index(self, request):
        return web.FileResponse(STATIC / 'index.html')

    async def _api_state(self, request):
        return web.json_response(self.robot.telemetry())

    async def _api_map_png(self, request):
        png, _ = await asyncio.get_running_loop().run_in_executor(
            None, lambda: self.robot.grid.png(opaque=True, scale=4))
        if png is None:
            return web.Response(status=404, text='mappa vuota')
        headers = {'Content-Disposition': 'attachment; filename="mappa_%s.png"' % time.strftime('%Y%m%d_%H%M%S')}
        return web.Response(body=png, content_type='image/png', headers=headers)

    # ------------------------------------------------------------------ websocket
    async def _ws(self, request):
        ws = web.WebSocketResponse(heartbeat=5.0, max_msg_size=1 << 16)
        await ws.prepare(request)
        client = Client(ws, request.remote)
        self.clients.add(client)
        log.info('GUI connected from %s (%d client(s))', client.peer, len(self.clients))
        await ws.send_str(_dumps({'t': 'hello', 'config': self.robot.config()}))
        await ws.send_str(_dumps(self.robot.nav.message()))
        self._map_force = True
        video_task = asyncio.create_task(self._video_loop(client))
        try:
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    await self._handle(client, msg.data)
                elif msg.type == WSMsgType.ERROR:
                    break
        finally:
            video_task.cancel()
            self.clients.discard(client)
            if client.drove:
                self.robot.drive.teleop(0.0, 0.0, 'disconnect')
            log.info('GUI disconnected from %s (%d client(s))', client.peer, len(self.clients))
        return ws

    async def _handle(self, client, text):
        try:
            m = json.loads(text)
            t = m.get('t')
            if t == 'drive':
                self.robot.drive.teleop(m.get('th', 0.0), m.get('tu', 0.0), m.get('src', 'gui'))
                client.drove = True
            elif t == 'ack':
                client.inflight = max(0, client.inflight - 1)
                client.last_ack = time.monotonic()
            elif t == 'ping':
                await client.ws.send_str(_dumps({'t': 'pong', 'id': m.get('id')}))
            elif t == 'stop':
                self.robot.drive.stop()
            elif t == 'limit':
                self.robot.drive.set_speed_limit(m.get('v', 0.7))
            elif t == 'video':
                client.video = bool(m.get('on', True))
            elif t == 'action':
                name = str(m.get('name'))
                args = m.get('args') if isinstance(m.get('args'), dict) else {}
                result = await asyncio.get_running_loop().run_in_executor(None, self.robot.action, name, args)
                if result.get('message') or not result.get('ok'):
                    await client.ws.send_str(_dumps({'t': 'result', 'name': name, **result}))
        except Exception as e:
            log.exception('Bad message %r', text[:200])
            await client.ws.send_str(_dumps({'t': 'result', 'ok': False, 'error': str(e)}))

    async def _video_loop(self, client):
        last_id = -1
        cam = self.robot.camera
        while True:
            await asyncio.sleep(0.005)
            if not client.video:
                continue
            if client.inflight >= VIDEO_MAX_INFLIGHT:
                if time.monotonic() - client.last_ack > 2.0:
                    client.inflight = 0               # lost acks (tab hidden): restart
                continue
            fid, jpeg = cam.get_jpeg()
            if jpeg is None or fid == last_id:
                continue
            last_id = fid
            client.inflight += 1
            try:
                await client.ws.send_bytes(b'\x01' + jpeg)
            except (ConnectionResetError, RuntimeError):
                return

    async def _broadcast_loop(self):
        period = 1.0 / self.conf.get('telemetry_hz', 20)
        map_version, map_sent = -1, 0.0
        nav_version = -1
        loop = asyncio.get_running_loop()
        while True:
            await asyncio.sleep(period)
            if not self.clients:
                continue
            try:
                await self._send_all(_dumps(self.robot.telemetry()))
                if self.robot.nav.version != nav_version:
                    msg = self.robot.nav.message()
                    nav_version = msg['version']
                    await self._send_all(_dumps(msg))
                now = time.monotonic()
                version = self.robot.grid.version
                due = now - map_sent >= self.conf.get('map_min_interval_s', 1.0)
                if (version != map_version and due) or self._map_force:
                    self._map_force = False
                    header, png = await loop.run_in_executor(None, self.robot.map_message)
                    map_version, map_sent = version, now
                    if png is not None:
                        h = json.dumps(header).encode()
                        await self._send_all(b'\x02' + struct.pack('>I', len(h)) + h + png)
            except Exception:
                log.exception('Broadcast error')

    async def _send_all(self, data):
        sends = []
        for c in list(self.clients):
            if not c.ws.closed:
                sends.append(c.ws.send_bytes(data) if isinstance(data, bytes) else c.ws.send_str(data))
        if sends:
            await asyncio.gather(*sends, return_exceptions=True)

    async def _on_startup(self, app):
        self._broadcast_task = asyncio.create_task(self._broadcast_loop())

    # ------------------------------------------------------------------ thread
    def start(self):
        self._thread = threading.Thread(name='WebServer', target=self._run, daemon=True)
        self._thread.start()
        if not self._ready.wait(10):
            raise RuntimeError('web server did not start')

    def _run(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        runner = web.AppRunner(self.app, access_log=None)
        self.loop.run_until_complete(runner.setup())
        site = web.TCPSite(runner, self.host, self.port)
        try:
            self.loop.run_until_complete(site.start())
        except OSError as e:
            log.error('Cannot listen on %s:%d: %s', self.host, self.port, e)
            self._ready.set()
            return
        log.info('GUI on http://%s:%d', self.host, self.port)
        self._ready.set()
        try:
            self.loop.run_forever()
        finally:
            self.loop.run_until_complete(runner.cleanup())
            self.loop.close()

    async def _shutdown(self):
        task = getattr(self, '_broadcast_task', None)
        if task is not None:
            task.cancel()
        for c in list(self.clients):
            await c.ws.close()

    def stop(self):
        if self.loop is not None and self.loop.is_running():
            try:
                asyncio.run_coroutine_threadsafe(self._shutdown(), self.loop).result(timeout=3)
            except Exception:
                pass
            self.loop.call_soon_threadsafe(self.loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=3)
