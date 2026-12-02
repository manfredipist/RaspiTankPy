"""End-to-end: simulated robot + web server + WebSocket client."""
import asyncio
import json
import math
import struct
import time

import aiohttp
import pytest

from raspi_tank.robot import Robot
from raspi_tank.web import WebServer


@pytest.fixture(scope='module')
def running(tmp_path_factory):
    robot = Robot(sim=True)
    robot.imu._cal_path = tmp_path_factory.mktemp('cal') / 'imu.json'
    robot.start()
    server = WebServer(robot, host='127.0.0.1', port=5199)
    server.start()
    deadline = time.time() + 5
    while not robot.imu.ready and time.time() < deadline:
        time.sleep(0.05)
    yield robot
    server.stop()
    robot.stop()


async def _session(robot, script):
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect('http://127.0.0.1:5199/ws') as ws:
            return await script(ws)


def test_static_gui_is_served(running):
    async def go():
        async with aiohttp.ClientSession() as s:
            async with s.get('http://127.0.0.1:5199/') as r:
                assert r.status == 200
                assert 'RaspiTank' in await r.text()
            async with s.get('http://127.0.0.1:5199/static/app.js') as r:
                assert r.status == 200
                assert r.headers['Cache-Control'] == 'no-store'
    asyncio.run(go())


def test_websocket_hello_state_video_and_drive(running):
    robot = running

    async def script(ws):
        hello = json.loads((await ws.receive(timeout=2)).data)
        assert hello['t'] == 'hello' and hello['config']['sim'] is True
        got_state = got_video = False
        x0 = robot.body.pose()[0]
        t_end = time.monotonic() + 4
        while time.monotonic() < t_end and not (got_state and got_video):
            await ws.send_str(json.dumps({'t': 'drive', 'th': 0.5, 'tu': 0.0, 'src': 'keyboard'}))
            msg = await ws.receive(timeout=2)
            if msg.type == aiohttp.WSMsgType.TEXT and json.loads(msg.data)['t'] == 'state':
                got_state = True
            elif msg.type == aiohttp.WSMsgType.BINARY and msg.data[0] == 1:
                assert msg.data[1:3] == b'\xff\xd8'           # JPEG
                got_video = True
                await ws.send_str('{"t":"ack"}')
        for _ in range(10):
            await ws.send_str(json.dumps({'t': 'drive', 'th': 0.5, 'tu': 0.0, 'src': 'keyboard'}))
            await asyncio.sleep(0.05)
        moved = robot.body.pose()[0] - x0
        await ws.send_str('{"t":"stop"}')
        return got_state, got_video, moved

    got_state, got_video, moved = asyncio.run(_session(robot, script))
    assert got_state and got_video
    assert moved > 0.03
    time.sleep(0.6)
    assert robot.drive.applied == (0.0, 0.0)          # dead-man after disconnect


def test_scan_builds_a_map_close_to_the_real_walls(running):
    robot = running
    robot.mapper.reset()
    robot.drive.start_task(__import__('raspi_tank.drive', fromlist=['ScanTask']).ScanTask(robot.imu, rate_dps=90))
    deadline = time.time() + 15
    while robot.drive.task is not None and time.time() < deadline:
        time.sleep(0.1)
    assert robot.drive.last_task_result['ok'], robot.drive.last_task_result
    time.sleep(0.3)

    async def script(ws):
        while True:
            msg = await ws.receive(timeout=3)
            if msg.type == aiohttp.WSMsgType.BINARY and msg.data[0] == 2:
                (hlen,) = struct.unpack('>I', msg.data[1:5])
                header = json.loads(msg.data[5:5 + hlen])
                assert msg.data[5 + hlen:5 + hlen + 4] == b'\x89PNG'
                return header

    header = asyncio.run(_session(robot, script))
    assert header['res'] == robot.grid.res and 'trail' in header

    import numpy as np
    from raspi_tank.sim import world as W
    sub, x0, y0 = robot.grid.crop(0)
    iy, ix = np.nonzero(sub > 0.4)
    assert len(ix) > 30
    xs, ys = x0 + (ix + 0.5) * robot.grid.res, y0 + (iy + 0.5) * robot.grid.res
    sx, sy, sth = W.START_POSE
    d = [robot.body.world.clearance(sx + a * math.cos(sth) - b * math.sin(sth), sy + a * math.sin(sth) + b * math.cos(sth))
         for a, b in zip(xs, ys)]
    assert np.median(d) < 0.10


def test_navigation_over_the_websocket(running):
    """Points, a goto refused until confirmed (the map is still almost empty), plans."""
    robot = running

    async def recv_until(ws, pred, timeout=5.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            msg = await ws.receive(timeout=timeout)
            if msg.type == aiohttp.WSMsgType.TEXT:
                m = json.loads(msg.data)
                if pred(m):
                    return m
        raise AssertionError('message not received')

    async def script(ws):
        await recv_until(ws, lambda m: m['t'] == 'nav')
        send = lambda action_, **args: ws.send_str(json.dumps({'t': 'action', 'name': action_, 'args': args}))
        x, y, _ = robot.pose.get()
        await send('wp_add', x=x + 2.5, y=y)
        m = await recv_until(ws, lambda m: m['t'] == 'nav' and m['waypoints'])
        name = m['waypoints'][-1]['name']
        await send('goto', target=name)
        m = await recv_until(ws, lambda m: m['t'] == 'result' and m.get('name') == 'goto')
        assert m['needs_confirm'] and m['warnings'] and m['preview']
        assert robot.drive._task is None or robot.drive._task.name != 'goto'
        await send('plan_save', name='giro', steps=[{'type': 'goto', 'target': name}, {'type': 'wait', 'seconds': 5}])
        m = await recv_until(ws, lambda m: m['t'] == 'nav' and m['plans'])
        assert m['plans'][0]['steps'][1] == {'type': 'wait', 'seconds': 5.0}
        await send('plan_save', name='bad', steps=[{'type': 'goto', 'target': 'nessuno'}])
        m = await recv_until(ws, lambda m: m['t'] == 'result' and m.get('name') == 'plan_save')
        assert not m['ok'] and 'non esiste' in m['error']
        await send('goto', target=name, confirm=True)
        m = await recv_until(ws, lambda m: m['t'] == 'result' and m.get('name') == 'goto')
        assert m['ok']
        m = await recv_until(ws, lambda m: m['t'] == 'nav' and m['route'])
        assert len(m['route']['path']) >= 4
        await ws.send_str(json.dumps({'t': 'stop'}))
        await recv_until(ws, lambda m: m['t'] == 'nav' and m['route'] is None)
        await send('wp_delete', name=name)
        await send('plan_delete', name='giro')

    asyncio.run(_session(robot, script))
