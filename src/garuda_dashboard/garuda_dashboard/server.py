"""
GARUDA ground back end (guide Step 34): FastAPI + WebSocket /live, serving the command center.

    python3 -m garuda_dashboard                       # PX4 SITL on udp 14540, http://localhost:8000
    python3 -m garuda_dashboard --mavlink udpin:0.0.0.0:14540 --port 8000 --rover-speed 2

REST:  GET /missions  /events  /hazards  /drone/status      WS: /live (data contract in web/index.html)
"""
import argparse
import asyncio
import collections
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS_ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(WS_ROOT, 'src', 'garuda_mission'))

import uvicorn  # noqa: E402
from fastapi import FastAPI, WebSocket, WebSocketDisconnect  # noqa: E402
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse  # noqa: E402

from garuda_mission.brain import MissionBrain  # noqa: E402
from garuda_mission.scenario import Scenario  # noqa: E402
from garuda_mission.vehicle import Vehicle  # noqa: E402

WEB = os.path.join(WS_ROOT, 'src', 'garuda_dashboard', 'web', 'index.html')
SCEN = os.path.join(WS_ROOT, 'src', 'garuda_worlds', 'scenario')


class Hub:
    """Fan-out to dashboards, plus a snapshot so a dashboard opened mid-mission sees everything."""

    def __init__(self):
        self.clients = set()
        self.clear()

    def clear(self):
        self.mission, self.site, self.world = {}, None, None
        self.hazards, self.events = {}, collections.OrderedDict()
        self.logs, self.marks, self.acks = collections.deque(maxlen=400), [], []
        self.latest, self.history = {}, []
        self._hist_t = collections.defaultdict(float)
        self.ended = None

    def publish(self, msg):
        t, d = msg['type'], msg['data']
        if t == 'reset':
            self.clear()
        elif t == 'mission':
            self.mission.update(d)
        elif t == 'site':
            self.site = d
        elif t == 'world':
            self.world = d
        elif t == 'hazard':
            self.hazards[d['hazard_id']] = d
        elif t == 'event':
            self.events.setdefault(d['event_id'], {}).update(d)
        elif t == 'log':
            self.logs.append(d)
        elif t == 'mark':
            self.marks.append(d)
        elif t == 'ack':
            self.acks.append(d)
        elif t == 'end':
            self.ended = d
        else:
            self.latest[t] = d
            now = time.monotonic()
            if t in ('status', 'links') and self.mission.get('start_utc_ms') and now - self._hist_t[t] >= (0.25 if t == 'status' else 1.0):
                self._hist_t[t] = now
                self.history.append({'type': t, 'data': d})
        raw = json.dumps(msg, separators=(',', ':'))
        for q in list(self.clients):
            if q.qsize() < 2000:
                q.put_nowait(raw)

    def snapshot(self):
        out = [{'type': 'reset', 'data': {}}]
        if self.mission:
            out.append({'type': 'mission', 'data': self.mission})
        if self.site:
            out.append({'type': 'site', 'data': self.site})
        if self.world:
            out.append({'type': 'world', 'data': self.world})
        out += [{'type': 'hazard', 'data': h} for h in self.hazards.values()]
        out += self.history
        out += [{'type': 'event', 'data': e} for e in self.events.values()]
        out += [{'type': 'ack', 'data': a} for a in self.acks]
        out += [{'type': 'mark', 'data': m} for m in self.marks]
        out += [{'type': 'log', 'data': l} for l in self.logs]
        out += [{'type': k, 'data': v} for k, v in self.latest.items() if k not in ('radar',)]
        if self.ended:
            out.append({'type': 'end', 'data': self.ended})
        return out


def build_app(args):
    app = FastAPI(title='GARUDA ground back end')
    hub = Hub()
    sc = Scenario.load(os.path.join(SCEN, 'scenario.json'), os.path.join(SCEN, 'site.json'))
    vehicle = Vehicle(args.mavlink)
    brain = MissionBrain(sc, vehicle, hub.publish, os.path.join(WS_ROOT, 'runs'), rover_speed=args.rover_speed)

    @app.on_event('startup')
    async def _start():
        asyncio.ensure_future(brain.run())

    @app.get('/')
    async def root():
        return RedirectResponse('/garuda.html?live=auto')

    @app.get('/garuda.html')
    async def page():
        return FileResponse(WEB, media_type='text/html')

    @app.get('/drone/status')
    async def drone_status():
        return JSONResponse({'state': brain.state, 'mission_time_s': brain.t, 'px4': {k: v for k, v in vehicle.st.items()}})

    @app.get('/events')
    async def events():
        return JSONResponse(list(brain.events.values()))

    @app.get('/hazards')
    async def hazards():
        return JSONResponse([{k: v for k, v in h.items() if not k.startswith('_')} for h in brain.hazards.values()])

    @app.get('/missions')
    async def missions():
        return JSONResponse([{'id': sc.mission['id'], 'name': sc.mission['name'], 'state': brain.state, 'area_ha': sc.area_ha,
                              'lines': len(sc.lines), 'spacing_m': sc.spacing, 'coverage': brain.coverage_pct()}])

    @app.post('/wifi/{state}')
    async def wifi(state: str):
        brain.command({'cmd': 'wifi', 'up': state == 'up'})
        return {'wifi': state}

    @app.websocket('/live')
    async def live(ws: WebSocket):
        await ws.accept()
        q = asyncio.Queue()
        await ws.send_text(json.dumps(hub.snapshot(), separators=(',', ':')))
        hub.clients.add(q)

        async def sender():
            while True:
                first = await q.get()
                batch = [first]
                while not q.empty() and len(batch) < 200:
                    batch.append(q.get_nowait())
                await ws.send_text('[' + ','.join(batch) + ']')

        task = asyncio.ensure_future(sender())
        try:
            while True:
                cmd = json.loads(await ws.receive_text())
                brain.command(cmd)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            hub.clients.discard(q)
            task.cancel()

    return app


def main():
    ap = argparse.ArgumentParser(description='GARUDA ground back end')
    ap.add_argument('--mavlink', default='udpin:0.0.0.0:14540', help='MAVLink connection (PX4 SITL offboard port by default)')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--rover-speed', type=float, default=1.0, help='>1 shortens the rover sequence for demos (1 = guide timings)')
    args = ap.parse_args()
    uvicorn.run(build_app(args), host=args.host, port=args.port, log_level='warning')


if __name__ == '__main__':
    main()
