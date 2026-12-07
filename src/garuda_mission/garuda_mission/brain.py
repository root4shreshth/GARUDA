"""
GARUDA Mission brain (guide Step 32) driving PX4 over MAVLink.

States:  STANDBY -> PREFLIGHT -> TAKEOFF -> GRID <-> {AVOID, INVESTIGATE, ROVER} -> RTL -> LANDED
PX4 flies the uploaded grid mission itself (AUTO.MISSION). The brain pauses it with Reposition
(Hold at a point) to investigate a person at 15 m, to detour around an obstacle, or to hover at 8 m
over a rubble gap for the Scout Rover, then resumes the mission where it left off.

Everything the dashboard shows is emitted as messages in the dashboard's data contract.
"""
import asyncio
import collections
import datetime
import math
import os
import time

import numpy as np

from . import comms
from .perception import Fusion, LidarEmulator, VisionEmulator, ground_temp
from .radar import BreathingDetector, VirtualUWB
from .scenario import dist_poly_edge, dist_polyline, point_in_poly
from .vehicle import AUTO_MISSION, Vehicle

DISPLAY = {'STANDBY': 'STANDBY', 'PREFLIGHT': 'STANDBY', 'TAKEOFF': 'TAKEOFF', 'GRID': 'MISSION', 'AVOID': 'MISSION',
           'INVESTIGATE': 'INVESTIGATE', 'ROVER': 'ROVER DEPLOY', 'RTL': 'RTL', 'LAND': 'LAND', 'LANDED': 'LANDED'}
FLYING = ('TAKEOFF', 'GRID', 'AVOID', 'INVESTIGATE', 'ROVER', 'RTL', 'LAND')


def iso_utc(ts=None):
    return datetime.datetime.fromtimestamp(ts or time.time(), datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


class ScoutRover:
    """Guide Step 31 sequence with the virtual radar. speed > 1 shortens every phase (demo use)."""

    def __init__(self, gap, rubble_top_m=1.5, speed=1.0):
        self.gap, self.speed = gap, speed
        v = gap['victim']
        self.victim = dict(pos=v['pos'], breath_bpm=v.get('breath_bpm', 0), chest_mm=v.get('chest_mm', 4), wall_cm=v.get('wall_cm', 0))
        self.heading = math.atan2(v['pos'][0] - gap['pos'][0], v['pos'][1] - gap['pos'][1])
        self.rubble_top = rubble_top_m
        self.state, self.tether, self.winch, self.tension, self.drive = 'DOCKED', 0.0, 0.0, 0.0, 0.0
        self.radar = VirtualUWB(seed=11)
        self.det = BreathingDetector(fs=self.radar.fs, ranges=self.radar.ranges)
        self.frames, self.result, self.done, self.t, self.phase_t = [], None, False, 0.0, 0.0
        self.disp_bin, self.ph_prev, self.ph_off, self.ph_mean = None, None, 0.0, None
        self.batt = 8.21
        self.scan_s = 20.0

    def start(self, hover_alt):
        self.tether_target = max(1.0, hover_alt - self.rubble_top)
        self.state, self.phase_t, self.done = 'LOWERING', 0.0, False

    def pos(self):
        return (self.gap['pos'][0] + self.drive * math.sin(self.heading), self.gap['pos'][1] + self.drive * math.cos(self.heading))

    def abort(self):
        if self.state not in ('DOCKED',):
            self.state, self.phase_t = 'RETRIEVING', 0.0
            self.drive = 0.0

    def step(self, dt):
        """Advance; returns (events list, radar samples list)."""
        ev, samples = [], []
        if self.state == 'DOCKED':
            self.winch, self.tension = 0.0, 0.0
            return ev, samples
        sp = self.speed
        self.phase_t += dt
        self.t += dt
        if self.state == 'LOWERING':
            self.winch = 0.3 * sp
            self.tether = min(self.tether_target, self.tether + self.winch * dt)
            self.tension = 3.4
            if self.tether >= self.tether_target:
                self.state, self.phase_t, self.tension, self.winch = 'ON GROUND', 0.0, 0.3, 0.0
                ev.append('ground')
        elif self.state == 'ON GROUND':          # drive 1.5 m into the gap at 0.1 m/s, then 2 s settle
            self.drive = min(1.5, self.drive + 0.1 * sp * dt)
            moving = self.drive < 1.5
            samples = self._radar(dt, moving)
            if not moving:
                if not getattr(self, '_settle', None):
                    self._settle = 0.0
                    ev.append('stopped')
                self._settle += dt * sp
                if self._settle >= 2.0:
                    self._settle = None
                    self.state, self.phase_t, self.frames, self.disp_bin = 'SCANNING', 0.0, [], None
                    ev.append('scan')
        elif self.state == 'SCANNING':
            samples = self._radar(dt, False, keep=True)
            if len(self.frames) >= int(self.scan_s * self.radar.fs):
                self.result = self.det.analyse(np.array(self.frames))
                self.state, self.phase_t = 'RETRIEVING', 0.0
                ev.append('result')
        elif self.state == 'RETRIEVING':
            if self.drive > 0:
                self.drive = max(0.0, self.drive - 0.1 * sp * dt)
                self.winch, self.tension = 0.0, 0.3
            else:
                self.winch = -(0.3 if self.tether > 1.0 else 0.15) * sp
                self.tension = 3.6
                self.tether = max(0.0, self.tether + self.winch * dt)
                if self.tether <= 0:
                    self.state, self.winch, self.tension, self.done = 'DOCKED', 0.0, 0.0, True
                    ev.append('docked')
        self.batt = max(7.6, self.batt - 0.0004 * dt)
        return ev, samples

    def _radar(self, dt, moving, keep=False):
        out = []
        self._acc = getattr(self, '_acc', 0.0) + dt * self.speed
        while self._acc >= 1 / self.radar.fs:
            self._acc -= 1 / self.radar.fs
            # the radar has its own frame clock (1 / fs per frame), so a sped-up rover sequence
            # does not slow down the victim's breathing as seen by the radar
            self.radar_t = getattr(self, 'radar_t', 0.0) + 1 / self.radar.fs
            fr = self.radar.frame(self.radar_t, self.pos(), self.heading, self.victim, moving)
            if keep:
                self.frames.append(fr)
                if len(self.frames) % 20 == 0:
                    self.disp_bin = self.det.best_bin(np.array(self.frames))
            b = self.disp_bin if self.disp_bin is not None else int(np.argmax(np.abs(fr)))
            ph = float(np.angle(fr[b]))
            if self.ph_prev is not None:
                d = ph - self.ph_prev
                self.ph_off -= 2 * math.pi * round(d / (2 * math.pi))
            self.ph_prev = ph
            v = ph + self.ph_off
            self.ph_mean = v if self.ph_mean is None else self.ph_mean + (v - self.ph_mean) * 0.02
            out.append(round(v - self.ph_mean, 3))
        return out

    def msg(self):
        r = self.result
        scanning = self.state == 'SCANNING'
        radar = {'state': 'scanning' if scanning else ('settling' if self.state == 'ON GROUND' else ('done' if r else 'idle')),
                 'bin_m': (round(float(self.radar.ranges[self.disp_bin]), 2) if self.disp_bin is not None else None) if (scanning or self.state == 'ON GROUND') else (r['range_m'] if r else None),
                 'bpm': r['bpm'] if r and r['detected'] else None, 'conf': r['conf'] if r and r['detected'] else None,
                 'detected': bool(r and r['detected']), 'scan_s': self.scan_s,
                 'elapsed_s': round(len(self.frames) / self.radar.fs, 1) if scanning else None}
        return {'state': self.state, 'tether_m': round(self.tether, 2), 'winch_mps': round(self.winch, 2),
                'tension_n': round(self.tension, 2), 'batt_v': round(self.batt, 2), 'radar': radar}


class MissionBrain:
    TICK = 0.05

    def __init__(self, sc, vehicle: Vehicle, emit, runs_dir, rover_speed=1.0):
        self.sc, self.v, self.emit_raw, self.runs_dir, self.rover_speed = sc, vehicle, emit, runs_dir, rover_speed
        self.geo = sc.geo
        self.texts = collections.deque(maxlen=50)
        vehicle.on_text = lambda text, sev: self.texts.append((text, sev))
        self.lora = comms.LoRaLink(self._lora_rx)
        self.loop = None
        self.reset(initial=True)

    # ------------------------------------------------------------------ helpers
    def emit(self, typ, data):
        self.emit_raw({'type': typ, 'data': data})

    def log(self, src, msg, level='info'):
        self.emit('log', {'ts_ms': time.time() * 1000, 'src': src, 'msg': msg, 'level': level})

    def mark(self, label, sev):
        self.emit('mark', {'t': round(self.t, 1), 'label': label, 'sev': sev})

    def ll(self, x, y):
        return list(self.geo.ll(x, y))

    def spawn(self, fn, *args):
        """Run a blocking vehicle call off the event loop."""
        return asyncio.ensure_future(asyncio.to_thread(fn, *args))

    def pose(self):
        st = self.v.st
        if st['lat'] is None:
            return None
        x, y = self.geo.xy(st['lat'], st['lon'])
        return (x, y, st['rel_alt'], st['hdg'])

    def amsl(self, rel):
        home = self.v.st['home']
        return (home[2] if home else self.geo.amsl0) + rel

    # ------------------------------------------------------------------ lifecycle
    def reset(self, initial=False):
        sc = self.sc
        self.state, self.t, self.t0, self.sub = 'STANDBY', 0.0, None, {}
        self.ev_seq, self.events, self.hazards = 0, {}, {}
        self.vision, self.lidar, self.fusion = VisionEmulator(sc), LidarEmulator(sc), Fusion()
        self.rover = ScoutRover(sc.gaps[0], speed=self.rover_speed)
        self.pending = collections.deque()
        self.line_cov = [None] * len(sc.lines)
        self.track_t, self.dist_m, self.last_xy = 0.0, 0.0, None
        self.wifi_up, self.wifi_forced, self.syncing = True, None, False
        self.last = collections.defaultdict(float)
        self.sectors = [12.0] * 72
        self.avoid_ready = 0.0
        self.was_airborne, self.ended = False, False
        self.last_seq, self.amps, self.used_mah, self.pct_hist = -1, 0.4, 0.0, collections.deque(maxlen=400)
        self.was_connected = None
        self.store = None
        self.emit('reset', {})
        self.emit_static()
        self.log('MISSION', f'Mission {sc.mission["id"]} loaded · {sc.area_ha:.2f} ha · {len(sc.lines)} lines · spacing {sc.spacing:.1f} m · alt {sc.mission["alt_m"]:.1f} m')
        self.log('MAP', 'Offline layers: H-01 flood extent, H-02 11 kV line')
        self.log('SIM', 'PX4 SITL + Gazebo flight · camera, thermal and LiDAR emulated from the scenario until Stage 3 sensors are on the model')

    def emit_static(self, start_ms=None):
        sc, g = self.sc, self.geo
        o = sc.origin
        self.emit('mission', {
            'id': sc.mission['id'], 'name': sc.mission['name'], 'home': {'lat': o['lat'], 'lon': o['lon'], 'amsl': o['amsl']},
            'launch': self.ll(*sc.launch), 'entry': self.ll(*sc.entry), 'polygon': [self.ll(*p) for p in sc.polygon],
            'lines': [[self.ll(*a), self.ll(*b)] for a, b in sc.lines], 'alt_m': sc.mission['alt_m'], 'spacing_m': round(sc.spacing, 1),
            'footprint_m': round(sc.footprint, 1), 'area_ha': sc.area_ha, 'start_utc_ms': start_ms})
        self.emit('site', {'features': sc.site_features_ll()})
        gap = sc.gaps[0]['pos']
        self.emit('world', {'fire': self.ll(*sc.fire['pos']), 's01': self.ll(*sc.person('S-01')['pos']),
                            's03': self.ll(*sc.person('S-03')['pos']), 'rubble': self.ll(gap[0], gap[1] + 1.5)})
        self.add_hazard({'hazard_id': 'H-01', 'type': 'flood', 'shape': 'polygon', 'coords': [self.ll(*p) for p in sc.flood], 'source': 'offline_map', '_pts': sc.flood})
        self.add_hazard({'hazard_id': 'H-02', 'type': 'powerline', 'shape': 'line', 'coords': [self.ll(*p) for p in sc.powerline], 'source': 'offline_map', 'note': '11 kV', '_pts': sc.powerline})

    def add_hazard(self, h):
        self.hazards[h['hazard_id']] = h
        self.emit('hazard', {k: v for k, v in h.items() if not k.startswith('_')})
        if self.store:
            self.store.hazard(self.sc.mission['id'], {k: v for k, v in h.items() if not k.startswith('_')})

    # ------------------------------------------------------------------ commands from the dashboard
    def command(self, cmd):
        c = cmd.get('cmd')
        if c == 'start':
            self.start()
        elif c == 'reset':
            if self.state in ('STANDBY', 'LANDED') and not self.v.st['armed']:
                self.reset()
            else:
                self.log('GCS', 'Reset ignored while the vehicle is armed', 'warn')
        elif c == 'rtl':
            if self.state in FLYING:
                self.log('PX4', 'Operator RTL · return alt 30.0 m', 'warn')
                self.mark('Operator RTL', 'R')
                if self.rover.state != 'DOCKED':
                    self.log('WINCH', 'Emergency retract SR-1', 'warn')
                    self.rover.abort()
                self.state = 'RTL'
                self.spawn(self.v.rtl)
            else:
                self.log('GCS', 'RTL rejected · vehicle not airborne', 'warn')
        elif c == 'abort':
            if self.state in FLYING:
                self.log('PX4', 'ABORT · land in place', 'error')
                self.mark('ABORT', 'R')
                self.rover.abort()
                self.state = 'LAND'
                self.spawn(self.v.land)
            else:
                self.log('GCS', 'ABORT rejected · vehicle not airborne', 'warn')
        elif c == 'ack':
            e = self.events.get(cmd.get('event_id'))
            if e:
                self.emit('ack', {'event_id': e['event_id'], 'operator': cmd.get('operator', 'operator'), 'ts_ms': time.time() * 1000})
                self.log('OPS', f'{e["event_id"]} acknowledged by {cmd.get("operator", "operator")}', 'ok')
        elif c == 'wifi':
            self.wifi_forced = bool(cmd.get('up'))

    def start(self):
        if self.state == 'LANDED':
            self.reset()
        if self.state != 'STANDBY':
            return
        if not self.v.st['connected']:
            self.log('GCS', 'Start rejected · no MAVLink heartbeat from PX4 (is the simulator running?)', 'error')
            return
        self.state, self.t0 = 'PREFLIGHT', time.monotonic()
        start_ms = time.time() * 1000
        mid = self.sc.mission['id']
        path = os.path.join(self.runs_dir, f'{mid}_{datetime.datetime.now().strftime("%Y%m%d_%H%M%S")}.sqlite')
        self.store = comms.Store(path)
        self.store.mission(mid, self.sc.mission['name'], time.time())
        for h in self.hazards.values():
            self.store.hazard(mid, {k: v for k, v in h.items() if not k.startswith('_')})
        self.emit('mission', {'start_utc_ms': start_ms})
        self.log('MISSION', f'Mission start · records → {path}')
        asyncio.ensure_future(self.preflight())

    async def preflight(self):
        st, sc = self.v.st, self.sc
        for _ in range(100):
            if st['home'] and st['fix'] >= 3:
                break
            await asyncio.sleep(0.2)
        if not st['home']:
            self.log('PX4', 'No home position yet · waiting for GPS', 'error')
            self.state = 'STANDBY'
            return
        alt = sc.mission['alt_m']
        lat, lon = st['lat'], st['lon']
        items = [Vehicle.item_takeoff(lat, lon, alt), Vehicle.item_speed(sc.mission['speed_mps'])]
        self.wp_line = {}
        for k, (a, b) in enumerate(sc.lines):
            for end, p in (('start', a), ('end', b)):
                self.wp_line[len(items)] = (k, end)
                items.append(Vehicle.item_waypoint(*self.geo.ll(*p), alt))
        self.rtl_seq = len(items)
        items.append(Vehicle.item_rtl())
        ok = await asyncio.to_thread(self.v.upload_mission, items)
        if not ok:
            self.log('PX4', 'Mission upload failed', 'error')
            self.state = 'STANDBY'
            return
        self.log('PX4', f'Mission uploaded · {len(items)} items · takeoff {alt:.0f} m · {sc.mission["speed_mps"]:.1f} m/s · RTL')
        res = await asyncio.to_thread(self.v.arm)
        if res != 0:
            self.log('PX4', f'Arming refused (result {res}) · see PX4 messages', 'error')
            self.state = 'STANDBY'
            return
        await asyncio.to_thread(self.v.set_auto, AUTO_MISSION)
        self.state = 'TAKEOFF'
        self.log('PX4', f'Armed · AUTO.MISSION · takeoff to {alt:.1f} m', 'ok')
        self.mark('Takeoff', 'B')

    def resume(self, why):
        self.spawn(self.v.set_auto, AUTO_MISSION)
        self.state, self.sub = 'GRID', {}
        line = self.wp_line.get(self.v.st['mission_seq'], (None,))[0]
        self.log('MISSION', f'{why} · resume grid' + (f' line {line + 1}/{len(self.sc.lines)}' if line is not None else ''))

    # ------------------------------------------------------------------ main loop
    async def run(self):
        self.loop = asyncio.get_running_loop()
        while True:
            await asyncio.sleep(self.TICK)
            try:
                self.tick(self.TICK)
            except Exception as e:  # keep flying the state machine; report the fault
                self.log('BRAIN', f'internal error: {e!r}', 'error')
                await asyncio.sleep(1)

    def tick(self, dt):
        st = self.v.st
        now = time.monotonic()
        if self.t0 and not self.ended:
            self.t = now - self.t0
        while self.texts:
            text, sev = self.texts.popleft()
            self.log('PX4', text, 'error' if sev <= 3 else 'warn' if sev == 4 else 'info')
        if st['connected'] != self.was_connected:
            self.was_connected = st['connected']
            self.log('MAVLINK', f'PX4 connected on {self.v.url} · {st["mode"]}' if st['connected'] else 'No heartbeat from PX4', 'ok' if st['connected'] else 'error')
        pose = self.pose()
        airborne = st['armed'] and st['rel_alt'] > 1.0
        self.was_airborne = self.was_airborne or airborne
        self.px4_transitions(st)
        self.state_machine(dt, st, pose)
        if pose and self.state in FLYING:
            self.coverage(pose)
        if self.every('vision', 0.1) and pose:
            self.perceive(0.1, pose)
        if self.every('lidar', 0.1) and pose:
            self.sectors = self.lidar.scan(pose)
            self.emit('obstacles', {'sectors': self.sectors, 'max_m': 12})
        self.rover_step(dt)
        if self.every('slow', 0.5):
            self.comms_step()
            self.slow_telemetry(st, pose)
        self.status(st, pose)

    def every(self, key, period):
        now = time.monotonic()
        if now - self.last[key] >= period:
            self.last[key] = now
            return True
        return False

    def px4_transitions(self, st):
        mode = st['mode']
        if self.state in FLYING and self.was_airborne and not st['armed'] and st['landed'] in (0, 1):
            self.finish()
            return
        if self.state in ('GRID', 'AVOID', 'INVESTIGATE', 'ROVER', 'TAKEOFF') and mode == 'AUTO.RTL':
            if self.v.st['mission_seq'] == getattr(self, 'rtl_seq', -1):
                self.grid_done()
            else:
                self.log('PX4', 'PX4 switched to Return (failsafe or another ground station)', 'warn')
                self.rover.abort()
                self.state = 'RTL'
        elif self.state in ('GRID', 'AVOID', 'INVESTIGATE', 'ROVER', 'RTL', 'TAKEOFF') and mode == 'AUTO.LAND' and self.state != 'RTL':
            self.state = 'LAND'

    def grid_done(self):
        cov = self.coverage_pct()
        persons = [e for e in self.events.values() if e['type'] == 'person']
        self.log('MISSION', f'Grid coverage {cov:.1f} % · {len(persons)} survivors · {len(self.hazards)} hazards → RTL', 'ok')
        self.log('PX4', 'AUTO.RTL · return alt 30.0 m')
        self.mark('RTL', 'B')
        self.state = 'RTL'

    def finish(self):
        if self.ended:
            return
        self.ended = True
        self.state = 'LANDED'
        self.log('PX4', f'Landed · disarmed · flight {int(self.t // 60)}:{int(self.t % 60):02d} · used {self.used_mah:.0f} mAh', 'ok')
        self.log('MISSION', 'Mission complete · report ready')
        self.mark('Landed', 'N')
        self.emit('end', {'t': round(self.t, 1)})
        if self.store:
            self.store.end_mission(self.sc.mission['id'], {'coverage': self.coverage_pct(), 'events': len(self.events), 'duration_s': self.t})

    # ------------------------------------------------------------------ state machine
    def state_machine(self, dt, st, pose):
        s, sc = self.state, self.sc
        alt = sc.mission['alt_m']
        if s == 'TAKEOFF' and st['rel_alt'] > alt - 1.0:
            self.state = 'GRID'
            self.log('NAV', f'Alt {st["rel_alt"]:.1f} m · grid line 1/{len(sc.lines)} · {sc.mission["speed_mps"]:.1f} m/s')
        if self.state == 'GRID':
            seq = st['mission_seq']
            if seq != self.last_seq:
                if self.last_seq in self.wp_line and self.wp_line[self.last_seq][1] == 'end':
                    k = self.wp_line[self.last_seq][0]
                    if k + 1 < len(sc.lines):
                        self.log('NAV', f'Line {k + 1}/{len(sc.lines)} complete · turn to line {k + 2}/{len(sc.lines)}')
                self.last_seq = seq
            if seq == getattr(self, 'rtl_seq', -1) or st['mode'] == 'AUTO.RTL':
                self.grid_done()
                return
            if pose and time.monotonic() > self.avoid_ready:
                self.check_obstacle(pose)
            if self.state == 'GRID' and self.pending:
                self.handle_detection(self.pending.popleft())
        elif s == 'AVOID':
            tx, ty = self.sub['target']
            if pose and (math.hypot(pose[0] - tx, pose[1] - ty) < 2.0 or time.monotonic() - self.sub['t'] > 15):
                self.avoid_ready = time.monotonic() + 8
                self.resume('Path clear')
        elif s == 'INVESTIGATE':
            self.investigate(st, pose)
        elif s == 'ROVER':
            self.rover_deploy(st, pose)

    def check_obstacle(self, pose):
        # only returns inside the flight corridor matter: ahead of the nose, within 3.5 m of the track.
        # React within 9 m: PX4 needs ~1 s to switch to Hold plus braking distance at 5 m/s.
        best = None
        for i, d in enumerate(self.sectors):
            if d >= 12.0:
                continue
            a = math.radians(i * 5 if i * 5 <= 180 else i * 5 - 360)
            fwd, lat = d * math.cos(a), d * math.sin(a)
            if 0 < fwd < 9.0 and abs(lat) < 3.5 and (best is None or d < best[0]):
                best = (d, i, lat)
        if best is None:
            return
        d, i, lat = best
        rel = lat
        self.log('NAV', f'Obstacle {d:.1f} m, sector {i * 5:03d}°, slowing', 'warn')
        x, y, alt, hdg = pose
        side = 1 if rel > 0 else -1           # obstacle on the right (rel > 0) -> pass on the left (+1)
        h = math.radians(hdg)
        fx, fy = math.sin(h), math.cos(h)
        lx, ly = -fy, fx                      # unit vector to the left of the heading (x east, y north)
        tx, ty = x + fx * 14 + side * lx * 8, y + fy * 14 + side * ly * 8
        self.log('NAV', f'Detour 8.0 m {"left" if side > 0 else "right"} · obstacle above {alt - 1.5:.0f} m (tree canopy)')
        self.mark('Obstacle', 'Y')
        self.state, self.sub = 'AVOID', {'target': (tx, ty), 't': time.monotonic()}
        self.spawn(self.v.reposition, *self.geo.ll(tx, ty), self.amsl(self.sc.mission['alt_m']))

    def investigate(self, st, pose):
        sub, sc = self.sub, self.sc
        ia = sc.mission['investigate_alt_m']
        tx, ty = sub['target']['pos']
        now = time.monotonic()
        if sub['phase'] == 'approach':
            near = pose and math.hypot(pose[0] - tx, pose[1] - ty) < 1.5 and abs(st['rel_alt'] - ia) < 0.8
            if near or now - sub['t'] > 25:
                sub['phase'], sub['t'] = 'observe', now
                self.log('MISSION', f'Hover {st["rel_alt"]:.1f} m over {sub["target"]["key"]} · tiled detection · watching for movement')
        elif sub['phase'] == 'observe' and now - sub['t'] >= 10:
            tg = sub['target']
            ev = self.person_event(tg, 'YELLOW', note='still 10 s · thermal max 34.6 °C' if tg['th_conf'] > 0.3 else 'still 10 s · RGB-led (thermal crossover)')
            self.log('TRIAGE', f'{tg["key"]} {ev["triage"]} · no movement 10 s · body heat present')
            self.mark(tg['key'], ev['triage'][0])
            self.resume('Investigate complete')

    def rover_deploy(self, st, pose):
        sub, sc = self.sub, self.sc
        ha = sc.mission['rover_hover_alt_m']
        gx, gy = sc.gaps[0]['pos']
        now = time.monotonic()
        ph = sub['phase']
        if ph == 'descend':
            near = pose and math.hypot(pose[0] - gx, pose[1] - gy) < 1.0 and abs(st['rel_alt'] - ha) < 0.5
            if near or now - sub['t'] > 35:
                sub['phase'], sub['t'] = 'hold', now
                mn = min(self.sectors)
                self.log('NAV', f'Hover {st["rel_alt"]:.1f} m AGL over gap · LiDAR ' + (f'min {mn:.1f} m' if mn < 12 else 'clear < 12 m'))
        elif ph == 'hold' and now - sub['t'] > 2:
            sub['phase'] = 'rover'
            self.rover.start(ha)
            self.log('WINCH', 'Claw open · lowering SR-1 at 0.30 m/s')
        elif ph == 'rover' and self.rover.done:
            sub['phase'], sub['t'] = 'climb', now
            self.spawn(self.v.reposition, *self.geo.ll(gx, gy), self.amsl(sc.mission['alt_m']))
        elif ph == 'climb' and (st['rel_alt'] > sc.mission['alt_m'] - 1.0 or now - sub['t'] > 25):
            self.resume('Rover recovered')

    # ------------------------------------------------------------------ perception, triage, events
    def perceive(self, dt, pose):
        if self.state not in ('TAKEOFF', 'GRID', 'AVOID', 'INVESTIGATE', 'ROVER'):
            return
        bg = ground_temp(self.t, self.sc.heat)
        contrast, changed = self.fusion.update(bg)
        if changed:
            self.log('FUSION', f'bg {bg:.1f} °C > 33.0 · contrast {contrast:.1f} °C → RGB-led (w_rgb 0.8 / w_th 0.2)', 'warn')
            self.mark('RGB-led', 'Y')
        new, boxes = self.vision.step(dt, pose, bg, self.fusion)
        self.emit('detections', {'cam': 'rgb', 'w': 1280, 'h': 720, 'boxes': boxes['rgb']})
        self.emit('detections', {'cam': 'thermal', 'w': 160, 'h': 120, 'boxes': boxes['thermal']})
        for d in new:
            src = '+'.join(d['sources'])
            self.log('AI', f'{d["cls"]} {d["conf"]:.2f} fused ({src})' if len(d['sources']) > 1 else f'{d["cls"]} {d["conf"]:.2f} rgb · thermal {d["th_conf"]:.2f}')
            if d['cls'] in ('person', 'rubble_gap') and not (d['cls'] == 'person' and d.get('moving')):
                if self.state == 'GRID':
                    self.handle_detection(d)
                else:
                    self.pending.append(d)
            else:
                self.handle_detection(d)

    def handle_detection(self, d):
        sc = self.sc
        if d['cls'] == 'fire':
            f = sc.fire
            eid = self.next_id()
            lat, lon = self.geo.ll(*f['pos'])
            self.add_hazard({'hazard_id': 'H-03', 'type': 'fire', 'shape': 'circle', 'lat': lat, 'lon': lon, 'radius_m': f['radius_m'], 'source': 'detected', 'event_id': eid, '_pts': None, '_xy': f['pos']})
            self.new_event(eid, 'H-03', 'fire', f['pos'], 4.0, d['conf'], d['sources'], 'HAZARD', note=f'hotspot {f["temp_k"] - 273:.0f} °C · zone r {f["radius_m"]:.0f} m', lora=True)
            self.log('MAP', 'Safe route updated (A*) · avoiding H-03 (r 12 m + 4 m margin)')
            self.mark('H-03 Fire', 'H')
        elif d['cls'] == 'debris':
            eid = self.next_id()
            pts = sc.debris
            self.add_hazard({'hazard_id': 'H-04', 'type': 'debris', 'shape': 'line', 'coords': [self.ll(*p) for p in pts], 'source': 'detected', 'event_id': eid, '_pts': pts})
            ln = math.hypot(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
            self.new_event(eid, 'H-04', 'debris', d['pos'], 4.5, d['conf'], d['sources'], 'HAZARD', note=f'Lane B blocked · {ln:.0f} m', lora=False)
            self.log('MAP', 'Safe route updated (A*) · Lane B closed at debris')
            self.mark('H-04 Debris', 'H')
        elif d['cls'] == 'person' and d.get('moving'):
            ev = self.person_event(d, 'GREEN', note='moving / waving')
            self.log('TRIAGE', f'{d["key"]} {ev["triage"]} · movement > 0.3 m between frames (waving)')
            self.mark(d['key'], ev['triage'][0])
        elif d['cls'] == 'person':
            self.state = 'INVESTIGATE'
            self.sub = {'phase': 'approach', 't': time.monotonic(), 'target': d}
            self.log('MISSION', f'INVESTIGATE {d["key"]} · descend to {sc.mission["investigate_alt_m"]:.0f} m')
            self.spawn(self.v.reposition, *self.geo.ll(*d['pos']), self.amsl(sc.mission['investigate_alt_m']))
        elif d['cls'] == 'rubble_gap':
            gx, gy = sc.gaps[0]['pos']
            self.state = 'ROVER'
            self.sub = {'phase': 'descend', 't': time.monotonic()}
            self.log('AI', 'rubble_gap · no visible person · collapsed structure')
            self.log('MISSION', f'ROVER DEPLOY at {self.geo.ll(gx, gy)[0]:.5f} N, {self.geo.ll(gx, gy)[1]:.5f} E · descend to {sc.mission["rover_hover_alt_m"]:.1f} m', 'warn')
            self.mark('Rover deploy', 'B')
            self.spawn(self.v.reposition, *self.geo.ll(gx, gy), self.amsl(sc.mission['rover_hover_alt_m']))

    def next_id(self):
        self.ev_seq += 1
        return f'G-{self.ev_seq:04d}'

    def nearby(self, x, y):
        out = []
        for h in self.hazards.values():
            if h['shape'] == 'circle':
                cx, cy = h['_xy']
                d = max(0.0, math.hypot(x - cx, y - cy) - h['radius_m'])
            elif h['shape'] == 'polygon':
                d = 0.0 if point_in_poly(x, y, h['_pts']) else dist_poly_edge(x, y, h['_pts'])
            else:
                d = dist_polyline(x, y, h['_pts'])
            if d <= 60:
                out.append({'type': h['type'], 'hazard_id': h['hazard_id'], 'dist_m': round(d)})
        return sorted(out, key=lambda n: n['dist_m'])

    def person_event(self, d, triage, note, sources=None, conf=None, pos=None, err=3.5, label=None):
        pos = pos or d['pos']
        near = self.nearby(*pos)
        order = ['GREEN', 'YELLOW', 'RED']
        if any(n['dist_m'] < 30 for n in near) and triage != 'RED':   # guide: hazard within 30 m raises one level
            triage = order[order.index(triage) + 1]
        eid = self.next_id()
        return self.new_event(eid, label or d['key'], 'person', pos, err, conf if conf is not None else d['conf'],
                              sources or d['sources'], triage, note=note, near=near, lora=triage != 'GREEN')

    def new_event(self, eid, label, typ, pos, err, conf, sources, triage, note='', near=None, lora=False):
        lat, lon = self.geo.ll(*pos)
        via = 'LoRa' if lora else ('Wi-Fi' if self.wifi_up else 'SiK')
        e = {'event_id': eid, 'label': label, 'type': typ, 'time_utc': iso_utc(), 'ts_ms': time.time() * 1000, 'mission_t': round(self.t, 1),
             'lat': round(lat, 6), 'lon': round(lon, 6), 'error_m': err, 'confidence': round(conf, 2), 'sources': sources, 'triage': triage,
             'nearby_hazards': near if near is not None else [], 'snapshot': f'img/{eid}_rgb.jpg', 'thermal': f'img/{eid}_th.png',
             'mission_id': self.sc.mission['id'], 'via': via, 'snap': 'synced' if self.wifi_up else 'queued', 'note': note}
        self.events[eid] = e
        self.emit('event', e)
        if self.store:
            self.store.event(e)
            if not self.wifi_up:
                self.store.enqueue('snapshot', eid + '_rgb', 182_000)
                self.store.enqueue('snapshot', eid + '_th', 21_000)
                self.log('COMMS', f'snapshot {eid} queued · store-and-forward queue: {self.store.pending()[0]}', 'warn')
        if lora:
            pkt = comms.encode(typ, self.ev_seq, lat, lon, conf, triage, err, max(0, self.v.st['pct']), 7)
            self.lora.send(pkt, (eid, label, triage))
        elif typ == 'person':
            self.log(via.replace('Wi-Fi', 'COMMS'), f'{eid} ({label}) sent via {via} (GREEN · not on LoRa)')
        return e

    def _lora_rx(self, d, latency, tag):
        """Ground-side LoRa receiver thread: decoded packet arrived."""
        if tag is None:
            return
        eid, label, tri = tag
        msg = f'RX {eid} ({label} {tri}) 24 B · CRC {"ok" if d["crc_ok"] else "FAIL"} · {latency:.2f} s'
        payload = {'type': 'log', 'data': {'ts_ms': time.time() * 1000, 'src': 'LoRa', 'msg': msg, 'level': 'ok' if d['crc_ok'] else 'error'}}
        if self.loop:
            self.loop.call_soon_threadsafe(self.emit_raw, payload)

    # ------------------------------------------------------------------ rover
    def rover_step(self, dt):
        before = self.rover.state
        events, samples = self.rover.step(dt)
        r = self.rover
        for e in events:
            if e == 'ground':
                self.log('ROVER', f'On ground · tether {r.tether:.1f} m · tension slack 0.3 N')
                self.log('ROVER', 'Drive 1.5 m into gap at 0.1 m/s')
                self.emit('radar_clear', {})
            elif e == 'stopped':
                self.log('ROVER', 'Stopped · settling 2 s before static scan')
            elif e == 'scan':
                self.log('RADAR', f'Static scan started · X4M200 · {r.scan_s:.0f} s')
            elif e == 'result':
                res = r.result
                if res['detected']:
                    self.log('RADAR', f'Breathing detected · {res["bpm"]:.0f} bpm · confidence {res["conf"]:.2f} · range {res["range_m"]:.1f} m · peak/median {res["ratio"]:.0f}', 'error')
                    rx, ry = r.pos()
                    est = (rx + res['range_m'] * math.sin(r.heading), ry + res['range_m'] * math.cos(r.heading))
                    vid = self.sc.gaps[0]['victim']['id']
                    ev = self.person_event({'key': vid, 'pos': est}, 'RED', note=f'breathing detected under rubble · {res["bpm"]:.0f} bpm',
                                           sources=['uwb'], conf=res['conf'], pos=est, err=2.5, label=vid)
                    self.log('TRIAGE', f'{vid} RED · breathing detected, not visible', 'error')
                    self.mark(vid, 'R')
                else:
                    self.log('RADAR', f'No breathing rhythm · NOT CONFIRMED (never "no survivor") · peak/median {res["ratio"]:.0f}', 'warn')
                self.log('WINCH', 'Scan complete · drive back · retrieving SR-1')
            elif e == 'docked':
                self.log('ROVER', 'Docked · claw locked', 'ok')
        if samples:
            self.emit('radar', {'fs': r.radar.fs, 'samples': samples})
        if r.state != 'DOCKED' or before != 'DOCKED' or self.every('rover', 1.0):
            if self.every('rovermsg', 0.1) or before != r.state:
                self.emit('rover', r.msg())

    # ------------------------------------------------------------------ coverage
    def coverage(self, pose):
        x, y, alt, _ = pose
        if self.last_xy:
            self.dist_m += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        if self.state in ('GRID', 'AVOID', 'INVESTIGATE', 'ROVER'):
            for k, (a, b) in enumerate(self.sc.lines):
                L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
                tt = ((x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1])) / L2
                if -0.02 <= tt <= 1.02 and abs((b[0] - a[0]) * (a[1] - y) - (a[0] - x) * (b[1] - a[1])) / math.sqrt(L2) <= 3.5:
                    tt = min(1.0, max(0.0, tt))
                    c = self.line_cov[k] or [1.0, 0.0]
                    self.line_cov[k] = [min(c[0], tt), max(c[1], tt)]
        if self.store and time.monotonic() - self.track_t > 1.0:
            self.track_t = time.monotonic()
            st = self.v.st
            self.store.track(self.sc.mission['id'], self.t, st['lat'], st['lon'], st['rel_alt'])

    def coverage_pct(self):
        tot = cov = 0.0
        for k, (a, b) in enumerate(self.sc.lines):
            ln = math.hypot(b[0] - a[0], b[1] - a[1])
            tot += ln
            c = self.line_cov[k]
            if c and c[1] > c[0]:
                cov += (c[1] - c[0]) * ln
        return 100.0 * cov / tot if tot else 0.0

    # ------------------------------------------------------------------ comms drill
    def comms_step(self):
        cfg = self.sc.comms
        drill = self.t0 is not None and cfg['wifi_drill_start_s'] <= self.t < cfg['wifi_drill_start_s'] + cfg['wifi_drill_duration_s']
        up = (not drill) if self.wifi_forced is None else self.wifi_forced
        if up != self.wifi_up:
            self.wifi_up = up
            if not up:
                if self.store:
                    self.store.enqueue('telemetry', 'track', 12_000)
                n = self.store.pending()[0] if self.store else 0
                self.log('COMMS', f'Wi-Fi/5G lost – store-and-forward queue: {n}', 'error')
                self.log('COMMS', 'LoRa + SiK active · RED/YELLOW alerts continue over LoRa')
                self.mark('Wi-Fi lost', 'R')
            else:
                n = self.store.pending()[0] if self.store else 0
                self.log('COMMS', f'Wi-Fi/5G restored – syncing queue: {n} items (oldest first)', 'ok')
                self.mark('Wi-Fi back', 'G')
                self.syncing = True
                for e in self.events.values():
                    if e['snap'] == 'queued':
                        e['snap'] = 'synced'
                        self.emit('event', {'event_id': e['event_id'], 'snap': 'synced'})
        if self.store and not self.wifi_up and self.state in FLYING and self.every('trackchunk', 10.0):
            self.store.enqueue('telemetry', 'track', 12_000)
            self.log('COMMS', f'store-and-forward queue: {self.store.pending()[0]} (track + telemetry chunk)')
        if self.store and self.syncing:
            sent, nbytes = self.store.drain(2)
            self.synced_bytes = getattr(self, 'synced_bytes', 0) + nbytes
            if self.store.pending()[0] == 0:
                self.syncing = False
                self.log('COMMS', f'Sync complete · queue: 0 · {self.synced_bytes / 1e6:.1f} MB uploaded', 'ok')
                self.synced_bytes = 0

    # ------------------------------------------------------------------ telemetry out
    def status(self, st, pose):
        if st['lat'] is None:
            return
        x, y = (pose[0], pose[1]) if pose else (0, 0)
        lx, ly = self.sc.launch
        self.emit('status', {
            'mission_time_s': round(self.t, 2), 'mode': DISPLAY[self.state], 'px4_mode': st['mode'], 'armed': st['armed'],
            'lat': st['lat'], 'lon': st['lon'], 'alt_agl': max(0.0, st['rel_alt']), 'alt_amsl': st['amsl'],
            'gs': math.hypot(st['vx'], st['vy']), 'vs': -st['vz'], 'hdg': st['hdg'], 'dist_home': math.hypot(x - lx, y - ly),
            'gps': {'fix': 'RTK' if st['fix'] >= 6 else '3D' if st['fix'] >= 3 else 'NO FIX', 'sats': st['sats'], 'hdop': round(st['hdop'], 2)}})

    def slow_telemetry(self, st, pose):
        t = self.t
        airborne = st['armed'] and st['rel_alt'] > 0.5
        # battery: PX4 SITL gives voltage and %, but no current -> estimate from the % slope (10 Ah pack)
        now = time.monotonic()
        if st['pct'] >= 0:
            self.pct_hist.append((now, st['pct']))
        a = st['a']
        if a < 0:
            if st['armed'] and len(self.pct_hist) > 60 and self.pct_hist[0][1] > st['pct']:
                (t0, p0), (t1, p1) = self.pct_hist[0], self.pct_hist[-1]
                a = (p0 - p1) / (t1 - t0) * 360.0 if t1 > t0 else 33.0
            else:
                a = 33.0 if airborne else (3.2 if st['armed'] else 0.4)
        self.amps = self.amps + (a - self.amps) * 0.2
        if st['armed']:
            self.used_mah += self.amps * 0.5 / 3.6
        pct = st['pct'] if st['pct'] >= 0 else 100
        self.emit('battery', {'v': st['v'], 'pct': pct, 'a': self.amps, 'cell_min': st['v'] / 6 - 0.012,
                              'remaining_s': max(0.0, (pct - 20) / 100 * 36000 / max(self.amps, 1)) if airborne else None, 'used_mah': self.used_mah})
        n = lambda k: 0.5 * math.sin(t * 0.37 + k) + 0.3 * math.sin(t * 1.3 + 2 * k)
        warm = 1 - math.exp(-t / 140)
        flying = self.state in FLYING
        self.emit('compute', {
            'vision': {'cpu': round(63 + 6 * n(1) if flying else 19), 'temp': round(56 + 10 * warm + n(2) if flying else 52, 1), 'fps': round(23 + n(3)) if flying else 0},
            'nav': {'cpu': round(44 + 5 * n(4) + (14 if self.state == 'AVOID' else 0) if flying else 22), 'temp': round(57 + 6 * warm + n(5) if flying else 51, 1)},
            'mission': {'cpu': round(24 + 4 * n(6) + (15 if self.state == 'ROVER' else 0) if flying else 9), 'temp': round(55 + 4 * warm + n(7) if flying else 49, 1)}})
        stby = not airborne or st['rel_alt'] > 15
        self.emit('sensors', {'rgb': {'st': 'ok', 'rate': '30 fps'}, 'thermal': {'st': 'ok', 'rate': '8.7 Hz'}, 'depth': {'st': 'ok', 'rate': '15 fps'},
                              'lidar': {'st': 'ok', 'rate': '10 Hz'}, 'range': {'st': 'ok', 'rate': f'{max(0.1, st["rel_alt"]):.1f} m'},
                              'flow': {'st': 'stby' if stby else 'ok', 'rate': 'STBY' if stby else 'q 172'}})
        bg = ground_temp(t, self.sc.heat)
        contrast = max(0.5, 6.1 - (bg - 31.2) * 0.9)
        w = self.fusion.weights
        self.emit('fusion', {'mode': self.fusion.mode, 'bg_c': bg, 'contrast_c': contrast, 'w_rgb': w[0], 'w_th': w[1]})
        x, y = (pose[0], pose[1]) if pose else self.sc.launch
        dh = math.hypot(x - self.sc.launch[0], y - self.sc.launch[1]) + 5
        sik = {'st': 'ok' if st['connected'] else 'off', 'rssi': round(-55 - 20 * math.log10(dh / 5) + 1.5 * math.sin(t * 0.7)) if st['connected'] else None}
        lora = {'st': 'ok', 'rssi': round(-63 - 20 * math.log10(dh / 5) + 1.2 * math.sin(t * 0.5)), 'snr': 7}
        wifi = {'st': 'ok', 'rssi': round(-57 - 0.06 * dh + 2 * math.sin(t * 0.3))} if self.wifi_up else {'st': 'off', 'rssi': None}
        self.emit('links', {'sik': sik, 'lora': lora, 'wifi': wifi, 'queue': self.store.pending()[0] if self.store else 0})
        line = 0
        seq = st['mission_seq']
        if hasattr(self, 'wp_line') and self.state in FLYING + ('LANDED',):
            done = [k for s, (k, end) in self.wp_line.items() if s <= seq]
            line = (max(done) + 1) if done else 0
            if seq >= getattr(self, 'rtl_seq', 1e9):
                line = len(self.sc.lines)
        cov = self.coverage_pct()
        self.emit('progress', {'coverage': cov, 'line': line, 'lines': len(self.sc.lines), 'covered_ha': cov / 100 * self.sc.area_ha, 'dist_m': self.dist_m})
