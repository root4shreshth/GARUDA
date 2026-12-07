"""
MAVLink link to PX4 (SITL over UDP now; the SiK 433 MHz radio on the real drone).

The back end connects as a ground station (MAV_TYPE_GCS) and sends a heartbeat every second,
so PX4's data-link-loss failsafe (GARUDA airframe: NAV_DLL_ACT 2 -> Return) protects the flight
if this program stops.
"""
import collections
import math
import threading
import time

from pymavlink import mavutil

mav = mavutil.mavlink

PX4_MAIN = {1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 4: 'AUTO', 5: 'ACRO', 6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'}
PX4_AUTO = {1: 'READY', 2: 'TAKEOFF', 3: 'LOITER', 4: 'MISSION', 5: 'RTL', 6: 'LAND', 8: 'FOLLOW', 9: 'PRECLAND'}
AUTO_LOITER, AUTO_MISSION = 3, 4


def px4_mode_name(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = PX4_MAIN.get(main, f'MODE{main}')
    if main == 4:
        name += '.' + PX4_AUTO.get(sub, str(sub))
    return name


class Vehicle:
    def __init__(self, url='udpin:0.0.0.0:14540', on_text=None):
        self.url = url
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.on_text = on_text
        self.slock = threading.Lock()
        self.target = (1, 1)
        self.st = {
            'connected': False, 'last_hb': 0.0, 'armed': False, 'custom_mode': 0, 'mode': '—',
            'lat': None, 'lon': None, 'rel_alt': 0.0, 'amsl': 0.0, 'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 'hdg': 0.0,
            'fix': 0, 'sats': 0, 'hdop': 0.0, 'v': 0.0, 'a': -1.0, 'pct': -1, 'landed': 0,
            'home': None, 'mission_seq': -1, 'reached': -1,
        }
        self._acks = {}
        self._upload = None
        self._streams_ok = False
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True, name='mavlink')
        self.thread.start()

    # ------------------------------------------------------------------ receive loop
    def _send(self, fn, *args):
        with self.slock:
            fn(*args)

    def _run(self):
        last_hb = last_req = 0.0
        while not self._stop:
            now = time.time()
            if now - last_hb >= 1.0:
                self._send(self.m.mav.heartbeat_send, mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
                last_hb = now
            if self.st['connected'] and now - last_req > 3.0 and (not self._streams_ok or self.st['home'] is None):
                self._request_streams()
                last_req = now
            # link is lost only when nothing at all has arrived for 5 s: when Gazebo runs slower than
            # real time (heavy GUI), PX4's 1 Hz heartbeat can be 2–4 s apart in wall-clock time
            if self.st['connected'] and now - self.st.get('last_rx', 0.0) > 5.0:
                self.st['connected'] = False
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.05)
            except Exception:
                msg = None
            if msg is not None:
                self._handle(msg)

    def _request_streams(self):
        for mid, hz in [(33, 20), (24, 2), (1, 2), (147, 2), (245, 2), (42, 2), (74, 5), (242, 1)]:
            self.command_long(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz, wait=False)
        self.command_long(mav.MAV_CMD_REQUEST_MESSAGE, 242, wait=False)
        self._streams_ok = True

    def _handle(self, msg):
        t = msg.get_type()
        st = self.st
        if t == 'BAD_DATA':
            return
        src = msg.get_srcSystem()
        if src == self.target[0] or t == 'HEARTBEAT':
            st['last_rx'] = time.time() if src != 255 else st.get('last_rx', 0.0)
        if t == 'HEARTBEAT':
            if msg.type == mav.MAV_TYPE_GCS or msg.autopilot == mav.MAV_AUTOPILOT_INVALID:
                return
            if msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
                return                      # camera / gimbal / other PX4 components: not the flight state
            self.target = (src, msg.get_srcComponent())
            st['last_rx'] = time.time()
            st['connected'] = True
            st['last_hb'] = time.time()
            st['armed'] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            st['custom_mode'] = msg.custom_mode
            st['mode'] = px4_mode_name(msg.custom_mode)
        elif src != self.target[0]:
            return
        elif t == 'GLOBAL_POSITION_INT':
            st.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7, rel_alt=msg.relative_alt / 1000.0, amsl=msg.alt / 1000.0,
                      vx=msg.vx / 100.0, vy=msg.vy / 100.0, vz=msg.vz / 100.0)
            if msg.hdg != 65535:
                st['hdg'] = msg.hdg / 100.0
        elif t == 'GPS_RAW_INT':
            st.update(fix=msg.fix_type, sats=msg.satellites_visible, hdop=(msg.eph / 100.0 if msg.eph != 65535 else 0.0))
        elif t == 'SYS_STATUS':
            st.update(v=msg.voltage_battery / 1000.0, a=(msg.current_battery / 100.0 if msg.current_battery >= 0 else -1.0), pct=msg.battery_remaining)
        elif t == 'EXTENDED_SYS_STATE':
            st['landed'] = msg.landed_state
        elif t == 'HOME_POSITION':
            st['home'] = (msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1000.0)
        elif t == 'MISSION_CURRENT':
            st['mission_seq'] = msg.seq
        elif t == 'MISSION_ITEM_REACHED':
            st['reached'] = msg.seq
        elif t == 'STATUSTEXT':
            # PX4 splits long texts into 50-byte chunks that share an id; join them before reporting
            text = msg.text.rstrip('\x00')
            sid = getattr(msg, 'id', 0)
            if sid:
                self._chunks = getattr(self, '_chunks', {})
                text = self._chunks.pop(sid, '') + text
                if len(msg.text.rstrip('\x00')) >= 50:
                    self._chunks[sid] = text
                    return
            if self.on_text and text.strip():
                self.on_text(text.strip(), msg.severity)
        elif t == 'COMMAND_ACK':
            ev = self._acks.get(msg.command)
            if ev:
                ev[1] = msg.result
                ev[0].set()
        elif t in ('MISSION_REQUEST_INT', 'MISSION_REQUEST') and self._upload:
            items = self._upload['items']
            if msg.seq < len(items):
                self._send_item(msg.seq, items[msg.seq])
        elif t == 'MISSION_ACK' and self._upload:
            self._upload['result'] = msg.type
            self._upload['done'].set()

    # ------------------------------------------------------------------ commands
    def command_long(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, wait=True, timeout=3.0):
        ev = [threading.Event(), None]
        if wait:
            self._acks[cmd] = ev
        self._send(self.m.mav.command_long_send, self.target[0], self.target[1], cmd, 0, p1, p2, p3, p4, p5, p6, p7)
        if not wait:
            return None
        ev[0].wait(timeout)
        self._acks.pop(cmd, None)
        return ev[1]

    def command_int(self, cmd, frame, p1=0, p2=0, p3=0, p4=0, x=0, y=0, z=0, wait=True, timeout=3.0):
        ev = [threading.Event(), None]
        if wait:
            self._acks[cmd] = ev
        self._send(self.m.mav.command_int_send, self.target[0], self.target[1], frame, cmd, 0, 0, p1, p2, p3, p4, x, y, z)
        if not wait:
            return None
        ev[0].wait(timeout)
        self._acks.pop(cmd, None)
        return ev[1]

    def arm(self):
        return self.command_long(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def set_auto(self, sub):
        return self.command_long(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, sub)

    def reposition(self, lat, lon, amsl):
        """Fly to a point and hold there (PX4 switches to Hold). Altitude is AMSL."""
        return self.command_int(mav.MAV_CMD_DO_REPOSITION, mav.MAV_FRAME_GLOBAL_INT, -1, 1, 0, math.nan,
                                int(lat * 1e7), int(lon * 1e7), amsl)

    def rtl(self):
        return self.command_long(mav.MAV_CMD_NAV_RETURN_TO_LAUNCH)

    def land(self):
        return self.command_long(mav.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)

    # ------------------------------------------------------------------ mission upload
    def _send_item(self, seq, it):
        self._send(self.m.mav.mission_item_int_send, self.target[0], self.target[1], seq, it['frame'], it['cmd'],
                   1 if seq == 0 else 0, 1, it.get('p1', 0), it.get('p2', 0), it.get('p3', 0), it.get('p4', 0),
                   int(it.get('lat', 0) * 1e7), int(it.get('lon', 0) * 1e7), float(it.get('alt', 0)), mav.MAV_MISSION_TYPE_MISSION)

    def upload_mission(self, items, timeout=15.0):
        """items: dicts with cmd, frame, p1..p4, lat, lon, alt. Returns True when PX4 accepts."""
        for attempt in range(3):
            self._upload = {'items': items, 'done': threading.Event(), 'result': None}
            self._send(self.m.mav.mission_count_send, self.target[0], self.target[1], len(items), mav.MAV_MISSION_TYPE_MISSION)
            ok = self._upload['done'].wait(timeout)
            res = self._upload['result']
            self._upload = None
            if ok and res == mav.MAV_MISSION_ACCEPTED:
                return True
        return False

    @staticmethod
    def item_takeoff(lat, lon, alt):
        return {'cmd': mav.MAV_CMD_NAV_TAKEOFF, 'frame': mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 'p4': math.nan, 'lat': lat, 'lon': lon, 'alt': alt}

    @staticmethod
    def item_speed(mps):
        return {'cmd': mav.MAV_CMD_DO_CHANGE_SPEED, 'frame': mav.MAV_FRAME_MISSION, 'p1': 1, 'p2': mps, 'p3': -1}

    @staticmethod
    def item_waypoint(lat, lon, alt, accept_m=2.0):
        return {'cmd': mav.MAV_CMD_NAV_WAYPOINT, 'frame': mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 'p2': accept_m, 'p4': math.nan, 'lat': lat, 'lon': lon, 'alt': alt}

    @staticmethod
    def item_rtl():
        return {'cmd': mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 'frame': mav.MAV_FRAME_MISSION}

    def close(self):
        self._stop = True
