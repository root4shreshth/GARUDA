"""
Offline-first comms (guide §14 and Step 33).

LoRa    RED / YELLOW alerts and hazards as the real 24-byte packet with CRC-16, sent over UDP to stand
        in for the 433 MHz radio. A receiver thread on the ground side decodes and checks the CRC.
Wi-Fi   the snapshot / database link. A drill switches it off and on; while it is down every record
        waits in the SQLite sync_queue and is uploaded oldest-first when it returns.
Store   SQLite file per mission (tables missions, events, hazard_zones, track, sync_queue).
"""
import json
import os
import socket
import sqlite3
import struct
import threading
import time

PKT = struct.Struct('<BBHiiBBIBBHH')        # 24 bytes, guide §14.2
assert PKT.size == 24
TYPES = {'person': 1, 'fire': 2, 'flood': 3, 'debris': 4, 'heartbeat': 9}
TRIAGE = {'GREEN': 0, 'YELLOW': 1, 'RED': 2, 'HAZARD': 3}


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(ev_type, event_no, lat, lon, conf, triage, error_m, battery_pct, mission_no):
    body = PKT.pack(1, TYPES.get(ev_type, 0), event_no & 0xFFFF, int(round(lat * 1e7)), int(round(lon * 1e7)),
                    int(round(conf * 100)), TRIAGE.get(triage, 3), int(time.time()), min(255, int(round(error_m))),
                    max(0, min(100, int(battery_pct))), mission_no & 0xFFFF, 0)
    crc = crc16_ccitt(body[:22])
    return body[:22] + struct.pack('<H', crc)


def decode(pkt):
    f = PKT.unpack(pkt)
    ok = crc16_ccitt(pkt[:22]) == f[11]
    return {'version': f[0], 'type': f[1], 'event_no': f[2], 'lat': f[3] / 1e7, 'lon': f[4] / 1e7, 'conf': f[5] / 100,
            'triage': f[6], 'time': f[7], 'error_m': f[8], 'battery': f[9], 'mission_no': f[10], 'crc_ok': ok}


class LoRaLink:
    """UDP stand-in for the SX1278 pair. airtime_s approximates SF9 / 125 kHz for 24 bytes."""

    def __init__(self, on_rx, port=47433, airtime_s=0.21):
        self.on_rx, self.port, self.airtime = on_rx, port, airtime_s
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(('127.0.0.1', port))
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sent = {}
        threading.Thread(target=self._rx_loop, daemon=True, name='lora-rx').start()

    def send(self, pkt, tag):
        self.sent[struct.unpack_from('<H', pkt, 2)[0]] = (time.time(), tag)
        threading.Timer(self.airtime, lambda: self.tx.sendto(pkt, ('127.0.0.1', self.port))).start()

    def _rx_loop(self):
        while True:
            data, _ = self.rx.recvfrom(64)
            if len(data) != 24:
                continue
            d = decode(data)
            t0, tag = self.sent.pop(d['event_no'], (time.time(), None))
            self.on_rx(d, time.time() - t0, tag)


class Store:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.lock = threading.Lock()
        with self.lock:
            self.db.executescript('''
              CREATE TABLE IF NOT EXISTS missions(id TEXT PRIMARY KEY, name TEXT, start_utc REAL, end_utc REAL, summary TEXT);
              CREATE TABLE IF NOT EXISTS events(event_id TEXT PRIMARY KEY, mission_id TEXT, type TEXT, label TEXT, time_utc TEXT,
                  lat REAL, lon REAL, error_m REAL, confidence REAL, sources TEXT, triage TEXT, nearby_hazards TEXT, snapshot TEXT, json TEXT);
              CREATE TABLE IF NOT EXISTS hazard_zones(hazard_id TEXT PRIMARY KEY, mission_id TEXT, type TEXT, shape TEXT, json TEXT);
              CREATE TABLE IF NOT EXISTS track(mission_id TEXT, t REAL, lat REAL, lon REAL, alt REAL);
              CREATE TABLE IF NOT EXISTS sync_queue(id INTEGER PRIMARY KEY AUTOINCREMENT, kind TEXT, ref TEXT, bytes INTEGER, created REAL, sent REAL);
            ''')

    def exec(self, sql, args=()):
        with self.lock:
            self.db.execute(sql, args)
            self.db.commit()

    def mission(self, mid, name, start):
        self.exec('INSERT OR REPLACE INTO missions(id, name, start_utc) VALUES (?,?,?)', (mid, name, start))

    def end_mission(self, mid, summary):
        self.exec('UPDATE missions SET end_utc=?, summary=? WHERE id=?', (time.time(), json.dumps(summary), mid))

    def event(self, e):
        self.exec('INSERT OR REPLACE INTO events VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?)',
                  (e['event_id'], e['mission_id'], e['type'], e.get('label'), e['time_utc'], e['lat'], e['lon'], e['error_m'],
                   e['confidence'], ','.join(e['sources']), e['triage'], json.dumps(e.get('nearby_hazards', [])), e.get('snapshot'), json.dumps(e)))

    def hazard(self, mid, h):
        self.exec('INSERT OR REPLACE INTO hazard_zones VALUES (?,?,?,?,?)', (h['hazard_id'], mid, h['type'], h['shape'], json.dumps(h)))

    def track(self, mid, t, lat, lon, alt):
        self.exec('INSERT INTO track VALUES (?,?,?,?,?)', (mid, t, lat, lon, alt))

    def enqueue(self, kind, ref, nbytes):
        self.exec('INSERT INTO sync_queue(kind, ref, bytes, created) VALUES (?,?,?,?)', (kind, ref, nbytes, time.time()))

    def pending(self):
        with self.lock:
            return self.db.execute('SELECT COUNT(*), COALESCE(SUM(bytes),0) FROM sync_queue WHERE sent IS NULL').fetchone()

    def drain(self, n):
        """Upload up to n queued items, oldest first. Returns (items, bytes) sent."""
        with self.lock:
            rows = self.db.execute('SELECT id, bytes FROM sync_queue WHERE sent IS NULL ORDER BY id LIMIT ?', (n,)).fetchall()
            now = time.time()
            for r in rows:
                self.db.execute('UPDATE sync_queue SET sent=? WHERE id=?', (now, r[0]))
            self.db.commit()
        return len(rows), sum(r[1] for r in rows)
