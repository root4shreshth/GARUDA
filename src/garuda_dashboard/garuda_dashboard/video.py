"""
Drone camera streams from Gazebo (Stage 3 sensors) for the command center.

Subscribes to the GARUDA camera topics over gz-transport and serves each as MJPEG:
    /video/rgb.mjpg      downward survey camera (Camera Module 3, 66 deg)
    /video/fpv.mjpg      forward pilot view (OAK-D Lite colour, tilted 15 deg down)
    /video/thermal.mjpg  thermal camera (160x120, real temperatures, AGC like the Lepton)
On the real drone the same endpoints would be fed by the Vision Pi's encoder instead.
"""
import io
import threading
import time

import numpy as np
from PIL import Image

STREAMS = {'rgb': '/garuda/rgb', 'fpv': '/garuda/fpv', 'thermal': '/garuda/thermal'}


class GzVideo:
    def __init__(self, on_first_frame=None, on_thermal_stats=None, max_fps=10.0, quality=72):
        self.max_fps, self.quality = max_fps, quality
        self.on_first_frame, self.on_thermal_stats = on_first_frame, on_thermal_stats
        self.frames = {k: (0, None) for k in STREAMS}       # name -> (sequence, jpeg bytes)
        self._last = {k: 0.0 for k in STREAMS}
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(3)
        self.available = False
        try:
            from gz.transport13 import Node
            from gz.msgs10.image_pb2 import Image as GzImage
        except Exception as e:                               # no Gazebo bindings: dashboard keeps its drawn views
            self.error = f'gz-transport Python bindings not available ({e})'
            return
        self.node = Node()
        for name, topic in STREAMS.items():
            self.node.subscribe(GzImage, topic, self._callback(name))
        self.available, self.error = True, None

    def _callback(self, name):
        def cb(msg):
            now = time.monotonic()
            if now - self._last[name] < 1.0 / self.max_fps:
                return
            self._last[name] = now
            try:
                jpeg = self._encode(name, msg)
            except Exception:
                return
            with self.lock:
                seq = self.frames[name][0] + 1
                self.frames[name] = (seq, jpeg)
            if seq == 1 and self.on_first_frame:
                self.on_first_frame(name)
        return cb

    def _encode(self, name, msg):
        w, h = msg.width, msg.height
        if name == 'thermal':
            # L16: kelvin / 0.01. Add Lepton-like noise, then percentile AGC to 8-bit grey (the dashboard
            # colours it with the ironbow palette).
            t = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w).astype(np.float32) * 0.01 - 273.15
            t = t + self.rng.normal(0, 0.12, t.shape).astype(np.float32)
            lo, hi = np.percentile(t, 1), np.percentile(t, 99.7)
            if hi - lo < 3.0:
                mid = (hi + lo) / 2
                lo, hi = mid - 1.5, mid + 1.5
            if self.on_thermal_stats:
                self.on_thermal_stats({'min_c': float(lo), 'max_c': float(t.max()), 'spot_c': float(t[h // 2, w // 2]), 'bg_c': float(np.median(t))})
            img = Image.fromarray(np.clip((t - lo) / (hi - lo) * 255, 0, 255).astype(np.uint8), 'L')
        else:
            img = Image.frombytes('RGB', (w, h), bytes(msg.data))
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=self.quality)
        return buf.getvalue()

    def latest(self, name):
        with self.lock:
            return self.frames.get(name, (0, None))
