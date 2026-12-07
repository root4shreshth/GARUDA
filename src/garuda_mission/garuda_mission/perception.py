"""
Perception stand-ins until Stage 3 (Gazebo sensors) and Stage 6 (YOLO in the loop) are done.

VisionEmulator  plays the Vision Pi: a target is "seen" when it lies inside the real camera
                footprint for the drone's actual pose, and its confidence follows the guide's
                heat-adaptive RGB-thermal fusion (Step 24). Replace with /vision/detections later.
LidarEmulator   plays the LD19 360 deg LiDAR (72 sectors x 5 deg, 12 m) by ray-casting the site's
                buildings and trees at the drone's real altitude.
"""
import math


def ground_temp(t, heat):
    """Afternoon heating: ground median temperature (deg C) over mission time."""
    x = (t - heat['rise_start_s']) / heat['rise_duration_s']
    s = 0.0 if x <= 0 else 1.0 if x >= 1 else x * x * (3 - 2 * x)
    return heat['ground_c_start'] + heat['ground_c_rise'] * s


class Fusion:
    """Guide Step 24: ground median > 33 deg C or contrast < 4 deg C -> RGB-led 0.8/0.2, else 0.5/0.5."""

    def __init__(self):
        self.mode = 'balanced'

    def update(self, bg_c):
        # contrast = hottest normal object (people, roofs) minus ground median; it shrinks as the ground heats
        contrast = max(0.5, 6.1 - (bg_c - 31.2) * 0.9)
        changed = False
        if self.mode == 'balanced' and (bg_c > 33.0 or contrast < 4.0):
            self.mode, changed = 'rgb_led', True
        return contrast, changed

    @property
    def weights(self):
        return (0.8, 0.2) if self.mode == 'rgb_led' else (0.5, 0.5)

    def fuse(self, rgb, th):
        w_rgb, w_th = self.weights
        fused = w_rgb * rgb + w_th * th
        if rgb > 0.3 and th > 0.3:
            fused += 0.10      # agreement bonus
        return min(0.99, fused)


class Camera:
    def __init__(self, hfov_deg, w, h):
        self.hfov, self.w, self.h = hfov_deg, w, h

    def project(self, pose, px, py):
        """Returns (u, v, ppm, fwd, rgt, half_w_m, half_h_m) for a ground point."""
        x, y, alt, hdg = pose
        fw = 2 * max(alt, 2.5) * math.tan(math.radians(self.hfov / 2))
        ppm = self.w / fw
        hd = math.radians(hdg)
        dx, dy = px - x, py - y
        fwd = dx * math.sin(hd) + dy * math.cos(hd)
        rgt = dx * math.cos(hd) - dy * math.sin(hd)
        return self.w / 2 + rgt * ppm, self.h / 2 - fwd * ppm, ppm, fwd, rgt, fw / 2, fw * self.h / self.w / 2


# The dashboard's synthetic camera views use the same two cameras, so boxes line up on screen.
RGB = Camera(66.0, 1280, 720)
THERMAL = Camera(57.0, 160, 120)


class VisionEmulator:
    def __init__(self, sc):
        self.targets = []
        f = sc.fire
        self.targets.append(dict(key='fire', cls='fire', pos=f['pos'], size=9.0, rgb=0.91, hot=True, frac=0.95))
        for p in sc.persons:
            self.targets.append(dict(key=p['id'], cls='person', pos=p['pos'], size=2.0 if p['pose'] == 'lying' else 1.6,
                                     rgb=0.86 if p['moving'] else 0.78, hot=False, frac=0.9, moving=p['moving']))
        for g in sc.gaps:
            self.targets.append(dict(key=g['id'], cls='rubble_gap', pos=g['pos'], size=3.2, rgb=0.74, hot=False, frac=0.6, th=0.0))
        (ax, ay), (bx, by) = sc.debris
        self.targets.append(dict(key='debris', cls='debris', pos=[(ax + bx) / 2, (ay + by) / 2], size=15.0, hh=5.0, rgb=0.77, hot=False, frac=0.9, th=0.0))
        self.dwell = {t['key']: 0.0 for t in self.targets}
        self.reported = set()

    def thermal_conf(self, tg, bg_c):
        if tg.get('hot'):
            return 0.95
        if 'th' in tg:
            return tg['th']
        return max(0.12, min(0.85, (34.6 - bg_c) / 4.0))   # body heat vs ground: collapses in crossover

    def step(self, dt, pose, bg_c, fusion):
        """Returns (new detections, rgb boxes, thermal boxes)."""
        new, boxes = [], {'rgb': [], 'thermal': []}
        if pose is None or pose[2] < 3.0:
            return new, boxes
        for tg in self.targets:
            rgb_c = tg['rgb']
            th_c = self.thermal_conf(tg, bg_c)
            u, v, ppm, fwd, rgt, hw, hh = RGB.project(pose, *tg['pos'])
            inside = abs(rgt) < hw * tg['frac'] and abs(fwd) < hh * tg['frac'] * 1.25
            self.dwell[tg['key']] = self.dwell[tg['key']] + dt if inside else 0.0
            if inside and self.dwell[tg['key']] >= 0.6 and tg['key'] not in self.reported:
                # people and fire are seen by both cameras -> heat-adaptive fusion; debris and rubble
                # gaps have no thermal class, so the RGB model alone decides
                fused = fusion.fuse(rgb_c, th_c) if tg['cls'] in ('person', 'fire') else rgb_c
                if fused >= 0.45:
                    self.reported.add(tg['key'])
                    new.append(dict(tg, rgb_conf=round(rgb_c, 2), th_conf=round(th_c, 2), conf=round(fused, 2),
                                    sources=['rgb', 'thermal'] if th_c > 0.3 else ['rgb']))
            if tg['key'] in self.reported or self.dwell[tg['key']] > 0.3:
                for name, cam, c in (('rgb', RGB, rgb_c), ('thermal', THERMAL, th_c)):
                    if c < 0.3:
                        continue
                    u, v, ppm, *_ = cam.project(pose, *tg['pos'])
                    bw, bh = tg['size'] * ppm, tg.get('hh', tg['size']) * ppm
                    if u + bw / 2 < 0 or u - bw / 2 > cam.w or v + bh / 2 < 0 or v - bh / 2 > cam.h:
                        continue
                    boxes[name].append({'x': u - bw / 2, 'y': v - bh / 2, 'w': bw, 'h': bh, 'cls': tg['cls'], 'conf': round(c, 2)})
        return new, boxes


class LidarEmulator:
    def __init__(self, sc, max_m=12.0):
        self.sc, self.max_m = sc, max_m

    def scan(self, pose):
        x, y, alt, hdg = pose
        out = [self.max_m] * 72
        if alt < 1.0:
            return out
        objs = [t for t in self.sc.trees if t['h_m'] > alt - 1.5 and math.hypot(t['x'] - x, t['y'] - y) < self.max_m + t['r_m']]
        blds = [b for b in self.sc.buildings if b['h_m'] > alt - 1.5 and math.hypot(b['cx'] - x, b['cy'] - y) < self.max_m + 10]
        if not objs and not blds:
            return out
        for i in range(72):
            a = math.radians(hdg + i * 5)
            ux, uy = math.sin(a), math.cos(a)
            best = self.max_m
            for t in objs:
                cx, cy = t['x'] - x, t['y'] - y
                b = cx * ux + cy * uy
                disc = b * b - (cx * cx + cy * cy - t['r_m'] ** 2)
                if disc >= 0:
                    d = b - math.sqrt(disc)
                    if 0 < d < best:
                        best = d
            for bl in blds:
                p = bl['pts']
                for j in range(4):
                    ax, ay = p[j - 1][0] - x, p[j - 1][1] - y
                    ex, ey = p[j][0] - p[j - 1][0], p[j][1] - p[j - 1][1]
                    den = ux * ey - uy * ex
                    if abs(den) < 1e-9:
                        continue
                    tt = (ax * ey - ay * ex) / den
                    uu = (ax * uy - ay * ux) / den
                    if tt > 0 and 0 <= uu <= 1 and tt < best:
                        best = tt
            out[i] = round(best, 2)
        return out
