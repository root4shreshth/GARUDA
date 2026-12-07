#!/usr/bin/env python3
"""
Generate the detailed GARUDA disaster world for Gazebo Harmonic.

    python3 make_world.py <scenario.json> <site.json> <worlds/disaster.sdf>

Writes
  worlds/disaster.sdf                        world: physics, sun, ground, water, fire, people, includes the site
  models/disaster_site/model.sdf, .config    static site model: mesh visuals + simple collision shapes
  models/disaster_site/meshes/*.obj, *.mtl   detailed scenery merged per group (generated, not committed)

Scenery: plastered houses with windows, doors, shop shutters, balconies, parapets, water tanks and
tin roofs; asphalt roads with markings and kerbs; dirt lanes; crop rows; trees and bushes; cars,
auto-rickshaws and the rescue team's vehicles; electric poles with sagging wires; the bridge; a
collapsed building with slabs, rubble, rebar and the open gap; a burning house; debris on Lane B.
Positions come from scenario.json + site.json so the map, the mission brain and Gazebo agree.
Temperatures follow the simulation guide (people 306 K, fire 600 K) on a hot afternoon (air 303 K, asphalt
316 K); Gazebo applies them per <visual>, so every visual carries its own thermal plugin.
"""
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from meshkit import Mesh  # noqa: E402

scenario_path, site_path, world_path = sys.argv[1:4]
sc = json.load(open(scenario_path))
site = json.load(open(site_path))['features']
WROOT = os.path.abspath(os.path.join(os.path.dirname(world_path), '..'))
MODEL_DIR = os.path.join(WROOT, 'models', 'disaster_site')
MESH_DIR = os.path.join(MODEL_DIR, 'meshes')
os.makedirs(MESH_DIR, exist_ok=True)
rnd = random.Random(20261207)

MAT = {
    'plaster_cream': (0.86, 0.80, 0.66), 'plaster_peach': (0.86, 0.66, 0.52), 'plaster_yellow': (0.88, 0.80, 0.52),
    'plaster_blue': (0.60, 0.71, 0.77), 'plaster_pink': (0.82, 0.62, 0.62), 'plaster_white': (0.88, 0.87, 0.83),
    'concrete': (0.62, 0.62, 0.60), 'brick': (0.58, 0.31, 0.23), 'charred': (0.13, 0.11, 0.10), 'ember': (1.0, 0.45, 0.10, 0.8),
    'roof_concrete': (0.54, 0.53, 0.51), 'tin': (0.50, 0.55, 0.58), 'tin_rust': (0.55, 0.35, 0.24), 'terracotta': (0.66, 0.33, 0.22),
    'glass': (0.12, 0.15, 0.19), 'frame': (0.30, 0.28, 0.26), 'door': (0.36, 0.22, 0.12), 'shutter': (0.45, 0.47, 0.49),
    'tank': (0.10, 0.10, 0.11), 'rail': (0.25, 0.25, 0.27),
    'asphalt': (0.27, 0.27, 0.28), 'marking': (0.92, 0.92, 0.86), 'kerb': (0.66, 0.64, 0.60), 'dirt': (0.55, 0.49, 0.38),
    'crop_row': (0.27, 0.40, 0.16), 'trunk': (0.32, 0.22, 0.14), 'leaf1': (0.20, 0.34, 0.15), 'leaf2': (0.27, 0.42, 0.18),
    'leaf3': (0.16, 0.28, 0.13), 'bush': (0.30, 0.42, 0.20),
    'car_white': (0.88, 0.88, 0.86), 'car_red': (0.62, 0.12, 0.10), 'car_blue': (0.15, 0.27, 0.52), 'car_grey': (0.45, 0.46, 0.48),
    'auto_yellow': (0.90, 0.75, 0.10), 'auto_green': (0.18, 0.50, 0.22), 'tyre': (0.07, 0.07, 0.07), 'rescue_orange': (0.95, 0.42, 0.08),
    'ambulance_red': (0.80, 0.08, 0.08), 'pole': (0.58, 0.58, 0.56), 'wire': (0.05, 0.05, 0.05),
    'rubble1': (0.60, 0.58, 0.54), 'rubble2': (0.48, 0.46, 0.42), 'rubble3': (0.70, 0.67, 0.62), 'rubble4': (0.42, 0.38, 0.35),
    'dust': (0.66, 0.61, 0.53), 'rebar': (0.45, 0.25, 0.15), 'void': (0.03, 0.03, 0.03), 'pad': (0.70, 0.70, 0.68),
    'crate': (0.55, 0.40, 0.22), 'tarp': (0.15, 0.35, 0.65),
}
PLASTER = ['plaster_cream', 'plaster_peach', 'plaster_yellow', 'plaster_blue', 'plaster_pink', 'plaster_white', 'concrete', 'brick']
LEAVES = ['leaf1', 'leaf2', 'leaf3']

roads = [f for f in site if f['kind'] in ('road', 'lane')]
buildings = [f for f in site if f['kind'] == 'building']
trees = [f for f in site if f['kind'] == 'tree']
collapsed = next(f for f in site if f['kind'] == 'collapsed')
flood = next(f['pts'] for f in site if f['kind'] == 'flood')
water = next(f['pts'] for f in site if f['kind'] == 'water')
gap = sc['gaps'][0]['pos']
keep = [tuple(p['pos']) for p in sc['persons']] + [tuple(sc['gaps'][0]['victim']['pos']), tuple(sc['launch']), tuple(sc['entry']), tuple(sc['fire']['pos'])]
COL = []          # collision primitives for the site model


def seg_dist(px, py, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0 if l2 == 0 else max(0, min(1, ((px - a[0]) * dx + (py - a[1]) * dy) / l2))
    return math.hypot(px - a[0] - t * dx, py - a[1] - t * dy)


def road_dist(x, y):
    return min(seg_dist(x, y, r['pts'][i - 1], r['pts'][i]) - r['width_m'] / 2 for r in roads for i in range(1, len(r['pts'])))


def in_poly(x, y, p):
    c, j = False, len(p) - 1
    for i in range(len(p)):
        if (p[i][1] > y) != (p[j][1] > y) and x < (p[j][0] - p[i][0]) * (y - p[i][1]) / (p[j][1] - p[i][1]) + p[i][0]:
            c = not c
        j = i
    return c


def free_spot(x, y, r):
    if in_poly(x, y, water) or road_dist(x, y) < r + 0.5:
        return False
    for b in buildings:
        cx, cy = sum(q[0] for q in b['pts']) / 4, sum(q[1] for q in b['pts']) / 4
        if in_poly(x, y, b['pts']) or math.hypot(x - cx, y - cy) < r + 3:
            return False
    if math.hypot(x - collapsed['cx'], y - collapsed['cy']) < 12:
        return False
    return all(math.hypot(x - k[0], y - k[1]) > r + 4 for k in keep)


def col_box(x, y, z, sx, sy, sz, yaw=0.0, roll=0.0, pitch=0.0):
    COL.append(f'<collision name="c{len(COL)}"><pose>{x:.2f} {y:.2f} {z:.2f} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose><geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry></collision>')


def col_cyl(x, y, z, r, h):
    COL.append(f'<collision name="c{len(COL)}"><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose><geometry><cylinder><radius>{r:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>')


def col_sphere(x, y, z, r):
    COL.append(f'<collision name="c{len(COL)}"><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose><geometry><sphere><radius>{r:.2f}</radius></sphere></geometry></collision>')


# =============================================================================== buildings
mb = Mesh()
for b in buildings:
    p = b['pts']
    cx, cy = sum(q[0] for q in p) / 4, sum(q[1] for q in p) / 4
    w = math.hypot(p[1][0] - p[0][0], p[1][1] - p[0][1])
    d = math.hypot(p[3][0] - p[0][0], p[3][1] - p[0][1])
    yaw = math.atan2(p[1][1] - p[0][1], p[1][0] - p[0][0])
    h = float(b.get('h_m', 6))
    burning = b.get('burning', False)
    body = 'charred' if burning else PLASTER[(b.get('tone', 0) * 3 + int(cx * 7 + cy * 13)) % len(PLASTER)]
    gable = not burning and h < 6.8 and rnd.random() < 0.35
    mb.box(body, (cx, cy, h / 2), (w, d, h), yaw=yaw, top_mat='charred' if burning else 'roof_concrete')
    COL.append(f'<collision name="c{len(COL)}"><pose>{cx:.2f} {cy:.2f} {h / 2:.2f} 0 0 {yaw:.3f}</pose><geometry><box><size>{w:.2f} {d:.2f} {h:.2f}</size></box></geometry></collision>')
    floors = max(1, round(h / 3.0))
    fh = h / floors
    # facades: windows, doors, shop shutters
    for i in range(4):
        a, bb = p[i], p[(i + 1) % 4]
        ex, ey = bb[0] - a[0], bb[1] - a[1]
        L = math.hypot(ex, ey)
        ux, uy = ex / L, ey / L
        nx, ny = uy, -ux                                   # outward normal (corners are counter-clockwise)
        mx, my = (a[0] + bb[0]) / 2, (a[1] + bb[1]) / 2
        faces_road = road_dist(mx + nx * 3, my + ny * 3) < road_dist(mx, my) - 1 and road_dist(mx, my) < 9
        n_win = max(1, int((L - 1.2) / 2.4))
        step = L / n_win
        door_k = rnd.randrange(n_win)
        for f in range(floors):
            z0 = f * fh
            for k in range(n_win):
                t0 = step * k + (step - 1.0) / 2
                A = (a[0] + ux * t0, a[1] + uy * t0)
                B = (a[0] + ux * (t0 + 1.0), a[1] + uy * (t0 + 1.0))
                if burning:
                    mb.wall_rect('ember', A, B, z0 + 0.9, z0 + min(fh - 0.6, 2.2), (nx, ny))
                elif f == 0 and faces_road and n_win >= 2:
                    S0 = (a[0] + ux * (step * k + 0.25), a[1] + uy * (step * k + 0.25))
                    S1 = (a[0] + ux * (step * (k + 1) - 0.25), a[1] + uy * (step * (k + 1) - 0.25))
                    mb.wall_rect('shutter', S0, S1, 0.0, min(2.5, fh - 0.3), (nx, ny))
                elif f == 0 and k == door_k and i == 0:
                    mb.wall_rect('door', A, B, 0.0, 2.1, (nx, ny))
                else:
                    mb.wall_rect('frame', (A[0] - ux * 0.08, A[1] - uy * 0.08), (B[0] + ux * 0.08, B[1] + uy * 0.08), z0 + 0.82, z0 + min(fh - 0.42, 2.18), (nx, ny), 0.02)
                    mb.wall_rect('glass', A, B, z0 + 0.9, z0 + min(fh - 0.5, 2.1), (nx, ny), 0.04)
            # floor band
            if f > 0 and not burning:
                mb.wall_rect('concrete', a, bb, z0 - 0.08, z0 + 0.08, (nx, ny), 0.05)
        # balconies on one long upper facade
        if floors >= 2 and not burning and i == 2 and L > 6 and rnd.random() < 0.45:
            for f in range(1, floors):
                z0 = f * fh
                bx, by = mx + nx * 0.55, my + ny * 0.55
                mb.box('concrete', (bx, by, z0 + 0.07), (min(4.0, L * 0.5), 1.1, 0.15), yaw=yaw if i % 2 == 0 else yaw + math.pi / 2)
                mb.box('rail', (mx + nx * 1.08, my + ny * 1.08, z0 + 0.6), (min(4.0, L * 0.5), 0.05, 0.9), yaw=yaw if i % 2 == 0 else yaw + math.pi / 2)
    if gable:
        rise = 1.3 + rnd.random() * 0.8
        if w >= d:
            mb.gable_roof(rnd.choice(['tin', 'tin_rust', 'terracotta']), body, (cx, cy), w, d, h, rise, yaw)
        else:
            mb.gable_roof(rnd.choice(['tin', 'tin_rust', 'terracotta']), body, (cx, cy), d, w, h, rise, yaw + math.pi / 2)
    elif not burning:
        for i in range(4):                                  # parapet
            a, bb = p[i], p[(i + 1) % 4]
            ex, ey = bb[0] - a[0], bb[1] - a[1]
            L = math.hypot(ex, ey)
            nx, ny = ey / L, -ex / L
            mb.box(body, ((a[0] + bb[0]) / 2 - nx * 0.08, (a[1] + bb[1]) / 2 - ny * 0.08, h + 0.35), (L, 0.16, 0.7), yaw=math.atan2(ey, ex))
        if rnd.random() < 0.7:                              # black water tank on a small stand
            tx, ty = cx + (rnd.random() - 0.5) * w * 0.4, cy + (rnd.random() - 0.5) * d * 0.4
            mb.box('rail', (tx, ty, h + 0.25), (1.2, 1.2, 0.5))
            mb.cylinder('tank', (tx, ty, h + 0.5), (tx, ty, h + 1.55), 0.55, n=10)
        if floors >= 2 and rnd.random() < 0.45:              # stair room
            mb.box(body, (cx - math.cos(yaw) * w * 0.25, cy - math.sin(yaw) * w * 0.25, h + 1.2), (2.4, 2.6, 2.4), yaw=yaw, top_mat='roof_concrete')
    else:                                                   # burnt roof: broken edges
        for k in range(5):
            mb.box('charred', (cx + (rnd.random() - 0.5) * w * 0.6, cy + (rnd.random() - 0.5) * d * 0.6, h + 0.2), (1.5 + rnd.random() * 2, 0.8 + rnd.random(), 0.3), yaw=rnd.random() * 3, pitch=(rnd.random() - 0.5) * 0.6)

# =============================================================================== roads, lanes, pad, bridge
mr = Mesh()
for r in roads:
    pts, wd = r['pts'], r['width_m']
    main = r['kind'] == 'road'
    for i in range(1, len(pts)):
        (ax, ay), (bx, by) = pts[i - 1], pts[i]
        L = math.hypot(bx - ax, by - ay)
        yaw = math.atan2(by - ay, bx - ax)
        ux, uy = (bx - ax) / L, (by - ay) / L
        nx, ny = -uy, ux
        mx, my = (ax + bx) / 2, (ay + by) / 2
        mr.box('asphalt' if main else 'dirt', (mx, my, 0.03), (L, wd, 0.06), yaw=yaw)
        if main:
            for s in range(int(L / 6)):                       # dashed centre line
                t = s * 6 + 1.5
                mr.flat_rect('marking', (ax + ux * t, ay + uy * t), 3.0, 0.15, yaw, 0.065)
            for side in (-1, 1):                              # edge lines and kerb + footpath
                ex, ey = mx + nx * side * (wd / 2 - 0.3), my + ny * side * (wd / 2 - 0.3)
                mr.flat_rect('marking', (ex, ey), L, 0.12, yaw, 0.065)
                kx, ky = mx + nx * side * (wd / 2 + 0.75), my + ny * side * (wd / 2 + 0.75)
                if not in_poly(kx, ky, water):
                    mr.box('kerb', (kx, ky, 0.08), (L, 1.5, 0.16), yaw=yaw)
pad = sc['launch']
mr.box('pad', (pad[0], pad[1], 0.025), (6, 6, 0.05))
for (x0, y0, x1, y1) in ((-1.1, -1.4, -0.7, 1.4), (0.7, -1.4, 1.1, 1.4), (-0.7, -0.2, 0.7, 0.2)):
    mr.quad('marking', [(pad[0] + x0, pad[1] + y0, 0.055), (pad[0] + x1, pad[1] + y0, 0.055), (pad[0] + x1, pad[1] + y1, 0.055), (pad[0] + x0, pad[1] + y1, 0.055)])
for k in range(24):
    a0, a1 = 2 * math.pi * k / 24, 2 * math.pi * (k + 1) / 24
    mr.quad('marking', [(pad[0] + 2.3 * math.cos(a0), pad[1] + 2.3 * math.sin(a0), 0.055), (pad[0] + 2.6 * math.cos(a0), pad[1] + 2.6 * math.sin(a0), 0.055),
                        (pad[0] + 2.6 * math.cos(a1), pad[1] + 2.6 * math.sin(a1), 0.055), (pad[0] + 2.3 * math.cos(a1), pad[1] + 2.3 * math.sin(a1), 0.055)])
for f in site:
    if f['kind'] == 'bridge':
        (ax, ay), (bx, by) = f['pts']
        L = math.hypot(bx - ax, by - ay)
        yaw = math.atan2(by - ay, bx - ax)
        mx, my = (ax + bx) / 2, (ay + by) / 2
        mr.box('concrete', (mx, my, 1.0), (L, f['width_m'], 0.5), yaw=yaw, top_mat='asphalt', bottom=True)
        col_box(mx, my, 1.0, L, f['width_m'], 0.5, yaw)
        ux, uy = (bx - ax) / L, (by - ay) / L
        nx, ny = -uy, ux
        for side in (-1, 1):
            rx, ry = mx + nx * side * f['width_m'] / 2, my + ny * side * f['width_m'] / 2
            mr.box('rail', (rx, ry, 1.75), (L, 0.08, 0.08), yaw=yaw)
            for s in range(int(L / 2.5) + 1):
                t = s * 2.5 - L / 2
                mr.box('rail', (rx + ux * t, ry + uy * t, 1.5), (0.08, 0.08, 0.6))
        for s in (-0.3, 0.0, 0.3):
            px, py = mx + ux * L * s, my + uy * L * s
            mr.box('concrete', (px, py, 0.4), (1.2, f['width_m'] * 0.7, 0.8), yaw=yaw)

# =============================================================================== nature: crop rows, trees, bushes
mn = Mesh()
for f in site:
    if f['kind'] != 'crop':
        continue
    xs, ys = [q[0] for q in f['pts']], [q[1] for q in f['pts']]
    y = min(ys) + 0.8
    while y < max(ys) - 0.5:
        x0, x1 = min(xs) + 0.6, max(xs) - 0.6
        if in_poly((x0 + x1) / 2, y, f['pts']) and x1 > x0:
            mn.box('crop_row', ((x0 + x1) / 2, y, 0.12), (x1 - x0, 0.45, 0.24))
        y += 1.3
for t in trees:
    x, y, r, h = t['x'], t['y'], float(t['r_m']), float(t['h_m'])
    trunk_top = h - r * 1.1
    mn.cylinder('trunk', (x, y, 0), (x, y, trunk_top), 0.14 + r * 0.05, n=6, r1=0.09 + r * 0.03)
    for k in range(2):
        a = rnd.random() * 6.28
        mn.tube('trunk', (x, y, trunk_top * 0.75), (x + math.cos(a) * r * 0.6, y + math.sin(a) * r * 0.6, trunk_top + r * 0.3), 0.07 + r * 0.02, n=5)
    blobs = 6 if t.get('big') else 4
    for k in range(blobs):
        a = 2 * math.pi * k / blobs + rnd.random()
        dd = r * (0.35 + rnd.random() * 0.25) if k else 0.0
        jr = random.Random(int(x * 100 + y * 10 + k))
        mn.sphere(LEAVES[(k + int(x)) % 3], (x + math.cos(a) * dd, y + math.sin(a) * dd, h - r + (rnd.random() - 0.3) * r * 0.5),
                  r * (0.62 + rnd.random() * 0.2), sz=0.82, subdiv=1, jitter=lambda i: (jr.random() - 0.5) * 0.18)
    tc = max(2.0, h - r * 1.4)
    col_cyl(x, y, tc / 2, 0.12 + r * 0.06, tc)
    col_sphere(x, y, h - r, r)
n_bush = 0
for i in range(2400):
    if n_bush >= 260:
        break
    x, y = rnd.uniform(-88, 306), rnd.uniform(-66, 175)
    s = rnd.uniform(0.35, 0.9)
    if not free_spot(x, y, s + 0.5):
        continue
    jr = random.Random(i)
    mn.sphere('bush', (x, y, s * 0.55), s, sz=0.7, subdiv=0, jitter=lambda k: (jr.random() - 0.5) * 0.3)
    n_bush += 1

# =============================================================================== vehicles, poles and wires
mv = Mesh()


def car(x, y, yaw, color, z=0.0, tilt=0.0):
    R = (math.cos(yaw), math.sin(yaw))
    mv.box(color, (x, y, z + 0.62), (4.2, 1.8, 0.75), yaw=yaw, roll=tilt)
    mv.box(color, (x - R[0] * 0.3, y - R[1] * 0.3, z + 1.25), (2.2, 1.6, 0.55), yaw=yaw, roll=tilt, top_mat=color)
    mv.box('glass', (x - R[0] * 0.3, y - R[1] * 0.3, z + 1.25), (2.0, 1.64, 0.4), yaw=yaw, roll=tilt)
    for fx in (-1.35, 1.35):
        for fy in (-0.9, 0.9):
            cx, cy = x + R[0] * fx - R[1] * fy, y + R[1] * fx + R[0] * fy
            mv.cylinder('tyre', (cx - R[1] * 0.11, cy + R[0] * 0.11, z + 0.33), (cx + R[1] * 0.11, cy - R[0] * 0.11, z + 0.33), 0.33, n=8)
    col_box(x, y, z + 0.8, 4.2, 1.8, 1.4, yaw, roll=tilt)


def auto_rickshaw(x, y, yaw):
    R = (math.cos(yaw), math.sin(yaw))
    mv.box('auto_green', (x, y, 0.75), (2.6, 1.35, 0.9), yaw=yaw)
    mv.box('auto_yellow', (x - R[0] * 0.2, y - R[1] * 0.2, 1.55), (2.3, 1.4, 0.12), yaw=yaw)
    for fx, fy in ((1.0, 0.0), (-0.9, 0.6), (-0.9, -0.6)):
        cx, cy = x + R[0] * fx - R[1] * fy, y + R[1] * fx + R[0] * fy
        mv.cylinder('tyre', (cx - R[1] * 0.08, cy + R[0] * 0.08, 0.25), (cx + R[1] * 0.08, cy - R[0] * 0.08, 0.25), 0.25, n=8)
    col_box(x, y, 0.8, 2.6, 1.4, 1.6, yaw)


placed = 0
for r in roads:
    pts = r['pts']
    for i in range(1, len(pts)):
        (ax, ay), (bx, by) = pts[i - 1], pts[i]
        L = math.hypot(bx - ax, by - ay)
        yaw = math.atan2(by - ay, bx - ax)
        ux, uy = (bx - ax) / L, (by - ay) / L
        for s in range(int(L / 45)):
            t = 20 + s * 45 + rnd.uniform(-8, 8)
            if t > L - 10:
                continue
            side = rnd.choice((-1, 1))
            off = r['width_m'] / 2 - (1.1 if r['kind'] == 'road' else 0.9)
            x, y = ax + ux * t - uy * off * side, ay + uy * t + ux * off * side
            if any(math.hypot(x - k[0], y - k[1]) < 9 for k in keep) or in_poly(x, y, water):
                continue
            submerged = in_poly(x, y, flood)
            if r['kind'] == 'lane' and rnd.random() < 0.5:
                auto_rickshaw(x, y, yaw + (math.pi if side > 0 else 0))
            else:
                car(x, y, yaw + (math.pi if side > 0 else 0), rnd.choice(['car_white', 'car_red', 'car_blue', 'car_grey']),
                    z=-0.15 if submerged else 0.0, tilt=0.08 if submerged else 0.0)
            placed += 1
# rescue team staging at the entry point: rescue truck, ambulance
ex, ey = sc['entry']
mv.box('rescue_orange', (ex + 9, ey - 1.8, 1.5), (6.5, 2.4, 2.4), top_mat='concrete')
mv.box('rescue_orange', (ex + 4.7, ey - 1.8, 1.25), (2.0, 2.3, 1.9))
mv.box('glass', (ex + 3.72, ey - 1.8, 1.6), (0.05, 2.0, 0.7))
for fx in (5.0, 8.0, 11.0):
    for fy in (-1.1, 1.1):
        mv.cylinder('tyre', (ex + fx, ey - 1.8 + fy - 0.15, 0.45), (ex + fx, ey - 1.8 + fy + 0.15, 0.45), 0.45, n=10)
col_box(ex + 8, ey - 1.8, 1.4, 8.5, 2.4, 2.8)
mv.box('car_white', (ex + 18, ey - 1.8, 1.3), (5.2, 2.1, 1.9))
mv.box('ambulance_red', (ex + 18, ey - 1.8, 1.4), (5.25, 2.15, 0.25))
for fx in (16.4, 19.6):
    for fy in (-0.95, 0.95):
        mv.cylinder('tyre', (ex + fx, ey - 1.8 + fy - 0.12, 0.38), (ex + fx, ey - 1.8 + fy + 0.12, 0.38), 0.38, n=10)
col_box(ex + 18, ey - 1.8, 1.2, 5.2, 2.1, 2.3)


def catenary(a, b, sag, n=8):
    pts = []
    for i in range(n + 1):
        t = i / n
        pts.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t - sag * 4 * t * (1 - t)))
    return pts


# low-voltage poles along the north side of Ring Road
ring = next(r for r in roads if r.get('name') == 'Ring Road')
(rx0, ry0), (rx1, ry1) = ring['pts'][0], ring['pts'][-1]
poles = []
x = rx0 + 6
while x < rx1 - 4:
    px, py = x, ry0 + ring['width_m'] / 2 + 1.6
    if free_spot(px, py, 0.3) or road_dist(px, py) > 0.5:
        clash = any(in_poly(px, py, b['pts']) for b in buildings)
        if not clash:
            poles.append((px, py))
    x += 34
for px, py in poles:
    mv.cylinder('pole', (px, py, 0), (px, py, 8.5), 0.14, n=6, r1=0.1)
    mv.box('pole', (px, py, 8.1), (0.12, 1.6, 0.12))
    col_cyl(px, py, 4.25, 0.15, 8.5)
for i in range(1, len(poles)):
    if poles[i][0] - poles[i - 1][0] > 40:
        continue
    for dy in (-0.7, 0.7):
        c = catenary((poles[i - 1][0], poles[i - 1][1] + dy, 8.15), (poles[i][0], poles[i][1] + dy, 8.15), 0.6)
        for k in range(1, len(c)):
            mv.tube('wire', c[k - 1], c[k], 0.02, n=3)
# 11 kV line (hazard H-02): taller poles, cross-arm, three wires
hv = sc['powerline']
for x, y in hv:
    mv.cylinder('pole', (x, y, 0), (x, y, 11.0), 0.18, n=8, r1=0.12)
    mv.box('rail', (x, y, 10.5), (2.4, 0.14, 0.14), yaw=math.atan2(hv[-1][1] - hv[0][1], hv[-1][0] - hv[0][0]) + math.pi / 2)
    col_cyl(x, y, 5.5, 0.18, 11.0)
for i in range(1, len(hv)):
    (ax, ay), (bx, by) = hv[i - 1], hv[i]
    yaw = math.atan2(by - ay, bx - ax) + math.pi / 2
    for o in (-1.0, 0.0, 1.0):
        ox, oy = math.cos(yaw) * o, math.sin(yaw) * o
        c = catenary((ax + ox, ay + oy, 10.6), (bx + ox, by + oy, 10.6), 1.4, n=14)
        for k in range(1, len(c)):
            mv.tube('wire', c[k - 1], c[k], 0.02, n=3)

# =============================================================================== collapsed building, rubble gap, debris
mc = Mesh()
cx, cy, W, D = collapsed['cx'], collapsed['cy'], collapsed['w'], collapsed['d']


def in_gap(x, y, pad_=0.0):
    return ((x - gap[0]) / (1.9 + pad_)) ** 2 + ((y - gap[1]) / (1.3 + pad_)) ** 2 < 1.0


# broken walls standing on three sides, with jagged tops
for (ax, ay, bx, by) in ((cx - W / 2, cy - D / 2, cx + W / 2, cy - D / 2), (cx + W / 2, cy - D / 2, cx + W / 2, cy + D / 2), (cx - W / 2, cy + D / 2, cx - W / 2, cy - D / 2)):
    L = math.hypot(bx - ax, by - ay)
    yaw = math.atan2(by - ay, bx - ax)
    n = int(L / 1.1)
    for k in range(n):
        t = (k + 0.5) / n
        hgt = max(0.4, 3.8 * math.sin(math.pi * t) * rnd.uniform(0.2, 1.0))
        x, y = ax + (bx - ax) * t, ay + (by - ay) * t
        mc.box('plaster_cream' if k % 3 else 'brick', (x, y, hgt / 2), (L / n * 0.98, 0.25, hgt), yaw=yaw, roll=rnd.uniform(-0.06, 0.06))
        col_box(x, y, hgt / 2, L / n, 0.25, hgt, yaw)
# fallen slabs leaning into the pile, leaving the gap open
for (sx, sy, yaw, pitch, roll) in ((cx - W * 0.28, cy + 1.6, 0.25, 0.42, 0.0), (cx + W * 0.27, cy - 1.4, -0.3, 0.0, -0.48), (cx + 1.0, cy + 3.4, 1.4, 0.3, 0.15)):
    if in_gap(sx, sy, 1.5):
        continue
    mc.box('concrete', (sx, sy, 1.2), (5.8, 4.2, 0.28), yaw=yaw, pitch=pitch, roll=roll, bottom=True)
    col_box(sx, sy, 1.2, 5.8, 4.2, 0.28, yaw, roll=roll, pitch=pitch)
    for k in range(10):                                     # rebar sticking out of the slab edges
        a = rnd.uniform(0, 6.28)
        bx_, by_ = sx + math.cos(a) * 2.6, sy + math.sin(a) * 2.0
        mc.tube('rebar', (bx_, by_, 1.2), (bx_ + rnd.uniform(-0.8, 0.8), by_ + rnd.uniform(-0.8, 0.8), 1.2 + rnd.uniform(0.3, 1.3)), 0.025, n=4)
# rubble mound of broken concrete, brick and dust
for k in range(420):
    x = cx + rnd.uniform(-0.52, 0.52) * W
    y = cy + rnd.uniform(-0.52, 0.52) * D
    if in_gap(x, y, 0.2):
        continue
    rr = ((x - cx) / (W / 2)) ** 2 + ((y - cy) / (D / 2)) ** 2
    zb = max(0.0, 1.7 * (1 - rr)) * rnd.uniform(0.5, 1.0)
    s = rnd.uniform(0.18, 1.1)
    mc.box(rnd.choice(['rubble1', 'rubble2', 'rubble3', 'rubble4', 'brick', 'dust']), (x, y, zb + s * 0.25), (s, s * rnd.uniform(0.5, 0.9), s * rnd.uniform(0.3, 0.6)),
           yaw=rnd.uniform(0, 3.14), pitch=rnd.uniform(-0.5, 0.5), roll=rnd.uniform(-0.5, 0.5))
for k in range(8):                                          # coarse collision for the mound
    x, y = cx + rnd.uniform(-0.35, 0.35) * W, cy + rnd.uniform(-0.35, 0.35) * D
    if not in_gap(x, y, 1.0):
        col_box(x, y, 0.5, 2.5, 2.0, 1.0, rnd.uniform(0, 3))
mc.box('dust', (cx, cy, 0.03), (W, D, 0.06))
# the gap: a dark opening with a ring of loose chunks
pts = []
for k in range(18):
    a = 2 * math.pi * k / 18
    rr = 1.0 + 0.25 * math.sin(a * 3 + 1.0)
    pts.append((gap[0] + math.cos(a) * 1.35 * rr, gap[1] + math.sin(a) * 0.9 * rr, 0.075))
mc.face('void', pts, normal=(0, 0, 1))
for k in range(26):
    a = rnd.uniform(0, 6.28)
    x, y = gap[0] + math.cos(a) * rnd.uniform(1.5, 2.2), gap[1] + math.sin(a) * rnd.uniform(1.0, 1.6)
    s = rnd.uniform(0.25, 0.7)
    mc.box(rnd.choice(['rubble1', 'rubble2', 'rubble4']), (x, y, s * 0.3), (s, s * 0.7, s * 0.5), yaw=rnd.uniform(0, 3), pitch=rnd.uniform(-0.6, 0.6))
# debris blocking Lane B: a fallen tree, bricks, crates and a tarp
(ax, ay), (bx, by) = sc['debris']
mc.tube('trunk', (ax + 1, ay - 2.4, 0.35), (bx - 2, by + 2.0, 0.45), 0.32, n=7)
for k in range(5):
    t = 0.55 + k * 0.1
    mc.sphere(LEAVES[k % 3], (ax + (bx - ax) * t, ay + (by - ay) * t + rnd.uniform(-1, 1), 0.9), 1.6, sz=0.6, subdiv=1)
col_box((ax + bx) / 2, (ay + by) / 2, 0.5, math.hypot(bx - ax, by - ay), 3.0, 1.0, math.atan2(by - ay, bx - ax))
for k in range(30):
    t = rnd.random()
    x, y = ax + (bx - ax) * t + rnd.uniform(-1, 1), ay + (by - ay) * t + rnd.uniform(-2.2, 2.2)
    if rnd.random() < 0.3:
        mc.box('crate', (x, y, 0.3), (0.8, 0.6, 0.6), yaw=rnd.uniform(0, 3))
    else:
        s = rnd.uniform(0.2, 0.5)
        mc.box(rnd.choice(['brick', 'rubble2', 'rubble3']), (x, y, s * 0.3), (s, s * 0.5, s * 0.4), yaw=rnd.uniform(0, 3), pitch=rnd.uniform(-0.5, 0.5))
mc.box('tarp', (ax + (bx - ax) * 0.3, ay + 1.4, 0.06), (3.0, 2.2, 0.04), yaw=0.4, roll=0.1)

# =============================================================================== write meshes, site model, world
groups = {'buildings': mb, 'roads': mr, 'nature': mn, 'vehicles': mv, 'rubble': mc}
tris = {}
for name, m in groups.items():
    tris[name] = m.write(os.path.join(MESH_DIR, name + '.obj'), MAT)

# surface temperatures (K) on a hot afternoon; Gazebo applies them per visual
SURF_K = {'buildings': 306, 'roads': 316, 'nature': 299, 'vehicles': 311, 'rubble': 305}


def thermal(k):
    return f'<plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal"><temperature>{k}</temperature></plugin>'


visuals = ''.join(f'<visual name="{n}"><geometry><mesh><uri>model://disaster_site/meshes/{n}.obj</uri></mesh></geometry><cast_shadows>{"true" if n in ("buildings", "nature", "vehicles", "rubble") else "false"}</cast_shadows>{thermal(SURF_K[n])}</visual>' for n in groups)
open(os.path.join(MODEL_DIR, 'model.config'), 'w').write(
    '<?xml version="1.0"?>\n<model><name>disaster_site</name><version>2.0</version><sdf version="1.9">model.sdf</sdf>'
    '<author><name>Team MetaMorphs-UU</name></author><description>GARUDA disaster site (generated by make_world.py)</description></model>\n')
open(os.path.join(MODEL_DIR, 'model.sdf'), 'w').write(
    '<?xml version="1.0"?>\n<!-- GENERATED by garuda_worlds/tools/make_world.py. Do not edit by hand. -->\n'
    '<sdf version="1.9"><model name="disaster_site"><static>true</static><link name="site">' + visuals + ''.join(COL) + '</link></model></sdf>\n')

O = []
w = O.append


def material(c, a=1.0, emissive=None):
    e = f'<emissive>{c[0] * emissive:.3f} {c[1] * emissive:.3f} {c[2] * emissive:.3f} 1</emissive>' if emissive else ''
    return f'<material><ambient>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {a}</ambient><diffuse>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {a}</diffuse><specular>0.1 0.1 0.1 1</specular>{e}</material>'


def poly_visual(name, pts, z, h, color, transparency=0.0, temp_k=None):
    p = ''.join(f'<point>{x:.2f} {y:.2f}</point>' for x, y in pts)
    return (f'<visual name="{name}"><pose>0 0 {z:.3f} 0 0 0</pose><geometry><polyline>{p}<height>{h}</height></polyline></geometry>'
            f'{material(color)}<transparency>{transparency}</transparency><cast_shadows>false</cast_shadows>{thermal(temp_k) if temp_k else ""}</visual>')


w('<?xml version="1.0" encoding="UTF-8"?>')
w('<!-- GENERATED by garuda_worlds/tools/make_world.py from scenario.json + site.json. Do not edit by hand. -->')
w('<sdf version="1.9"><world name="disaster">')
w('<physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate></physics>')
w('<gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field><atmosphere type="adiabatic"><temperature>303.15</temperature><temperature_gradient>-0.0065</temperature_gradient></atmosphere>')
w('<scene><grid>false</grid><ambient>0.50 0.50 0.52 1</ambient><background>0.66 0.76 0.86 1</background><shadows>true</shadows></scene>')
w('<light name="sun" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>1.1</intensity>'
  '<direction>-0.45 0.35 -0.82</direction><diffuse>0.95 0.92 0.86 1</diffuse><specular>0.25 0.25 0.25 1</specular></light>')
w('<model name="ground_plane"><static>true</static><link name="link">'
  '<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry>'
  '<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>'
  f'<visual name="soil"><geometry><plane><normal>0 0 1</normal><size>700 600</size></plane></geometry>{material((0.50, 0.46, 0.36))}{thermal(302)}</visual>'
  + ''.join(poly_visual(f'crop{i}', f['pts'], 0.0, 0.012, (0.40, 0.47, 0.25), temp_k=299) for i, f in enumerate(x for x in site if x['kind'] == 'crop'))
  + ''.join(poly_visual(f'field{i}', f['pts'], 0.0, 0.010, (0.47, 0.52, 0.30), temp_k=300) for i, f in enumerate(x for x in site if x['kind'] == 'field'))
  + '</link></model>')
# flood and river: translucent water over the ground, roads and cars (depth ~0.35 m)
w('<model name="water"><static>true</static><link name="link">'
  + poly_visual('river', water, 0.0, 0.30, (0.22, 0.30, 0.27), 0.05, temp_k=297)
  + poly_visual('flood', flood, 0.0, 0.36, (0.36, 0.38, 0.30), 0.22, temp_k=299)
  + '</link></model>')
w('<include><uri>model://disaster_site</uri><name>site</name><pose>0 0 0 0 0 0</pose></include>')

# fire: flames, glowing core and a drifting smoke column (600 K for the thermal camera)
fx, fy = sc['fire']['pos']
burn = next((b for b in buildings if b.get('burning')), None)
roof_z = float(burn['h_m']) if burn else 0.0
flames = ''
fr = random.Random(7)
for k in range(14):                     # tall flame tongues through the broken roof (ellipsoids, glowing)
    a = k * 2.4
    rr = 0.3 + (k % 5) * 0.9
    hgt = 1.6 + fr.random() * 2.6
    col = (1.0, 0.42 + 0.25 * fr.random(), 0.05)
    flames += (f'<visual name="flame{k}"><pose>{math.cos(a) * rr:.2f} {math.sin(a) * rr:.2f} {roof_z + hgt * 0.45:.2f} 0 0 0</pose>'
               f'<geometry><ellipsoid><radii>{0.45 + fr.random() * 0.35:.2f} {0.45 + fr.random() * 0.35:.2f} {hgt / 2:.2f}</radii></ellipsoid></geometry>{material(col, emissive=1.0)}'
               f'<cast_shadows>false</cast_shadows>{thermal(sc["fire"]["temp_k"])}</visual>')
for k in range(4):                      # flames licking out of the ground-floor openings
    a = k * 1.57 + 0.4
    flames += (f'<visual name="wflame{k}"><pose>{math.cos(a) * 4.6:.2f} {math.sin(a) * 3.8:.2f} 1.6 0 0 0</pose>'
               f'<geometry><ellipsoid><radii>0.5 0.5 1.3</radii></ellipsoid></geometry>{material((1.0, 0.5, 0.06), emissive=1.0)}<cast_shadows>false</cast_shadows>{thermal(sc["fire"]["temp_k"])}</visual>')
smoke = ''
for k in range(10):                     # smoke column drifting north-east, thinning with height
    r = 1.8 + k * 0.7
    smoke += (f'<visual name="smoke{k}"><pose>{0.5 + k * 1.5:.2f} {0.4 + k * 1.1:.2f} {roof_z + 3.5 + k * 2.6:.2f} 0 0 0</pose>'
              f'<geometry><ellipsoid><radii>{r:.2f} {r:.2f} {r * 0.8:.2f}</radii></ellipsoid></geometry>{material((0.22, 0.21, 0.20), a=0.7)}'
              f'<transparency>{0.12 + k * 0.06:.2f}</transparency><cast_shadows>false</cast_shadows>{thermal(330 - k * 3)}</visual>')
w(f'<model name="fire"><static>true</static><pose>{fx} {fy} 0 0 0 0</pose><link name="fire">{flames}{smoke}</link></model>')


def person(name, x, y, pose, shirt, temp, yaw=0.5):
    skin, pants = (0.42, 0.29, 0.20), (0.18, 0.20, 0.32)
    v = []
    def part(n, px, py, pz, geo, col, r=0.0, p=0.0, yw=0.0):
        v.append(f'<visual name="{n}"><pose>{px:.2f} {py:.2f} {pz:.2f} {r:.3f} {p:.3f} {yw:.3f}</pose><geometry>{geo}</geometry>{material(col)}{thermal(temp)}</visual>')
    cyl = lambda r, l: f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'
    if pose == 'lying':            # lying on the back, body along local x
        part('torso', 0.0, 0, 0.16, '<box><size>0.62 0.36 0.22</size></box>', shirt)
        part('head', 0.48, 0, 0.13, '<sphere><radius>0.12</radius></sphere>', skin)
        part('leg_l', -0.62, 0.1, 0.09, cyl(0.075, 0.82), pants, p=1.5708)
        part('leg_r', -0.62, -0.1, 0.09, cyl(0.075, 0.82), pants, p=1.5708)
        part('arm_l', 0.05, 0.26, 0.09, cyl(0.055, 0.6), shirt, p=1.5708, yw=0.25)
        part('arm_r', 0.05, -0.26, 0.09, cyl(0.055, 0.6), shirt, p=1.5708, yw=-0.25)
        col = '<collision name="c"><pose>-0.1 0 0.12 0 1.5708 0</pose><geometry><capsule><radius>0.18</radius><length>1.3</length></capsule></geometry></collision>'
    else:                          # standing and waving the right arm
        part('leg_l', 0, 0.1, 0.42, cyl(0.075, 0.84), pants)
        part('leg_r', 0, -0.1, 0.42, cyl(0.075, 0.84), pants)
        part('torso', 0, 0, 1.13, '<box><size>0.24 0.4 0.6</size></box>', shirt)
        part('head', 0, 0, 1.58, '<sphere><radius>0.12</radius></sphere>', skin)
        part('arm_l', 0, 0.25, 1.12, cyl(0.05, 0.58), shirt)
        part('arm_r', 0, -0.36, 1.62, cyl(0.05, 0.58), shirt, r=0.6)
        col = '<collision name="c"><pose>0 0 0.85 0 0 0</pose><geometry><capsule><radius>0.22</radius><length>1.2</length></capsule></geometry></collision>'
    return f'<model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose><link name="body">{"".join(v)}{col}</link></model>'


shirts = {'S-01': (0.66, 0.18, 0.16), 'S-03': (0.86, 0.68, 0.12)}
for p in sc['persons']:
    w(person('person_' + p['id'].replace('-', '').lower(), p['pos'][0], p['pos'][1], p['pose'], shirts.get(p['id'], (0.3, 0.3, 0.5)), p['temp_k']))
for g in sc['gaps']:
    v = g['victim']
    w(person('victim_' + v['id'].replace('-', '').lower(), v['pos'][0], v['pos'][1], 'lying', (0.25, 0.32, 0.48), 306, yaw=1.1))

o = sc['origin']
w(f'<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>'
  f'<latitude_deg>{o["lat"]}</latitude_deg><longitude_deg>{o["lon"]}</longitude_deg><elevation>{o["amsl"]}</elevation></spherical_coordinates>')
w('</world></sdf>')
open(world_path, 'w').write('\n'.join(O) + '\n')
print(f'wrote {world_path}')
print('meshes (triangles): ' + ', '.join(f'{k} {v:,}' for k, v in tris.items()) + f' · total {sum(tris.values()):,}')
print(f'site collisions: {len(COL)} · vehicles placed: {placed} · bushes: {n_bush} · poles: {len(poles)}')
