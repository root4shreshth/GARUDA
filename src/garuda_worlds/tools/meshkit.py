"""
Tiny mesh toolkit for generating detailed, low-draw-call Gazebo scenery.

Everything is built in world coordinates (z up, metres) and written as one Wavefront OBJ
per scenery group, with one material per colour. Gazebo then draws a few large meshes
instead of hundreds of separate boxes, which keeps the simulation close to real time.
Faces of closed primitives are oriented outward automatically.
"""
import math
from collections import defaultdict


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a):
    l = math.sqrt(_dot(a, a)) or 1.0
    return (a[0] / l, a[1] / l, a[2] / l)


def rot(yaw=0.0, pitch=0.0, roll=0.0):
    """Rotation matrix Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def apply(R, p, t=(0, 0, 0)):
    return (R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t[0],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t[1],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t[2])


class Mesh:
    def __init__(self):
        self.v, self.n = [], []
        self.faces = defaultdict(list)          # material -> [(vertex ids, normal id)]

    def face(self, mat, pts, center=None, normal=None):
        """Add a planar convex polygon. With center, the face is turned to point away from it."""
        if normal is None:
            nx = ny = nz = 0.0
            for i in range(len(pts)):
                a, b = pts[i], pts[(i + 1) % len(pts)]
                nx += (a[1] - b[1]) * (a[2] + b[2])
                ny += (a[2] - b[2]) * (a[0] + b[0])
                nz += (a[0] - b[0]) * (a[1] + b[1])
            normal = _norm((nx, ny, nz))
        if center is not None:
            fc = tuple(sum(p[k] for p in pts) / len(pts) for k in range(3))
            if _dot(normal, _sub(fc, center)) < 0:
                pts = list(reversed(pts))
                normal = (-normal[0], -normal[1], -normal[2])
        base = len(self.v)
        self.v.extend(pts)
        self.n.append(normal)
        self.faces[mat].append((tuple(range(base + 1, base + len(pts) + 1)), len(self.n)))

    # ---------------------------------------------------------------- primitives
    def box(self, mat, c, size, yaw=0.0, pitch=0.0, roll=0.0, bottom=False, top_mat=None):
        sx, sy, sz = size[0] / 2, size[1] / 2, size[2] / 2
        R = rot(yaw, pitch, roll)
        P = [apply(R, (x, y, z), c) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
        # indices: x*4 + y*2 + z
        quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (1, 3, 7, 5)]
        if bottom:
            quads.append((0, 4, 6, 2))
        for q in quads:
            m = top_mat if (top_mat and q == (1, 3, 7, 5)) else mat
            self.face(m, [P[i] for i in q], center=c)

    def cylinder(self, mat, p0, p1, r, n=8, caps=True, r1=None):
        """Cylinder (or frustum with r1) from p0 to p1."""
        r1 = r if r1 is None else r1
        ax = _sub(p1, p0)
        L = math.sqrt(_dot(ax, ax))
        if L < 1e-6:
            return
        w = _norm(ax)
        tmp = (1, 0, 0) if abs(w[0]) < 0.9 else (0, 1, 0)
        u = _norm(_cross(w, tmp))
        v = _cross(w, u)
        c = tuple((p0[k] + p1[k]) / 2 for k in range(3))
        ring0, ring1 = [], []
        for i in range(n):
            a = 2 * math.pi * i / n
            d = (math.cos(a) * u[0] + math.sin(a) * v[0], math.cos(a) * u[1] + math.sin(a) * v[1], math.cos(a) * u[2] + math.sin(a) * v[2])
            ring0.append((p0[0] + d[0] * r, p0[1] + d[1] * r, p0[2] + d[2] * r))
            ring1.append((p1[0] + d[0] * r1, p1[1] + d[1] * r1, p1[2] + d[2] * r1))
        for i in range(n):
            j = (i + 1) % n
            if r1 > 1e-6:
                self.face(mat, [ring0[i], ring0[j], ring1[j], ring1[i]], center=c)
            else:
                self.face(mat, [ring0[i], ring0[j], p1], center=c)
        if caps:
            self.face(mat, ring0, center=c)
            if r1 > 1e-6:
                self.face(mat, ring1, center=c)

    def tube(self, mat, p0, p1, r=0.03, n=4):
        self.cylinder(mat, p0, p1, r, n=n, caps=False)

    def sphere(self, mat, c, r, sx=1.0, sy=1.0, sz=1.0, subdiv=1, jitter=None):
        t = (1 + math.sqrt(5)) / 2
        verts = [_norm(p) for p in [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
                                     (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]]
        tris = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
                (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
        for _ in range(subdiv):
            cache, nt = {}, []
            def mid(a, b):
                k = (min(a, b), max(a, b))
                if k not in cache:
                    verts.append(_norm(tuple((verts[a][i] + verts[b][i]) / 2 for i in range(3))))
                    cache[k] = len(verts) - 1
                return cache[k]
            for a, b, cc in tris:
                ab, bc, ca = mid(a, b), mid(b, cc), mid(cc, a)
                nt += [(a, ab, ca), (b, bc, ab), (cc, ca, bc), (ab, bc, ca)]
            tris = nt
        P = []
        for i, p in enumerate(verts):
            k = 1.0 + (jitter(i) if jitter else 0.0)
            P.append((c[0] + p[0] * r * sx * k, c[1] + p[1] * r * sy * k, c[2] + p[2] * r * sz * k))
        for a, b, cc in tris:
            self.face(mat, [P[a], P[b], P[cc]], center=c)

    def cone(self, mat, base, r, h, n=8):
        self.cylinder(mat, base, (base[0], base[1], base[2] + h), r, n=n, r1=0.0)

    def quad(self, mat, pts):
        """One-sided flat polygon (normal from winding)."""
        self.face(mat, pts)

    def flat_rect(self, mat, c, length, width, yaw, z):
        """Horizontal rectangle facing up (road markings, pads)."""
        R = rot(yaw)
        P = [apply(R, (x, y, 0), (c[0], c[1], z)) for x, y in ((-length / 2, -width / 2), (length / 2, -width / 2), (length / 2, width / 2), (-length / 2, width / 2))]
        self.face(mat, P, normal=(0, 0, 1))

    def wall_rect(self, mat, a, b, z0, z1, normal_xy, offset=0.03):
        """Vertical rectangle on a facade from a to b (xy points) between heights z0..z1, pushed out by offset."""
        nx, ny = normal_xy
        ox, oy = nx * offset, ny * offset
        P = [(a[0] + ox, a[1] + oy, z0), (b[0] + ox, b[1] + oy, z0), (b[0] + ox, b[1] + oy, z1), (a[0] + ox, a[1] + oy, z1)]
        self.face(mat, P, center=(a[0] - nx, a[1] - ny, (z0 + z1) / 2))

    def gable_roof(self, roof_mat, gable_mat, c, length, width, base_z, rise, yaw, overhang=0.35):
        """Pitched roof with the ridge along 'length'."""
        R = rot(yaw)
        L, W = length / 2 + overhang, width / 2 + overhang
        p = lambda x, y, z: apply(R, (x, y, z), (c[0], c[1], 0))
        e1, e2, e3, e4 = p(-L, -W, base_z), p(L, -W, base_z), p(L, W, base_z), p(-L, W, base_z)
        r1, r2 = p(-L, 0, base_z + rise), p(L, 0, base_z + rise)
        cc = (c[0], c[1], base_z + rise * 0.3)
        self.face(roof_mat, [e1, e2, r2, r1], center=cc)
        self.face(roof_mat, [e3, e4, r1, r2], center=cc)
        g1, g2 = p(-length / 2, -width / 2, base_z), p(-length / 2, width / 2, base_z)
        g3, g4 = p(length / 2, -width / 2, base_z), p(length / 2, width / 2, base_z)
        self.face(gable_mat, [g1, g2, p(-length / 2, 0, base_z + rise * (width / 2) / W)], center=cc)
        self.face(gable_mat, [g3, g4, p(length / 2, 0, base_z + rise * (width / 2) / W)], center=cc)

    # ---------------------------------------------------------------- output
    def write(self, obj_path, materials):
        """materials: name -> (r, g, b) or (r, g, b, emissive_strength)."""
        import os
        mtl_name = os.path.splitext(os.path.basename(obj_path))[0] + '.mtl'
        with open(os.path.join(os.path.dirname(obj_path), mtl_name), 'w') as f:
            for name in self.faces:
                col = materials[name]
                r, g, b = col[:3]
                f.write(f'newmtl {name}\nKa {r * 0.6:.3f} {g * 0.6:.3f} {b * 0.6:.3f}\nKd {r:.3f} {g:.3f} {b:.3f}\nKs 0.04 0.04 0.04\nNs 8\nd 1\nillum 2\n')
                if len(col) > 3 and col[3] > 0:
                    f.write(f'Ke {r * col[3]:.3f} {g * col[3]:.3f} {b * col[3]:.3f}\n')
                f.write('\n')
        with open(obj_path, 'w') as f:
            f.write(f'# generated by garuda_worlds/tools/meshkit.py\nmtllib {mtl_name}\n')
            f.write(''.join(f'v {x:.2f} {y:.2f} {z:.2f}\n' for x, y, z in self.v))
            f.write(''.join(f'vn {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in self.n))
            for name, fl in self.faces.items():
                f.write(f'g {name}\nusemtl {name}\n')
                f.write(''.join('f ' + ' '.join(f'{i}//{ni}' for i in ids) + '\n' for ids, ni in fl))
        return sum(len(ids) - 2 for fl in self.faces.values() for ids, _ in fl)
