"""Scenario, site geometry and the grid planner (guide Step 19)."""
import json
import math
from dataclasses import dataclass, field


class Geo:
    """Local tangent plane: metres east (x) / north (y) of an origin. Same maths as the dashboard."""

    def __init__(self, lat0, lon0, amsl0):
        self.lat0, self.lon0, self.amsl0 = lat0, lon0, amsl0
        self.m_lat = 111320.0
        self.m_lon = 111320.0 * math.cos(math.radians(lat0))

    def ll(self, x, y):
        return self.lat0 + y / self.m_lat, self.lon0 + x / self.m_lon

    def xy(self, lat, lon):
        return (lon - self.lon0) * self.m_lon, (lat - self.lat0) * self.m_lat


def point_in_poly(x, y, p):
    c = False
    j = len(p) - 1
    for i in range(len(p)):
        if (p[i][1] > y) != (p[j][1] > y) and x < (p[j][0] - p[i][0]) * (y - p[i][1]) / (p[j][1] - p[i][1]) + p[i][0]:
            c = not c
        j = i
    return c


def dist_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def dist_polyline(px, py, pts):
    return min(dist_seg(px, py, *pts[i - 1], *pts[i]) for i in range(1, len(pts)))


def dist_poly_edge(px, py, pts):
    return min(dist_seg(px, py, *pts[i - 1], *pts[i]) for i in range(len(pts)))


def poly_area(p):
    a = 0.0
    j = len(p) - 1
    for i in range(len(p)):
        a += (p[j][0] + p[i][0]) * (p[j][1] - p[i][1])
        j = i
    return abs(a / 2)


def plan_grid(poly, alt_m, hfov_deg, overlap, inset=2.0):
    """Boustrophedon lines parallel to x (the polygon's long edge runs east-west).
    spacing = 2 h tan(hfov/2) (1 - overlap)  ->  15.2 m at 20 m with the 57 deg thermal camera."""
    footprint = 2 * alt_m * math.tan(math.radians(hfov_deg / 2))
    spacing = footprint * (1 - overlap)
    ys = [p[1] for p in poly]
    y = min(ys) + spacing / 2
    lines = []
    while y < max(ys):
        xs = []
        for i in range(len(poly)):
            (ax, ay), (bx, by) = poly[i - 1], poly[i]
            if (ay <= y <= by) or (by <= y <= ay):
                if ay != by:
                    xs.append(ax + (bx - ax) * (y - ay) / (by - ay))
        if len(xs) >= 2:
            x0, x1 = min(xs) + inset, max(xs) - inset
            if x1 - x0 > 10:
                a, b = (x0, y), (x1, y)
                lines.append((a, b) if len(lines) % 2 == 0 else (b, a))
        y += spacing
    return lines, spacing, footprint


@dataclass
class Scenario:
    raw: dict
    site: list
    geo: Geo = field(init=False)

    def __post_init__(self):
        o = self.raw['origin']
        self.geo = Geo(o['lat'], o['lon'], o['amsl'])
        m = self.raw['mission']
        self.lines, self.spacing, self.footprint = plan_grid(self.raw['polygon'], m['alt_m'], m['thermal_hfov_deg'], m['line_overlap'])
        self.area_ha = poly_area(self.raw['polygon']) / 10000
        self.buildings = [f for f in self.site if f['kind'] == 'building']
        for b in self.buildings:
            b['cx'] = sum(p[0] for p in b['pts']) / 4
            b['cy'] = sum(p[1] for p in b['pts']) / 4
        self.trees = [f for f in self.site if f['kind'] == 'tree']
        self.flood = next(f['pts'] for f in self.site if f['kind'] == 'flood')

    @classmethod
    def load(cls, scenario_path, site_path):
        return cls(json.load(open(scenario_path)), json.load(open(site_path))['features'])

    def __getattr__(self, k):
        raw = self.__dict__.get('raw')
        if raw is not None and k in raw:
            return raw[k]
        raise AttributeError(k)

    def person(self, pid):
        return next(p for p in self.raw['persons'] if p['id'] == pid)

    def site_features_ll(self):
        """Site features with lat/lon coordinates, as the dashboard 'site' message expects."""
        out = []
        for f in self.site:
            g = dict(f)
            if 'pts' in g:
                g['coords'] = [list(self.geo.ll(x, y)) for x, y in g.pop('pts')]
            if 'x' in g and 'y' in g:
                g['lat'], g['lon'] = self.geo.ll(g.pop('x'), g.pop('y'))
            out.append(g)
        return out
