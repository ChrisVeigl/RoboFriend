#!/usr/bin/env python3
"""
Build a metric robot map from the architectural floor plan floorplan.svg.

Outputs (written next to this script):
  floorplan_map.svg      the original drawing plus extra layers: floor area, drivable area,
                         keep-out zones, room labels with clear dimensions, 1 m grid and map axes
  map/occupancy.pgm      occupancy grid (ROS map_server format), walls + furniture
  map/occupancy.yaml     ROS map_server metadata (resolution, origin)
  map/drivable.png       cells the robot CENTRE may occupy (robot radius already applied)
  map/rooms.png          room index per cell (pixel value = room id, 0 = none)
  map/map.json           frame definition, scale, rooms (area, clear size, bounding box), keep-out zones

Only numpy and Pillow are needed.  Usage:
  python3 generate_map.py [--robot-radius 0.15] [--resolution 0.02] [--no-furniture]

Map frame (all outputs):
  origin  = lower-left corner of the map grid (see map.json "frame" for its place in the drawing)
  x       = to the right in the drawing (parallel to the long top facade), metres
  y       = up in the drawing, metres  -> right-handed, heading is counter-clockwise from +x
"""
import argparse, json, math, os, re, xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
SVG_IN = os.path.join(HERE, 'floorplan.svg')
SVG_OUT = os.path.join(HERE, 'floorplan_map.svg')
MAP_DIR = os.path.join(HERE, 'map')

# ---------------------------------------------------------------- scale -----------------------------
# The PDF was exported from CAD at 1:100.  1 SVG user unit = 1 px @ 96 dpi = 0.26458 mm on paper
# = 26.458 mm in reality.  Checked against the printed setting-out dimensions (460/350/410/500 cm):
# their spacing in the SVG gives 2.646-2.648 cm per unit.
M_PER_UNIT = 0.0254 / 96 * 100

# Map window in SVG user units (covers the whole building with a margin)
WIN_X0, WIN_Y0, WIN_X1, WIN_Y1 = 95.0, 365.0, 1005.0, 1200.0

# Building envelope along the centre lines of the outer walls (SVG units).  Everything outside is
# "outside" even where the drawing has door/window openings (terrace doors, facade gaps).
ENVELOPE = [(134.31, 408.84), (968.08, 408.84), (968.08, 898.67), (867.54, 898.67),
            (859.22, 1157.95), (106.34, 1128.47)]

# Areas the robot must never enter although they are not closed by black lines (SVG units).
KEEPOUT = [
    {'name': 'Staircase', 'poly': [(476.6, 671.4), (688.0, 671.4), (688.0, 839.7), (476.6, 839.7)]},
    {'name': 'Lift shafts', 'poly': [(779.0, 671.4), (873.6, 671.4), (873.6, 839.7), (779.0, 839.7)]},
]

# One seed point per room (SVG units).  Rename freely; ids follow this order.
ROOMS = [
    ('Open office', (321.8, 554.0)),
    ('Meeting B4.02', (662.0, 516.0)),
    ('Meeting B4.03', (851.0, 516.0)),
    ('Corridor', (919.0, 743.0)),
    ('Lift lobby', (726.0, 758.0)),
    ('Storage (core)', (428.0, 705.0)),
    ('WC / shower', (428.0, 784.5)),
    ('Side room', (208.0, 806.0)),
    ('Lounge / kitchen', (473.0, 1007.5)),
]
DOOR_CLOSE_M = 0.10   # gaps narrower than 2x this are closed when separating rooms

# Layers of the drawing that are hidden in floorplan_map.svg (electrical setting-out, pink dims)
HIDE_LAYERS = ['layer-oc2', 'layer-oc8', 'layer-oc22', 'layer-oc23']

# ---------------------------------------------------------------- SVG parsing -----------------------
SVGNS = '{http://www.w3.org/2000/svg}'
LABEL = '{http://www.inkscape.org/namespaces/inkscape}label'
TOK = re.compile(r'[A-Za-z]|[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?')


def parse_transform(s):
    M = np.eye(3)
    for name, args in re.findall(r'(\w+)\s*\(([^)]*)\)', s or ''):
        a = [float(x) for x in re.split(r'[ ,]+', args.strip()) if x]
        T = np.eye(3)
        if name == 'matrix':
            T = np.array([[a[0], a[2], a[4]], [a[1], a[3], a[5]], [0, 0, 1]])
        elif name == 'translate':
            T[0, 2] = a[0]; T[1, 2] = a[1] if len(a) > 1 else 0
        elif name == 'scale':
            T[0, 0] = a[0]; T[1, 1] = a[1] if len(a) > 1 else a[0]
        elif name == 'rotate':
            t = math.radians(a[0]); T[:2, :2] = [[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]]
        M = M @ T
    return M


def parse_path(d):
    """Return a list of (points, closed) sub-paths; cubic curves are flattened."""
    toks = TOK.findall(d); i = 0; cmd = None
    cur = np.zeros(2); start = np.zeros(2); subs = []; pts = []

    def num():
        nonlocal i
        v = float(toks[i]); i += 1; return v
    while i < len(toks):
        if toks[i].isalpha():
            cmd = toks[i]; i += 1
        rel = cmd.islower(); C = cmd.upper()
        if C == 'Z':
            if pts:
                pts.append(start.copy()); subs.append((pts, True)); pts = []
            cur = start.copy(); continue
        if C == 'M':
            if pts:
                subs.append((pts, False))
            p = np.array([num(), num()]); cur = cur + p if rel else p
            start = cur.copy(); pts = [cur.copy()]; cmd = 'l' if rel else 'L'; continue
        if C == 'L':
            p = np.array([num(), num()]); cur = cur + p if rel else p
        elif C == 'H':
            x = num(); cur = np.array([cur[0] + x if rel else x, cur[1]])
        elif C == 'V':
            y = num(); cur = np.array([cur[0], cur[1] + y if rel else y])
        elif C == 'C':
            c1 = np.array([num(), num()]); c2 = np.array([num(), num()]); p = np.array([num(), num()])
            if rel:
                c1, c2, p = c1 + cur, c2 + cur, p + cur
            if not pts:
                pts = [cur.copy()]
            for t in np.linspace(0, 1, 9)[1:]:
                pts.append((1-t)**3*cur + 3*(1-t)**2*t*c1 + 3*(1-t)*t*t*c2 + t**3*p)
            cur = p; continue
        else:
            raise ValueError('unsupported path command ' + cmd)
        if not pts:
            pts = [start.copy()]
        pts.append(cur.copy())
    if pts:
        subs.append((pts, False))
    return subs


def style(s, key):
    m = re.search(key + r':([^;]+)', s or '')
    return m.group(1) if m else None


def load_elements(fn):
    root = ET.parse(fn).getroot(); out = []

    def rec(e, M, layer):
        for c in e:
            tag = c.tag.replace(SVGNS, '')
            Mc = M @ parse_transform(c.get('transform'))
            if tag == 'g':
                rec(c, Mc, c.get(LABEL) or layer)
            elif tag == 'path':
                st = c.get('style', ''); d = c.get('d')
                scale = math.sqrt(abs(np.linalg.det(Mc[:2, :2])))
                for pts, closed in parse_path(d):
                    P = np.array(pts); P = (Mc[:2, :2] @ P.T).T + Mc[:2, 2]
                    out.append(dict(layer=layer, pts=P, closed=closed, curved=bool(re.search('[cC]', d)),
                                    stroke=style(st, 'stroke'), fill=style(st, 'fill'),
                                    sw=float(style(st, 'stroke-width') or 1) * scale))
    rec(root, np.eye(3), None)
    return out


def classify(e):
    """'wall' = fixed construction, 'furniture' = movable/fitted furniture, None = ignored."""
    L, st = e['layer'], e['stroke']
    grey_line = st not in (None, 'none', '#000000') and (e['fill'] in (None, 'none') or not e['closed'])
    if L in ('01_BVL', '01_SVL', '01_STL', 'KO-GIP-S'):      # walls, columns, facade, stairs
        return 'boundary' if grey_line else 'wall'           # grey dashed lintels over door openings
    if L == '01_SSVL':                                       # glazing, door leaves, lifts, WC
        if grey_line:
            return 'boundary'                                # dashed beam lines (overhead)
        if st != '#000000' or e['curved']:                   # door swing arcs
            return None
        return 'wall'
    if L == '_001_Einrichtung Neu' and st == '#000000':
        return 'furniture'
    return None


# ---------------------------------------------------------------- grid helpers ----------------------
class Grid:
    def __init__(self, res):
        self.res = res
        self.W = int(round((WIN_X1 - WIN_X0) * M_PER_UNIT / res))
        self.H = int(round((WIN_Y1 - WIN_Y0) * M_PER_UNIT / res))
        self.upp = res / M_PER_UNIT                 # SVG units per cell
        self.y_bottom = WIN_Y0 + self.H * self.upp  # SVG y of the map origin

    # SVG units <-> grid pixel (column, row; row 0 at top) <-> map metres
    def u2px(self, P):
        return [((x - WIN_X0) / self.upp, (y - WIN_Y0) / self.upp) for x, y in P]

    def px2u(self, c, r):
        return WIN_X0 + c * self.upp, WIN_Y0 + r * self.upp

    def u2m(self, x, y):
        return (x - WIN_X0) * M_PER_UNIT, (self.y_bottom - y) * M_PER_UNIT

    def m2u(self, X, Y):
        return WIN_X0 + X / M_PER_UNIT, self.y_bottom - Y / M_PER_UNIT

    def blank(self):
        return Image.new('L', (self.W, self.H), 0)


def dilate(m, r):
    """Binary dilation with an (approximate) disc of radius r cells."""
    m = m.copy()
    for i in range(int(round(r))):
        s = m.copy()
        s[1:] |= m[:-1]; s[:-1] |= m[1:]; s[:, 1:] |= m[:, :-1]; s[:, :-1] |= m[:, 1:]
        if i % 3 != 2:   # mix square and cross steps -> octagon close to a disc
            s[1:, 1:] |= m[:-1, :-1]; s[:-1, :-1] |= m[1:, 1:]; s[1:, :-1] |= m[:-1, 1:]; s[:-1, 1:] |= m[1:, :-1]
        m = s
    return m


def flood(mask, seed):
    im = Image.fromarray(mask.astype(np.uint8) * 100).copy()   # copy: fromarray may share a read-only buffer
    ImageDraw.floodfill(im, seed, 255)
    return np.array(im) == 255


def grow_labels(lab, allowed):
    lab = lab.copy()
    while True:
        new = lab.copy()
        for sl_dst, sl_src in (((slice(1, None),), (slice(None, -1),)), ((slice(None, -1),), (slice(1, None),)),
                               ((slice(None), slice(1, None)), (slice(None), slice(None, -1))),
                               ((slice(None), slice(None, -1)), (slice(None), slice(1, None)))):
            d = new[sl_dst]; s = lab[sl_src]; a = allowed[sl_dst]
            take = (d == 0) & (s > 0) & a
            d[take] = s[take]
        if (new == lab).all():
            return lab
        lab = new


def runs_through(mask_line, i):
    """Return (start, end) of the run of True values containing index i, or None."""
    if not mask_line[i]:
        return None
    a = i
    while a > 0 and mask_line[a - 1]:
        a -= 1
    b = i
    while b < len(mask_line) - 1 and mask_line[b + 1]:
        b += 1
    return a, b


def rects_from_mask(mask):
    """Merge a raster mask into rectangles (row runs, merged vertically). Returns (c0, r0, c1, r1)."""
    open_runs = {}; rects = []
    for r in range(mask.shape[0]):
        row = mask[r]
        d = np.diff(np.concatenate(([0], row.view(np.int8), [0])))
        starts = np.nonzero(d == 1)[0]; ends = np.nonzero(d == -1)[0]
        cur = {}
        for a, b in zip(starts, ends):
            key = (int(a), int(b))
            cur[key] = open_runs.pop(key, r)
        for (a, b), r0 in open_runs.items():
            rects.append((a, r0, b, r))
        open_runs = cur
    for (a, b), r0 in open_runs.items():
        rects.append((a, r0, b, mask.shape[0]))
    return rects


# ---------------------------------------------------------------- main ------------------------------
def build(args):
    g = Grid(args.resolution)
    E = load_elements(SVG_IN)

    masks = {}
    for cls in ('wall', 'furniture', 'boundary'):
        im = g.blank(); d = ImageDraw.Draw(im)
        for e in E:
            if classify(e) != cls:
                continue
            P = g.u2px(e['pts'])
            if len(P) > 1:
                d.line(P, fill=255, width=max(1, int(round(e['sw'] / g.upp))))
            if e['fill'] not in (None, 'none') and e['closed'] and len(P) > 2:
                d.polygon(P, fill=255)
        masks[cls] = np.array(im) > 0

    im = g.blank(); ImageDraw.Draw(im).polygon(g.u2px(ENVELOPE), fill=255)
    inside = np.array(im) > 0
    im = g.blank(); d = ImageDraw.Draw(im)
    for k in KEEPOUT:
        d.polygon(g.u2px(k['poly']), fill=255)
    keepout = np.array(im) > 0

    wall = masks['wall'] | ~inside | keepout
    furn = masks['furniture'] if args.furniture else np.zeros_like(wall)
    floor = ~wall                         # floor between walls (furniture ignored)
    free = floor & ~furn                  # floor not covered by furniture

    # rooms: door openings are closed by the lintel lines of the drawing, small gaps by a closing
    closed = ~dilate(~floor | masks['boundary'], DOOR_CLOSE_M / g.res)
    lab = np.zeros(wall.shape, np.int32)
    for rid, (name, seed) in enumerate(ROOMS, 1):
        c, r = (int(v) for v in g.u2px([seed])[0])
        if not closed[r, c]:
            raise SystemExit(f'seed of room "{name}" is not inside the room')
        region = flood(closed, (c, r)) & (lab == 0)
        lab[region] = rid
    main_floor = flood(floor, tuple(int(v) for v in g.u2px([ROOMS[0][1]])[0]))
    lab = grow_labels(lab, main_floor | (lab > 0))
    lab[~floor] = 0

    # robot centre configuration space: keep robot radius away from walls and furniture
    cspace = ~dilate(~free, args.robot_radius / g.res)
    def nearest(mask, seed):
        c, r = g.u2px([seed])[0]; rr, cc = np.nonzero(mask)
        if len(rr) == 0:
            return None
        k = np.argmin((rr - r) ** 2 + (cc - c) ** 2); return int(cc[k]), int(rr[k])
    drivable = flood(cspace, nearest(cspace, ROOMS[0][1]))       # reachable from the open office
    for rid, (name, seed) in enumerate(ROOMS, 1):
        if not (cspace & (lab == rid)).any():
            print(f'note: "{name}": no room for a robot of radius {args.robot_radius} m')
        elif not (drivable & (lab == rid)).any():
            print(f'note: "{name}" is not reachable from the open office for a robot of radius '
                  f'{args.robot_radius} m (door too narrow or blocked)')
    cell_m2 = g.res ** 2

    # ---- room statistics -------------------------------------------------------------------------
    rooms = []
    for rid, (name, seed) in enumerate(ROOMS, 1):
        m = lab == rid
        rows, cols = np.nonzero(m)
        cy, cx = rows.mean(), cols.mean()
        # clear (wall-to-wall) width / depth through the room centre, measured on walls-only floor
        ci, ri = int(round(cx)), int(round(cy))
        if not m[ri, ci]:   # L-shaped room: use the room cell nearest to the centroid
            k = np.argmin((rows - cy) ** 2 + (cols - cx) ** 2); ri, ci = int(rows[k]), int(cols[k])
        lab_c = (ci, ri)
        off = int(round(0.9 / g.res))   # put the dimension lines 0.9 m beside the label
        if m[min(ri + off, m.shape[0] - 1), ci] and m[ri, min(ci + 2 * off, m.shape[1] - 1)]:
            ri, ci = ri + off, ci + 2 * off
        h = runs_through(m[ri], ci); v = runs_through(m[:, ci], ri)
        x0u, yu = g.px2u(h[0], ri + 0.5); x1u, _ = g.px2u(h[1] + 1, ri + 0.5)
        xu, y0u = g.px2u(ci + 0.5, v[0]); _, y1u = g.px2u(ci + 0.5, v[1] + 1)
        bx0, by1 = g.u2m(*g.px2u(cols.min(), rows.min())); bx1, by0 = g.u2m(*g.px2u(cols.max() + 1, rows.max() + 1))
        cxm, cym = g.u2m(*g.px2u(cx + 0.5, cy + 0.5))
        rooms.append(dict(
            id=rid, name=name,
            floor_area_m2=round(m.sum() * cell_m2, 2),
            free_area_m2=round((m & free).sum() * cell_m2, 2),
            drivable_centre_area_m2=round((m & drivable).sum() * cell_m2, 2),
            clear_width_m=round((h[1] - h[0] + 1) * g.res, 2),
            clear_depth_m=round((v[1] - v[0] + 1) * g.res, 2),
            width_line_m=[[round(v_, 3) for v_ in g.u2m(x0u, yu)], [round(v_, 3) for v_ in g.u2m(x1u, yu)]],
            depth_line_m=[[round(v_, 3) for v_ in g.u2m(xu, y0u)], [round(v_, 3) for v_ in g.u2m(xu, y1u)]],
            bbox_m=dict(x_min=round(bx0, 3), y_min=round(by0, 3), x_max=round(bx1, 3), y_max=round(by1, 3)),
            centroid_m=[round(cxm, 3), round(cym, 3)],
            _svg=dict(h=(x0u, x1u, yu), v=(y0u, y1u, xu), c=g.px2u(lab_c[0] + 0.5, lab_c[1] + 0.5)),
        ))

    # ---- raster outputs --------------------------------------------------------------------------
    os.makedirs(MAP_DIR, exist_ok=True)
    occ = np.full(wall.shape, 254, np.uint8)        # free
    occ[furn] = 0; occ[wall] = 0                     # occupied
    occ[~inside] = 205                               # unknown / outside the building
    occ_img = Image.fromarray(occ[::1])              # row 0 = top = max y (ROS convention)
    occ_img.save(os.path.join(MAP_DIR, 'occupancy.pgm'))
    with open(os.path.join(MAP_DIR, 'occupancy.yaml'), 'w') as f:
        f.write('image: occupancy.pgm\n'
                f'resolution: {g.res}\n'
                'origin: [0.0, 0.0, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n')
    Image.fromarray((drivable * 255).astype(np.uint8)).save(os.path.join(MAP_DIR, 'drivable.png'))
    Image.fromarray(lab.astype(np.uint8)).save(os.path.join(MAP_DIR, 'rooms.png'))

    # landmarks: inner corners that are easy to find on site (for setting the start pose)
    def lm(name, xu, yu):
        X, Y = g.u2m(xu, yu); return dict(name=name, x_m=round(X, 3), y_m=round(Y, 3))
    meta = dict(
        source='floorplan.svg (CAD export, scale 1:100)',
        frame=dict(
            description='Map frame: origin = lower-left corner of the map grid, x to the right of the '
                        'drawing (parallel to the top facade), y up in the drawing, metres. Right-handed: '
                        'heading theta is counter-clockwise from +x. Same handedness as the robot frame '
                        '(x forward, y left).',
            svg_units_to_map='x_m = (u - %.4f) * %.8f ;  y_m = (%.4f - v) * %.8f' %
                             (WIN_X0, M_PER_UNIT, g.y_bottom, M_PER_UNIT),
            metres_per_svg_unit=M_PER_UNIT,
            map_size_m=[round(g.W * g.res, 3), round(g.H * g.res, 3)],
        ),
        grid=dict(resolution_m=g.res, width_cells=g.W, height_cells=g.H,
                  cell_of_point='col = floor(x_m / res), row = height_cells - 1 - floor(y_m / res)',
                  files=dict(occupancy='map/occupancy.pgm (0 = occupied, 254 = free, 205 = outside)',
                             drivable='map/drivable.png (255 = robot centre may be here)',
                             rooms='map/rooms.png (pixel value = room id)')),
        robot_radius_m=args.robot_radius,
        furniture_is_obstacle=args.furniture,
        landmarks=[lm('Inner corner top-left (open office)', *ENV_INNER['tl']),
                   lm('Inner corner top-right (meeting B4.03)', *ENV_INNER['tr']),
                   lm('Inner corner bottom-left (lounge)', *ENV_INNER['bl'])],
        rooms=[{k: v for k, v in r.items() if not k.startswith('_')} for r in rooms],
        keepout=[dict(name=k['name'], polygon_m=[[round(c, 3) for c in g.u2m(*p)] for p in k['poly']])
                 for k in KEEPOUT],
        totals=dict(floor_area_m2=round(sum(r['floor_area_m2'] for r in rooms), 2),
                    drivable_centre_area_m2=round(drivable.sum() * cell_m2, 2)),
    )
    with open(os.path.join(MAP_DIR, 'map.json'), 'w') as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)

    write_svg(g, floor, free, drivable, rooms, args)
    print(json.dumps(meta['totals']))
    for r in meta['rooms']:
        print(f"{r['id']:2d} {r['name']:18s} {r['clear_width_m']:5.2f} x {r['clear_depth_m']:5.2f} m  "
              f"floor {r['floor_area_m2']:6.2f} m2  drivable(centre) {r['drivable_centre_area_m2']:6.2f} m2")


# inner wall corners used as landmarks (SVG units, read from the wall geometry)
ENV_INNER = {'tl': (141.9, 414.9), 'tr': (962.0, 414.9), 'bl': (113.9, 1123.2)}


# ---------------------------------------------------------------- SVG output ------------------------
def write_svg(g, floor, free, drivable, rooms, args):
    def path_from_mask(mask):
        parts = []
        for c0, r0, c1, r1 in rects_from_mask(mask):
            x, y = g.px2u(c0, r0)
            parts.append('M%.2f %.2fh%.2fv%.2fh%.2fz' % (x, y, (c1 - c0) * g.upp, (r1 - r0) * g.upp,
                                                         -(c1 - c0) * g.upp))
        return ''.join(parts)

    def layer(lid, label, body, locked=False):
        lk = ' sodipodi:insensitive="true"' if locked else ''
        return (f'<g inkscape:groupmode="layer" id="{lid}" inkscape:label="{label}"{lk}>\n{body}\n</g>\n')

    under = layer('robot-floor', 'ROBOT 1 floor (between walls)',
                  f'<path style="fill:#e3f1fb;stroke:none" d="{path_from_mask(floor & ~free)}"/>\n'
                  f'<path style="fill:#c8ecc8;stroke:none" d="{path_from_mask(free)}"/>', True)
    under += layer('robot-drivable', f'ROBOT 2 drivable (robot centre, r={args.robot_radius} m)',
                   f'<path style="fill:#5cbf6a;fill-opacity:0.55;stroke:none" d="{path_from_mask(drivable)}"/>',
                   True)
    ko = ''.join('<path style="fill:#fbd5d4;stroke:#e53935;stroke-width:0.8;'
                 'stroke-dasharray:3,2" d="M%s Z"/>' % ' L'.join('%.2f %.2f' % p for p in k['poly'])
                 + '<text x="%.2f" y="%.2f" style="font:bold 7px sans-serif;fill:#c62828;text-anchor:middle">'
                 'NO GO: %s</text>' % (sum(p[0] for p in k['poly']) / 4, sum(p[1] for p in k['poly']) / 4 + 2,
                                       k['name'])
                 for k in KEEPOUT)
    under += layer('robot-keepout', 'ROBOT 3 keep-out zones', ko)

    # 1 m grid + axes + coordinate labels
    gw, gh = g.W * g.res, g.H * g.res
    grid = []
    for X in range(0, int(gw) + 1):
        x, y0 = g.m2u(X, 0); _, y1 = g.m2u(X, gh)
        grid.append(f'<path d="M{x:.2f} {y0:.2f}V{y1:.2f}" style="stroke:#1e88e5;stroke-opacity:'
                    f'{0.45 if X % 5 == 0 else 0.18};stroke-width:{0.5 if X % 5 == 0 else 0.3};fill:none"/>')
        grid.append(f'<text x="{x:.2f}" y="{y1 - 2:.2f}" style="font:6px sans-serif;fill:#1565c0;'
                    f'text-anchor:middle">{X}</text>')
    for Y in range(0, int(gh) + 1):
        x0, y = g.m2u(0, Y); x1, _ = g.m2u(gw, Y)
        grid.append(f'<path d="M{x0:.2f} {y:.2f}H{x1:.2f}" style="stroke:#1e88e5;stroke-opacity:'
                    f'{0.45 if Y % 5 == 0 else 0.18};stroke-width:{0.5 if Y % 5 == 0 else 0.3};fill:none"/>')
        grid.append(f'<text x="{x0 - 2:.2f}" y="{y + 2:.2f}" style="font:6px sans-serif;fill:#1565c0;'
                    f'text-anchor:end">{Y}</text>')
    ox, oy = g.m2u(0, 0); ax, _ = g.m2u(1.5, 0); _, ay = g.m2u(0, 1.5)
    grid.append(f'<path d="M{ox:.2f} {oy:.2f}H{ax:.2f}" style="stroke:#d32f2f;stroke-width:1.6;fill:none"/>'
                f'<path d="M{ax:.2f} {oy:.2f}l-5 -2.5v5z" style="fill:#d32f2f"/>'
                f'<text x="{ax + 3:.2f}" y="{oy + 2.5:.2f}" style="font:bold 8px sans-serif;fill:#d32f2f">x</text>'
                f'<path d="M{ox:.2f} {oy:.2f}V{ay:.2f}" style="stroke:#2e7d32;stroke-width:1.6;fill:none"/>'
                f'<path d="M{ox:.2f} {ay:.2f}l-2.5 5h5z" style="fill:#2e7d32"/>'
                f'<text x="{ox - 3:.2f}" y="{ay - 2:.2f}" style="font:bold 8px sans-serif;fill:#2e7d32;'
                f'text-anchor:end">y</text>'
                f'<circle cx="{ox:.2f}" cy="{oy:.2f}" r="1.6" style="fill:#000"/>'
                f'<text x="{ox + 3:.2f}" y="{oy + 9:.2f}" style="font:7px sans-serif;fill:#000">'
                f'origin (0, 0) – grid 1 m, labels in m</text>')
    over = layer('robot-grid', 'ROBOT 4 metric grid (1 m)', '\n'.join(grid))

    # room labels and clear dimensions (text placed beside the label box, never under it)
    dims, labels = [], []
    col = '#0d47a1'
    for r in rooms:
        s = r['_svg']; cx, cy = s['c']
        (x0, x1, yh), (y0, y1, xv) = s['h'], s['v']
        small = r['floor_area_m2'] < 12
        fs = 0.72 if small else 1.0
        lines = [(r['name'], 'bold', 8 * fs),
                 (f'{r["clear_width_m"]:.2f} × {r["clear_depth_m"]:.2f} m clear', 'normal', 6 * fs),
                 (f'floor {r["floor_area_m2"]:.1f} m² · drivable {r["drivable_centre_area_m2"]:.1f} m²', 'normal', 6 * fs)]
        w = max(len(l) * sz * 0.56 for l, _, sz in lines) + 4
        hgt = sum(sz for _, _, sz in lines) + 7 * fs + 2
        bx0, bx1, by0, by1 = cx - w / 2, cx + w / 2, cy - lines[0][2] - 1.5, cy - lines[0][2] - 1.5 + hgt
        labels.append(f'<rect x="{bx0:.2f}" y="{by0:.2f}" width="{w:.2f}" height="{hgt:.2f}" rx="2" '
                      f'style="fill:#ffffff;fill-opacity:0.9;stroke:{col};stroke-width:0.4"/>')
        yy = cy
        for k, (txt, weight, sz) in enumerate(lines):
            labels.append(f'<text x="{cx:.2f}" y="{yy:.2f}" style="font-weight:{weight};font-size:{sz:.1f}px;'
                          f'font-family:sans-serif;fill:{col};text-anchor:middle">{txt}</text>')
            yy += sz + 1.5 if k == 0 else sz + 1

        def place(a0, a1, b0, b1, cross, c0, c1, tw):
            """centre of the text along a line a0..a1; avoid the label box b0..b1 if the line crosses it"""
            mid = (a0 + a1) / 2
            if not (c0 - 9 < cross < c1 + 9) or mid + tw / 2 < b0 or mid - tw / 2 > b1:
                return mid
            left, right = b0 - a0, a1 - b1
            return (a0 + b0) / 2 if left >= right else (b1 + a1) / 2

        dfs = 7 * fs; t = 2.5 * fs
        tw = 4.2 * dfs * 0.6 + 2
        dims.append(f'<path d="M{x0:.2f} {yh:.2f}H{x1:.2f}M{x0:.2f} {yh - t:.2f}v{2 * t:.2f}M{x1:.2f} {yh - t:.2f}v{2 * t:.2f}'
                    f'M{x0 - 1.5:.2f} {yh + 1.5:.2f}l3 -3M{x1 - 1.5:.2f} {yh + 1.5:.2f}l3 -3" '
                    f'style="stroke:{col};stroke-width:0.6;fill:none"/>')
        mx = place(x0, x1, bx0, bx1, yh, by0, by1, tw)
        dims.append(f'<text x="{mx:.2f}" y="{yh - 1.6:.2f}" style="font-weight:bold;font-size:{dfs:.1f}px;'
                    f'font-family:sans-serif;fill:{col};text-anchor:middle">{r["clear_width_m"]:.2f} m</text>')
        dims.append(f'<path d="M{xv:.2f} {y0:.2f}V{y1:.2f}M{xv - t:.2f} {y0:.2f}h{2 * t:.2f}M{xv - t:.2f} {y1:.2f}h{2 * t:.2f}'
                    f'M{xv - 1.5:.2f} {y0 + 1.5:.2f}l3 -3M{xv - 1.5:.2f} {y1 + 1.5:.2f}l3 -3" '
                    f'style="stroke:{col};stroke-width:0.6;fill:none"/>')
        my = place(y0, y1, by0, by1, xv, bx0, bx1, tw)
        dims.append(f'<text transform="translate({xv - 1.6:.2f},{my:.2f}) rotate(-90)" style="font-weight:bold;'
                    f'font-size:{dfs:.1f}px;font-family:sans-serif;fill:{col};text-anchor:middle">'
                    f'{r["clear_depth_m"]:.2f} m</text>')
    dims += labels
    over += layer('robot-dims', 'ROBOT 5 room labels and clear dimensions', '\n'.join(dims))

    # legend
    lx, ly = 1010, 420
    legend = [f'<rect x="{lx}" y="{ly}" width="190" height="122" rx="3" style="fill:#fff;stroke:#555;stroke-width:0.5"/>',
              f'<text x="{lx + 6}" y="{ly + 12}" style="font:bold 8px sans-serif">Robot map legend</text>']
    items = [('#c8ecc8', 'floor free of walls and furniture'),
             ('#e3f1fb', 'floor under furniture (tables, kitchen)'),
             ('#5cbf6a', f'drivable: robot centre, radius {args.robot_radius} m'),
             ('#f8c9c8', 'keep-out zone (stairs, lifts)')]
    for k, (c, t) in enumerate(items):
        legend.append(f'<rect x="{lx + 6}" y="{ly + 20 + k * 11}" width="12" height="7" style="fill:{c};stroke:#777;stroke-width:0.3"/>'
                      f'<text x="{lx + 22}" y="{ly + 26 + k * 11}" style="font:6px sans-serif">{t}</text>')
    notes = ['Scale 1:100 — 1 SVG unit = 26.458 mm.',
             'Map frame: origin lower-left of grid, x right, y up (m),',
             'heading counter-clockwise from +x.',
             'Room sizes = clear wall-to-wall dimension through room centre.',
             'Grid data: map/occupancy.pgm|yaml, map/drivable.png, map/map.json',
             'Regenerate: python3 generate_map.py --robot-radius 0.15']
    for k, t in enumerate(notes):
        legend.append(f'<text x="{lx + 6}" y="{ly + 72 + k * 8}" style="font:5.5px sans-serif;fill:#333">{t}</text>')
    over += layer('robot-legend', 'ROBOT 6 legend', '\n'.join(legend))

    src = open(SVG_IN, encoding='utf-8').read()
    for lid in HIDE_LAYERS:
        src = src.replace(f'id="{lid}"', f'id="{lid}" style="display:none"', 1)
    i = src.index('</sodipodi:namedview>') + len('</sodipodi:namedview>')
    src = src[:i] + '\n' + under + src[i:]
    j = src.rindex('</svg>')
    src = src[:j] + over + src[j:]
    with open(SVG_OUT, 'w', encoding='utf-8') as f:
        f.write(src)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot-radius', type=float, default=0.15,
                    help='robot footprint radius + safety margin in metres (default 0.15)')
    ap.add_argument('--resolution', type=float, default=0.02, help='grid cell size in metres (default 0.02)')
    ap.add_argument('--no-furniture', dest='furniture', action='store_false',
                    help='do not treat furniture as obstacle')
    build(ap.parse_args())
