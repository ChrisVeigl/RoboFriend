#!/usr/bin/env python3
"""
Test of scan_overlay.py with made-up recordings.

    python3 scan_overlay_test.py

A robot with a perfect position drives along the paths of the exported map through a "real world"
that differs from the plan: a box stands on free floor, and a piece of what is drawn is missing.
The distance sensor is a ray cast through that world. The overlay must show the box as UNKNOWN and
the missing piece as SEEN THROUGH, and nothing else. Nothing in map/ or floorplan.svg is changed:
all output goes to a temporary folder.
"""

import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np
from PIL import Image

import scan_overlay as so

fails = 0


def check(ok, what):
    global fails
    print(('PASS  ' if ok else 'FAIL  ') + what)
    if not ok:
        fails += 1


def nav_edges():
    """Polylines of the paths in the homebase frame (mm)."""
    edges, cur = [], None
    with open(so.NAV_FILE, encoding='utf-8') as f:
        for line in f:
            p = line.split()
            if p[:1] == ['EDGE']:
                cur = []
                edges.append(cur)
            elif p[:1] == ['V'] and cur is not None:
                cur.append((float(p[1]), float(p[2])))
    return edges


def drive(ov, world, edges, file, crc, step_mm=60.0):
    """Write a recording of a drive along the paths through `world` (True = something is there)."""
    res = ov.res
    with open(file, 'w', encoding='utf-8') as f:
        f.write(json.dumps(dict(type='tofrec', version=1, robot='test', nav_crc=crc)) + '\n')
        t = 0
        for line in edges:
            for (x0, y0), (x1, y1) in zip(line, line[1:]):
                n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step_mm))
                th = math.atan2(y1 - y0, x1 - x0)
                for i in range(n):
                    x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
                    zones = []
                    for col in range(8):
                        az = th + math.radians((3.5 - col) * 5.625)
                        for d in np.arange(100.0, 3500.0, res * 500):          # half a cell per step
                            px = x + math.cos(th) * so.SENSOR_X_MM + math.cos(az) * d
                            py = y + math.sin(th) * so.SENSOR_X_MM + math.sin(az) * d
                            c, r = ov.to_cells(np.array([px]), np.array([py]))
                            c, r = int(c[0]), int(r[0])
                            if not (0 <= c < ov.W and 0 <= r < ov.H):
                                break
                            if world[r, c]:
                                # the point in the robot frame (x forward from the axle centre, y left)
                                fx = so.SENSOR_X_MM + math.cos(az - th) * d
                                fy = math.sin(az - th) * d
                                zones.append([24 + col, 5, round(fx), round(fy), 150])
                                break
                    t += 66
                    f.write(json.dumps(dict(t=t, x=round(x), y=round(y), th=round(math.degrees(th), 2), s='FOLLOW',
                                            f=1, z=zones), separators=(',', ':')) + '\n')


def near(items, x, y, dist):
    return [d for d in items if math.hypot(d['x_m'] - x, d['y_m'] - y) <= dist]


def main():
    tmp = tempfile.mkdtemp(prefix='scan_overlay_test_')
    so.OVERLAY, so.PREVIEW, so.REPORT = (os.path.join(tmp, n) for n in ('overlay.png', 'preview.png', 'report.json'))

    ov = so.Overlay()
    edges = nav_edges()
    res = ov.res
    cells = lambda m: int(round(m / res))                                      # noqa: E731

    # ---- the plan as the world: nothing to report ----
    plain = os.path.join(tmp, 'plain.jsonl')
    drive(ov, ov.drawn, edges, plain, ov.nav_crc)
    rep = so.build([plain], quiet=True)
    check(rep['recordings'] == ['plain.jsonl'] and rep['cells_seen'] > 300, f'a drive is read: {rep["cells_seen"]} cells seen')
    check(rep['unknown'] == [] and rep['seen_through'] == [], 'a world like the plan gives no differences')
    im = Image.open(so.OVERLAY)
    check(im.size == (ov.W, ov.H) and im.mode == 'RGBA' and os.path.exists(so.PREVIEW),
          'the overlay has the size of the map grid; a preview is written')
    a = np.array(im)
    red = (a[..., 3] > 0) & (a[..., 0] == so.COLORS['wall'][0]) & (a[..., 2] == so.COLORS['wall'][2])
    near_plan = so.gm.dilate(ov.drawn, 2)
    check(red.sum() > 300 and (red & ~near_plan).sum() == 0, 'every red point lies on something drawn in the plan')

    # ---- a box on free floor ----
    # beside a path, with free floor all around
    box = None
    clear = ~so.gm.dilate(~ov.free, cells(0.45))
    for line in edges:
        for (x0, y0), (x1, y1) in zip(line, line[1:]):
            th = math.atan2(y1 - y0, x1 - x0)
            mx, my = (x0 + x1) / 2 + math.cos(th) * 900 - math.sin(th) * 250, (y0 + y1) / 2 + math.sin(th) * 900 + math.cos(th) * 250
            c, r = ov.to_cells(np.array([mx]), np.array([my]))
            c, r = int(c[0]), int(r[0])
            if 0 <= c < ov.W and 0 <= r < ov.H and clear[r, c] and math.hypot(x1 - x0, y1 - y0) > 1500:
                box = (c, r)
                break
        if box:
            break
    check(box is not None, 'the map has a free place beside a path for the test box')
    if box is None:
        return 1
    world = ov.drawn.copy()
    h = cells(0.15)
    world[box[1] - h:box[1] + h, box[0] - h:box[0] + h] = True                 # 30 x 30 cm
    bx, by = (box[0] + 0.5) * res, (ov.H - box[1] - 0.5) * res

    boxed = os.path.join(tmp, 'boxed.jsonl')
    drive(ov, world, edges, boxed, ov.nav_crc)
    rep = so.build([boxed], quiet=True)
    hit = near(rep['unknown'], bx, by, 0.3)
    check(len(hit) >= 1 and len(rep['unknown']) == len(hit), f'the box is reported as UNKNOWN at its place, and nothing else: {rep["unknown"]}')
    a = np.array(Image.open(so.OVERLAY))
    magenta = (a[..., 0] == so.COLORS['unknown'][0]) & (a[..., 1] == so.COLORS['unknown'][1]) & (a[..., 3] == 255)
    rows, cols = np.nonzero(magenta)
    check(len(rows) > 0 and abs(cols.mean() - box[0]) < h + 3 and abs(rows.mean() - box[1]) < h + 3,
          'it is painted magenta in the overlay')

    # seen in both recordings: strong. (The box hides a piece of wall from one of them: that piece may be
    # pale, where rays passing beside the box came near it. The overlay has the size of the map grid.)
    rep = so.build([boxed, plain], quiet=True)
    a = np.array(Image.open(so.OVERLAY))
    wall_px = (a[..., 0] == so.COLORS['wall'][0]) & (a[..., 1] == so.COLORS['wall'][1])
    each = []
    for f in (boxed, plain):
        o = so.Overlay()
        o.add(f, *so.read_recording(f)[1:])
        each.append(o.wall > 0)
    both = each[0] & each[1]
    pale = wall_px & (a[..., 3] != 255)
    check(len(rep['recordings']) == 2 and (wall_px & both).sum() > 300 and (a[..., 3][wall_px & both] == 255).all()
          and not (pale & both).any(), f'walls seen in both recordings are painted strong ({pale.sum()} pale pixels, '
                                       f'all of them hidden by the box in one recording)')
    # Two recordings from the homebase, looking the same way: the first sees something 1 m ahead, the
    # second looks past that place and sees something at 2 m. The thing at 1 m has gone: pale.
    def one_frame(name, dist):
        path = os.path.join(tmp, name)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(json.dumps(dict(type='tofrec', version=1, nav_crc=ov.nav_crc)) + '\n')
            for k in range(3):
                f.write(json.dumps(dict(t=k * 66, x=0, y=0, th=0, s='IDLE', f=1, z=[[27, 5, dist, 0, 150]])) + '\n')
        return path

    two = so.Overlay()
    for f in (one_frame('near.jsonl', 1000), one_frame('far.jsonl', 2000)):
        two.add(f, *so.read_recording(f)[1:])
    once = (two.wall == 1) & (two.covered > 1)
    c1, r1 = (int(v[0]) for v in two.to_cells(np.array([1000.0]), np.array([0.0])))
    c2, r2 = (int(v[0]) for v in two.to_cells(np.array([2000.0]), np.array([0.0])))
    check(two.wall[r1, c1] == 1 and once[r1, c1] and two.wall[r2, c2] == 1 and not once[r2, c2],
          'what one recording saw and a later one looked past is marked as seen once (painted pale)')

    # ---- something drawn is missing in the world ----
    # A piece of a thin wall (at most 25 cm thick, floor on both sides) that a path runs towards: the sensor
    # looks forward (+-22 degrees), so only a gap ahead is crossed by many rays; behind a missing piece of an
    # outer wall, of a large solid block or of a wall beside the path there is mostly no echo to see.
    m_, half, side = cells(1.5), cells(0.3), cells(0.6)

    def thin(r, c):
        if not (m_ <= r < ov.H - m_ and m_ <= c < ov.W - m_) or not ov.drawn[r, c]:
            return False
        for dc, dr in ((1, 0), (0, 1)):
            run = sum(bool(ov.drawn[r + dr * q, c + dc * q]) for q in range(-half, half + 1))
            if run <= cells(0.25) and ov.free[r - dr * side, c - dc * side] and ov.free[r + dr * side, c + dc * side]:
                return True
        return False

    ahead = {}
    for line in edges:
        for (x0, y0), (x1, y1) in zip(line, line[1:]):
            th = math.atan2(y1 - y0, x1 - x0)
            for i_ in range(max(1, int(math.hypot(x1 - x0, y1 - y0) / 60.0))):
                f_ = i_ * 60.0 / max(1.0, math.hypot(x1 - x0, y1 - y0))
                d = np.arange(600.0, 2500.0, res * 500)
                c, r = ov.to_cells(x0 + (x1 - x0) * f_ + math.cos(th) * d, y0 + (y1 - y0) * f_ + math.sin(th) * d)
                ok = (c >= 0) & (c < ov.W) & (r >= 0) & (r < ov.H)
                c, r = c[ok].astype(int), r[ok].astype(int)
                hit = np.flatnonzero(ov.drawn[r, c])
                if len(hit) and thin(r[hit[0]], c[hit[0]]):
                    key = (int(r[hit[0]]), int(c[hit[0]]))
                    ahead[key] = ahead.get(key, 0) + 1
    check(len(ahead) > 0, f'a path runs towards a thin wall ({len(ahead)} cells of thin walls straight ahead)')
    gr, gc = max(ahead, key=ahead.get)
    yy, xx = np.ogrid[:ov.H, :ov.W]
    world = ov.drawn & ~((xx - gc) ** 2 + (yy - gr) ** 2 <= cells(0.5) ** 2)
    gx, gy = (gc + 0.5) * res, (ov.H - gr - 0.5) * res

    gone = os.path.join(tmp, 'gone.jsonl')
    drive(ov, world, edges, gone, ov.nav_crc)
    rep = so.build([gone], quiet=True)
    check(len(near(rep['seen_through'], gx, gy, 0.6)) >= 1 and len(near(rep['seen_through'], gx, gy, 0.6)) == len(rep['seen_through']),
          f'a missing piece of the plan is reported as SEEN THROUGH at its place, and nothing else: {rep["seen_through"]}')

    # ---- options and bad input ----
    full = so.read_recording(plain)[2]
    short = so.read_recording(plain, max_drive_m=3.0)
    check(0 < len(short[2]) < len(full) and len(short[1]) < 3000 / 60 + 3, '--max-drive uses only the first metres of a recording')

    other = os.path.join(tmp, 'other.jsonl')
    drive(ov, ov.drawn, edges[:1], other, ov.nav_crc ^ 1)
    rep = so.build([other, os.path.join(so.HERE, 'nav', 'nav.txt'), os.path.join(tmp, 'nothing.jsonl')], quiet=True)
    check(rep['recordings'] == [] and [s['file'] for s in rep['skipped']] == ['other.jsonl', 'nav.txt', 'nothing.jsonl']
          and rep['cells_seen'] == 0, 'a recording made with another map, another file and a missing file are skipped')
    check(np.array(Image.open(so.OVERLAY))[..., 3].max() == 0, 'without recordings the overlay is empty (transparent)')
    rep = so.build([other], force=True, quiet=True)
    check(rep['recordings'] == ['other.jsonl'], '--force uses a recording made with another map')

    # ---- the layer in the drawing ----
    svg = os.path.join(tmp, 'plan.svg')
    with open(so.gm.SVG_IN, encoding='utf-8') as f:
        original = so.LAYER_RE.sub('', f.read())
    with open(svg, 'w', encoding='utf-8', newline='\n') as f:
        f.write(original)
    check(so.install(svg, ov.g) == 'added' and so.install(svg, ov.g) == 'renewed', 'the layer is added once, then renewed')
    with open(svg, encoding='utf-8') as f:
        text = f.read()
    check(text.count('id="robot-scan"') == 1 and 'xlink:href="map/scan_overlay.png"' in text and 'sodipodi:insensitive="true"' in text
          and text.rstrip().endswith('</svg>') and text.index('id="robot-scan"') > text.rindex('inkscape:groupmode="layer"', 0, text.index('id="robot-scan"') - 40),
          'it is a locked layer on top, linking the overlay picture')
    elements = so.gm.load_elements(svg)
    check(len(elements) == len(so.gm.load_elements(so.gm.SVG_IN)) and not any(e['layer'] == so.LAYER_LABEL for e in elements),
          'generate_map.py reads no geometry from that layer')
    check(so.uninstall(svg) and not so.uninstall(svg), 'the layer can be removed again')
    with open(svg, encoding='utf-8') as f:
        check(f.read() == original, '... leaving the drawing as it was')

    shutil.rmtree(tmp, ignore_errors=True)
    print('FAILED' if fails else 'all tests passed')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
