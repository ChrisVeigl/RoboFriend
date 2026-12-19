#!/usr/bin/env python3
"""
Test of guide_replay.py with a simulated drive.

    python3 guide_replay_test.py            # add --keep to keep the recording and the picture

A robot drives over the paths of the exported map (home -> iotlab -> office-b4.03 -> home, about 50 m).
Its odometry drifts like the real one (wheel scale, turn scale, heading creep, a homebase placed 1 degree
and a few centimetres off). The distance sensor is a ray cast through a world made of the plan plus
clutter the plan does not know: groups of chair legs beside the paths, boxes, and a sideboard placed
25 cm in front of a guide wall. The replay must bring the position much closer to the truth than the
odometry, without ever making it worse, and the building blocks must reject clutter.
Nothing in the project is changed: output goes to a temporary folder.
"""

import heapq
import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np

import guide_replay as gr
import nav_model as nm
import scan_overlay as so

fails = 0


def check(ok, what):
    global fails
    print(('PASS  ' if ok else 'FAIL  ') + what)
    if not ok:
        fails += 1


# ---------------------------------------------------------------- the simulated drive ---------------
def read_nav():
    nodes, edges, cur = {}, [], None
    with open(so.NAV_FILE, encoding='utf-8') as f:
        for line in f:
            p = line.split()
            if p[:1] == ['NODE']:
                nodes[p[5]] = int(p[1])
            elif p[:1] == ['EDGE']:
                cur = dict(a=int(p[2]), b=int(p[3]), v=[])
                edges.append(cur)
            elif p[:1] == ['V'] and cur is not None:
                cur['v'].append((float(p[1]), float(p[2])))
    return nodes, edges


def route(nodes, edges, names):
    """Polyline (homebase frame, mm) through the named locations, shortest paths between them."""
    adj = {}
    for e in edges:
        L = sum(math.dist(p, q) for p, q in zip(e['v'], e['v'][1:]))
        adj.setdefault(e['a'], []).append((L, e['b'], e['v']))
        adj.setdefault(e['b'], []).append((L, e['a'], e['v'][::-1]))
    pts = []
    for s, t in zip(names, names[1:]):
        s, t = nodes[s], nodes[t]
        dist, prev, heap = {s: 0}, {}, [(0, s)]
        while heap:
            d, u = heapq.heappop(heap)
            if u == t:
                break
            for L, v, poly in adj.get(u, []):
                if d + L < dist.get(v, 1e18):
                    dist[v], prev[v] = d + L, (u, poly)
                    heapq.heappush(heap, (d + L, v))
        legs = []
        while t != s:
            u, poly = prev[t]
            legs.append(poly)
            t = u
        for poly in reversed(legs):
            pts += poly if not pts else poly[1:]
    return pts


class World:
    """The plan's walls and furniture plus clutter, on the 2 cm map grid."""

    def __init__(self, ov):
        self.ov = ov
        _, _, wall, furn, _, _ = gr.plan_masks()
        # The sensor sits low and looks under tables and chairs: of the drawn furniture only legs are
        # seen, 4 cm wide, about every 50 cm along the outline. (Cabinets become see-through too; their
        # walls are no guides anyway.)
        outline = furn & ~so.gm.dilate(~furn, 1)
        rows, cols = np.indices(furn.shape)
        legs = outline & (((rows % 25 == 0) & (cols % 25 < 2)) | ((cols % 25 == 0) & (rows % 25 < 2)))
        self.grid = wall | so.gm.dilate(legs, 1)

    def box(self, X, Y, w, h, th=0.0):
        """Solid rectangle centred at map (X, Y) metres."""
        res, H = self.ov.res, self.ov.H
        c, s = math.cos(th), math.sin(th)
        for u in np.arange(-w / 2, w / 2 + 1e-9, res / 2):
            for v in np.arange(-h / 2, h / 2 + 1e-9, res / 2):
                x, y = X + c * u - s * v, Y + s * u + c * v
                col, row = int(x / res), H - 1 - int(y / res)
                if 0 <= col < self.ov.W and 0 <= row < H:
                    self.grid[row, col] = True

    def free(self, X, Y, r):
        res, H = self.ov.res, self.ov.H
        c0, r0 = int((X - r) / res), H - 1 - int((Y + r) / res)
        n = int(2 * r / res) + 1
        return not self.ov.drawn[r0:r0 + n, c0:c0 + n].any() and not self.grid[r0:r0 + n, c0:c0 + n].any()

    def cast(self, X, Y, TH, az, max_m=3.0):
        """Distance (m) from the sensor at (X, Y) along the headings TH + az, nan if nothing."""
        res, H, W = self.ov.res, self.ov.H, self.ov.W
        d = np.arange(0.05, max_m, 0.01)
        ang = TH + az[:, None]
        px, py = X + np.cos(ang) * d, Y + np.sin(ang) * d
        col, row = (px / res).astype(int), H - 1 - (py / res).astype(int)
        ok = (col >= 0) & (col < W) & (row >= 0) & (row < H)
        hit = np.zeros(px.shape, bool)
        hit[ok] = self.grid[row[ok], col[ok]]
        first = hit.argmax(axis=1)
        return np.where(hit.any(axis=1), d[first], np.nan)


def to_map(mp, x, y, th):
    c, s = math.cos(mp[2]), math.sin(mp[2])
    return mp[0] + c * x - s * y, mp[1] + s * x + c * y, th + mp[2]


# odometry errors of the simulated drives: (turns come out this factor, heading creeps deg per metre, distances
# come out this factor). Several, because with a single one a wrong correction can happen to cancel the drift.
DRIFTS = [(0.99, 0.15, 1.015), (0.99, 0.15, 0.985), (1.01, -0.15, 1.015), (0.99, -0.15, 0.985), (1.01, 0.15, 1.0),
          (1.0, 0.05, 1.005)]


SIDE_AT = (0.045, -0.200)          # the right side sensor in the robot frame (m), looking right


def simulate(world, mp, path_mm, file, seed=7, drift=DRIFTS[0], side=False, side_yaw_deg=0.0):
    """
    Drive along the polyline (homebase frame, mm). Writes a recording with the drifting odometry pose
    and the sensor points of the true pose. Returns the true poses (map frame, m, rad) per frame.
    side: a right side sensor as well (one frame after each forward frame); side_yaw_deg: it looks this much
    further left than its mounting says (an error of its yaw calibration).
    """
    rng = np.random.default_rng(seed)
    srng = np.random.default_rng(seed + 100)
    az = np.radians((3.5 - np.arange(8)) * 5.625)
    # true start: 3 cm beside and 1 cm behind the homebase, turned 1 degree
    tx, ty, tth = (-0.01, 0.03, math.radians(1.0)) if drift else (0.0, 0.0, 0.0)
    ox, oy, oth = 0.0, 0.0, 0.0                       # what the odometry believes (homebase frame, m)
    truth = []
    P = [(x / 1000, y / 1000) for x, y in path_mm]
    steps = []                                       # (ds, dth) of the true motion
    hx, hy, hth = tx, ty, tth
    for (x0, y0), (x1, y1) in zip(P, P[1:]):
        want = math.atan2(y1 - y0, x1 - x0)
        turn = (want - hth + math.pi) % (2 * math.pi) - math.pi
        if abs(turn) > math.radians(20):             # turn on the spot first
            n = int(abs(turn) / math.radians(4)) + 1
            steps += [(0.0, turn / n)] * n
            hth += turn
            turn = 0.0
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(L / 0.04))
        # steer gently towards the next vertex (like the pure-pursuit follower)
        for i in range(n):
            steps.append((L / n, turn / n))
        hth += turn
    with open(file, 'w', encoding='utf-8') as f:
        f.write(json.dumps(dict(type='tofrec', version=1, robot='sim')) + '\n')
        for k, (ds, dth) in enumerate(steps):
            # truth
            tth += dth
            tx += math.cos(tth) * ds
            ty += math.sin(tth) * ds
            # odometry
            k_turn, creep, k_ds = (drift[0], math.radians(drift[1]), drift[2]) if drift else (1.0, 0.0, 1.0)
            oth += dth * k_turn + creep * ds
            ox += math.cos(oth) * ds * k_ds
            oy += math.sin(oth) * ds * k_ds
            X, Y, TH = to_map(mp, tx, ty, tth)
            truth.append((X, Y, TH))
            sx, sy = X + math.cos(TH) * so.SENSOR_X_MM / 1000, Y + math.sin(TH) * so.SENSOR_X_MM / 1000
            d = world.cast(sx, sy, TH, az)
            zones = []
            for col in range(8):
                if np.isnan(d[col]):
                    continue
                for row, z in ((2, 150), (3, 350)):
                    dd = (d[col] + rng.normal(0, 0.01)) * 1000
                    zones.append([row * 8 + col, 5, round(so.SENSOR_X_MM + math.cos(az[col]) * dd),
                                  round(math.sin(az[col]) * dd), z])
            f.write(json.dumps(dict(t=k * 66, x=round(ox * 1000), y=round(oy * 1000), th=round(math.degrees(oth), 2),
                                    s='FOLLOW', f=1, z=zones), separators=(',', ':')) + '\n')
            if side:
                # 8 columns across 45 degrees about the sensor's axis (straight to the right); three rows on a
                # wall: 0.15, 0.35 and 0.5 m high. Points in the robot frame as the mounting says.
                c, sn = math.cos(TH), math.sin(TH)
                gx, gy = X + c * SIDE_AT[0] - sn * SIDE_AT[1], Y + sn * SIDE_AT[0] + c * SIDE_AT[1]
                true_az = -math.pi / 2 + az + math.radians(side_yaw_deg)
                d = world.cast(gx, gy, TH, true_az, max_m=2.6)
                zones = []
                for col in range(8):
                    if np.isnan(d[col]):
                        continue
                    for row, z in ((2, 150), (3, 350), (4, 500)):
                        dd = (d[col] + srng.normal(0, 0.006)) * 1000
                        b = -math.pi / 2 + az[col]                       # where the robot believes it looks
                        zones.append([row * 8 + col, 5, round(SIDE_AT[0] * 1000 + math.cos(b) * dd),
                                      round(SIDE_AT[1] * 1000 + math.sin(b) * dd), z])
                f.write(json.dumps(dict(t=k * 66 + 30, x=round(ox * 1000), y=round(oy * 1000),
                                        th=round(math.degrees(oth), 2), s='FOLLOW', f=0, k='right', z=zones),
                                   separators=(',', ':')) + '\n')
    return np.array(truth)


def clutter(world, mp, path_mm, guides, rng):
    """Chair-leg groups and boxes beside the path, and a sideboard in front of a guide wall."""
    placed = dict(legs=0, boxes=0, sideboard=0)
    P = np.array([to_map(mp, x / 1000, y / 1000, 0)[:2] for x, y in path_mm])
    for (x0, y0), (x1, y1) in zip(P, P[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        th = math.atan2(y1 - y0, x1 - x0)
        for t in np.arange(0.5, L, 1.6):
            side = rng.choice([-1, 1]) * rng.uniform(0.6, 1.3)
            X = x0 + math.cos(th) * t - math.sin(th) * side
            Y = y0 + math.sin(th) * t + math.cos(th) * side
            if not world.free(X, Y, 0.35):
                continue
            if rng.random() < 0.75:                  # a chair: four legs, 45 cm apart, turned randomly
                a = rng.uniform(0, math.pi)
                for u, v in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
                    world.box(X + 0.22 * (u * math.cos(a) - v * math.sin(a)),
                              Y + 0.22 * (u * math.sin(a) + v * math.cos(a)), 0.03, 0.03)
                placed['legs'] += 1
            else:                                    # a bin or a bag
                world.box(X, Y, 0.3, 0.3, rng.uniform(0, math.pi))
                placed['boxes'] += 1
    # a sideboard (1.4 m x 0.4 m) moved 25 cm in front of the guide wall nearest to the middle of the path
    mid = P[len(P) // 3]
    best = None
    for k in range(len(guides)):
        if guides.L[k] < 2.5:
            continue
        t = np.clip((mid - guides.a[k]) @ guides.u[k], 0.8, guides.L[k] - 0.8)
        foot = guides.a[k] + guides.u[k] * t
        dist = math.dist(foot, mid)
        if best is None or dist < best[0]:
            best = (dist, k, foot)
    if best:
        _, k, foot = best
        c = foot + guides.n[k] * (0.25 + 0.2)
        world.box(c[0], c[1], 1.4, 0.4, math.atan2(guides.u[k, 1], guides.u[k, 0]))
        placed['sideboard'] = 1
    return placed


def errors(poses, truth):
    """Position error (m), heading error (deg), and the position error along / across the true heading."""
    d = poses[:, :2] - truth[:, :2]
    e = np.hypot(d[:, 0], d[:, 1])
    h = np.degrees(np.abs((poses[:, 2] - truth[:, 2] + math.pi) % (2 * math.pi) - math.pi))
    c, s = np.cos(truth[:, 2]), np.sin(truth[:, 2])
    return e, h, np.abs(d[:, 0] * c + d[:, 1] * s), np.abs(-d[:, 0] * s + d[:, 1] * c)


# ---------------------------------------------------------------- tests -----------------------------
def unit_tests():
    rng = np.random.default_rng(3)
    # a wall 1.5 m long with 40 points, plus 30 clutter points
    t = rng.uniform(0, 1.5, 40)
    wall = np.column_stack([t, 2.0 + rng.normal(0, 0.008, 40)])
    junk = rng.uniform([0, 0], [1.5, 1.8], (30, 2))
    lines = gr.extract_lines(np.vstack([wall, junk]), rng)
    check(len(lines) >= 1 and np.isin(np.arange(40), lines[0]).mean() > 0.9 and (lines[0] >= 40).sum() <= 3,
          'a wall is found among clutter points')
    legs = []
    for cx, cy in ((0.3, 1.0), (1.2, 0.4), (2.0, 1.3)):          # three chairs: four legs each, a few points per leg
        for u, v in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            legs.append(np.array([cx + 0.22 * u, cy + 0.22 * v]) + rng.normal(0, 0.008, (5, 2)))
    check(gr.extract_lines(np.vstack(legs), rng) == [] or
          all(np.ptp(np.vstack(legs)[i], axis=0).max() < gr.LINE_MIN_LEN_M + 0.5 for i in gr.extract_lines(np.vstack(legs), rng)),
          'chair legs alone give no long lines')
    gap = np.vstack([np.column_stack([np.linspace(0, 0.5, 15), np.full(15, 1.0)]),
                     np.column_stack([np.linspace(1.5, 2.0, 15), np.full(15, 1.0)])])
    check(all(np.ptp(gap[i, 0]) <= 0.55 for i in gr.extract_lines(gap, rng)), 'a line is not bridged over a 1 m gap')

    G = gr.Guides([dict(id=0, use=True, x1=0, y1=2.0, x2=3, y2=2.0, nx=0, ny=-1),
                   dict(id=1, use=True, x1=0, y1=-1.0, x2=3, y2=-1.0, nx=0, ny=1),
                   dict(id=2, use=False, x1=0, y1=1.0, x2=3, y2=1.0, nx=0, ny=-1)])
    check(len(G) == 2 and G.ids == [0, 1], 'guides with "use": false are left out')
    robot = np.array([1.0, 0.5])
    S = np.column_stack([np.linspace(0.5, 1.5, 20), np.full(20, 1.95)])
    check(gr.match_line(S, G, robot) == 0, 'a line 5 cm from a guide is matched to it')
    check(gr.match_line(S + [0, -0.3], G, robot) == 'no_guide', 'a sofa 35 cm in front of the wall is not')
    check(gr.match_line(np.column_stack([S[:, 1] - 1, S[:, 0]]), G, robot) == 'no_guide', 'a crossing line is not')
    check(gr.match_line(S, G, np.array([1.0, 2.5])) == 'no_guide', 'a guide seen from behind is not')
    check(gr.match_line(S + [5, 0], G, robot) == 'no_guide', 'a line beyond the end of the guide is not')
    G2 = gr.Guides([dict(id=0, use=True, x1=0, y1=2.0, x2=3, y2=2.0, nx=0, ny=-1),
                    dict(id=1, use=True, x1=0, y1=1.9, x2=3, y2=1.9, nx=0, ny=-1)])
    check(gr.match_line(S, G2, robot) == 'ambiguous', 'two guides at nearly the same place: ambiguous')

    # least squares: one wall moves only across it; two walls fix x and y; heading from a turned wall
    n0, d0 = G.n[0], G.d[0]
    on = np.column_stack([np.linspace(0.5, 1.5, 20), np.full(20, 2.0)])          # exactly on guide 0
    q, rms = gr.solve([(on + [0.03, 0.05], n0, d0)], robot)
    check(abs(q[1] + 0.05) < 0.003 and abs(q[0]) < 0.002 and max(rms) < 0.005, 'one wall: corrected across it only')
    on2 = np.column_stack([np.full(20, 3.0), np.linspace(-0.5, 1.5, 20)])        # on a wall x = 3 (n = -x)
    q, rms = gr.solve([(on + [0.04, 0.05], n0, d0), (on2 + [0.04, 0.05], np.array([-1.0, 0]), -3.0)], robot)
    check(abs(q[0] + 0.04) < 0.003 and abs(q[1] + 0.05) < 0.003 and abs(q[2]) < 0.002, 'two crossing walls: x and y')
    ang = math.radians(2)
    R = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    q, _ = gr.solve([((on - robot) @ R.T + robot, n0, d0)], robot)
    check(abs(q[2] + ang) < math.radians(0.2), 'a wall turned by 2 degrees: heading corrected by -2 degrees')

    # a door 1.5 m ahead (x = 1.5), seen 10 cm too near and ajar by 2 degrees: position corrected, heading not
    g = gr.Guides(nm.door_faces([dict(id=0, use=True, x1=1.5, y1=-0.45, x2=1.5, y2=0.45, nx=-1.0, ny=0.0, stop=1.2, opener='', name='')]))
    t = np.linspace(-0.45, 0.45, 20)
    leaf = lambda deg: np.column_stack([1.4 - (t + 0.45) * math.sin(math.radians(deg)), -0.45 + (t + 0.45) * math.cos(math.radians(deg))])
    robot = np.zeros(2)
    k = gr.match_line(leaf(2), g, robot)
    check(k == 0 and gr.match_line(leaf(5), g, robot) == 'no_guide', 'a door matches when ajar by 2 degrees, not by 5')
    q, _ = gr.solve([(gr.door_points(leaf(2), g.n[0], g.d[0], g.u[0], robot), g.n[0], g.d[0])], robot)
    check(abs(q[0] - 0.1) < 0.03 and abs(q[2]) < math.radians(0.1), 'a door corrects the distance to it, not the heading')


def main():
    keep = '--keep' in sys.argv
    tmp = tempfile.mkdtemp(prefix='guide_replay_test_')
    unit_tests()

    ov = so.Overlay()
    items = gr.suggest()
    check(sum(g['use'] for g in items) >= 20 and all(g['kind'] == 'wall' for g in items if g['use']),
          f'{sum(g["use"] for g in items)} wall faces are suggested as guides')
    size = [math.hypot(g['x2'] - g['x1'], g['y2'] - g['y1']) for g in items]
    short = [L for g, L in zip(items, size) if g['use'] and L < 1.0]
    check(len(short) >= 5 and min(size) >= gr.LINE_MIN_LEN_M - 0.01
          and all(L > 0.99 for g, L in zip(items, size) if g['kind'] == 'furniture'),
          f'{len(short)} of them are short wall sections (0.4 to 1 m); no short furniture faces')
    res = ov.res
    bad = 0
    for g in items:
        if not g['use']:
            continue
        mx, my = (g['x1'] + g['x2']) / 2, (g['y1'] + g['y2']) / 2
        behind = ov.drawn[ov.H - 1 - int((my - g['ny'] * 0.01) / res), int((mx - g['nx'] * 0.01) / res)]
        front = ov.drawn[ov.H - 1 - int((my + g['ny'] * 0.05) / res), int((mx + g['nx'] * 0.05) / res)]
        bad += (not behind) or front
    check(bad == 0, 'every guide has a wall behind it and free floor in front')

    guides = gr.Guides(items)
    mp = so.read_mappose()[:3]
    nodes, edges = read_nav()
    path = route(nodes, edges, ['home', 'iotlab', 'office-b4.03', 'home'])
    world = World(ov)
    placed = clutter(world, mp, path, guides, np.random.default_rng(5))
    check(placed['legs'] >= 8 and placed['sideboard'] == 1, f'clutter placed: {placed}')
    rec = os.path.join(tmp, 'sim.jsonl')
    truth = simulate(world, mp, path, rec)

    gfile = os.path.join(tmp, 'guides.json')
    gr.save_guides(items, gfile)
    rep, results = gr.run([rec], gfile, quiet=not keep, picture=os.path.join(tmp, 'replay.png'),
                          report=os.path.join(tmp, 'report.json'))
    r = results[0]
    s = rep['recordings'][0]
    e_raw, h_raw, _, _ = errors(r['raw'], truth)
    e_cor, h_cor, along, across = errors(r['corr'], truth)
    print(f'      driven {s["driven_m"]} m; position error raw: mean {e_raw.mean():.3f} max {e_raw.max():.3f} m, '
          f'corrected: mean {e_cor.mean():.3f} max {e_cor.max():.3f} m; heading at the end {h_raw[-1]:.2f} -> {h_cor[-1]:.2f} deg')
    tracked = r['blind'] < 1.5                      # up to 1.5 m after a match
    print(f'      up to 1.5 m after a match ({tracked.mean() * 100:.0f} % of the frames): across the way mean '
          f'{across[tracked].mean():.3f} m, along the way mean {along[tracked].mean():.3f} max {along[tracked].max():.3f} m; '
          f'longest stretch without a match {s["longest_without_match_m"]} m')
    check(s['driven_m'] > 30 and e_raw.max() > 0.3, 'the odometry drifts (sanity check of the simulation)')
    # the same drive with other odometry errors: the averages count
    runs = [(e_raw.mean(), e_raw.max(), e_cor.mean(), e_cor.max(), across[tracked].mean(), along[tracked].mean())]
    for i, d in enumerate(DRIFTS[1:]):
        f = os.path.join(tmp, f'sim{i}.jsonl')
        tr = simulate(world, mp, path, f, drift=d)
        q = gr.replay(gr.read_frames(f)[1], guides, mp)
        a, b = errors(q['raw'], tr), errors(q['corr'], tr)
        near_match = q['blind'] < 1.5
        runs.append((a[0].mean(), a[0].max(), b[0].mean(), b[0].max(), b[3][near_match].mean(), b[2][near_match].mean()))
    m = np.mean(runs, axis=0)
    print(f'      average of {len(runs)} drives: raw mean {m[0]:.3f} max {m[1]:.3f} m, corrected mean {m[2]:.3f} '
          f'max {m[3]:.3f} m; up to 1.5 m after a match across {m[4]:.3f} m, along {m[5]:.3f} m')
    check(m[2] < 0.3 * m[0] and m[3] < 0.5 * m[1],
          'the corrected position is much closer to the truth (mean and worst case)')
    # A side wall fixes the position across it; along the way only crossing surfaces help (the limit
    # of the method, see guide_replay.py), so that error stays larger.
    check(tracked.mean() > 0.3 and m[4] < 0.1,
          'up to 1.5 m after a match the position across the way is within 10 cm on average')
    check(m[5] < 0.15, 'and along the way within 15 cm on average')
    check(h_cor[-1] < 1.0 and h_cor[-1] < h_raw[-1], 'the heading at the end is within 1 degree')
    # firmware 0.9.1: a correction is made only when it is significant; otherwise the guide confirms the pose
    seen = s['applied'] + s['small_m']
    check(seen > 0.2 * s['updates'] and s['applied'] > 0.05 * s['updates'],
          f'guides are used often enough ({s["applied"]} corrections, {s["small_m"]} confirmations of {s["updates"]})')
    # more points lie within 3 cm of a guide (the median of the points within 20 cm is no measure: the corrected
    # pose brings far more points into that band)
    on = {k: s[k]['points'] * s[k]['within_3cm'] for k in ('fit_raw', 'fit_corrected')}
    check(on['fit_corrected'] > 1.5 * on['fit_raw'],
          f'more points lie on the guides afterwards ({on["fit_raw"]:.0f} -> {on["fit_corrected"]:.0f} within 3 cm)')

    # ---- the side sensor (firmware 0.9.1): the same drives with a right side sensor ----
    side_runs, side_stats = [], []
    for i, d in enumerate(DRIFTS):
        f = os.path.join(tmp, f'side{i}.jsonl')
        tr = simulate(world, mp, path, f, drift=d, side=True)
        q = gr.replay(gr.read_frames(f, sides=True)[1], guides, mp)
        b = errors(q['corr'], tr)
        side_runs.append((b[0].mean(), b[0].max(), b[1][-1], b[3][q['blind'] < 1.5].mean()))
        side_stats.append(q['stats'])
    ms = np.mean(side_runs, axis=0)
    st0 = side_stats[0]
    print(f'      with a right side sensor, average of {len(side_runs)} drives: corrected mean {ms[0]:.3f} max {ms[1]:.3f} m '
          f'(forward sensor alone {m[2]:.3f} / {m[3]:.3f}), heading at the end {ms[2]:.2f} deg, across {ms[3]:.3f} m; '
          f'first drive: {st0["side_lines"]} side lines, {st0["side_matched"]} matched, {st0["side_applied"]} '
          f'corrections ({st0["side_heading"]} of the heading), no trend {st0["side_no_trend"]}')
    check(all(s_['side_frames'] > 1000 and s_['side_lines'] > 0.3 * s_['side_frames'] for s_ in side_stats),
          'the side frames are replayed and give wall lines')
    check(sum(s_['side_applied'] for s_ in side_stats) > 0 and sum(s_['side_heading'] for s_ in side_stats) > 0,
          'the side sensor corrects the distance and the heading')
    check(ms[0] <= 1.05 * m[2] and ms[1] <= 1.1 * m[3], 'with the side sensor the position is not worse')
    check(ms[2] < 1.0, 'and the heading at the end within 1 degree')
    # a side sensor whose yaw calibration is 1 degree off: the trend alone (not calibrated) does not mind it;
    # told it is calibrated to 0.2 degrees, its line angles disagree with the trend and are left out
    f = os.path.join(tmp, 'side_yaw.jsonl')
    tr = simulate(world, mp, path, f, side=True, side_yaw_deg=1.0)
    fr_s = gr.read_frames(f, sides=True)[1]
    q0 = gr.replay(fr_s, guides, mp)
    q1 = gr.replay(fr_s, guides, mp, yaw_sig_deg=0.2)
    e0, e1 = errors(q0['corr'], tr), errors(q1['corr'], tr)
    print(f'      side sensor 1 deg off: trend alone mean {e0[0].mean():.3f} m, heading {e0[1][-1]:.2f} deg; '
          f'"calibrated": mean {e1[0].mean():.3f} m, heading {e1[1][-1]:.2f} deg, disagree {q1["stats"]["side_disagree"]}')
    check(e0[0].mean() <= 1.1 * side_runs[0][0] + 0.01 and e0[1][-1] < 1.0,
          'a side sensor 1 degree off does not spoil the correction from the distance trend')
    check(e1[1][-1] < 1.0 and e1[0].mean() <= 1.2 * side_runs[0][0] + 0.01,
          '... nor when it is wrongly believed calibrated')
    # firmware 0.9.3: the recording's header says whether the side sensors' yaw was calibrated
    check(gr.side_yaw_sigma({'side': {'right': {'yaw_deg': -90.0, 'yawcal': 1, 'yaw_sig_deg': 0.2},
                                      'left': {'yaw_deg': 90.0, 'yawcal': 0, 'yaw_sig_deg': -1}}})
          == {'right': 0.2, 'left': -1.0} and gr.side_yaw_sigma({}) == {},
          'the yaw calibration of each side sensor is read from the header')
    with open(f, encoding='utf-8') as fh:
        lines = fh.readlines()
    head = json.loads(lines[0])
    head['side'] = {'right': {'yaw_deg': -90.0, 'yawcal': 1, 'yaw_sig_deg': 0.2}}
    lines[0] = json.dumps(head) + ' ' * 50 + '\n'                   # padded, as the hub writes it
    fh2 = os.path.join(tmp, 'side_yaw_hdr.jsonl')
    with open(fh2, 'w', encoding='utf-8') as fh:
        fh.writelines(lines)
    _, out_h, _ = gr.replay_all([fh2], items, force=True)
    check(out_h and out_h[0]['side_yaw_sigma_deg'] == {'right': 0.2}
          and out_h[0]['side_disagree'] == q1['stats']['side_disagree'],
          'a recording whose header says "calibrated" is replayed with the line angles')

    # two walls of a corridor, not quite parallel in the plan and 3 cm nearer than drawn: no step along them
    y = np.linspace(0.5, 2.0, 30)
    right = np.array([1.0, 0.004]) / math.hypot(1.0, 0.004)
    q, _ = gr.solve([(np.column_stack([np.full(30, -0.67), y]), np.array([1.0, 0.0]), -0.70),
                     (np.column_stack([0.67 - 0.004 * y, y]), -right, -0.70)], np.zeros(2))
    check(abs(q[1]) < 0.02, f'two walls that disagree by 6 cm do not move the robot along them ({q[1] * 1000:.0f} mm)')

    # firmware 0.8.2: the uncorrected odometry is replayed, not the pose the robot had already corrected
    rawf = os.path.join(tmp, 'raw.jsonl')
    with open(rawf, 'w', encoding='utf-8') as f:
        f.write(json.dumps(dict(type='tofrec', version=1, robot='test', firmware='0.8.2')) + '\n')
        for k in range(40):                                      # corrected by 30 mm to the left at frame 10, set by hand at 20
            x, y0 = 1000 + k * 10, 500 + (30 if k >= 10 else 0) + (2000 if k >= 20 else 0)
            f.write(json.dumps(dict(t=k, x=x, y=y0, th=90.0, s='FOLLOW', f=1, r=[7, -k * 10, 0.0], z=[])) + '\n')
            # the side sensors' frames are read only when asked for (read_frames(sides=True))
            f.write(json.dumps(dict(t=k, x=x, y=y0, th=90.0, s='FOLLOW', f=0, r=[7, -k * 10, 0.0], k='right',
                                    z=[[5, 5, 45, -1200, 300]])) + '\n')
    fr = gr.read_frames(rawf)[1]
    frs = gr.read_frames(rawf, sides=True)[1]
    check(len(fr) == 40 and len(frs) == 80 and frs[1][4] == 'right' and frs[0][4] is None,
          f'the forward frames alone, or with the side frames ({len(fr)} / {len(frs)} of 80 lines)')
    check(np.allclose(fr[0][:3], (1000, 500, 90)) and abs(fr[19][0] - 1190) < 1 and abs(fr[19][1] - 500) < 1,
          'a recording with the uncorrected odometry is replayed with it')
    check(abs(fr[20][0] - 1200) < 1 and abs(fr[20][1] - 2530) < 1, 'when the robot is told its place, the replay follows')
    old = os.path.join(tmp, 'old.jsonl')
    with open(old, 'w', encoding='utf-8') as f:
        f.write(json.dumps(dict(type='tofrec', version=1, robot='test', firmware='0.8.0')) + '\n')
    _, _, skipped = gr.replay_all([old], items)
    check(len(skipped) == 1 and '0.8.2' in skipped[0]['why'], 'a recording with the old sensor geometry is skipped')

    # without guides nothing changes
    nog = os.path.join(tmp, 'none.json')
    gr.save_guides([dict(g, use=False) for g in items], nog)
    _, results = gr.run([rec], nog, quiet=True, picture=None, report=os.path.join(tmp, 'r2.json'))
    check(np.allclose(results[0]['raw'], results[0]['corr']), 'without guides the pose stays as recorded')

    if keep:
        print(f'kept in {tmp}')
    else:
        shutil.rmtree(tmp, ignore_errors=True)
    print('FAILED' if fails else 'all tests passed')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
