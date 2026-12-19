#!/usr/bin/env python3
"""
Which way should two VL53L5CX sensors look? A geometric study on the real floor plan.

    python3 layout_study.py            # prints the table, writes layout_study.json

Every path of floorplan/nav_project.json is driven in both directions (a pose every 10 cm). At each pose,
the 64 zones of each sensor are cast in 3D: a zone ray ends on the floor or on a wall / furniture leg of the
plan (the World of floorplan/guide_replay_test.py: walls, plus the legs of drawn furniture). A wall point
counts for the position correction if it is 10..60 cm above the floor, at most RANGE_M away, and lies on a
switched-on guide wall of floorplan/guides.json.

From ONE frame (no points collected while driving, so no odometry or timing error bends the line):
  heading      the best guide wall seen with 4+ zones: sigma of its angle from a line fit
               (zone noise 10 mm + 1 % of the distance, more at grazing incidence). The gyro holds the
               heading between frames, so 15 frames a second can be averaged: 2 deg per frame is about
               0.5 deg per second of driving. "no head" = longest stretch without a frame under 2 deg.
  across       some guide wall gives 3+ zones (the distance to it)
  along        a guide wall whose normal is within 50 deg of the driving direction gives 3+ zones
               (a wall ahead or behind, a door jamb: fixes the position along the path)
In front of the robot (flat floor, no walls): where a box 15 cm high and 10 cm wide is first seen, straight
ahead and at the robot's edge, and where the nearest floor is seen (drop-offs).

Nothing here is measured: it shows what each layout can see, not how well the real sensor ranges.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FLOOR = os.path.join(HERE, '..', '..', 'floorplan')
sys.path.insert(0, FLOOR)
os.chdir(FLOOR)

import guide_replay as gr            # noqa: E402
import guide_replay_test as grt      # noqa: E402
import nav_model as nm               # noqa: E402
import scan_overlay as so            # noqa: E402

RANGE_M = 2.5                         # GF_DEF_RANGE_MM
Z_MIN, Z_MAX = 0.10, 0.60             # GF_Z_MIN_MM, GF_Z_MAX_MM
STEP_M = 0.10
ZONE_DEG = 45.0 / 8
ROBOT_HALF_W = 0.19                   # outer width 380 mm
SENSOR_X = 0.045                      # in front of the wheel axle

# name: [(yaw deg, + = left; pitch deg, - = down; height m[, offset to the left of the centre line m]), ...]
LAYOUTS = {
    'now: forward, 47 cm, 35 down': [(0, -35, 0.468)],
    'one forward, 40 cm, 18 down': [(0, -18, 0.40)],
    'A: forward + side 90': [(0, -18, 0.40), (-90, -18, 0.40)],
    'A90b: forward 25 down + side 90, 12 down': [(0, -25, 0.40), (-90, -12, 0.40)],
    'REC: forward 20 down + side 90, 12 down': [(0, -20, 0.40), (-90, -12, 0.40)],
    'A90d: forward 20 down + side 90, 6 down': [(0, -20, 0.40), (-90, -6, 0.40)],
    'REC20: as REC, side sensor 20 cm right': [(0, -20, 0.40), (-90, -12, 0.40, -0.20)],
    'REC20L: as REC20, but on the left': [(0, -20, 0.40), (90, -12, 0.40, 0.20)],
    'REC20 75: side sensor 20 cm right, 75 deg': [(0, -20, 0.40), (-75, -12, 0.40, -0.20)],
    'THREE: forward + right + left, 20 cm out': [(0, -20, 0.40), (-90, -12, 0.40, -0.20), (90, -12, 0.40, 0.20)],
    'RL: right + left only (no forward)': [(-90, -12, 0.40, -0.20), (90, -12, 0.40, 0.20)],
    'A75: forward + side 75': [(0, -18, 0.40), (-75, -18, 0.40)],
    'A60: forward + side 60': [(0, -18, 0.40), (-60, -18, 0.40)],
    'B15: both 15 out (15 deg overlap)': [(15, -18, 0.40), (-15, -18, 0.40)],
    'B20: both 20 out (5 deg overlap)': [(20, -18, 0.40), (-20, -18, 0.40)],
    'B22: both 22.5 out (edge to edge)': [(22.5, -18, 0.40), (-22.5, -18, 0.40)],
}


def zone_dirs(yaw, pitch):
    """Unit vectors (64, 3) of the zone centres in the robot frame (x forward, y left, z up)."""
    a = np.radians((3.5 - np.arange(8)) * ZONE_DEG)          # columns: left .. right
    e = np.radians((3.5 - np.arange(8)) * ZONE_DEG)          # rows: up .. down
    E, A = np.meshgrid(e, a, indexing='ij')
    # each zone looks through the middle of its square on a plane in front of the sensor
    v = np.stack([np.ones_like(A), np.tan(A), np.tan(E)], -1).reshape(-1, 3)
    v /= np.linalg.norm(v, axis=1)[:, None]
    p, y = math.radians(pitch), math.radians(yaw)
    Ry = np.array([[math.cos(p), 0, -math.sin(p)], [0, 1, 0], [math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return v @ Ry.T @ Rz.T


def frame_points(world, X, Y, TH, sensors):
    """Wall points (map frame) of one pose: list per sensor of (k, 3) arrays (x, y, z) and their range."""
    out = []
    for yaw, pitch, h, *off in sensors:
        lat = off[0] if off else 0.0
        sx = X + math.cos(TH) * SENSOR_X - math.sin(TH) * lat
        sy = Y + math.sin(TH) * SENSOR_X + math.cos(TH) * lat
        v = zone_dirs(yaw, pitch)
        hor = np.hypot(v[:, 0], v[:, 1])
        az = np.arctan2(v[:, 1], v[:, 0])
        slope = v[:, 2] / hor                               # height change per metre horizontally
        d_wall = world.cast(sx, sy, TH, az, max_m=4.0)
        d_floor = np.where(slope < 0, h / np.maximum(-slope, 1e-9), np.inf)
        wall = ~np.isnan(d_wall) & (d_wall < d_floor)
        d = np.where(wall, d_wall, 0.0)
        z = h + slope * d
        rng = d / hor                                        # along the ray
        keep = wall & (z >= Z_MIN) & (z <= Z_MAX) & (d <= RANGE_M) & (rng <= 4.0)
        px, py = sx + np.cos(TH + az) * d, sy + np.sin(TH + az) * d
        out.append((np.column_stack([px, py, z])[keep], d[keep], (TH + az)[keep]))
    return out


def on_guides(P, guides, tol=0.04):
    """Index of the guide each point lies on, -1 if none."""
    idx = np.full(len(P), -1)
    best = np.full(len(P), tol)
    for k in range(len(guides)):
        s = np.abs(P[:, :2] @ guides.n[k] - guides.d[k])
        t = (P[:, :2] - guides.a[k]) @ guides.u[k]
        ok = (t > -0.02) & (t < guides.L[k] + 0.02) & (s < best)
        idx[ok], best[ok] = k, s[ok]
    return idx


def frame_info(world, guides, X, Y, TH, sensors):
    heading_sigma, across, along = math.inf, False, False
    for P, d, ray in frame_points(world, X, Y, TH, sensors):
        if not len(P):
            continue
        g = on_guides(P, guides)
        for k in set(g[g >= 0].tolist()):
            m = g == k
            if m.sum() >= 3:
                across = True
                if abs(guides.n[k] @ np.array([math.cos(TH), math.sin(TH)])) >= math.cos(math.radians(50)):
                    along = True
            if m.sum() >= 4:
                # line fit along the guide: spread of the points along it, noise per zone
                t = (P[m, :2] - guides.a[k]) @ guides.u[k]
                inc = np.arccos(np.clip(np.abs(np.cos(ray[m]) * guides.n[k][0] + np.sin(ray[m]) * guides.n[k][1]), 0, 1))
                sig = (0.010 + 0.01 * d[m]) / np.maximum(np.cos(inc), 0.3)
                w = 1 / sig ** 2
                tm = (w * t).sum() / w.sum()
                var_slope = 1 / (w * (t - tm) ** 2).sum() if ((t - tm) ** 2).sum() > 1e-6 else math.inf
                heading_sigma = min(heading_sigma, math.degrees(math.sqrt(var_slope)))
    return heading_sigma, across, along


def stretches(flags, step):
    """Longest run of False (metres)."""
    best = run = 0
    for f in flags:
        run = 0 if f else run + 1
        best = max(best, run)
    return best * step


def ahead(sensors):
    """Flat floor, no walls: where a 15 x 10 cm box is first seen (centre, robot edge), nearest floor (m from axle)."""
    xs = np.arange(0.20, 3.0, 0.02)

    def first_seen(lat):
        seen = []
        for x in xs:
            hit = False
            for yaw, pitch, h, *off in sensors:
                v = zone_dirs(yaw, pitch)
                hor = np.hypot(v[:, 0], v[:, 1])
                slope = v[:, 2] / hor
                # horizontal distance at which the ray passes the box's centre line, along its direction
                dx, dy = x - SENSOR_X, lat - (off[0] if off else 0.0)
                t = (v[:, 0] * dx + v[:, 1] * dy) / hor
                perp = np.abs(v[:, 0] * dy - v[:, 1] * dx) / hor
                zt = h + slope * t
                d_floor = np.where(slope < 0, h / np.maximum(-slope, 1e-9), np.inf)
                hit |= bool(((t > 0) & (perp < 0.05 + t * math.radians(ZONE_DEG) / 2) & (zt >= 0) & (zt <= 0.15)
                             & (t <= d_floor + 0.05)).any())
            seen.append(hit)
        seen = np.array(seen)
        return float(xs[seen].max()) if seen.any() else None, float(xs[seen].min()) if seen.any() else None

    near_floor = math.inf
    for yaw, pitch, h, *off in sensors:
        v = zone_dirs(yaw, pitch)
        hor = np.hypot(v[:, 0], v[:, 1])
        slope = v[:, 2] / hor
        d = np.where(slope < 0, h / np.maximum(-slope, 1e-9), np.inf)
        fx = SENSOR_X + v[:, 0] / hor * d
        fy = v[:, 1] / hor * d + (off[0] if off else 0.0)
        inpath = (np.abs(fy) <= ROBOT_HALF_W) & (fx > 0)
        if inpath.any():
            near_floor = min(near_floor, float(fx[inpath].min()))
    centre = first_seen(0.0)
    edge = first_seen(ROBOT_HALF_W)
    return dict(box_centre_far_m=centre[0], box_centre_near_m=centre[1], box_edge_far_m=edge[0],
                box_edge_near_m=edge[1], nearest_floor_in_path_m=near_floor)


def main():
    ov = so.Overlay()
    world = grt.World(ov)
    guides = gr.Guides(nm.GuideSet.load().items)
    proj = nm.Project.load(os.path.join(FLOOR, 'nav_project.json'))
    poses = []                                               # one list per path and direction
    for p in proj.paths:
        pts = proj.path_points(p)
        for P in (pts, pts[::-1]):
            seq = []
            for (x0, y0), (x1, y1) in zip(P, P[1:]):
                L = math.hypot(x1 - x0, y1 - y0)
                th = math.atan2(y1 - y0, x1 - x0)
                for s in np.arange(0, L, STEP_M):
                    seq.append((x0 + math.cos(th) * s, y0 + math.sin(th) * s, th))
            poses.append(seq)
    total = sum(len(s) for s in poses) * STEP_M
    print(f'{len(proj.paths)} paths, both directions: {total:.0f} m, a pose every {STEP_M * 100:.0f} cm; '
          f'{len(guides)} guide walls\n')
    results = {}
    hdr = (f'{"layout":42s} {"head<1":>6s} {"<2deg":>6s} {"<4deg":>6s} {"across":>7s} {"along":>6s} {"no head":>8s} '
           f'{"no along":>8s} {"box far":>8s} {"box edge":>8s} {"floor":>6s}')
    print(hdr)
    print(f'{"":42s} {"%":>6s} {"%":>6s} {"%":>6s} {"%":>7s} {"%":>6s} {"max m":>8s} {"max m":>8s} '
          f'{"m":>8s} {"m":>8s} {"m":>6s}')
    for name, sensors in LAYOUTS.items():
        hs, ac, al, head_ok, along_ok = [], [], [], [], []
        for seq in poses:
            h1, a1 = [], []
            for X, Y, TH in seq:
                s, a, b = frame_info(world, guides, X, Y, TH, sensors)
                hs.append(s); ac.append(a); al.append(b)
                h1.append(s < 2.0); a1.append(b)
            head_ok.append(stretches(h1, STEP_M))
            along_ok.append(stretches(a1, STEP_M))
        hs = np.array(hs)
        fw = ahead(sensors)
        r = dict(heading_lt_1deg=float((hs < 1).mean()), heading_lt_2deg=float((hs < 2).mean()),
                 heading_lt_4deg=float((hs < 4).mean()), heading_lt_05deg=float((hs < 0.5).mean()),
                 across=float(np.mean(ac)), along=float(np.mean(al)), longest_without_heading_m=max(head_ok),
                 longest_without_along_m=max(along_ok), **fw)
        results[name] = r
        f = lambda v: '-' if v is None else f'{v:.2f}'
        print(f'{name:42s} {100 * r["heading_lt_1deg"]:6.0f} {100 * r["heading_lt_2deg"]:6.0f} {100 * r["heading_lt_4deg"]:6.0f} '
              f'{100 * r["across"]:7.0f} {100 * r["along"]:6.0f} {r["longest_without_heading_m"]:8.1f} '
              f'{r["longest_without_along_m"]:8.1f} {f(r["box_centre_far_m"]):>8s} {f(r["box_edge_far_m"]):>8s} '
              f'{f(r["nearest_floor_in_path_m"]):>6s}')
    with open(os.path.join(HERE, 'layout_study.json'), 'w', encoding='utf-8') as fh:
        json.dump(results, fh, indent=1)
    print('\nbox far / edge: farthest distance (from the axle) at which a 15 cm box straight ahead / at the robot\'s '
          'edge is seen;\nfloor: nearest floor seen inside the robot\'s width (drop-offs nearer than this are '
          'not seen).')


if __name__ == '__main__':
    main()
