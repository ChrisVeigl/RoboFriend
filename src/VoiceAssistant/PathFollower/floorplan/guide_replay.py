#!/usr/bin/env python3
"""
Offline test of a pose correction WHILE DRIVING, against marked "guide" surfaces of the floor plan.

The navigation editor (nav_editor.py) does all of this in its window (suggest, switch on / off, draw,
"Test with recordings"); this script is for more detailed numbers, or without the editor:

    python3 guide_replay.py --suggest            # propose guide surfaces -> guides.json, map/guides.png
    python3 guide_replay.py                      # replay all recordings in recordings/ with these guides
    python3 guide_replay.py recordings/tof_20261207_101500.jsonl ...

Idea: only well-known, stable surfaces (walls, fixed furniture with a flat face) are used as references.
Everything else the distance sensor sees (chairs, table legs, bins, people) is thrown away:

1. Points at wall height (10 to 60 cm above the floor, up to 2.5 m away) of the last 0.6 m of driving
   are collected. Over that short distance the odometry is good, so they keep their shape.
2. Straight lines are searched in them (RANSAC, at least 12 points, 0.4 m long, no gap over 25 cm).
   Chair and table legs rarely form such lines.
3. Each line is matched to a guide: similar direction, seen from the room side, lying along the guide,
   and near the place where the guide should be: 15 cm right after a correction, growing by 4 cm per
   metre driven without one (up to 60 cm), because the odometry drifts meanwhile. The line is turned
   parallel to the guide before its distance is measured, so a heading error is not taken for a shift.
   Lines without a guide, or with two possible guides, are dropped. This step removes what remains:
   a sofa or a shelf is not a guide.
4. The matched lines give a correction of x, y and heading (least squares), of which half is applied,
   at most 4 cm and 1.5 degrees per step while tracking (more after a long stretch without guides).
   One wall corrects heading and the distance to that wall; the position along it needs a second,
   crossing surface (corner, door jamb, wall ahead). The heading only from lines of at least 0.8 m, seen
   while the robot turned less than 5 degrees, once per 0.6 m of driving (heading_from); other lines
   correct the distance to their guide only, like a door.

5. Side sensors (frames "k": "right" / "left", firmware 0.9.0 on): each frame's wall line is matched on its
   own; one second of matches is averaged and gives the distance across the guide, and, from the trend of
   that distance along 0.8 m or more of it, the heading (side_frame, as gfSideFrame in guide_fix.h). Their
   line angles count too if the sensor's yaw was calibrated: the recording's header says so (firmware 0.9.3
   on), --side-yaw-sigma overrides it.

The algorithm is the firmware's (../src/guide_fix.h); this is to try it, and other settings, on real recordings.

Files:
    guides.json           the guide surfaces, map frame (metres), each with "use": true / false.
                          --suggest writes it from the wall faces of the plan (straight, at least 0.4 m
                          long, not hidden behind drawn furniture, near the drivable area). Furniture
                          faces from 1 m are listed too, switched off. Edit "use" to pick; add your own entries
                          (x1 y1 x2 y2 on the visible face, n = unit normal pointing into the room).
    map/guides.png        the guides with their ids on the plan (blue = used, orange = not used)
    map/guide_replay.png  per recording: raw track (grey), corrected track (green), the points of the
                          matched lines (magenta), the guides (blue)
    map/guide_report.json the numbers (also printed)

Needs numpy and Pillow; the map (generate_map.py) and the navigation export (nav/nav.txt) must exist.
"""

import argparse
import glob
import json
import math
import os
import sys
from collections import deque

import numpy as np
from PIL import Image, ImageDraw

import generate_map as gm
import nav_model as nm
import scan_overlay as so

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, 'map')
GUIDES_FILE = os.path.join(HERE, 'guides.json')
GUIDES_PNG = os.path.join(MAP_DIR, 'guides.png')
REPLAY_PNG = os.path.join(MAP_DIR, 'guide_replay.png')
REPORT = os.path.join(MAP_DIR, 'guide_report.json')

# ---- guide suggestion ----
MIN_WALL_M = 0.4             # shortest wall section (beside a door, a pillar): a line must be LINE_MIN_LEN_M long
MIN_WALL_PART_M = 0.6        # shortest visible part of a wall that is partly hidden behind furniture
MIN_FURNITURE_M = 1.0        # shorter furniture faces are mostly chairs and table ends
SEE_FROM_M = 2.5             # a drivable place must be this near straight in front of the face
FRONT_FLOOR_M = 0.3           # in front of a face there must be floor ...
FRONT_FLOOR_SHARE = 0.7       # ... over this share of that strip (not a sliver between facade lines)
DASH_M = 0.4                 # gaps that follow each other this closely: a dashed line (door opening), not a wall
                             # (dashes give one every 0.3 m on the 2 cm grid, slanted walls one every 0.5 m)
DOOR_WIDTH_M = (0.6, 1.5)    # width of a door leaf (radius of its swing arc)
DOOR_REACH_M = 1.0           # a door with no drivable place this near on either side is left out
MERGE_CELLS = 2              # faces of one wall that step by a cell or two are one guide

# ---- replay ----
Z_MIN_MM, Z_MAX_MM = 100, 600    # wall band (above skirting boards and low clutter)
RANGE_MM = 2500                  # farther points are too sparse and too noisy
WINDOW_M = 0.6                   # points of the last 0.6 m of driving ...
WINDOW_FRAMES = 45               # ... or 3 s (standing / turning)
UPDATE_EVERY = 5                 # frames between two corrections (15 frames per second)
LINE_TOL_M = 0.03
LINE_MIN_PTS = 12
LINE_MIN_LEN_M = 0.4
LINE_MAX_GAP_M = 0.25
MAX_LINES = 4
RANSAC_ITERS = 60
MATCH_ANGLE_DEG = 8.0            # lines and guides must be this parallel ...
DOOR_ANGLE_DEG = 3.0             # ... a door (it may be ajar) this parallel, at any time ...
DOOR_GATE_M = 0.3                # ... and never farther away than this
GATE_M = 0.15                    # ... and this near, right after a correction. The odometry drifts while
GATE_GROWTH = 0.04               # no guide is seen: per metre driven since the last correction the gate grows by
ANGLE_GROWTH_DEG = 0.4           # this much, up to
GATE_MAX_M = 0.6                 # (a wrong match becomes likely beyond that)
ANGLE_MAX_DEG = 15.0             # (after a correction the gate keeps twice the part of it not applied yet)
OVERLAP_MARGIN_M = 0.15
OVERLAP_MIN = 0.7
AMBIGUOUS_M = 0.10               # two guides whose distances differ less than this: drop the line
GAIN = 0.5
SET_POSE_MM = 400                # a jump of the recorded pose beyond this: it was set by hand ("at")
MAX_STEP_M = 0.04
MAX_STEP_DEG = 1.5
FIT_MAX_RMS_M = 0.04
PRIOR_XY = 1e-2                  # keeps the position along the walls at zero, also between two walls that are not
PRIOR_TH = 1e-4                  # quite parallel (with 1e-4, 3 cm between them moved the robot by 25 cm); heading
PARALLEL_DEG = 10.0              # matched surfaces all within this of each other: correction only across them
HEADING_MIN_LEN_M = 0.8          # The heading is corrected only from lines this long (3 cm of noise on a 0.4 m line
                                 # is already 4 degrees), ...
TURN_MAX_DEG = 5.0               # ... seen while the robot turned less than this (heading span of the window), ...
HEADING_EVERY_M = WINDOW_M       # ... and from new points only: after a heading correction, not before the robot
                                 # has driven this far (otherwise the same points turn it again and again).
                                 # Other lines correct the distance only (as a door does). See guide_fix.h.
PRIOR_ALONG = 1e6                # ... (the position along them is held); see GF_PARALLEL_DEG in guide_fix.h
# When a correction is made (firmware 0.9.1, as guide_fix.h): only if it is larger than SIG_Z_* times its
# measurement uncertainty (line noise and the accuracy of the plan), and within PLAUS_Z times the uncertainty of
# pose and measurement together; then the Kalman share of it. The pose uncertainty grows with driving and turning.
MAP_M = 0.01                     # accuracy of a guide surface in the plan (guides are checked against scans)
MAP_MIN_DEG = 0.1               # the direction of a surface is never known better than this
SIG_Z_M = 2.0
SIG_Z_DEG = 2.0
PLAUS_Z = 3.0
SIG_D0_M = 0.3
SIG_TH0_DEG = 5.0
ODO_GROWTH = 0.02                # per m driven (m)
GYRO_DEG_PER_M = 0.25
GYRO_TURN_FRAC = 0.015
SIG_D_MIN_M = 0.005
# side sensors (main.cpp SWALL_*, guide_fix.h GF_SIDE_*)
SIDE_POS_MM = {'right': (45.0, -200.0), 'left': (45.0, 200.0)}   # TOF_RIGHT_* / TOF_LEFT_*: for the range only
SWALL_Z_MIN_MM, SWALL_Z_MAX_MM, SWALL_RANGE_MM = 100.0, 600.0, 2500.0
SWALL_TOL_MM, SWALL_MIN_PTS, SWALL_MIN_SPAN_MM, SWALL_RMS_MAX_MM = 25.0, 12, 300.0, 12.0
SIDE_BATCH = 15
SIDE_MIN_OBS = 8
SIDE_MIN_SHARE = 0.7
SIDE_SPREAD_M = 0.03
SIDE_SEG_PTS = 9
SIDE_HIST = 12
SIDE_SLOPE_MIN_M = 0.8
SIDE_AGREE_Z = 2.5
SIDE_YAW_SIG_DEG = None          # yaw calibration of the side sensors: None = as the recording says, < 0 = not
                                 # calibrated (--side-yaw-sigma)
SIG_TH_MIN_DEG = 0.05

COL = {'used': (0, 190, 255), 'unused': (245, 140, 0), 'blocked': (150, 150, 150), 'raw': (90, 90, 90),
       'corr': (0, 160, 60), 'match': (216, 0, 200), 'start': (0, 0, 0)}


# ================================================================ guide suggestion ==================
def plan_masks():
    """Walls, furniture, floor and drivable area of the plan on the map grid (row 0 at the top)."""
    with open(os.path.join(MAP_DIR, 'map.json'), encoding='utf-8') as f:
        meta = json.load(f)
    res = meta['grid']['resolution_m']
    g = gm.Grid(res)
    E = gm.load_elements(gm.SVG_IN)
    masks = {}
    for cls in ('wall', 'furniture'):
        im = g.blank()
        d = ImageDraw.Draw(im)
        for e in E:
            if gm.classify(e) != cls:
                continue
            P = g.u2px(e['pts'])
            if len(P) > 1:
                d.line(P, fill=255, width=max(1, int(round(e['sw'] / g.upp))))
            if e['fill'] not in (None, 'none') and e['closed'] and len(P) > 2:
                d.polygon(P, fill=255)
        masks[cls] = np.array(im) > 0
    im = g.blank()
    ImageDraw.Draw(im).polygon(g.u2px(gm.ENVELOPE), fill=255)
    inside = np.array(im) > 0
    im = g.blank()
    d = ImageDraw.Draw(im)
    for k in gm.KEEPOUT:
        d.polygon(g.u2px(k['poly']), fill=255)
    keepout = np.array(im) > 0
    drivable = np.array(Image.open(os.path.join(MAP_DIR, 'drivable.png'))) > 127
    if drivable.shape != masks['wall'].shape:
        raise SystemExit('map/drivable.png does not fit the grid: run generate_map.py again')
    # A keep-out zone drawn over a wall (the staircase) hides that wall's face: count it as wall there.
    wall = masks['wall'] | (keepout & gm.dilate(masks['wall'], 2))
    # Floor = the floor the robot can reach. Walls are drawn as two thin lines; the space between them
    # is enclosed and drops out here.
    floor = inside & ~wall & ~keepout
    room = drivable & floor
    while True:
        grown = gm.dilate(room, 1) & floor
        if (grown == room).all():
            break
        room = grown
    return meta, res, wall, masks['furniture'], room, drivable


def _runs(line, max_gap):
    """(start, end) inclusive of the True runs of a 1-D mask, joining gaps up to max_gap cells."""
    idx = np.flatnonzero(line)
    if not len(idx):
        return []
    out, a, b = [], idx[0], idx[0]
    for i in idx[1:]:
        if i - b - 1 <= max_gap:
            b = i
        else:
            out.append((a, b))
            a = b = i
    out.append((a, b))
    return out


def faces(solid, open_, res, min_len_m, kind):
    """
    Straight axis-parallel faces of `solid` that border `open_` -> guides
    {x1, y1, x2, y2, nx, ny} in map metres, the normal pointing into the open side.
    Slanted walls are not found (the plan is nearly rectilinear).
    """
    H, W = solid.shape
    min_cells = int(round(min_len_m / res))
    raw = []                                    # (normal, offset in cells, start, end) along the face
    f = np.zeros_like(solid)
    f[1:] = solid[1:] & open_[:-1]              # open above (image) = +y in the map
    for r in range(H):
        for a, b in _runs(f[r], 1):
            raw.append(((0, 1), H - r, a, b + 1))
    f = np.zeros_like(solid)
    f[:-1] = solid[:-1] & open_[1:]
    for r in range(H):
        for a, b in _runs(f[r], 1):
            raw.append(((0, -1), H - r - 1, a, b + 1))
    f = np.zeros_like(solid)
    f[:, :-1] = solid[:, :-1] & open_[:, 1:]
    for c in range(W):
        for a, b in _runs(f[:, c], 1):
            raw.append(((1, 0), c + 1, H - b - 1, H - a))
    f = np.zeros_like(solid)
    f[:, 1:] = solid[:, 1:] & open_[:, :-1]
    for c in range(W):
        for a, b in _runs(f[:, c], 1):
            raw.append(((-1, 0), c, H - b - 1, H - a))

    # Join the pieces of one face: a slightly slanted wall is drawn as a staircase of short runs
    # that step by a cell. Pieces are joined while one straight line still fits them all.
    def fit(pcs):
        t = np.array([v for _, a, b in pcs for v in (a, b)], float)
        o = np.array([off for off, _, _ in pcs for _ in (0, 1)], float)
        w = np.array([b - a for _, a, b in pcs for _ in (0, 1)], float) + 1
        A = np.column_stack([np.ones_like(t), t]) * np.sqrt(w)[:, None]
        coef = np.linalg.lstsq(A, o * np.sqrt(w), rcond=None)[0]
        return coef, float(np.abs(o - (coef[0] + coef[1] * t)).max())

    raw.sort(key=lambda t: (t[0], t[2], t[1]))
    groups = []                                 # [normal, [(offset, a, b), ...]]
    for n, off, a, b in raw:
        for gr in groups:
            if gr[0] != n:
                continue
            last_off, _, last_b = gr[1][-1]
            if a <= last_b + MERGE_CELLS and a >= last_b - MERGE_CELLS and abs(off - last_off) <= MERGE_CELLS \
                    and fit(gr[1] + [(off, a, b)])[1] <= 1.5:
                gr[1].append((off, a, b))
                break
        else:
            groups.append([n, [(off, a, b)]])

    out = []
    for n, pcs in groups:
        a, b = min(p[1] for p in pcs), max(p[2] for p in pcs)
        if b - a < min_cells:
            continue
        (c0, c1), _ = fit(pcs)
        o1, o2 = (c0 + c1 * a) * res, (c0 + c1 * b) * res
        if n[1]:                                # horizontal face: y = offset(x)
            x1, x2, y1, y2 = a * res, b * res, o1, o2
        else:                                   # vertical face: x = offset(y)
            x1, x2, y1, y2 = o1, o2, a * res, b * res
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        nx, ny = -dy / L, dx / L                # normal of the fitted line, on the side of the axis normal
        if nx * n[0] + ny * n[1] < 0:
            nx, ny = -nx, -ny
        out.append(dict(kind=kind, x1=round(x1, 3), y1=round(y1, 3), x2=round(x2, 3), y2=round(y2, 3),
                        nx=round(nx, 4), ny=round(ny, 4)))
    return out


def _strip(mask, res, gd, depth):
    """
    `mask` sampled in front of guide gd: array (positions along the face, steps along its normal up to
    `depth` metres), one sample per grid cell, starting half a cell in front of the face.
    """
    H, W = mask.shape
    L = math.hypot(gd['x2'] - gd['x1'], gd['y2'] - gd['y1'])
    t = (np.arange(int(L / res)) + 0.5) * res / max(L, 1e-9)
    e = (np.arange(int(depth / res)) + 0.5) * res
    if not len(t) or not len(e):
        return np.zeros((0, 0), bool)
    x = gd['x1'] + (gd['x2'] - gd['x1']) * t[:, None] + gd['nx'] * e[None, :]
    y = gd['y1'] + (gd['y2'] - gd['y1']) * t[:, None] + gd['ny'] * e[None, :]
    col, row = np.floor(x / res).astype(int), H - 1 - np.floor(y / res).astype(int)
    ok = (col >= 0) & (col < W) & (row >= 0) & (row < H)
    out = np.zeros(x.shape, bool)
    out[ok] = mask[row[ok], col[ok]]
    return out


def _cut(gd, t0, t1):
    """The part of guide gd between the shares t0 and t1 of its length."""
    out = dict(gd)
    for k, t in (('1', t0), ('2', t1)):
        for v in 'xy':
            out[v + k] = round(gd[v + '1'] + (gd[v + '2'] - gd[v + '1']) * t, 3)
    return out


def _solid_parts(wall, res, gd, min_len_m):
    """
    The solid parts of a wall face. The openings of some doors are drawn as dashed lines, in line with
    the wall beside them; faces() joins the dashes.
    """
    solid = _strip(wall, res, dict(gd, nx=-gd['nx'], ny=-gd['ny']), 3 * res).any(axis=1)
    n = len(solid)
    starts = np.flatnonzero(~solid & np.r_[True, solid[:-1]])      # where the gaps begin
    dashed = np.zeros(n, bool)
    for a, b in zip(starts, starts[1:]):
        if (b - a) * res <= DASH_M:
            half = (b - a) // 2                                     # with about half a dash at each end
            dashed[max(0, a - half):b + half + 1] = True
    if not dashed.any():
        return [gd]
    return [_cut(gd, a / n, (b + 1) / n) for a, b in _runs(~dashed, 0) if (b + 1 - a) * res >= min_len_m - 1e-6]


def suggest():
    """Candidate guides of the plan (list of dicts with id and use)."""
    meta, res, wall, furn, floor, drivable = plan_masks()
    out = []
    for kind, solid, open_ in (('wall', wall, floor), ('furniture', furn & ~wall, floor & ~furn)):
        shortest = MIN_WALL_M if kind == 'wall' else MIN_FURNITURE_M
        found = faces(solid, open_, res, shortest, kind)
        if kind == 'wall':
            found = [part for gd in found for part in _solid_parts(wall, res, gd, shortest)]
        for gd in found:
            room = _strip(open_, res, gd, FRONT_FLOOR_M)
            if not room.size or room.mean() < FRONT_FLOOR_SHARE:
                continue                         # a sliver between facade lines, not a room
            along = _strip(wall, res, gd, FRONT_FLOOR_M).any(axis=1)
            if along.size and along.mean() > 0.5:
                continue                         # another wall line runs right in front of this face
            # Look straight out of the face into the room: up to the first drivable cell there must be
            # neither furniture nor another wall (0 = visible, 1 = hidden, 2 = no drivable place in front).
            drv = _strip(drivable, res, gd, SEE_FROM_M)
            other = _strip(furn, res, gd, SEE_FROM_M) if kind == 'wall' else np.zeros_like(drv)
            other |= _strip(wall, res, gd, SEE_FROM_M)
            first = np.where(drv.any(axis=1), drv.argmax(axis=1), -1)
            state = np.full(len(first), 2)
            for i, f in enumerate(first):
                if f >= 0:
                    state[i] = 1 if other[i, :f].any() else 0
            hidden = np.convolve(state == 1, np.ones(5), 'same') > 0            # 4 cm margin at each side
            state[hidden] = 1
            cuts = np.flatnonzero(np.diff(state)) + 1
            n = len(state)
            for part in np.split(np.arange(n), cuts):
                st = state[part[0]] if len(part) else 2
                if st == 2 or (kind == 'furniture' and st == 1):
                    continue
                # a short wall counts if (nearly) all of it is visible; of a longer one, a gap between two
                # desks is not worth a guide
                whole = len(part) >= 0.8 * n
                if len(part) * res < (shortest if whole else max(shortest, MIN_WALL_PART_M)) - 1e-6:
                    continue
                piece = _cut(gd, part[0] / n, (part[-1] + 1) / n)
                piece['blocked'] = float(st == 1)
                piece['use'] = bool(kind == 'wall' and st == 0)
                out.append(piece)
    for i, gd in enumerate(out):
        gd['id'] = i
    order = ('id', 'use', 'kind', 'x1', 'y1', 'x2', 'y2', 'nx', 'ny', 'blocked')
    return [{key: gd[key] for key in order} for gd in out]


def suggest_doors():
    """
    The doors of the plan (see nm.GuideSet.doors), all switched on. The plan shows a door by its open leaf (a
    straight line from the hinge) and the quarter circle of its swing: the closed leaf goes from the hinge to
    the other end of the arc.
    """
    with open(os.path.join(MAP_DIR, 'map.json'), encoding='utf-8') as f:
        res = json.load(f)['grid']['resolution_m']
    g = gm.Grid(res)
    drivable = np.array(Image.open(os.path.join(MAP_DIR, 'drivable.png'))) > 127
    arcs, lines = [], []
    for e in gm.load_elements(gm.SVG_IN):
        P = np.array([g.u2m(*q) for q in e['pts']], float).reshape(-1, 2)
        if e['curved'] and not e['closed'] and len(P) >= 5:
            arcs.append(P)
        elif not e['curved'] and len(P) == 2:
            lines.append(P)
    out = []
    for P in arcs:
        a, b = P[0], P[-1]
        for hinge in (np.array([a[0], b[1]]), np.array([b[0], a[1]])):           # the corners of its box
            r = np.hypot(*(P - hinge).T)
            if not DOOR_WIDTH_M[0] <= r.mean() <= DOOR_WIDTH_M[1] or np.ptp(r) > 0.06:
                continue
            for open_end, shut in ((a, b), (b, a)):
                if not any(min(max(np.hypot(*(L[0] - hinge)), np.hypot(*(L[1] - open_end))),
                               max(np.hypot(*(L[1] - hinge)), np.hypot(*(L[0] - open_end)))) < 0.06 for L in lines):
                    continue
                v = shut - hinge
                n = np.array([-v[1], v[0]]) / np.hypot(*v)
                if n @ (open_end - hinge) < 0:
                    n = -n
                d = dict(id=len(out), use=True, x1=round(float(hinge[0]), 3), y1=round(float(hinge[1]), 3),
                         x2=round(float(shut[0]), 3), y2=round(float(shut[1]), 3), nx=round(float(n[0]), 4) + 0.0,
                         ny=round(float(n[1]), 4) + 0.0, stop=nm.DOOR_STOP_M, opener='', name='')
                if not any(_strip(drivable, res, dict(d, nx=s * d['nx'], ny=s * d['ny']), DOOR_REACH_M).any() for s in (1, -1)):
                    continue
                if not any(nm.same_door(d, o) for o in out):
                    out.append(d)
    return out


def save_guides(guides, path, doors=()):
    nm.save_guides_file(guides, path, nm.plan_stamp(), doors)


def load_guides(path):
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    return data['guides'] + nm.door_faces(nm.read_doors(data))


class Guides:
    """The used guides (walls, and the faces of doors: nm.door_faces) as arrays (map frame, metres)."""

    def __init__(self, items):
        items = [g for g in items if g.get('use')]
        self.ids = [g['id'] for g in items]
        self.door = [bool(g.get('door')) for g in items]
        self.a = np.array([[g['x1'], g['y1']] for g in items], float).reshape(-1, 2)
        b = np.array([[g['x2'], g['y2']] for g in items], float).reshape(-1, 2)
        v = b - self.a
        self.L = np.hypot(v[:, 0], v[:, 1])
        self.u = v / np.maximum(self.L, 1e-9)[:, None]
        n = np.array([[g['nx'], g['ny']] for g in items], float).reshape(-1, 2)
        n = n - (n * self.u).sum(1)[:, None] * self.u          # exactly perpendicular, unit
        self.n = n / np.maximum(np.hypot(n[:, 0], n[:, 1]), 1e-9)[:, None]
        self.d = (self.n * self.a).sum(1)

    def __len__(self):
        return len(self.ids)


# ================================================================ replay ============================
def read_frames(path, sides=False):
    """
    Recording -> header, list of (x mm, y mm, th deg, points (k, 3) mm in the robot frame, valid only).
    sides: also the frames of the side sensors, in the order they came, as (x, y, th, points, k) with
    k = 'right' / 'left' (None for the forward sensor).
    From firmware 0.8.2 on the pose is the uncorrected odometry ("r"), so the replay does not work on poses the
    robot has already corrected. It is joined to the robot's pose at the first frame, and again after a jump that
    no correction makes (the robot was told where it stands).
    """
    frames = []
    A, last = None, None                                     # odometry frame -> homebase frame; last pose of the robot
    with open(path, encoding='utf-8') as f:
        try:
            head = json.loads(f.readline())
        except ValueError:
            head = None
        if not isinstance(head, dict) or head.get('type') != 'tofrec':
            raise ValueError('not a sensor recording')
        for line in f:
            try:
                fr = json.loads(line)
                k = fr.get('k')
                if k and not sides:
                    continue
                k = {'side': 'right'}.get(k, k)              # "side": the right one, in files of firmware 0.9.0
                z = np.array([p[2:5] for p in fr['z'] if p[1] == so.VALID], float).reshape(-1, 3)
                x, y, th = float(fr['x']), float(fr['y']), float(fr['th'])
                if fr.get('r'):
                    O = _T(float(fr['r'][0]), float(fr['r'][1]), math.radians(fr['r'][2]))
                    if A is None or math.hypot(x - last[0], y - last[1]) > SET_POSE_MM:
                        A = _T(x, y, math.radians(th)) @ np.linalg.inv(O)
                    last = (x, y)
                    x, y, th = _pose(A @ O)
                    th = math.degrees(th)
                frames.append((x, y, th, z, k) if sides else (x, y, th, z))
            except (ValueError, KeyError, TypeError, IndexError):
                continue
    return head, frames


def _T(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def _apply(T, P):
    return P @ T[:2, :2].T + T[:2, 2]


def _pose(T):
    return T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])


def extract_lines(P, rng):
    """Straight lines in the points P (n, 2) -> [indices into P] (largest first)."""
    lines = []
    remaining = np.arange(len(P))
    for _ in range(MAX_LINES):
        if len(remaining) < LINE_MIN_PTS:
            break
        Q = P[remaining]
        best_cnt, best = 0, None
        for _ in range(RANSAC_ITERS):
            i, j = rng.choice(len(Q), 2, replace=False)
            v = Q[j] - Q[i]
            L = math.hypot(v[0], v[1])
            if L < 0.15:
                continue
            inl = np.abs((Q - Q[i]) @ np.array([-v[1], v[0]]) / L) < LINE_TOL_M
            cnt = int(inl.sum())
            if cnt > best_cnt:
                best_cnt, best = cnt, inl
        if best is None or best_cnt < LINE_MIN_PTS:
            break
        inl = best
        for _ in range(2):                                  # refine with the principal axis
            S = Q[inl]
            c = S.mean(0)
            w, V = np.linalg.eigh(np.cov((S - c).T))
            inl = np.abs((Q - c) @ V[:, 0]) < LINE_TOL_M
            if inl.sum() < 3:
                break
        idx = np.flatnonzero(inl)
        if len(idx) >= LINE_MIN_PTS:
            # the largest piece without a gap (a door opening splits a wall)
            t = (Q[idx] - c) @ V[:, 1]
            o = np.argsort(t)
            cuts = np.flatnonzero(np.diff(t[o]) > LINE_MAX_GAP_M) + 1
            pieces = np.split(o, cuts)
            piece = max(pieces, key=len)
            if len(piece) >= LINE_MIN_PTS and t[piece].max() - t[piece].min() >= LINE_MIN_LEN_M:
                lines.append(remaining[idx[piece]])
        remaining = remaining[~inl]
    return lines


def match_line(S, guides, robot, gate=GATE_M, angle_deg=MATCH_ANGLE_DEG):
    """
    Guide index for the line points S, or a reason why there is none. The line is first turned about
    the robot until it is parallel to the guide: a heading error moves far points a lot, and it must
    not count as a distance (the angle has its own limit).
    """
    c = S.mean(0)
    w, V = np.linalg.eigh(np.cov((S - c).T))
    u = V[:, 1]
    sin_max = math.sin(math.radians(angle_deg))
    sin_door = math.sin(math.radians(min(angle_deg, DOOR_ANGLE_DEG)))
    cands = []
    for k in range(len(guides)):
        gu = guides.u[k]
        cross, dot = u[0] * gu[1] - u[1] * gu[0], u[0] * gu[0] + u[1] * gu[1]
        if abs(cross) > (sin_door if guides.door[k] else sin_max):
            continue
        if robot @ guides.n[k] - guides.d[k] < 0.05:
            continue                                         # seen from behind
        dth = math.atan2(cross, dot)                         # turn u onto +-gu (|dth| < 90 deg)
        if dth > math.pi / 2:
            dth -= math.pi
        elif dth < -math.pi / 2:
            dth += math.pi
        cs, sn = math.cos(dth), math.sin(dth)
        R = S - robot
        T = np.column_stack([cs * R[:, 0] - sn * R[:, 1], sn * R[:, 0] + cs * R[:, 1]]) + robot
        s = float((T @ guides.n[k]).mean() - guides.d[k])
        if abs(s) > (min(gate, DOOR_GATE_M) if guides.door[k] else gate):
            continue
        t = (T - guides.a[k]) @ gu
        if ((t > -OVERLAP_MARGIN_M) & (t < guides.L[k] + OVERLAP_MARGIN_M)).mean() < OVERLAP_MIN:
            continue
        cands.append((abs(s), k))
    if not cands:
        return 'no_guide'
    cands.sort()
    if len(cands) > 1 and cands[1][0] - cands[0][0] < AMBIGUOUS_M:
        return 'ambiguous'
    return cands[0][1]


def door_points(S, n, d, u, robot):
    """
    The points S of a line matched to a door, replaced by points straight in front of the robot with the same
    distance to the door: a door may be ajar, so it corrects the position but says nothing about the heading.
    """
    c = S - S.mean(0)
    v = np.linalg.eigh(c.T @ c)[1][:, 1]
    a = math.atan2(v[0] * u[1] - v[1] * u[0], v @ u)     # turn the line about the robot until it is parallel
    a -= math.pi * round(a / math.pi)
    R = S - robot
    T = np.column_stack([math.cos(a) * R[:, 0] - math.sin(a) * R[:, 1], math.sin(a) * R[:, 0] + math.cos(a) * R[:, 1]]) + robot
    off = float((T @ n).mean() - d)
    return np.repeat((robot - (robot @ n - d - off) * n)[None], len(S), axis=0)


def heading_from(S, door, turned_deg, since_heading_m):
    """
    None if the matched line S may correct the heading, else why not: 'door' (it may be ajar), 'short' (shorter
    than HEADING_MIN_LEN_M), 'turning' (the robot turned more than TURN_MAX_DEG while the window was collected:
    a small time offset between sensor and heading bends the line) or 'seen' (these points have turned the pose
    already). Such a line corrects the distance to its surface only (door_points).
    """
    if door:
        return 'door'
    c = S - S.mean(0)
    u = np.linalg.eigh(c.T @ c)[1][:, 1]
    t = c @ u
    if t.max() - t.min() < HEADING_MIN_LEN_M:
        return 'short'
    if turned_deg > TURN_MAX_DEG:
        return 'turning'
    if since_heading_m < HEADING_EVERY_M:
        return 'seen'
    return None


def solve(matches, robot):
    """
    Least-squares correction (dx, dy, dth) about the robot position for [(points, guide n, guide d)].
    All surfaces within PARALLEL_DEG of each other (a corridor, one wall): only across them (as guide_fix.h).
    """
    # basis u (across), v (along): u = the mean normal of parallel surfaces, else x
    dbl = [2 * math.atan2(n[1], n[0]) for _, n, _ in matches]
    c, s = sum(math.cos(a) for a in dbl), sum(math.sin(a) for a in dbl)
    parallel = math.hypot(c, s) / len(dbl) >= math.cos(math.radians(2 * PARALLEL_DEG))
    au = math.atan2(s, c) / 2 if parallel else 0.0
    u = np.array([math.cos(au), math.sin(au)])
    v = np.array([-u[1], u[0]])
    A, b, w = [], [], []
    for S, n, d in matches:
        rel = S - robot
        lever = n[0] * -rel[:, 1] + n[1] * rel[:, 0]        # n . J(p - r), J = rotation by +90 deg
        A.append(np.column_stack([np.full(len(S), n @ u), np.full(len(S), n @ v), lever]))
        b.append(-(S @ n - d))
        w.append(np.full(len(S), 1.0 / len(S)))
    A, b, w = np.vstack(A), np.concatenate(b), np.concatenate(w)
    Hm = (A * w[:, None]).T @ A + np.diag([PRIOR_XY, PRIOR_ALONG if parallel else PRIOR_XY, PRIOR_TH])
    q = np.linalg.solve(Hm, (A * w[:, None]).T @ b)
    # residuals in the (u, v) basis, then the correction back to x, y
    quv = q.copy()
    q = np.array([quv[0] * u[0] + quv[1] * v[0], quv[0] * u[1] + quv[1] * v[1], quv[2]])
    # residual of every line after the fit
    rms, i = [], 0
    for S, n, d in matches:
        r = b[i:i + len(S)] - A[i:i + len(S)] @ quv
        rms.append(float(np.sqrt((r * r).mean())))
        i += len(S)
    return q, rms


class Certainty:
    """The pose uncertainty and the decisions of guide_fix.h (gfDecideTh, gfDecidePos)."""

    def __init__(self, stats):
        self.P = np.eye(2) * SIG_D0_M ** 2
        self.sig_th = math.radians(SIG_TH0_DEG)
        self.st = stats

    def grow(self, step_m, turn_rad):
        d = (ODO_GROWTH + self.sig_th) * step_m
        sd = math.sqrt(0.5 * (self.P[0, 0] + self.P[1, 1]))
        self.P[0, 0] += 2 * sd * d + d * d
        self.P[1, 1] += 2 * sd * d + d * d
        self.sig_th = min(math.radians(SIG_TH0_DEG),
                          self.sig_th + math.radians(GYRO_DEG_PER_M) * step_m + GYRO_TURN_FRAC * abs(turn_rad))

    def heading(self, nu, sig_m):
        S = self.sig_th ** 2 + sig_m ** 2
        mn = math.radians(SIG_TH_MIN_DEG)
        if abs(nu) > PLAUS_Z * math.sqrt(S):
            self.st['implausible_deg'] += 1
            return 0.0
        if abs(nu) < SIG_Z_DEG * sig_m:
            self.st['small_deg'] += 1
            r = SIG_Z_DEG * sig_m
            self.sig_th = max(mn, math.sqrt(1 / (1 / self.sig_th ** 2 + 1 / r ** 2)))
            return 0.0
        K = min(self.sig_th ** 2 / S, GAIN)                  # at most GAIN, as guide_fix.h
        self.sig_th = max(mn, math.sqrt((1 - K) ** 2 * self.sig_th ** 2 + K * K * sig_m ** 2))
        return K * nu

    def position(self, n, nu, sig_m):
        n = np.asarray(n, float)
        pn = self.P @ n
        pv = float(n @ pn)
        if abs(nu) > PLAUS_Z * math.sqrt(pv + sig_m ** 2):
            self.st['implausible_m'] += 1
            return np.zeros(2)
        small = abs(nu) < SIG_Z_M * sig_m
        r2 = (SIG_Z_M * sig_m if small else sig_m) ** 2
        S2 = pv + r2
        k = pn / S2
        if pv / S2 > GAIN:
            k = k * GAIN * S2 / pv
        d = np.zeros(2) if small else k * nu
        if small:
            self.st['small_m'] += 1
        A = np.eye(2) - np.outer(k, n)
        self.P = A @ self.P @ A.T + np.outer(k, k) * r2
        self.P[0, 0] = max(self.P[0, 0], SIG_D_MIN_M ** 2)
        self.P[1, 1] = max(self.P[1, 1], SIG_D_MIN_M ** 2)
        return d


def map_angle(guides, k):
    """Accuracy of the direction of surface k in the plan (rad)."""
    return max(math.radians(MAP_MIN_DEG), math.atan(1.41 * MAP_M / max(guides.L[k], 1e-3)))


def side_wall_line(z, k):
    """
    The wall line of one side frame (as sideWallLine in main.cpp, but in the robot frame): points (n, 3) mm ->
    (middle (2,), unit direction (2,), length) in metres, robot frame, or None.
    """
    if not len(z):
        return None
    sx, sy = SIDE_POS_MM.get(k, (0.0, 0.0))
    keep = (z[:, 2] >= SWALL_Z_MIN_MM) & (z[:, 2] <= SWALL_Z_MAX_MM) & \
           (np.hypot(z[:, 0] - sx, z[:, 1] - sy) <= SWALL_RANGE_MM)
    p = z[keep, :2]
    n = len(p)
    if n < SWALL_MIN_PTS:
        return None
    # the line through two points that has the most points near it (pairs in the firmware's order)
    I, J = np.triu_indices(n, 1)
    u = p[J] - p[I]
    L = np.hypot(u[:, 0], u[:, 1])
    ok = L >= 100.0
    if not ok.any():
        return None
    I, J, u, L = I[ok], J[ok], u[ok], L[ok]
    N = np.column_stack([-u[:, 1], u[:, 0]]) / L[:, None]
    cnt = (np.abs(N @ p.T - (N * p[I]).sum(1)[:, None]) < SWALL_TOL_MM).sum(1)
    w = int(cnt.argmax())
    if cnt[w] < SWALL_MIN_PTS:
        return None
    bi, bj = int(I[w]), int(J[w])
    u = p[bj] - p[bi]
    nn = np.array([-u[1], u[0]]) / np.hypot(*u)
    q = p[np.abs(p @ nn - nn @ p[bi]) < SWALL_TOL_MM]
    c = q.mean(0)
    d = np.linalg.eigh(np.cov((q - c).T))[1][:, 1]           # main direction
    nn = np.array([-d[1], d[0]])
    res = (p - c) @ nn
    on = np.abs(res) < SWALL_TOL_MM
    t = (p[on] - c) @ d
    rms = float(np.sqrt((res[on] ** 2).mean())) if on.any() else 999.0
    if on.sum() < SWALL_MIN_PTS or np.ptp(t) < SWALL_MIN_SPAN_MM or rms > SWALL_RMS_MAX_MM:
        return None
    mid = c + d * 0.5 * (t.min() + t.max())
    return mid / 1000.0, d, float(np.ptp(t)) / 1000.0


class SideBatch:
    """The matches of one side sensor (GfSideBatch): map frame, moved with every correction (move)."""

    def __init__(self):
        self.frames, self.obs, self.hist = 0, [], deque(maxlen=SIDE_HIST)
        self.th0 = self.lo = self.hi = 0.0

    def move(self, T, dth):
        """A correction T (3x3, about the robot) turning by dth: what was seen moves with it (gfMoveSeen)."""
        self.obs = [(g, h, _apply(T, c[None])[0], a - dth) for g, h, c, a in self.obs]
        self.hist = deque(((g, _apply(T, c[None])[0]) for g, c in self.hist), maxlen=SIDE_HIST)
        self.th0 += dth


def side_observe(B, guides, robot, th, seg, gate, angle, stats):
    """One side frame into its batch (the first half of gfSideFrame). robot, th: the corrected pose."""
    if B.frames == 0:
        B.obs, B.th0, B.lo, B.hi = [], th, 0.0, 0.0
    B.frames += 1
    dT = math.remainder(th - B.th0, 2 * math.pi)
    B.lo, B.hi = min(B.lo, dT), max(B.hi, dT)
    if seg is None or not len(guides):
        return None
    stats['side_lines'] += 1
    mid, d, L = seg
    cs, sn = math.cos(th), math.sin(th)
    Rm = np.array([[cs, -sn], [sn, cs]])
    w, u = robot + Rm @ mid, Rm @ d
    S = w + np.outer(L * (np.arange(SIDE_SEG_PTS) / (SIDE_SEG_PTS - 1) - 0.5), u)
    g = match_line(S, guides, robot, gate, angle)
    if isinstance(g, str):
        stats[g] += 1
        return S
    if len(B.obs) >= SIDE_BATCH:
        return S
    stats['side_matched'] += 1
    gu = guides.u[g]
    a = math.atan2(u[0] * gu[1] - u[1] * gu[0], u @ gu)     # the turn that lays the line onto the guide
    if a > math.pi / 2:
        a -= math.pi
    elif a < -math.pi / 2:
        a += math.pi
    rel = w - robot
    c = robot + np.array([math.cos(a) * rel[0] - math.sin(a) * rel[1], math.sin(a) * rel[0] + math.cos(a) * rel[1]])
    B.obs.append((g, not guides.door[g], c, a))
    return S


def side_decide(B, guides, cert, yaw_sig_deg, stats):
    """
    A full batch (the second half of gfSideFrame) -> None, or (guide, offset m, dth wanted, sigma of it or
    -1, position correction (2,), dth to apply). cert decides as for the forward sensor.
    """
    if B.frames < SIDE_BATCH:
        return None
    B.frames = 0
    obs, B.obs = B.obs, []
    if not obs:
        return None
    ids = [o[0] for o in obs]
    best = max(set(ids), key=ids.count)
    cnt = ids.count(best)
    if cnt < SIDE_MIN_OBS:
        return None
    if cnt < SIDE_MIN_SHARE * len(obs):
        stats['side_mixed'] += 1
        return None
    n, d0, gu, a0 = guides.n[best], guides.d[best], guides.u[best], guides.a[best]
    C = np.array([o[2] for o in obs if o[0] == best])
    A = np.array([o[3] for o in obs if o[0] == best])
    e = C @ n - d0
    off, sd_off = float(e.mean()), float(e.std())
    a_mean, sd_a = float(A.mean()), float(A.std())
    if sd_off > SIDE_SPREAD_M:
        stats['side_spread'] += 1
        return None
    if B.hist and B.hist[-1][0] != best:
        B.hist.clear()
    B.hist.append((best, C.mean(0)))

    dth_all, sig_all = 0.0, -1.0
    if not guides.door[best]:
        H = np.array([c for _, c in B.hist])
        tt, oo = (H - a0) @ gu, H @ n - d0
        m = len(H)
        Stt = float(((tt - tt.mean()) ** 2).sum()) if m else 0.0
        if math.degrees(B.hi - B.lo) > TURN_MAX_DEG:
            stats['heading_turning'] += 1
        elif m < 3 or np.ptp(tt) < SIDE_SLOPE_MIN_M or Stt < 1e-6:
            stats['side_no_trend'] += 1
        else:
            slope = float(((tt - tt.mean()) * (oo - oo.mean())).sum()) / Stt
            r = oo - (oo.mean() + slope * (tt - tt.mean()))
            rms_t = max(math.sqrt(float((r * r).sum()) / max(m - 2, 1)), 0.003)
            sig_t = rms_t / math.sqrt(Stt)
            nJg = -n[0] * gu[1] + n[1] * gu[0]
            dth_t = -slope * nJg                             # the turn that removes the trend
            if yaw_sig_deg >= 0:
                ys = math.radians(max(yaw_sig_deg, 0.05))
                sig_l = math.sqrt(sd_a ** 2 / cnt + ys ** 2)
                if abs(a_mean - dth_t) > SIDE_AGREE_Z * math.hypot(sig_l, sig_t):
                    stats['side_disagree'] += 1
                    dth_all, sig_all = dth_t, sig_t
                else:
                    wt, wl = 1 / sig_t ** 2, 1 / sig_l ** 2
                    dth_all, sig_all = (wt * dth_t + wl * a_mean) / (wt + wl), math.sqrt(1 / (wt + wl))
            else:
                dth_all, sig_all = dth_t, sig_t
    dth = cert.heading(dth_all, math.hypot(sig_all, map_angle(guides, best))) if sig_all > 0 else 0.0
    dxy = cert.position(n, -off, math.sqrt(sd_off ** 2 / cnt + MAP_M ** 2))
    return best, off, dth_all, dxy, dth


def replay(frames, guides, mappose, seed=1, yaw_sig_deg=None):
    """
    Replays one recording. mappose = homebase in the map frame (m, m, rad).
    Returns raw and corrected poses (map frame, m, rad), the metres driven since the last match per frame,
    the points of the matched lines and counters. Frames of the side sensors (read_frames(sides=True)) take
    part as well; the poses are those of the forward sensor's frames. yaw_sig_deg: the uncertainty of the side
    sensors' yaw calibration (degrees, < 0: not calibrated), one number or {'right': .., 'left': ..}; default
    SIDE_YAW_SIG_DEG, else not calibrated.
    """
    if yaw_sig_deg is None:
        yaw_sig_deg = SIDE_YAW_SIG_DEG if SIDE_YAW_SIG_DEG is not None else -1.0
    yaw_sig = yaw_sig_deg if isinstance(yaw_sig_deg, dict) else {'right': yaw_sig_deg, 'left': yaw_sig_deg}
    rng = np.random.default_rng(seed)
    M = _T(*mappose)
    C = np.eye(3)                                            # correction: corrected = C * raw
    win = deque()                                            # (driven m, points (k, 2) raw map frame, heading rad)
    raw, corr, matched_pts, blinds = [], [], [], []
    stats = dict(frames=len(frames), driven_m=0.0, updates=0, applied=0, lines=0, matched=0,
                 no_line=0, no_guide=0, ambiguous=0, bad_fit=0, too_few_points=0,
                 heading_applied=0, heading_short=0, heading_turning=0, heading_seen=0,
                 small_m=0, small_deg=0, implausible_m=0, implausible_deg=0,
                 side_frames=0, side_lines=0, side_matched=0, side_applied=0, side_heading=0, side_mixed=0,
                 side_spread=0, side_no_trend=0, side_disagree=0)
    side = {'right': SideBatch(), 'left': SideBatch()}
    stats['frames'] = sum(1 for f in frames if len(f) < 5 or f[4] is None)
    cert = Certainty(stats)
    driven, last_match, blind_max = 0.0, 0.0, 0.0
    heading_at = -HEADING_EVERY_M                            # `driven` at the last heading correction
    unc_m, unc_deg, unc_at = 0.0, 0.0, 0.0       # pose uncertainty left after the last correction
    max_step = (MAX_STEP_M, math.radians(MAX_STEP_DEG))
    last_R, k = None, -1
    for f in frames:
        x, y, th, z = f[:4]
        kind = f[4] if len(f) > 4 else None
        R = M @ _T(x / 1000.0, y / 1000.0, math.radians(th))
        if last_R is not None:                               # every frame, of any sensor (gfOdom)
            step = math.hypot(R[0, 2] - last_R[0, 2], R[1, 2] - last_R[1, 2])
            driven += step
            cert.grow(step, math.remainder(math.radians(th) - last_th, 2 * math.pi))
        last_th, last_R = math.radians(th), R

        if kind is not None:                                 # a side sensor (gfSideFrame)
            B = side.get(kind)
            if B is None:
                continue
            stats['side_frames'] += 1
            cx_, cy_, cth_ = _pose(C @ R)
            robot = np.array([cx_, cy_])
            grown = driven - unc_at
            gate = min(GATE_MAX_M, GATE_M + unc_m + GATE_GROWTH * grown)
            angle = min(ANGLE_MAX_DEG, MATCH_ANGLE_DEG + unc_deg + ANGLE_GROWTH_DEG * grown)
            S = side_observe(B, guides, robot, cth_, side_wall_line(z, kind), gate, angle, stats)
            out = side_decide(B, guides, cert, yaw_sig.get(kind, -1.0), stats)
            if out is None:
                continue
            g, off, dth_all, dxy, dth = out
            if dxy[0] == 0 and dxy[1] == 0 and dth == 0:
                last_match = driven                          # the pose is confirmed
                continue
            step_m = max(max_step[0], (gate - GATE_M) / 2)
            step_th = max(max_step[1], math.radians((angle - MATCH_ANGLE_DEG) / 2))
            t = math.hypot(*dxy)
            if t > step_m:
                dxy = dxy * step_m / t
            dth = max(-step_th, min(step_th, dth))
            blind_max = max(blind_max, driven - last_match)
            stats['applied'] += 1
            stats['side_applied'] += 1
            stats['matched'] += 1
            if dth != 0:
                stats['side_heading'] += 1
            last_match = driven
            if not guides.door[g]:
                full = -off * guides.n[g]
                unc_m = 2 * math.hypot(full[0] - dxy[0], full[1] - dxy[1])
                unc_deg = 2 * math.degrees(abs(dth_all - dth))
                unc_at = driven
            T = _T(robot[0] + dxy[0], robot[1] + dxy[1], 0) @ _T(0, 0, dth) @ _T(-robot[0], -robot[1], 0)
            C = T @ C
            for B2 in side.values():
                B2.move(T, dth)
            if S is not None:
                matched_pts.append(_apply(T, S))
            continue

        k += 1
        rng_mm = np.hypot(z[:, 0] - so.SENSOR_X_MM, z[:, 1]) if len(z) else np.zeros(0)
        keep = (z[:, 2] >= Z_MIN_MM) & (z[:, 2] <= Z_MAX_MM) & (rng_mm <= RANGE_MM) if len(z) else np.zeros(0, bool)
        win.append((driven, _apply(R, z[keep, :2] / 1000.0), math.radians(th)))
        while len(win) > 1 and (win[0][0] < driven - WINDOW_M or len(win) > WINDOW_FRAMES):
            win.popleft()

        if k % UPDATE_EVERY == 0:
            stats['updates'] += 1
            P = _apply(C, np.vstack([p for _, p, _ in win]))
            ths = np.array([t for _, _, t in win])
            turned = math.degrees(float(np.ptp(np.unwrap(ths)))) if len(ths) > 1 else 0.0
            robot = _apply(C, R[:2, 2][None])[0]
            if len(P) < LINE_MIN_PTS:
                stats['too_few_points'] += 1
            else:
                lines = extract_lines(P, rng)
                stats['lines'] += len(lines)
                if not lines:
                    stats['no_line'] += 1
                # uncertainty: what was left over at the last correction, plus the drift since then
                grown = driven - unc_at
                gate = min(GATE_MAX_M, GATE_M + unc_m + GATE_GROWTH * grown)
                angle = min(ANGLE_MAX_DEG, MATCH_ANGLE_DEG + unc_deg + ANGLE_GROWTH_DEG * grown)
                matches, by_door, with_heading = [], True, False
                mguide, mheading = [], []
                for idx in lines:
                    g = match_line(P[idx], guides, robot, gate, angle)
                    if isinstance(g, str):
                        stats[g] += 1
                    else:
                        S = P[idx]
                        why = heading_from(S, guides.door[g], turned, driven - heading_at)
                        if why:
                            if why != 'door':
                                stats['heading_' + why] += 1
                            S = door_points(S, guides.n[g], guides.d[g], guides.u[g], robot)
                        else:
                            with_heading = True
                        matches.append((S, guides.n[g], guides.d[g]))
                        mguide.append(g)
                        mheading.append(not why)
                        by_door = by_door and guides.door[g]
                if matches:
                    q, rms = solve(matches, robot)
                    if max(rms) > FIT_MAX_RMS_M:
                        stats['bad_fit'] += 1
                    else:
                        # measurement uncertainties (as gfFrame): line noise and the accuracy of the plan
                        rms_fit = max(rms)
                        n_pts = sum(len(S) for S, _, _ in matches)
                        sig_d = math.sqrt(rms_fit ** 2 / n_pts + MAP_M ** 2)
                        sig_th = 1e9
                        for (S, _, _), g, ht in zip(matches, mguide, mheading):
                            if not ht:
                                continue
                            c0 = S - S.mean(0)
                            u0 = np.linalg.eigh(c0.T @ c0)[1][:, 1]
                            L = float(np.ptp(c0 @ u0))
                            sl = rms_fit / (L * math.sqrt(len(S) / 12.0))
                            sig_th = min(sig_th, math.hypot(sl, map_angle(guides, g)))
                        full = q.copy()
                        dth = cert.heading(float(q[2]), sig_th) if with_heading else 0.0
                        if with_heading and dth == 0.0:          # no heading correction: the position with it held
                            with_heading = False
                            matches = [(door_points(S, guides.n[g], guides.d[g], guides.u[g], robot) if ht else S, n_, d_)
                                       for (S, n_, d_), g, ht in zip(matches, mguide, mheading)]
                            q, rms = solve(matches, robot)
                            full = np.array([q[0], q[1], 0.0])
                        # parallel surfaces: across them only (as solve)
                        dbl = [2 * math.atan2(n_[1], n_[0]) for _, n_, _ in matches]
                        cc, ss = sum(math.cos(a_) for a_ in dbl), sum(math.sin(a_) for a_ in dbl)
                        if math.hypot(cc, ss) / len(dbl) >= math.cos(math.radians(2 * PARALLEL_DEG)):
                            au = math.atan2(ss, cc) / 2
                            u_ = np.array([math.cos(au), math.sin(au)])
                            dxy = cert.position(u_, float(full[:2] @ u_), sig_d)
                        else:
                            dxy = cert.position((1, 0), float(full[0]), sig_d) + cert.position((0, 1), float(full[1]), sig_d)
                        q = np.array([dxy[0], dxy[1], dth])
                        last_match = driven
                        if q[0] == 0 and q[1] == 0 and q[2] == 0:
                            pass                                     # the pose is confirmed
                        else:
                            stats['matched'] += len(matches)
                            stats['applied'] += 1
                            blind_max = max(blind_max, driven - last_match)
                            # small steps while tracking, larger ones only as far as the gate was opened
                            # by driving blind
                            step_m = max(max_step[0], (gate - GATE_M) / 2)
                            step_th = max(max_step[1], math.radians((angle - MATCH_ANGLE_DEG) / 2))
                            t = math.hypot(q[0], q[1])
                            if t > step_m:
                                q[:2] *= step_m / t
                            q[2] = max(-step_th, min(step_th, q[2]))
                            # The part not applied yet may still be there: keep the gate open for it.
                            # A door ahead corrects only along the way: the gate stays as it is for the side walls.
                            if not by_door:
                                unc_m = 2 * math.hypot(full[0] - q[0], full[1] - q[1])
                                unc_deg = 2 * math.degrees(abs(full[2] - q[2]))
                                unc_at = driven
                            if with_heading and q[2] != 0:
                                stats['heading_applied'] += 1
                                heading_at = driven
                            rot = _T(0, 0, q[2])
                            T = _T(robot[0] + q[0], robot[1] + q[1], 0) @ rot @ _T(-robot[0], -robot[1], 0)
                            C = T @ C
                            for B2 in side.values():
                                B2.move(T, q[2])
                            for S, _, _ in matches:
                                matched_pts.append(_apply(T, S))
        raw.append(_pose(R))
        corr.append(_pose(C @ R))
        blinds.append(driven - last_match)
    blind_max = max(blind_max, driven - last_match)
    stats['driven_m'] = round(driven, 2)
    stats['longest_without_match_m'] = round(blind_max, 2)
    cx, cy, cth = _pose(C)
    stats['final_correction'] = dict(dx_m=round(corr[-1][0] - raw[-1][0], 3) if raw else 0,
                                     dy_m=round(corr[-1][1] - raw[-1][1], 3) if raw else 0,
                                     dth_deg=round(math.degrees(cth), 2))
    pts = np.vstack(matched_pts) if matched_pts else np.zeros((0, 2))
    return dict(raw=np.array(raw).reshape(-1, 3), corr=np.array(corr).reshape(-1, 3), matched=pts,
                blind=np.array(blinds), stats=stats)


def guide_fit(frames, poses, guides, every=3):
    """
    How well the wall-height points lie on the guides with the given poses (map frame):
    median distance (m) of the points within 20 cm of a guide, and how many lie within 3 cm.
    No ground truth is needed: a better pose puts the walls where they are drawn.
    """
    if not len(guides):
        return None
    P = []
    for k in range(0, len(frames), every):
        x, y, th, z = frames[k]
        if not len(z):
            continue
        rng_mm = np.hypot(z[:, 0] - so.SENSOR_X_MM, z[:, 1])
        keep = (z[:, 2] >= Z_MIN_MM) & (z[:, 2] <= Z_MAX_MM) & (rng_mm <= RANGE_MM)
        P.append(_apply(_T(*poses[k]), z[keep, :2] / 1000.0))
    if not P:
        return None
    P = np.vstack(P)
    best = np.full(len(P), np.inf)
    for k in range(len(guides)):
        s = np.abs(P @ guides.n[k] - guides.d[k])
        t = (P - guides.a[k]) @ guides.u[k]
        on = (t > -0.05) & (t < guides.L[k] + 0.05)
        best = np.where(on & (s < best), s, best)
    near = best[best < 0.20]
    if not len(near):
        return dict(points=0)
    return dict(points=int(len(near)), median_m=round(float(np.median(near)), 4),
                within_3cm=round(float((near < 0.03).mean()), 3))


# ================================================================ pictures =========================
class Plan:
    """floorplan_map.png with a map-frame (metres) -> pixel transform."""

    def __init__(self):
        with open(os.path.join(MAP_DIR, 'map.json'), encoding='utf-8') as f:
            meta = json.load(f)
        pre = meta['preview_png']
        self.img = Image.open(os.path.join(HERE, pre['file'])).convert('RGB')
        self.left, self.bottom, self.right, self.top = pre['extent_m']
        self.kx = self.img.width / (self.right - self.left)
        self.ky = self.img.height / (self.top - self.bottom)

    def px(self, X, Y):
        return (X - self.left) * self.kx, (self.top - Y) * self.ky

    def draw_guides(self, d, items, labels=True):
        for g in items:
            col = COL['used'] if g.get('use') else (COL['blocked'] if g.get('blocked', 0) else COL['unused'])
            a, b = self.px(g['x1'], g['y1']), self.px(g['x2'], g['y2'])
            d.line([a, b], fill=col, width=5 if g.get('use') else 3)
            m = self.px((g['x1'] + g['x2']) / 2 + g['nx'] * 0.25, (g['y1'] + g['y2']) / 2 + g['ny'] * 0.25)
            if labels:
                d.text((m[0] - 6, m[1] - 6), str(g['id']), fill=col)


def guides_picture(items, path):
    plan = Plan()
    img = plan.img.copy()
    plan.draw_guides(ImageDraw.Draw(img), items)
    img.save(path)


def replay_picture(items, results, path):
    plan = Plan()
    img = plan.img.copy()
    d = ImageDraw.Draw(img)
    plan.draw_guides(d, [g for g in items if g.get('use')], labels=False)
    xs, ys = [], []
    for r in results:
        for P in (r['matched'][::2],):
            for X, Y in P:
                px, py = plan.px(X, Y)
                d.rectangle([px - 1, py - 1, px + 1, py + 1], fill=COL['match'])
        for key, width in (('raw', 2), ('corr', 3)):
            T = r[key]
            if len(T) > 1:
                d.line([plan.px(X, Y) for X, Y, _ in T], fill=COL[key], width=width)
        if len(r['raw']):
            px, py = plan.px(*r['raw'][0][:2])
            d.ellipse([px - 6, py - 6, px + 6, py + 6], outline=COL['start'], width=2)
            xs += [r['raw'][:, 0].min(), r['raw'][:, 0].max(), r['corr'][:, 0].min(), r['corr'][:, 0].max()]
            ys += [r['raw'][:, 1].min(), r['raw'][:, 1].max(), r['corr'][:, 1].min(), r['corr'][:, 1].max()]
    if xs:                                                   # crop to the drives
        a = plan.px(min(xs) - 1.5, max(ys) + 1.5)
        b = plan.px(max(xs) + 1.5, min(ys) - 1.5)
        box = (max(0, int(a[0])), max(0, int(a[1])), min(img.width, int(b[0])), min(img.height, int(b[1])))
        if box[2] > box[0] and box[3] > box[1]:
            img = img.crop(box)
    img.save(path)


# ================================================================ main =============================
def side_yaw_sigma(head):
    """The side sensors' yaw calibration from a recording's header -> {'right': deg, ...} (-1: not calibrated)."""
    if SIDE_YAW_SIG_DEG is not None:
        return {'right': SIDE_YAW_SIG_DEG, 'left': SIDE_YAW_SIG_DEG}
    out = {}
    for k, v in (head.get('side') or {}).items():
        if isinstance(v, dict):
            out[k] = float(v.get('yaw_sig_deg', -1)) if v.get('yawcal') else -1.0
    return out


def replay_all(files, items, force=False):
    """
    Replays the recordings with the guides `items` (the used ones count). Returns (results, stats per
    recording, skipped [{file, why}]). Also used by nav_editor.py ("Test with recordings").
    """
    guides = Guides(items)
    mx, my, mth, crc = so.read_mappose()
    out, results, skipped = [], [], []
    for path in files:
        name = os.path.basename(path)
        try:
            head, frames = read_frames(path, sides=True)
        except (OSError, ValueError) as error:
            skipped.append(dict(file=name, why=str(error)))
            continue
        if so.old_geometry(head) and not force:
            skipped.append(dict(file=name, why=so.old_geometry(head)))
            continue
        if head.get('nav_crc') and head['nav_crc'] != crc and not force:
            skipped.append(dict(file=name, why='recorded with another map on the robot; use --force to take it anyway'))
            continue
        fwd = [f[:4] for f in frames if f[4] is None]
        if not fwd:
            skipped.append(dict(file=name, why='no frames of the forward sensor'))
            continue
        r = replay(frames, guides, (mx, my, mth), yaw_sig_deg=side_yaw_sigma(head))
        r['stats']['side_yaw_sigma_deg'] = side_yaw_sigma(head)
        r['stats']['fit_raw'] = guide_fit(fwd, r["raw"], guides)
        r['stats']['fit_corrected'] = guide_fit(fwd, r["corr"], guides)
        r['file'] = name
        results.append(r)
        out.append(dict(file=name, **r['stats']))
    return results, out, skipped


def run(files, guides_path=GUIDES_FILE, force=False, quiet=False, picture=REPLAY_PNG, report=REPORT):
    say = (lambda *a: None) if quiet else print
    if os.path.exists(guides_path):
        items = load_guides(guides_path)
    else:
        say(f'{gm.show_path(guides_path)} not found: using the suggested guides (see --suggest).')
        items = suggest() + nm.door_faces(suggest_doors())
    guides = Guides(items)
    results, out, skipped = replay_all(files, items, force)
    rep = dict(guides_used=len(guides), recordings=out, skipped=skipped)
    with open(report, 'w', encoding='utf-8') as f:
        json.dump(rep, f, indent=1)
    if picture:
        replay_picture(items, results, picture)

    say(f'{len(guides)} guides in use.')
    for s in out:
        upd = max(1, s['updates'])
        say(f'\n{s["file"]}: {s["driven_m"]} m, {s["frames"]} frames, {s["updates"]} correction attempts')
        say(f'  lines found {s["lines"]}, matched to a guide {s["matched"]}, without guide {s["no_guide"]}, '
            f'ambiguous {s["ambiguous"]}')
        say(f'  corrections applied {s["applied"]} ({100 * s["applied"] / upd:.0f} % of the attempts), '
            f'no line {s["no_line"]}, too few points {s["too_few_points"]}, rejected fit {s["bad_fit"]}')
        say(f'  longest stretch without a match: {s["longest_without_match_m"]} m')
        if s.get('side_frames'):
            say(f'  side sensors: {s["side_frames"]} frames, {s["side_lines"]} wall lines, {s["side_matched"]} matched, '
                f'{s["side_applied"]} corrections ({s["side_heading"]} of the heading); not used: mixed '
                f'{s["side_mixed"]}, spread {s["side_spread"]}, no trend {s["side_no_trend"]}, '
                f'disagree {s["side_disagree"]}')
        fc = s['final_correction']
        say(f'  correction at the end: dx {fc["dx_m"]:+.3f} m, dy {fc["dy_m"]:+.3f} m, heading {fc["dth_deg"]:+.2f} deg')
        fr, fc2 = s['fit_raw'], s['fit_corrected']
        if fr and fr.get('points') and fc2 and fc2.get('points'):
            say(f'  points on the guides: median {fr["median_m"] * 100:.1f} cm -> {fc2["median_m"] * 100:.1f} cm, '
                f'within 3 cm {fr["within_3cm"] * 100:.0f} % -> {fc2["within_3cm"] * 100:.0f} %')
    for s in skipped:
        say(f'skipped {s["file"]}: {s["why"]}')
    if picture:
        say(f'\nWritten: {gm.show_path(picture)}, {gm.show_path(report)}')
    return rep, results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('files', nargs='*', help='recordings (default: all in recordings/)')
    ap.add_argument('--suggest', action='store_true', help='propose guides from the plan and stop')
    ap.add_argument('--overwrite', action='store_true', help='with --suggest: replace an existing guides.json')
    ap.add_argument('--show', action='store_true', help='draw guides.json (after editing it) into map/guides.png and stop')
    ap.add_argument('--guides', default=GUIDES_FILE, help='guides file (default: guides.json)')
    ap.add_argument('--force', action='store_true', help='also use recordings made with another map on the robot')
    ap.add_argument('--range', type=float, default=RANGE_MM / 1000, metavar='M',
                    help='use sensor points up to this distance (default %(default)s m)')
    ap.add_argument('--side-yaw-sigma', type=float, default=None, metavar='DEG',
                    help='the side sensors\' yaw was calibrated with this uncertainty: their line angles count for '
                         'the heading too; -1: not calibrated, the distance trend alone (default: as the '
                         'recording\'s header says; not calibrated in recordings before firmware 0.9.3)')
    args = ap.parse_args()
    globals()['RANGE_MM'] = args.range * 1000
    globals()['SIDE_YAW_SIG_DEG'] = args.side_yaw_sigma

    if args.suggest:
        items, doors = suggest(), suggest_doors()
        target = args.guides
        if os.path.exists(target) and not args.overwrite:
            target = os.path.join(HERE, 'guides_suggested.json')
            print(f'{gm.show_path(args.guides)} exists and is kept (--overwrite replaces it).')
        save_guides(items, target, doors)
        guides_picture(items + nm.door_faces(doors), GUIDES_PNG)
        used = sum(1 for g in items if g['use'])
        print(f'{len(items)} candidate surfaces, {used} switched on (walls), '
              f'{sum(1 for g in items if g["kind"] == "wall" and not g["use"])} walls hidden by furniture, '
              f'{sum(1 for g in items if g["kind"] == "furniture")} furniture faces (off), '
              f'{len(doors)} doors.')
        print(f'Written: {gm.show_path(target)}, {gm.show_path(GUIDES_PNG)}')
        return 0

    if args.show:
        items = load_guides(args.guides)
        guides_picture(items, GUIDES_PNG)
        print(f'{sum(1 for g in items if g["use"])} of {len(items)} surfaces switched on. '
              f'Written: {gm.show_path(GUIDES_PNG)}')
        return 0

    files = args.files or sorted(glob.glob(os.path.join(so.REC_DIR, '*.jsonl')))
    if not files:
        print(f'No recordings in {gm.show_path(so.REC_DIR)}/. Make one in the Robot tab ("Start recording").')
        return 0
    run(files, args.guides, args.force)
    return 0


if __name__ == '__main__':
    sys.exit(main())
