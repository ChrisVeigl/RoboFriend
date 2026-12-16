// guide_fix.h - pose correction WHILE DRIVING against the guide surfaces of the map (nav.txt, GUIDE lines).
//
// Guide surfaces are known, stable faces of the building (walls, fixed furniture) marked in the floor-plan
// tools (floorplan/guide_replay.py --suggest, guides.json, nav_editor.py export). Everything else the distance
// sensor sees (chairs, table legs, bins, people) is ignored. For every sensor frame:
//
//   1. Points at wall height (GF_Z_MIN_MM .. GF_Z_MAX_MM above the floor, up to the range setting away) are
//      placed with the current pose and kept for the last GF_WINDOW_MM of driving (at most GF_MAX_FRAMES
//      frames). Over that short distance the odometry is good, so they keep their shape.
//   2. Every GF_UPDATE_EVERY frames straight lines are searched in them (RANSAC, at least GF_LINE_MIN_PTS points
//      and GF_LINE_MIN_LEN_MM long, no gap over GF_LINE_MAX_GAP_MM). Chair and table legs rarely form such lines.
//   3. Each line is matched to a guide: nearly parallel, seen from the room side, lying along the guide, and
//      near the place where the guide should be. The line is first turned about the robot until it is parallel
//      to the guide, so a heading error is not taken for a shift. The allowed distance ("gate") is GF_GATE_MM
//      right after a correction and grows while no guide is seen, because the odometry drifts meanwhile.
//      Lines without a guide, or with two possible guides, are dropped.
//      A closed door (DOOR lines) counts as a guide too, with tighter limits (GF_DOOR_...): a door that is ajar
//      must not turn the pose, so it corrects the position only. An open door gives no line at its place.
//   4. The matched lines give a least-squares correction of x, y and heading about the robot. Half of it is
//      applied, at most GF_MAX_STEP_MM / GF_MAX_STEP_DEG per step while tracking (more after a long stretch
//      without guides). One wall corrects the heading and the distance to that wall; the position along it
//      needs a second, crossing surface (corner, door jamb, wall ahead). Two opposite walls are never exactly
//      parallel in the plan, and a corridor is never exactly as wide as drawn: the tiny slant would let every
//      correction push the robot a little along the corridor, and these steps add up (16 cm over 4 m in a corridor
//      6 cm narrower than drawn). So if all matched surfaces lie within GF_PARALLEL_DEG of each other, the robot is
//      only moved across them.
//      The heading of the IMU is good for minutes, the angle of a short line is not (3 cm of noise on a 0.4 m
//      line is already 4 degrees). So a line turns the pose only if it is at least GF_HEADING_MIN_LEN_MM long,
//      the robot turned less than GF_TURN_MAX_DEG while its points were collected (while turning, a small time
//      offset between sensor frame and heading bends the line), and the robot has driven GF_HEADING_EVERY_MM
//      since the last heading correction (new points: the same points must not turn it again and again).
//      Every other line corrects the distance to its surface only, like a door. (Recording of 2026-12-16: a
//      0.4 m wall piece seen while turning at a waypoint turned the pose by -3 degrees, the robot then drove
//      4 m beside a wall it believed to be parallel and missed the next waypoint.)
//
// The same algorithm, with the same constants, was tried out offline with recorded drives:
// floorplan/guide_replay.py (and its test, floorplan/guide_replay_test.py).
//
// No dynamic memory, no Arduino dependency (builds on the host: algotest.cpp). RAM: sizeof(GuideFix), about
// 21 KB (the firmware puts it on the heap).
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "nav_map.h"

#define GF_Z_MIN_MM          100.0f   // wall band: above skirting boards and low clutter ...
#define GF_Z_MAX_MM          600.0f   // ... and below table tops
#define GF_DEF_RANGE_MM      2500.0f  // farther points are sparse and noisy (setting "guideRange")
#define GF_WINDOW_MM         600.0f   // points of the last 0.6 m of driving ...
#define GF_MAX_FRAMES        45       // ... or 3 s (standing, turning on the spot)
#define GF_MAX_PTS           900      // points in the window (the oldest frames are dropped first)
#define GF_UPDATE_EVERY      5        // frames between two corrections (15 frames per second)
#define GF_LINE_TOL_MM       30.0f
#define GF_LINE_MIN_PTS      12
#define GF_LINE_MIN_LEN_MM   400.0f
#define GF_LINE_MAX_GAP_MM   250.0f
#define GF_MAX_LINES         4
#define GF_RANSAC_ITERS      60
#define GF_MATCH_ANGLE_DEG   8.0f     // lines and guides must be this parallel ...
#define GF_DOOR_ANGLE_DEG    3.0f     // ... a door this parallel, however long ago the last correction was ...
#define GF_DOOR_GATE_MM      300.0f   // ... and never farther away than this
#define GF_GATE_MM           150.0f   // ... and this near, right after a correction
#define GF_GATE_GROWTH       0.04f    // per mm driven since the last correction, the gate grows by this (mm)
#define GF_ANGLE_GROWTH_DEG  0.0004f  // per mm driven, the angle limit grows by this (deg)
#define GF_GATE_MAX_MM       600.0f   // a wrong match becomes likely beyond that
#define GF_ANGLE_MAX_DEG     15.0f
#define GF_OVERLAP_MARGIN_MM 150.0f
#define GF_OVERLAP_MIN       0.7f     // share of the line points that must lie along the guide
#define GF_AMBIGUOUS_MM      100.0f   // two guides whose distances differ less than this: drop the line
#define GF_GAIN              0.5f
#define GF_MAX_STEP_MM       40.0f
#define GF_MAX_STEP_DEG      1.5f
#define GF_FIT_MAX_RMS_MM    40.0f
#define GF_PRIOR_XY          1e-2f    // keeps the position along the walls at zero, also between two walls that are
                                      // not quite parallel (1e-4 let 30 mm between them move the robot by 250 mm)
#define GF_PRIOR_TH          1e-4f    // the same for the heading
#define GF_HEADING_MIN_LEN_MM 800.0f  // a line turns the pose only if it is this long, ...
#define GF_TURN_MAX_DEG      5.0f     // ... the robot turned less than this while its points were collected, ...
#define GF_HEADING_EVERY_MM  GF_WINDOW_MM   // ... and drove this far since the last heading correction
#define GF_PARALLEL_DEG      10.0f    // matched surfaces all within this of each other: correction only across them
#define GF_PRIOR_ALONG       1e6f     // ... (the position along them is held)
#define GF_MAX_HITS          300      // matched points kept for display (hub map)

struct GfFrame { float driven, th; uint16_t first, n; };   // th: heading (rad) at the frame
struct GfSortItem { float t; uint16_t i; };

struct GfStats {
  uint32_t frames, updates, applied, lines, matched, noLine, noGuide, ambiguous, badFit, fewPts;
  uint32_t headingApplied, headingShort, headingTurning, headingSeen;   // lines that did not turn the pose, and why
};

struct GuideFix {
  NavPt    pts[GF_MAX_PTS];         // window points, homebase frame (moved along with every correction)
  GfFrame  fr[GF_MAX_FRAMES];
  int      nFr, nPts;
  float    driven;                  // mm driven (odometry, corrections not counted)
  float    lastX, lastY;
  bool     havePose;
  float    lastMatch;               // `driven` at the last correction
  float    headingAt;               // `driven` at the last correction of the heading
  float    uncMm, uncDeg, uncAt;    // uncertainty left after the last correction, and `driven` then
  uint32_t rng;
  GfStats  st;
  NavPt    hits[GF_MAX_HITS];       // points of the last matched lines (ring)
  int      nHits, hitHead;
  uint32_t hitVer;                  // changes when hits were added
  uint16_t wRem[GF_MAX_PTS], wInl[GF_MAX_PTS], wIdx[GF_MAX_PTS];   // work arrays
  GfSortItem wSrt[GF_MAX_PTS];
};

// What gfFrame() did
struct GfResult {
  bool  applied;                    // a correction was made: pose += (dx, dy, dth) (dth about the robot)
  float dx, dy, dth;                // mm, mm, rad
  float blindMm;                    // mm driven without a correction before this one
  int   lines, matched;
  int   guide[GF_MAX_LINES];        // the matched surfaces (numbers as in nav.txt: GUIDE lines, then DOOR lines) ...
  float off[GF_MAX_LINES];          // ... and the distance of the seen line from each (mm), before the correction
};

// Are all matched surfaces within GF_PARALLEL_DEG of each other (opposite normals count as parallel)? Then
// (ux, uy) is their mean normal. A corridor, or one wall: they say nothing reliable about the position along them.
static bool gfParallel(const NavGraph& nav, const int* guideOf, int nl, double& ux, double& uy) {
  double c = 0, s = 0;
  int n = 0;
  for (int l = 0; l < nl; l++) {
    if (guideOf[l] < 0) continue;
    const NavGuide G = navSurface(nav, guideOf[l]);
    double a = 2.0 * atan2((double)G.ny, (double)G.nx);   // double angle: n and -n are the same direction
    c += cos(a); s += sin(a); n++;
  }
  if (n == 0 || sqrt(c * c + s * s) / n < cos(2.0 * GF_PARALLEL_DEG * M_PI / 180.0)) return false;
  double a = atan2(s, c) / 2.0;
  ux = cos(a); uy = sin(a);
  return true;
}

static inline void gfInit(GuideFix& g) { memset(&g, 0, sizeof(g)); g.rng = 0x9E3779B9u; g.headingAt = -GF_HEADING_EVERY_MM; }

// Forget the window (after the pose was set by hand). Statistics and displayed points stay.
static inline void gfReset(GuideFix& g) {
  g.nFr = g.nPts = 0;
  g.havePose = false;
  g.lastMatch = g.uncAt = g.driven;
  g.headingAt = g.driven - GF_HEADING_EVERY_MM;            // new points: they may turn the pose
  g.uncMm = g.uncDeg = 0;
}

static inline uint32_t gfRand(GuideFix& g) {               // xorshift32
  uint32_t x = g.rng;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  return g.rng = x;
}

// Distance since the last correction (mm)
static inline float gfBlind(const GuideFix& g) { return g.driven - g.lastMatch; }

struct GfLine { int first, n; float len; };               // indices into a work array, length (mm)

// Principal axis of the points P[idx[0..n-1]]: centre (cx, cy), unit direction (ux, uy)
static void gfAxis(const NavPt* P, const uint16_t* idx, int n, float& cx, float& cy, float& ux, float& uy) {
  double mx = 0, my = 0;
  for (int i = 0; i < n; i++) { mx += P[idx[i]].x; my += P[idx[i]].y; }
  mx /= n; my /= n;
  double sxx = 0, sxy = 0, syy = 0;
  for (int i = 0; i < n; i++) {
    double a = P[idx[i]].x - mx, b = P[idx[i]].y - my;
    sxx += a * a; sxy += a * b; syy += b * b;
  }
  float phi = 0.5f * atan2f((float)(2.0 * sxy), (float)(sxx - syy));
  cx = (float)mx; cy = (float)my; ux = cosf(phi); uy = sinf(phi);
}

static int gfCmp(const void* a, const void* b) {
  float d = ((const GfSortItem*)a)->t - ((const GfSortItem*)b)->t;
  return d < 0 ? -1 : d > 0 ? 1 : 0;
}

// Sequential RANSAC on P[0..n-1]. The lines are written to `lines`, their point indices to `out`
// (lines[k].first .. +n). Returns the number of lines.
static int gfExtractLines(GuideFix& g, const NavPt* P, int n, GfLine* lines, uint16_t* out) {
  uint16_t* rem = g.wRem;
  uint16_t* inl = g.wInl;
  GfSortItem* srt = g.wSrt;
  int nRem = n, nOut = 0, nl = 0;
  for (int i = 0; i < n; i++) rem[i] = (uint16_t)i;
  for (int l = 0; l < GF_MAX_LINES && nRem >= GF_LINE_MIN_PTS; l++) {
    int bestCnt = 0;
    float bnx = 0, bny = 0, bd = 0;
    for (int it = 0; it < GF_RANSAC_ITERS; it++) {
      int a = rem[gfRand(g) % nRem], b = rem[gfRand(g) % nRem];
      float vx = P[b].x - P[a].x, vy = P[b].y - P[a].y, L = sqrtf(vx * vx + vy * vy);
      if (L < 150.0f) continue;
      float nx = -vy / L, ny = vx / L, d = nx * P[a].x + ny * P[a].y;
      int cnt = 0;
      for (int k = 0; k < nRem; k++)
        if (fabsf(nx * P[rem[k]].x + ny * P[rem[k]].y - d) < GF_LINE_TOL_MM) cnt++;
      if (cnt > bestCnt) { bestCnt = cnt; bnx = nx; bny = ny; bd = d; }
    }
    if (bestCnt < GF_LINE_MIN_PTS) break;
    // inliers, refined twice with the principal axis
    int ni = 0;
    for (int k = 0; k < nRem; k++)
      if (fabsf(bnx * P[rem[k]].x + bny * P[rem[k]].y - bd) < GF_LINE_TOL_MM) inl[ni++] = rem[k];
    float cx = 0, cy = 0, ux = 1, uy = 0;
    for (int r = 0; r < 2 && ni >= 3; r++) {
      gfAxis(P, inl, ni, cx, cy, ux, uy);
      ni = 0;
      for (int k = 0; k < nRem; k++)
        if (fabsf(-uy * (P[rem[k]].x - cx) + ux * (P[rem[k]].y - cy)) < GF_LINE_TOL_MM) inl[ni++] = rem[k];
    }
    if (ni >= GF_LINE_MIN_PTS) {
      // the largest piece without a gap (a door opening splits a wall)
      for (int k = 0; k < ni; k++) { srt[k].t = ux * (P[inl[k]].x - cx) + uy * (P[inl[k]].y - cy); srt[k].i = inl[k]; }
      qsort(srt, ni, sizeof(GfSortItem), gfCmp);
      int bs = 0, bn = 0, s = 0;
      for (int k = 1; k <= ni; k++) {
        if (k == ni || srt[k].t - srt[k - 1].t > GF_LINE_MAX_GAP_MM) {
          if (k - s > bn) { bn = k - s; bs = s; }
          s = k;
        }
      }
      if (bn >= GF_LINE_MIN_PTS && srt[bs + bn - 1].t - srt[bs].t >= GF_LINE_MIN_LEN_MM) {
        lines[nl].first = nOut; lines[nl].n = bn; lines[nl].len = srt[bs + bn - 1].t - srt[bs].t;
        for (int k = 0; k < bn; k++) out[nOut++] = srt[bs + k].i;
        nl++;
      }
    }
    // remove all inliers from the remaining points
    int w = 0;
    for (int k = 0; k < nRem; k++) {
      bool isIn = fabsf(-uy * (P[rem[k]].x - cx) + ux * (P[rem[k]].y - cy)) < GF_LINE_TOL_MM;
      if (ni < 3) isIn = fabsf(bnx * P[rem[k]].x + bny * P[rem[k]].y - bd) < GF_LINE_TOL_MM;
      if (!isIn) rem[w++] = rem[k];
    }
    if (w == nRem) break;
    nRem = w;
  }
  return nl;
}

// Guide for the line points, or -1 (no guide) / -2 (ambiguous). off = signed distance of the line from it,
// after the line was turned parallel
static int gfMatchLine(const NavGraph& nav, const NavPt* P, const uint16_t* idx, int n, float rx, float ry,
                       float gate, float angleDeg, float& off) {
  float cx, cy, ux, uy;
  gfAxis(P, idx, n, cx, cy, ux, uy);
  float sinMax = sinf(angleDeg * (float)M_PI / 180.0f);
  float best = 1e9f, second = 1e9f;
  int bestK = -1;
  const float sinDoor = sinf(fminf(angleDeg, GF_DOOR_ANGLE_DEG) * (float)M_PI / 180.0f);
  for (int k = 0; k < navSurfaces(nav); k++) {
    const NavGuide G = navSurface(nav, k);
    const bool door = navIsDoor(nav, k);
    float gx = G.bx - G.ax, gy = G.by - G.ay, L = sqrtf(gx * gx + gy * gy);
    gx /= L; gy /= L;
    float cr = ux * gy - uy * gx, dt = ux * gx + uy * gy;
    if (fabsf(cr) > (door ? sinDoor : sinMax)) continue;
    float d0 = G.nx * G.ax + G.ny * G.ay;
    if (G.nx * rx + G.ny * ry - d0 < 50.0f) continue;     // seen from behind
    float a = atan2f(cr, dt);                              // turn the line onto the guide (|a| < 90 deg)
    if (a > (float)M_PI / 2) a -= (float)M_PI;
    else if (a < -(float)M_PI / 2) a += (float)M_PI;
    float cs = cosf(a), sn = sinf(a);
    double s = 0;
    int along = 0;
    for (int i = 0; i < n; i++) {
      float px = P[idx[i]].x - rx, py = P[idx[i]].y - ry;
      float tx = cs * px - sn * py + rx, ty = sn * px + cs * py + ry;
      s += G.nx * tx + G.ny * ty - d0;
      float t = (tx - G.ax) * gx + (ty - G.ay) * gy;
      if (t > -GF_OVERLAP_MARGIN_MM && t < L + GF_OVERLAP_MARGIN_MM) along++;
    }
    float sOff = (float)(s / n), sd = fabsf(sOff);
    if (sd > (door ? fminf(gate, GF_DOOR_GATE_MM) : gate) || along < GF_OVERLAP_MIN * n) continue;
    if (sd < best) { second = best; best = sd; bestK = k; off = sOff; }
    else if (sd < second) second = sd;
  }
  if (bestK < 0) return -1;
  if (second - best < GF_AMBIGUOUS_MM) return -2;
  return bestK;
}

static bool gfSolve3(double A[3][3], const double b[3], double x[3]) {
  double M[3][4];
  for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) M[i][j] = A[i][j]; M[i][3] = b[i]; }
  for (int c = 0; c < 3; c++) {
    int p = c;
    for (int r = c + 1; r < 3; r++) if (fabs(M[r][c]) > fabs(M[p][c])) p = r;
    if (fabs(M[p][c]) < 1e-12) return false;
    if (p != c) for (int j = 0; j < 4; j++) { double t = M[c][j]; M[c][j] = M[p][j]; M[p][j] = t; }
    for (int r = 0; r < 3; r++) {
      if (r == c) continue;
      double f = M[r][c] / M[c][c];
      for (int j = c; j < 4; j++) M[r][j] -= f * M[c][j];
    }
  }
  for (int i = 0; i < 3; i++) x[i] = M[i][3] / M[i][i];
  return true;
}

// One sensor frame. (x, y, th) = pose at the time of the frame (homebase frame, mm, rad); zx/zy/zz = the
// valid points of the frame in the robot frame (x forward from the axle centre, y left, z above the floor),
// sensorX = sensor distance in front of the axle, rangeMm = farthest point to use (from the sensor).
static GfResult gfFrame(GuideFix& g, const NavGraph& nav, float x, float y, float th,
                        const float* zx, const float* zy, const float* zz, int n, float sensorX, float rangeMm) {
  GfResult res;
  memset(&res, 0, sizeof(res));
  g.st.frames++;
  if (g.havePose) g.driven += sqrtf((x - g.lastX) * (x - g.lastX) + (y - g.lastY) * (y - g.lastY));
  g.lastX = x; g.lastY = y; g.havePose = true;

  // drop old frames: farther back than the window, too many, or no room for this frame's points
  int keep = 0;
  for (int i = 0; i < n; i++) {
    float r = sqrtf((zx[i] - sensorX) * (zx[i] - sensorX) + zy[i] * zy[i]);
    if (zz[i] >= GF_Z_MIN_MM && zz[i] <= GF_Z_MAX_MM && r <= rangeMm) keep++;
  }
  if (keep > GF_MAX_PTS) keep = GF_MAX_PTS;
  int drop = 0;
  while (drop < g.nFr && (g.fr[drop].driven < g.driven - GF_WINDOW_MM || g.nFr - drop >= GF_MAX_FRAMES ||
                          g.nPts - (g.fr[drop].first + g.fr[drop].n) + keep > GF_MAX_PTS)) drop++;
  if (drop) {
    int shift = (drop < g.nFr) ? g.fr[drop].first : g.nPts;
    memmove(g.pts, g.pts + shift, (g.nPts - shift) * sizeof(NavPt));
    g.nPts -= shift;
    for (int i = drop; i < g.nFr; i++) { g.fr[i - drop] = g.fr[i]; g.fr[i - drop].first -= shift; }
    g.nFr -= drop;
  }
  // this frame
  float cs = cosf(th), sn = sinf(th);
  GfFrame& f = g.fr[g.nFr++];
  f.driven = g.driven; f.th = th; f.first = (uint16_t)g.nPts; f.n = 0;
  for (int i = 0; i < n && g.nPts < GF_MAX_PTS; i++) {
    float r = sqrtf((zx[i] - sensorX) * (zx[i] - sensorX) + zy[i] * zy[i]);
    if (zz[i] < GF_Z_MIN_MM || zz[i] > GF_Z_MAX_MM || r > rangeMm) continue;
    g.pts[g.nPts].x = x + cs * zx[i] - sn * zy[i];
    g.pts[g.nPts].y = y + sn * zx[i] + cs * zy[i];
    g.nPts++; f.n++;
  }

  if (g.st.frames % GF_UPDATE_EVERY != 0 || navSurfaces(nav) == 0) return res;
  g.st.updates++;
  if (g.nPts < GF_LINE_MIN_PTS) { g.st.fewPts++; return res; }

  uint16_t* lineIdx = g.wIdx;
  GfLine lines[GF_MAX_LINES];
  int nl = gfExtractLines(g, g.pts, g.nPts, lines, lineIdx);
  g.st.lines += nl;
  res.lines = nl;
  if (!nl) { g.st.noLine++; return res; }

  float grown = g.driven - g.uncAt;
  float gate = fminf(GF_GATE_MAX_MM, GF_GATE_MM + g.uncMm + GF_GATE_GROWTH * grown);
  float angle = fminf(GF_ANGLE_MAX_DEG, GF_MATCH_ANGLE_DEG + g.uncDeg + GF_ANGLE_GROWTH_DEG * grown);
  // how far the robot turned while the window was collected
  float turnLo = 0, turnHi = 0;
  for (int i = 0; i < g.nFr; i++) {
    float d = remainderf(g.fr[i].th - th, 2.0f * (float)M_PI);
    if (d < turnLo) turnLo = d;
    if (d > turnHi) turnHi = d;
  }
  const bool turning = (turnHi - turnLo) * 180.0f / (float)M_PI > GF_TURN_MAX_DEG;
  const bool seen = g.driven - g.headingAt < GF_HEADING_EVERY_MM;
  int guideOf[GF_MAX_LINES];
  float offOf[GF_MAX_LINES] = {0};
  bool noTurn[GF_MAX_LINES];                               // the line corrects the distance only (door, short, ...)
  int nm = 0;
  bool byDoor = true;                                      // matched to doors only
  bool withHeading = false;
  for (int l = 0; l < nl; l++) {
    int k = gfMatchLine(nav, g.pts, lineIdx + lines[l].first, lines[l].n, x, y, gate, angle, offOf[l]);
    guideOf[l] = k;
    noTurn[l] = true;
    if (k == -1) g.st.noGuide++;
    else if (k == -2) g.st.ambiguous++;
    else {
      nm++;
      const bool door = navIsDoor(nav, k);
      byDoor = byDoor && door;
      if (door) continue;
      if (lines[l].len < GF_HEADING_MIN_LEN_MM) g.st.headingShort++;
      else if (turning) g.st.headingTurning++;
      else if (seen) g.st.headingSeen++;
      else { noTurn[l] = false; withHeading = true; }
    }
  }
  if (!nm) return res;

  // least squares about the robot: per point n.(p + d + dth J (p - r)) = d0, every line weighs the same.
  // Unknowns: dx, dy (mm) and dth * 1000 (the lever arm in metres keeps the numbers alike).
  // A door, or a line that may not turn the pose (noTurn), says nothing about the heading (no lever arm,
  // the distance of the turned line).
  // The position is solved in a basis u (across), v = u turned by 90 deg. All surfaces (nearly) parallel: u is
  // their mean normal and v (along them) is held. Otherwise u, v = x, y.
  double ux = 1, uy = 0;
  bool parallel = gfParallel(nav, guideOf, nl, ux, uy);
  double H[3][3] = {{GF_PRIOR_XY, 0, 0}, {0, parallel ? GF_PRIOR_ALONG : GF_PRIOR_XY, 0}, {0, 0, GF_PRIOR_TH}};
  double b[3] = {0, 0, 0};
  for (int l = 0; l < nl; l++) {
    int k = guideOf[l];
    if (k < 0) continue;
    const NavGuide G = navSurface(nav, k);
    float d0 = G.nx * G.ax + G.ny * G.ay;
    const bool door = noTurn[l];
    double w = 1.0 / lines[l].n;
    for (int i = 0; i < lines[l].n; i++) {
      const NavPt& p = g.pts[lineIdx[lines[l].first + i]];
      double a[3] = {G.nx * ux + G.ny * uy, -G.nx * uy + G.ny * ux,
                     door ? 0.0 : (G.nx * -(p.y - y) + G.ny * (p.x - x)) / 1000.0};
      double e = door ? -offOf[l] : -(G.nx * p.x + G.ny * p.y - d0);
      for (int r = 0; r < 3; r++) { b[r] += w * a[r] * e; for (int c = 0; c < 3; c++) H[r][c] += w * a[r] * a[c]; }
    }
  }
  double q[3];
  if (!gfSolve3(H, b, q)) { g.st.badFit++; return res; }
  { double qu = q[0], qv = q[1]; q[0] = qu * ux - qv * uy; q[1] = qu * uy + qv * ux; }   // back to x, y
  // residual of every matched line after the fit
  for (int l = 0; l < nl; l++) {
    int k = guideOf[l];
    if (k < 0) continue;
    const NavGuide G = navSurface(nav, k);
    float d0 = G.nx * G.ax + G.ny * G.ay;
    const bool door = noTurn[l];
    double e2 = 0;
    for (int i = 0; i < lines[l].n; i++) {
      const NavPt& p = g.pts[lineIdx[lines[l].first + i]];
      double a2 = door ? 0.0 : (G.nx * -(p.y - y) + G.ny * (p.x - x)) / 1000.0;
      double r = (door ? offOf[l] : G.nx * p.x + G.ny * p.y - d0) + G.nx * q[0] + G.ny * q[1] + a2 * q[2];
      e2 += r * r;
    }
    if (sqrt(e2 / lines[l].n) > GF_FIT_MAX_RMS_MM) { g.st.badFit++; return res; }
  }

  // apply a part: small steps while tracking, larger ones only as far as the gate was opened by driving blind
  double full[3] = {q[0], q[1], q[2] / 1000.0};
  double dx = GF_GAIN * full[0], dy = GF_GAIN * full[1], dth = GF_GAIN * full[2];
  double stepMm = fmax(GF_MAX_STEP_MM, (gate - GF_GATE_MM) / 2);
  double stepTh = fmax(GF_MAX_STEP_DEG, (angle - GF_MATCH_ANGLE_DEG) / 2) * M_PI / 180.0;
  double t = sqrt(dx * dx + dy * dy);
  if (t > stepMm) { dx *= stepMm / t; dy *= stepMm / t; }
  if (dth > stepTh) dth = stepTh;
  if (dth < -stepTh) dth = -stepTh;

  // move the window points (and the shown hits) with the pose: rotation about the robot, then the shift
  float c2 = cosf((float)dth), s2 = sinf((float)dth);
  for (int i = 0; i < g.nPts; i++) {
    float px = g.pts[i].x - x, py = g.pts[i].y - y;
    g.pts[i].x = x + c2 * px - s2 * py + (float)dx;
    g.pts[i].y = y + s2 * px + c2 * py + (float)dy;
  }
  for (int i = 0; i < g.nFr; i++) g.fr[i].th += (float)dth;   // the turn of the window is the robot's own
  for (int l = 0; l < nl; l++) {
    if (guideOf[l] < 0) continue;
    for (int i = 0; i < lines[l].n; i += 2) {
      g.hits[g.hitHead] = g.pts[lineIdx[lines[l].first + i]];
      g.hitHead = (g.hitHead + 1) % GF_MAX_HITS;
      if (g.nHits < GF_MAX_HITS) g.nHits++;
    }
  }
  g.hitVer++;

  res.applied = true;
  res.dx = (float)dx; res.dy = (float)dy; res.dth = (float)dth;
  res.blindMm = gfBlind(g);
  res.matched = nm;
  g.st.applied++;
  g.st.matched += nm;
  g.lastMatch = g.driven;
  if (withHeading) { g.headingAt = g.driven; g.st.headingApplied++; }
  for (int l = 0, i = 0; l < nl; l++) if (guideOf[l] >= 0) { res.guide[i] = guideOf[l]; res.off[i++] = offOf[l]; }
  // what was not applied may still be there: keep the gate open for it
  // (a door ahead corrects only along the way: then the gate stays as it is for the walls beside the robot)
  if (!byDoor) {
    g.uncMm = 2.0f * (float)sqrt((full[0] - dx) * (full[0] - dx) + (full[1] - dy) * (full[1] - dy));
    g.uncDeg = 2.0f * (float)(fabs(full[2] - dth) * 180.0 / M_PI);
    g.uncAt = g.driven;
  }
  g.lastX += (float)dx; g.lastY += (float)dy;              // the jump is no driving
  return res;
}
