// nav_map.h - navigation graph from the floor-plan editor (floorplan/nav_editor.py) for the ESP32.
//
// The editor exports two files (see floorplan/README.md, "Navigation editor"):
//   nav.txt   homebase, named locations (nodes), drivable paths (edges) and guide surfaces (walls for
//             the pose correction while driving, see guide_fix.h) in the HOMEBASE frame:
//             x = direction the robot faces on the homebase, y = to its left, millimetres.
//             This is the frame of the firmware's odometry pose, so no transformation is needed.
//   grid.bin  optional coarse drivable grid (1 bit per cell) in the MAP frame; MAPPOSE in nav.txt
//             gives the homebase pose in that frame.
//
// Usage on the robot:
//   NavGraph g; navInit(g);
//   File f = LittleFS.open("/nav.txt"); while (f.available()) { String s = f.readStringUntil('\n');
//                                                               if (!navParseLine(g, s.c_str())) break; }
//   if (!navFinish(g)) -> g.error / g.errorLine
//   int n = navRoute(g, navFindNode(g, "home"), navFindNode(g, "Kitchen"), pts, MAX_POINTS, 50.0f, &len);
//   -> pts[0..n-1] is a breadcrumb chain (50 mm spacing) for the existing pure-pursuit follower.
//   navRouteFromPose() does the same for a robot standing anywhere near a path (this is what the firmware uses).
//
// No dynamic memory, no Arduino dependency (also builds on the host: see navtest.cpp).
// RAM: about 10 KB for the graph with the limits in nav_limits.h.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <ctype.h>

#include "nav_limits.h"
#define NAV_FORMAT_VERSION 3      // versions 1 (no guide surfaces) and 2 (no doors) are read as well
#define NAV_DOOR_LEAF_MM   50.0f  // thickness of a door leaf
static_assert(NAV_MAX_NODES <= 127 && NAV_MAX_EDGES <= 127, "node and edge ids are stored in (u)int8_t");
static_assert(NAV_MAX_VERTS <= 65535, "vertex indices are uint16_t");

struct NavPt   { float x, y; };                                  // mm
struct NavNode { char name[NAV_MAX_NAME_BYTES + 1]; float x, y, th; bool hasTh; };   // mm, mm, rad (homebase frame)
struct NavEdge { uint8_t a, b; uint16_t first, n; float len; };  // vertices verts[first .. first+n-1], a -> b
// Guide surface: the visible face of a wall from (ax, ay) to (bx, by), unit normal (nx, ny) pointing into the room
struct NavGuide { float ax, ay, bx, by, nx, ny; };                // mm, mm, mm, mm, unit
// Door: the closed leaf from (ax, ay) to (bx, by), its face on the side the door swings to; unit normal (nx, ny)
// to that side. stop = distance from the door at which the robot waits while the door is closed (0 = no own distance).
struct NavDoor  { float ax, ay, bx, by, nx, ny, stop; };          // mm, mm, mm, mm, unit, mm

struct NavGraph {
  NavNode  nodes[NAV_MAX_NODES];
  NavEdge  edges[NAV_MAX_EDGES];
  NavPt    verts[NAV_MAX_VERTS];
  NavGuide guides[NAV_MAX_GUIDES];
  NavDoor  doors[NAV_MAX_DOORS];
  uint8_t  nNodes, nEdges, nGuides, nDoors;
  uint8_t  version;                // of the file (NAV line)
  uint16_t nVerts;
  float    mapX, mapY, mapTh;      // homebase pose in the map frame (mm, mm, rad)
  bool     hasGrid;                // nav.txt refers to grid.bin
  // parser state
  bool     started, ended;
  int      vertsLeft;              // vertices still expected for the current edge
  int      line;
  int      errorLine;
  const char* error;
};

static inline void navInit(NavGraph& g) {
  memset(&g, 0, sizeof(g));
}

static inline bool navFail(NavGraph& g, const char* why) {
  if (!g.error) { g.error = why; g.errorLine = g.line; }
  return false;
}

// All faces the position can be corrected against: the guide surfaces, then both faces of every (closed) door
static inline int navSurfaces(const NavGraph& g) { return g.nGuides + 2 * g.nDoors; }
static inline bool navIsDoor(const NavGraph& g, int k) { return k >= g.nGuides; }
static inline NavGuide navSurface(const NavGraph& g, int k) {
  if (k < g.nGuides) return g.guides[k];
  const NavDoor& d = g.doors[(k - g.nGuides) / 2];
  if ((k - g.nGuides) % 2 == 0) return {d.ax, d.ay, d.bx, d.by, d.nx, d.ny};
  const float t = NAV_DOOR_LEAF_MM;                        // the other face, one leaf behind
  return {d.ax - t * d.nx, d.ay - t * d.ny, d.bx - t * d.nx, d.by - t * d.ny, -d.nx, -d.ny};
}

// Checks a face from (ax, ay) to (bx, by); on success (nx, ny) is the exact unit normal on the side it pointed to
static const char* navFaceNormal(float ax, float ay, float bx, float by, float& nx, float& ny) {
  float ux = bx - ax, uy = by - ay, L = sqrtf(ux * ux + uy * uy), nl = sqrtf(nx * nx + ny * ny);
  if (!(L >= 100.0f)) return "guide_too_short";
  ux /= L; uy /= L;
  if (!(nl >= 0.5f && nl <= 1.5f) || fabsf(ux * nx + uy * ny) > 0.2f * nl) return "bad_guide_normal";
  float px = -uy, py = ux;
  if (px * nx + py * ny < 0) { px = -px; py = -py; }
  nx = px; ny = py;
  return nullptr;
}

// Feed nav.txt one line at a time (with or without the line end). Returns false on the first error.
static bool navParseLine(NavGraph& g, const char* raw) {
  g.line++;
  if (g.error) return false;
  char buf[200];
  size_t n = strlen(raw);
  while (n && (raw[n - 1] == '\n' || raw[n - 1] == '\r' || raw[n - 1] == ' ')) n--;
  const char* t = raw;
  while (*t == ' ' || *t == '\t') t++;
  if (*t == '#') return true;                              // comments may be of any length
  if (n >= sizeof(buf)) return navFail(g, "line_too_long");
  memcpy(buf, raw, n); buf[n] = 0;
  char* s = buf;
  while (*s == ' ' || *s == '\t') s++;
  if (!*s || *s == '#') return true;
  if (g.ended) return true;                                // ignore anything after END

  if (g.vertsLeft > 0) {
    float x, y;
    if (sscanf(s, "V %f %f", &x, &y) != 2) return navFail(g, "vertex_expected");
    if (g.nVerts >= NAV_MAX_VERTS) return navFail(g, "too_many_vertices");
    g.verts[g.nVerts++] = {x, y};
    if (--g.vertsLeft == 0) {                              // edge complete: length, end points
      NavEdge& e = g.edges[g.nEdges - 1];
      float L = 0;
      for (int i = 1; i < e.n; i++) {
        const NavPt& p = g.verts[e.first + i - 1]; const NavPt& q = g.verts[e.first + i];
        L += sqrtf((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y));
      }
      e.len = L;
    }
    return true;
  }

  if (!strncmp(s, "NAV ", 4)) {
    int v = atoi(s + 4);
    if (v < 1 || v > NAV_FORMAT_VERSION) return navFail(g, "unsupported_version");
    g.version = (uint8_t)v;
    g.started = true;
    return true;
  }
  if (!g.started) return navFail(g, "missing_NAV_header");

  if (!strncmp(s, "MAPPOSE ", 8)) {
    float x, y, th;
    if (sscanf(s + 8, "%f %f %f", &x, &y, &th) != 3) return navFail(g, "bad_MAPPOSE");
    g.mapX = x; g.mapY = y; g.mapTh = th * (float)M_PI / 180.0f;
    return true;
  }
  if (!strncmp(s, "NODE ", 5)) {
    int id, used = 0; float x, y; char th[16];
    if (sscanf(s + 5, "%d %f %f %15s %n", &id, &x, &y, th, &used) < 4 || used == 0) return navFail(g, "bad_NODE");
    if (id != g.nNodes) return navFail(g, "node_ids_not_sequential");
    if (g.nNodes >= NAV_MAX_NODES) return navFail(g, "too_many_nodes");
    const char* name = s + 5 + used;
    if (!*name || strlen(name) > NAV_MAX_NAME_BYTES) return navFail(g, "bad_node_name");
    NavNode& nd = g.nodes[g.nNodes++];
    strcpy(nd.name, name);
    nd.x = x; nd.y = y;
    nd.hasTh = strcmp(th, "-") != 0;
    nd.th = nd.hasTh ? (float)atof(th) * (float)M_PI / 180.0f : 0.0f;
    return true;
  }
  if (!strncmp(s, "EDGE ", 5)) {
    int id, a, b, nv;
    if (sscanf(s + 5, "%d %d %d %d", &id, &a, &b, &nv) != 4) return navFail(g, "bad_EDGE");
    if (g.nEdges >= NAV_MAX_EDGES) return navFail(g, "too_many_edges");
    if (a < 0 || b < 0 || a >= g.nNodes || b >= g.nNodes || a == b) return navFail(g, "edge_node_unknown");
    if (nv < 2) return navFail(g, "edge_needs_two_vertices");
    if (g.nVerts + nv > NAV_MAX_VERTS) return navFail(g, "too_many_vertices");
    NavEdge& e = g.edges[g.nEdges++];
    e.a = (uint8_t)a; e.b = (uint8_t)b; e.first = g.nVerts; e.n = (uint16_t)nv; e.len = 0;
    g.vertsLeft = nv;
    return true;
  }
  if (!strncmp(s, "GUIDE ", 6)) {
    float ax, ay, bx, by, nx, ny;
    if (g.version < 2) return navFail(g, "unknown_keyword");
    if (sscanf(s + 6, "%f %f %f %f %f %f", &ax, &ay, &bx, &by, &nx, &ny) != 6) return navFail(g, "bad_GUIDE");
    if (g.nGuides >= NAV_MAX_GUIDES) return navFail(g, "too_many_guides");
    if (const char* why = navFaceNormal(ax, ay, bx, by, nx, ny)) return navFail(g, why);
    g.guides[g.nGuides++] = {ax, ay, bx, by, nx, ny};
    return true;
  }
  if (!strncmp(s, "DOOR ", 5)) {                           // opener|name|room|room follow: only the hub needs them
    float ax, ay, bx, by, nx, ny, stop;
    if (g.version < 3) return navFail(g, "unknown_keyword");
    if (sscanf(s + 5, "%f %f %f %f %f %f %f", &ax, &ay, &bx, &by, &nx, &ny, &stop) != 7) return navFail(g, "bad_DOOR");
    if (g.nDoors >= NAV_MAX_DOORS) return navFail(g, "too_many_doors");
    if (navFaceNormal(ax, ay, bx, by, nx, ny)) return navFail(g, "bad_door_geometry");
    if (!(stop >= 0.0f && stop <= 2000.0f)) return navFail(g, "bad_door_stop");
    g.doors[g.nDoors++] = {ax, ay, bx, by, nx, ny, stop};
    return true;
  }
  if (!strncmp(s, "GRID", 4)) { g.hasGrid = true; return true; }
  if (!strcmp(s, "END")) { g.ended = true; return true; }
  return navFail(g, "unknown_keyword");
}

// Call after the last line. False if the file was incomplete or invalid.
static bool navFinish(NavGraph& g) {
  if (g.error) return false;
  if (!g.started) return navFail(g, "empty_file");
  if (g.vertsLeft) return navFail(g, "edge_incomplete");
  if (!g.ended) return navFail(g, "missing_END");
  if (g.nNodes == 0 || strcmp(g.nodes[0].name, "home") != 0) return navFail(g, "node0_must_be_home");
  return true;
}

// Node index by name (case-insensitive) or by number ("3"); -1 if unknown.
static int navFindNode(const NavGraph& g, const char* name) {
  for (int i = 0; i < g.nNodes; i++) {
    const char* a = g.nodes[i].name; const char* b = name;
    while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) { a++; b++; }
    if (!*a && !*b) return i;
  }
  char* end;
  long v = strtol(name, &end, 10);
  if (*name && !*end && v >= 0 && v < g.nNodes) return (int)v;
  return -1;
}

// Node nearest to (x, y) in the homebase frame, and its distance (mm).
[[maybe_unused]] static int navNearestNode(const NavGraph& g, float x, float y, float* dist) {
  int best = -1; float bd = 1e30f;
  for (int i = 0; i < g.nNodes; i++) {
    float d = hypotf(g.nodes[i].x - x, g.nodes[i].y - y);
    if (d < bd) { bd = d; best = i; }
  }
  if (dist) *dist = bd;
  return best;
}

// Shortest route from node `from` to node `to` over the edges (Dijkstra), written as a breadcrumb chain
// with `spacing` mm between points (first = start node, last = goal node exactly).
// Returns the number of points, or: -1 unknown node, -2 no route, -3 does not fit into maxOut.
// lenOut (optional) = route length in mm.  Route as node list: navRouteNodes().
static int navRouteNodes(const NavGraph& g, int from, int to, uint8_t* nodesOut, int8_t* edgesOut,
                         int8_t* dirOut, int maxN) {
  if (from < 0 || to < 0 || from >= g.nNodes || to >= g.nNodes) return -1;
  float dist[NAV_MAX_NODES]; int8_t prevE[NAV_MAX_NODES]; bool done[NAV_MAX_NODES];
  for (int i = 0; i < g.nNodes; i++) { dist[i] = 1e30f; prevE[i] = -1; done[i] = false; }
  dist[from] = 0;
  for (;;) {
    int u = -1;
    for (int i = 0; i < g.nNodes; i++) if (!done[i] && dist[i] < 1e29f && (u < 0 || dist[i] < dist[u])) u = i;
    if (u < 0 || u == to) break;
    done[u] = true;
    for (int k = 0; k < g.nEdges; k++) {
      const NavEdge& e = g.edges[k];
      int v = (e.a == u) ? e.b : (e.b == u) ? e.a : -1;
      if (v < 0 || done[v]) continue;
      if (dist[u] + e.len < dist[v]) { dist[v] = dist[u] + e.len; prevE[v] = (int8_t)k; }
    }
  }
  if (dist[to] > 1e29f) return -2;
  // walk back
  int cnt = 0, v = to;
  uint8_t tmpN[NAV_MAX_NODES + 1]; int8_t tmpE[NAV_MAX_NODES]; int8_t tmpD[NAV_MAX_NODES];
  tmpN[cnt] = (uint8_t)v;
  while (v != from) {
    const NavEdge& e = g.edges[prevE[v]];
    int u = (e.a == v) ? e.b : e.a;
    tmpE[cnt] = prevE[v]; tmpD[cnt] = (e.a == u) ? 1 : -1;     // +1: drive the edge a -> b
    v = u; cnt++;
    tmpN[cnt] = (uint8_t)v;
  }
  if (cnt + 1 > maxN) return -3;
  for (int i = 0; i <= cnt; i++) nodesOut[i] = tmpN[cnt - i];
  for (int i = 0; i < cnt; i++) { if (edgesOut) edgesOut[i] = tmpE[cnt - 1 - i]; if (dirOut) dirOut[i] = tmpD[cnt - 1 - i]; }
  return cnt + 1;                                                 // number of nodes on the route
}

// Breadcrumb writer: joins straight pieces into one chain with `spacing` mm between the points.
struct NavCrumbs { NavPt* out; int n, maxOut; float spacing, carry, total; NavPt last; bool full; };

static inline void navCrumbStart(NavCrumbs& c, NavPt* out, int maxOut, float spacing, NavPt first) {
  c.out = out; c.n = 0; c.maxOut = maxOut; c.spacing = spacing; c.carry = 0; c.total = 0; c.last = first;
  c.full = maxOut < 1;
  if (!c.full) c.out[c.n++] = first;
}

static inline void navCrumbLine(NavCrumbs& c, NavPt p, NavPt q) {
  float L = hypotf(q.x - p.x, q.y - p.y);
  if (L < 1e-3f || c.full) return;
  float t = c.spacing - c.carry;                                   // distance along this piece to the next point
  while (t < L - 1e-3f) {
    if (c.n >= c.maxOut) { c.full = true; return; }
    c.out[c.n++] = {p.x + (q.x - p.x) * t / L, p.y + (q.y - p.y) * t / L};
    t += c.spacing;
  }
  c.carry = L - (t - c.spacing);
  c.total += L;
  c.last = q;
}

// End exactly on the last point (the last step may be shorter than `spacing`); a breadcrumb within 1 mm
// of it is moved onto it instead of adding a near-duplicate. Returns the number of points or -3.
static inline int navCrumbEnd(NavCrumbs& c) {
  if (c.full) return -3;
  if (hypotf(c.out[c.n - 1].x - c.last.x, c.out[c.n - 1].y - c.last.y) > 1.0f) {
    if (c.n >= c.maxOut) return -3;
    c.out[c.n++] = c.last;
  } else if (c.n > 1) {
    c.out[c.n - 1] = c.last;
  }
  return c.n;
}

// Edges of a node route, appended to the chain
static inline void navCrumbEdges(NavCrumbs& c, const NavGraph& g, const int8_t* edges, const int8_t* dirs, int nEdges) {
  for (int k = 0; k < nEdges; k++) {
    const NavEdge& e = g.edges[edges[k]];
    for (int i = 1; i < e.n; i++) {
      int ia = dirs[k] > 0 ? e.first + i - 1 : e.first + e.n - i;
      int ib = dirs[k] > 0 ? e.first + i     : e.first + e.n - i - 1;
      navCrumbLine(c, g.verts[ia], g.verts[ib]);
    }
  }
}

[[maybe_unused]] static int navRoute(const NavGraph& g, int from, int to, NavPt* out, int maxOut, float spacing, float* lenOut) {
  uint8_t nodes[NAV_MAX_NODES + 1]; int8_t edges[NAV_MAX_NODES]; int8_t dirs[NAV_MAX_NODES];
  int nn = navRouteNodes(g, from, to, nodes, edges, dirs, NAV_MAX_NODES + 1);
  if (nn < 0) return nn;
  NavCrumbs c;
  navCrumbStart(c, out, maxOut, spacing, {g.nodes[from].x, g.nodes[from].y});
  navCrumbEdges(c, g, edges, dirs, nn - 1);
  int n = navCrumbEnd(c);
  if (n > 0 && lenOut) *lenOut = c.total;
  return n;
}

// Length of the shortest route between two nodes in mm, negative if there is none.
static float navRouteLength(const NavGraph& g, int from, int to) {
  uint8_t nodes[NAV_MAX_NODES + 1]; int8_t edges[NAV_MAX_NODES];
  int nn = navRouteNodes(g, from, to, nodes, edges, nullptr, NAV_MAX_NODES + 1);
  if (nn < 0) return -1.0f;
  float L = 0;
  for (int k = 0; k < nn - 1; k++) L += g.edges[edges[k]].len;
  return L;
}

// Point of the paths nearest to (x, y): edge, segment (index of its first vertex within the edge) and the
// point itself. Returns the distance in mm, or a negative value if the graph has no paths.
static float navNearestOnPaths(const NavGraph& g, float x, float y, int* edgeOut, int* segOut, NavPt* ptOut) {
  float best = -1.0f;
  for (int k = 0; k < g.nEdges; k++) {
    const NavEdge& e = g.edges[k];
    for (int i = 0; i + 1 < e.n; i++) {
      NavPt p = g.verts[e.first + i], q = g.verts[e.first + i + 1];
      float dx = q.x - p.x, dy = q.y - p.y, l2 = dx * dx + dy * dy;
      float t = l2 > 1e-6f ? ((x - p.x) * dx + (y - p.y) * dy) / l2 : 0.0f;
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      NavPt c = {p.x + t * dx, p.y + t * dy};
      float d = hypotf(x - c.x, y - c.y);
      if (best < 0 || d < best) { best = d; if (edgeOut) *edgeOut = k; if (segOut) *segOut = i; if (ptOut) *ptOut = c; }
    }
  }
  return best;
}

// Route for a robot standing at (x, y) anywhere near the paths (for example after it was stopped on the
// way): from the nearest point of the paths along that path to whichever end gives the shorter way, then
// over the graph to node `to`. The chain starts at the nearest path point, not at (x, y).
// maxSnap: largest allowed distance between the robot and the paths (mm).
// Returns the number of points, or: -1 unknown node, -2 no route, -3 does not fit, -4 too far from the paths.
// startDist (optional) = distance from (x, y) to the first point.
static int navRouteFromPose(const NavGraph& g, float x, float y, int to, NavPt* out, int maxOut, float spacing,
                            float maxSnap, float* lenOut, float* startDist) {
  if (to < 0 || to >= g.nNodes) return -1;
  int ek = -1, seg = 0; NavPt c = {0, 0};
  float d = navNearestOnPaths(g, x, y, &ek, &seg, &c);
  if (d < 0) {                                                     // no paths at all: only "already there" works
    if (hypotf(g.nodes[to].x - x, g.nodes[to].y - y) > maxSnap) return -2;
    if (maxOut < 1) return -3;
    out[0] = {g.nodes[to].x, g.nodes[to].y};
    if (lenOut) *lenOut = 0;
    if (startDist) *startDist = hypotf(out[0].x - x, out[0].y - y);
    return 1;
  }
  if (d > maxSnap) return -4;
  const NavEdge& e = g.edges[ek];
  // distance along the edge from the nearest point to its two ends
  float toA = hypotf(c.x - g.verts[e.first + seg].x, c.y - g.verts[e.first + seg].y), toB = 0;
  for (int i = 0; i < seg; i++)
    toA += hypotf(g.verts[e.first + i + 1].x - g.verts[e.first + i].x, g.verts[e.first + i + 1].y - g.verts[e.first + i].y);
  toB = e.len - toA; if (toB < 0) toB = 0;
  float la = navRouteLength(g, e.a, to), lb = navRouteLength(g, e.b, to);
  if (la < 0 && lb < 0) return -2;
  bool viaA = lb < 0 || (la >= 0 && toA + la <= toB + lb);
  NavCrumbs cr;
  navCrumbStart(cr, out, maxOut, spacing, c);
  if (viaA) {                                                      // back along the edge to its first vertex
    navCrumbLine(cr, c, g.verts[e.first + seg]);
    for (int i = seg; i > 0; i--) navCrumbLine(cr, g.verts[e.first + i], g.verts[e.first + i - 1]);
  } else {
    navCrumbLine(cr, c, g.verts[e.first + seg + 1]);
    for (int i = seg + 1; i + 1 < e.n; i++) navCrumbLine(cr, g.verts[e.first + i], g.verts[e.first + i + 1]);
  }
  uint8_t nodes[NAV_MAX_NODES + 1]; int8_t edges[NAV_MAX_NODES]; int8_t dirs[NAV_MAX_NODES];
  int nn = navRouteNodes(g, viaA ? e.a : e.b, to, nodes, edges, dirs, NAV_MAX_NODES + 1);
  if (nn < 0) return nn;
  navCrumbEdges(cr, g, edges, dirs, nn - 1);
  int n = navCrumbEnd(cr);
  if (n > 0) { if (lenOut) *lenOut = cr.total; if (startDist) *startDist = hypotf(c.x - x, c.y - y); }
  return n;
}

// First door the route leads through, from point idx on in direction dir (+1/-1), within `look` mm along the route.
// Returns the door or -1; *dist = straight distance from (x, y) to the place where the route crosses the door.
static int navDoorAhead(const NavGraph& g, const NavPt* route, int n, int idx, int dir, float x, float y,
                        float look, NavPt* cross, float* dist) {
  if (!g.nDoors) return -1;
  const float side = 100.0f;                               // the route may pass this far beside the leaf's ends
  float s = 0;
  for (int i = idx; i >= 0 && i < n && i + dir >= 0 && i + dir < n && s <= look; i += dir) {
    const NavPt& p = route[i]; const NavPt& q = route[i + dir];
    for (int k = 0; k < g.nDoors; k++) {
      const NavDoor& d = g.doors[k];
      float a = d.nx * (p.x - d.ax) + d.ny * (p.y - d.ay), b = d.nx * (q.x - d.ax) + d.ny * (q.y - d.ay);
      if ((a > 0) == (b > 0)) continue;                    // both points on the same side
      float f = a / (a - b), cx = p.x + f * (q.x - p.x), cy = p.y + f * (q.y - p.y);
      float lx = d.bx - d.ax, ly = d.by - d.ay, L = hypotf(lx, ly);
      float t = ((cx - d.ax) * lx + (cy - d.ay) * ly) / L;
      if (t < -side || t > L + side) continue;
      if (cross) *cross = {cx, cy};
      if (dist) *dist = hypotf(cx - x, cy - y);
      return k;
    }
    s += hypotf(q.x - p.x, q.y - p.y);
  }
  return -1;
}

// ---- optional coarse grid (grid.bin) -----------------------------------------------------------------
// Header, 16 bytes little endian: "NAVG", u16 version, u16 width, u16 height, u16 cell mm, u32 reserved,
// then height rows of ceil(width/8) bytes, row 0 = bottom (map y = 0), bit 0 = leftmost cell.
struct NavGrid { uint16_t w, h, cellMm, rowBytes; const uint8_t* bits; };

[[maybe_unused]] static bool navGridInit(NavGrid& gr, const uint8_t* data, size_t n) {
  if (n < 16 || memcmp(data, "NAVG", 4) != 0) return false;
  uint16_t ver = data[4] | (data[5] << 8);
  gr.w = data[6] | (data[7] << 8); gr.h = data[8] | (data[9] << 8); gr.cellMm = data[10] | (data[11] << 8);
  gr.rowBytes = (uint16_t)((gr.w + 7) / 8);
  if (ver != 1 || !gr.cellMm || n < 16 + (size_t)gr.rowBytes * gr.h) return false;
  gr.bits = data + 16;
  return true;
}

// Homebase frame (odometry, mm) -> map frame (mm)
static inline void navHomeToMap(const NavGraph& g, float x, float y, float* mx, float* my) {
  float c = cosf(g.mapTh), s = sinf(g.mapTh);
  *mx = g.mapX + c * x - s * y;
  *my = g.mapY + s * x + c * y;
}

// true if the robot centre may be at (x, y) in the homebase frame according to the grid
[[maybe_unused]] static bool navGridFree(const NavGrid& gr, const NavGraph& g, float x, float y) {
  float mx, my; navHomeToMap(g, x, y, &mx, &my);
  if (mx < 0 || my < 0) return false;
  int c = (int)(mx / gr.cellMm), r = (int)(my / gr.cellMm);
  if (c >= gr.w || r >= gr.h) return false;
  return (gr.bits[(size_t)r * gr.rowBytes + (c >> 3)] >> (c & 7)) & 1;
}
