// nav_map.h - navigation graph from the floor-plan editor (floorplan/nav_editor.py) for the ESP32.
//
// The editor exports two files (see floorplan/README.md, "Navigation editor"):
//   nav.txt   homebase, named locations (nodes) and drivable paths (edges) in the HOMEBASE frame:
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
//
// No dynamic memory, no Arduino dependency (also builds on the host: see navtest.cpp).
// RAM: about 5 KB for the graph with the default limits.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <ctype.h>

#ifndef NAV_MAX_NODES
#define NAV_MAX_NODES 32          // home included
#endif
#ifndef NAV_MAX_EDGES
#define NAV_MAX_EDGES 50
#endif
#ifndef NAV_MAX_VERTS
#define NAV_MAX_VERTS 1024        // polyline vertices of all edges together
#endif
#define NAV_FORMAT_VERSION 1
static_assert(NAV_MAX_NODES <= 127 && NAV_MAX_EDGES <= 127, "node and edge ids are stored in (u)int8_t");
static_assert(NAV_MAX_VERTS <= 65535, "vertex indices are uint16_t");

struct NavPt   { float x, y; };                                  // mm
struct NavNode { char name[16]; float x, y, th; bool hasTh; };   // mm, mm, rad (homebase frame)
struct NavEdge { uint8_t a, b; uint16_t first, n; float len; };  // vertices verts[first .. first+n-1], a -> b

struct NavGraph {
  NavNode  nodes[NAV_MAX_NODES];
  NavEdge  edges[NAV_MAX_EDGES];
  NavPt    verts[NAV_MAX_VERTS];
  uint8_t  nNodes, nEdges;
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

// Feed nav.txt one line at a time (with or without the line end). Returns false on the first error.
static bool navParseLine(NavGraph& g, const char* raw) {
  g.line++;
  if (g.error) return false;
  char buf[96];
  size_t n = strlen(raw);
  while (n && (raw[n - 1] == '\n' || raw[n - 1] == '\r' || raw[n - 1] == ' ')) n--;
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
    if (atoi(s + 4) != NAV_FORMAT_VERSION) return navFail(g, "unsupported_version");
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
    if (!*name || strlen(name) > 15) return navFail(g, "bad_node_name");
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

static int navRoute(const NavGraph& g, int from, int to, NavPt* out, int maxOut, float spacing, float* lenOut) {
  uint8_t nodes[NAV_MAX_NODES + 1]; int8_t edges[NAV_MAX_NODES]; int8_t dirs[NAV_MAX_NODES];
  int nn = navRouteNodes(g, from, to, nodes, edges, dirs, NAV_MAX_NODES + 1);
  if (nn < 0) return nn;
  int n = 0; float total = 0, carry = 0;                          // carry: distance since the last breadcrumb
  if (maxOut < 1) return -3;
  out[n++] = {g.nodes[from].x, g.nodes[from].y};
  NavPt last = out[0];
  for (int k = 0; k < nn - 1; k++) {
    const NavEdge& e = g.edges[edges[k]];
    for (int i = 1; i < e.n; i++) {
      int ia = dirs[k] > 0 ? e.first + i - 1 : e.first + e.n - i;
      int ib = dirs[k] > 0 ? e.first + i     : e.first + e.n - i - 1;
      NavPt p = g.verts[ia], q = g.verts[ib];
      float L = hypotf(q.x - p.x, q.y - p.y);
      if (L < 1e-3f) continue;
      float t = spacing - carry;                                   // distance along this segment to the next point
      while (t < L - 1e-3f) {
        if (n >= maxOut) return -3;
        out[n++] = {p.x + (q.x - p.x) * t / L, p.y + (q.y - p.y) * t / L};
        t += spacing;
      }
      carry = L - (t - spacing);
      total += L;
      last = q;
    }
  }
  // end exactly on the goal (the last step may be shorter than `spacing`); a breadcrumb within 1 mm of the
  // goal is moved onto it instead of adding a near-duplicate
  if (hypotf(out[n - 1].x - last.x, out[n - 1].y - last.y) > 1.0f) {
    if (n >= maxOut) return -3;
    out[n++] = last;
  } else if (n > 1) {
    out[n - 1] = last;
  }
  if (lenOut) *lenOut = total;
  return n;
}

// ---- optional coarse grid (grid.bin) -----------------------------------------------------------------
// Header, 16 bytes little endian: "NAVG", u16 version, u16 width, u16 height, u16 cell mm, u32 reserved,
// then height rows of ceil(width/8) bytes, row 0 = bottom (map y = 0), bit 0 = leftmost cell.
struct NavGrid { uint16_t w, h, cellMm, rowBytes; const uint8_t* bits; };

static bool navGridInit(NavGrid& gr, const uint8_t* data, size_t n) {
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
static bool navGridFree(const NavGrid& gr, const NavGraph& g, float x, float y) {
  float mx, my; navHomeToMap(g, x, y, &mx, &my);
  if (mx < 0 || my < 0) return false;
  int c = (int)(mx / gr.cellMm), r = (int)(my / gr.cellMm);
  if (c >= gr.w || r >= gr.h) return false;
  return (gr.bits[(size_t)r * gr.rowBytes + (c >> 3)] >> (c & 7)) & 1;
}
