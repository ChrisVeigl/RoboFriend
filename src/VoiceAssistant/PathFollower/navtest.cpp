// Host test of src/nav_map.h with files exported by floorplan/nav_editor.py.
// Build and run from the project folder:
//   g++ -std=gnu++17 -O1 -Wall -I src navtest.cpp -o navtest && ./navtest floorplan/nav [expect.txt]
// expect.txt (optional, written by the test script): lines "<from> <to> <length_mm>" with node numbers.
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include "nav_map.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static std::vector<uint8_t> readFile(const std::string& fn) {
  std::vector<uint8_t> d; FILE* f = fopen(fn.c_str(), "rb");
  if (!f) return d;
  uint8_t buf[4096]; size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0) d.insert(d.end(), buf, buf + n);
  fclose(f);
  return d;
}

static bool loadNav(NavGraph& g, const std::string& fn) {
  navInit(g);
  FILE* f = fopen(fn.c_str(), "r");
  if (!f) { printf("cannot open %s\n", fn.c_str()); return false; }
  char line[256];
  while (fgets(line, sizeof line, f)) if (!navParseLine(g, line)) break;
  fclose(f);
  return navFinish(g);
}

static bool parseText(NavGraph& g, const char* text) {
  navInit(g);
  std::string s(text); size_t a = 0;
  while (a < s.size()) {
    size_t b = s.find('\n', a); if (b == std::string::npos) b = s.size();
    if (!navParseLine(g, s.substr(a, b - a).c_str())) break;
    a = b + 1;
  }
  return navFinish(g);
}

// A chain of NAV_MAX_NODES nodes 1 m apart, filled up to NAV_MAX_EDGES with shortcut edges.
static std::string fullGraph(int nodes, int edges) {
  std::string s = "NAV 1\n"; char b[96];
  for (int i = 0; i < nodes; i++) {
    snprintf(b, sizeof b, i ? "NODE %d %d 0 - n%d\n" : "NODE %d %d 0 0 home\n", i, i * 1000, i); s += b;
  }
  for (int k = 0; k < edges; k++) {
    int a, c;
    if (k < nodes - 1) { a = k; c = k + 1; }                          // the chain
    else { a = (k * 7) % (nodes - 2); c = a + 2; }                    // shortcuts over two nodes (same length)
    snprintf(b, sizeof b, "EDGE %d %d %d 2\nV %d 0\nV %d 0\n", k, a, c, a * 1000, c * 1000); s += b;
  }
  return s + "END\n";
}

static void capacityTests() {
  static NavGraph g;
  CHECK(parseText(g, fullGraph(NAV_MAX_NODES, NAV_MAX_EDGES).c_str()), "full graph rejected: %s line %d",
        g.error, g.errorLine);
  CHECK(g.nNodes == NAV_MAX_NODES && g.nEdges == NAV_MAX_EDGES, "full graph counts %d %d", g.nNodes, g.nEdges);
  static NavPt pts[1500]; float len = 0;
  int n = navRoute(g, 0, NAV_MAX_NODES - 1, pts, 1500, 50.0f, &len);
  CHECK(n > 0 && fabsf(len - (NAV_MAX_NODES - 1) * 1000.0f) < 1.0f, "route over the full graph: %d, %.1f", n, len);
  CHECK(!parseText(g, fullGraph(NAV_MAX_NODES + 1, NAV_MAX_EDGES).c_str()), "too many nodes accepted");
  CHECK(!parseText(g, fullGraph(NAV_MAX_NODES, NAV_MAX_EDGES + 1).c_str()), "too many edges accepted");
}

static void syntheticTests() {
  NavGraph g;
  // a square: home(0,0) - A(1000,0) - B(1000,1000), and a long detour home - B
  const char* ok =
      "# test\nNAV 1\nMAPPOSE 2000 3000 90\n"
      "NODE 0 0 0 0 home\nNODE 1 1000 0 - Living room\nNODE 2 1000 1000 45.0 Kitchen\n"
      "EDGE 0 0 1 2\nV 0 0\nV 1000 0\n"
      "EDGE 1 1 2 2\nV 1000 0\nV 1000 1000\n"
      "EDGE 2 0 2 3\nV 0 0\nV 0 3000\nV 1000 1000\nEND\n";
  CHECK(parseText(g, ok), "valid file rejected: %s line %d", g.error, g.errorLine);
  CHECK(g.nNodes == 3 && g.nEdges == 3 && g.nVerts == 7, "counts %d %d %d", g.nNodes, g.nEdges, g.nVerts);
  CHECK(!strcmp(g.nodes[1].name, "Living room"), "name with space: '%s'", g.nodes[1].name);
  CHECK(!g.nodes[1].hasTh && g.nodes[2].hasTh && fabsf(g.nodes[2].th - 0.7854f) < 1e-3f, "headings");
  CHECK(navFindNode(g, "KITCHEN") == 2 && navFindNode(g, "living room") == 1 && navFindNode(g, "2") == 2 &&
        navFindNode(g, "garage") == -1, "navFindNode");
  NavPt pts[200]; float len = 0;
  int n = navRoute(g, 0, 2, pts, 200, 50.0f, &len);
  CHECK(fabsf(len - 2000) < 0.5f, "shortest route via Living room, len %.1f", len);
  CHECK(n == 41, "2000 mm at 50 mm -> 41 points, got %d", n);
  CHECK(fabsf(pts[20].x - 1000) < 0.01f && fabsf(pts[20].y) < 0.01f, "corner point");
  CHECK(fabsf(pts[n - 1].x - 1000) < 0.01f && fabsf(pts[n - 1].y - 1000) < 0.01f, "goal point");
  n = navRoute(g, 2, 0, pts, 200, 50.0f, &len);                       // reverse direction
  CHECK(n == 41 && fabsf(pts[n - 1].x) < 0.01f && fabsf(pts[n - 1].y) < 0.01f, "reverse route");
  CHECK(navRoute(g, 0, 2, pts, 10, 50.0f, &len) == -3, "too small buffer");
  CHECK(navRoute(g, 0, 7, pts, 200, 50.0f, &len) == -1, "unknown node");
  float mx, my; navHomeToMap(g, 1000, 0, &mx, &my);                  // homebase faces +y of the map
  CHECK(fabsf(mx - 2000) < 0.01f && fabsf(my - 4000) < 0.01f, "home->map %.1f %.1f", mx, my);

  // routes from a position somewhere near the paths (robot stopped on the way)
  float sd = 0;
  n = navRouteFromPose(g, 400, 100, 2, pts, 200, 50.0f, 800.0f, &len, &sd);     // on home - Living room
  CHECK(n == 33 && fabsf(len - 1600) < 0.5f && fabsf(sd - 100) < 0.5f, "from pose to Kitchen: %d, %.1f, %.1f", n, len, sd);
  CHECK(fabsf(pts[0].x - 400) < 0.01f && fabsf(pts[0].y) < 0.01f && fabsf(pts[n - 1].x - 1000) < 0.01f &&
        fabsf(pts[n - 1].y - 1000) < 0.01f, "from pose: starts on the path, ends on the goal");
  n = navRouteFromPose(g, 400, 100, 0, pts, 200, 50.0f, 800.0f, &len, &sd);     // back along the same path
  CHECK(n == 9 && fabsf(len - 400) < 0.5f && fabsf(pts[n - 1].x) < 0.01f, "from pose back home: %d, %.1f", n, len);
  n = navRouteFromPose(g, -50, 2000, 2, pts, 200, 50.0f, 800.0f, &len, &sd);    // on the detour: forward is shorter
  CHECK(n > 0 && fabsf(len - (1000 + 2236.07f)) < 1.0f && fabsf(pts[0].x) < 0.01f && fabsf(pts[0].y - 2000) < 0.01f,
        "from pose on the detour: %d, %.1f", n, len);
  n = navRouteFromPose(g, 10, 600, 2, pts, 200, 50.0f, 800.0f, &len, &sd);      // on the detour near home: back is shorter
  CHECK(n > 0 && fabsf(len - 2600) < 1.0f, "from pose, back to home and around: %d, %.1f", n, len);
  n = navRouteFromPose(g, 1000, 1000, 2, pts, 200, 50.0f, 800.0f, &len, &sd);   // already there
  CHECK(n == 1 && len < 0.5f && fabsf(pts[0].x - 1000) < 0.01f, "from pose on the goal: %d, %.1f", n, len);
  CHECK(navRouteFromPose(g, 5000, 5000, 2, pts, 200, 50.0f, 800.0f, &len, &sd) == -4, "too far from the paths");
  CHECK(navRouteFromPose(g, 400, 100, 9, pts, 200, 50.0f, 800.0f, &len, &sd) == -1, "from pose: unknown node");
  CHECK(navRouteFromPose(g, 400, 100, 2, pts, 5, 50.0f, 800.0f, &len, &sd) == -3, "from pose: too small buffer");
  for (int i = 1; i < 200; i++) pts[i] = {0, 0};
  n = navRouteFromPose(g, 400, 100, 2, pts, 200, 50.0f, 800.0f, &len, &sd);
  for (int i = 1; i < n; i++)
    CHECK(hypotf(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y) <= 51.01f, "from pose: spacing at %d", i);

  const char* bad[] = {
      "NAV 4\nNODE 0 0 0 0 home\nEND\n",                                    // version
      "NAV 1\nNODE 0 0 0 0 home\nGUIDE 0 0 1000 0 0 1\nEND\n",              // GUIDE in version 1
      "NAV 2\nNODE 0 0 0 0 home\nGUIDE 0 0 1000 0 0\nEND\n",                // GUIDE: a number missing
      "NAV 2\nNODE 0 0 0 0 home\nGUIDE 0 0 50 0 0 1\nEND\n",                // GUIDE: too short
      "NAV 2\nNODE 0 0 0 0 home\nGUIDE 0 0 1000 0 1 0\nEND\n",              // GUIDE: normal along the wall
      "NAV 2\nNODE 0 0 0 0 home\nGUIDE 0 0 1000 0 0 3\nEND\n",              // GUIDE: normal not a unit vector
      "NODE 0 0 0 0 home\n",                                                  // no header
      "NAV 2\nNODE 0 0 0 0 home\nDOOR 0 0 900 0 0 1 1200\nEND\n",            // DOOR in version 2
      "NAV 3\nNODE 0 0 0 0 home\nDOOR 0 0 900 0 0 1\nEND\n",                 // DOOR: no stop distance
      "NAV 3\nNODE 0 0 0 0 home\nDOOR 0 0 900 0 1 0 1200\nEND\n",            // DOOR: normal along the leaf
      "NAV 3\nNODE 0 0 0 0 home\nDOOR 0 0 900 0 0 1 9000\nEND\n",            // DOOR: stop distance too large
      "NAV 1\nNODE 0 0 0 0 home\nNODE 2 1 1 - A\nEND\n",                     // id gap
      "NAV 1\nNODE 0 0 0 0 home\nNODE 1 1 1 - A\nEDGE 0 0 1 3\nV 0 0\nV 1 1\nEND\n",   // missing vertex
      "NAV 1\nNODE 0 0 0 0 home\nEDGE 0 0 5 2\nV 0 0\nV 1 1\nEND\n",         // unknown node
      "NAV 1\nNODE 0 0 0 0 home\n",                                           // no END
      "NAV 1\nNODE 0 0 0 0 dock\nEND\n",                                      // node 0 not home
      "NAV 1\nNODE 0 0 0 0 home\nNODE 1 1 1 - ThisNameIsTooLong\nEND\n",     // name > 15
  };
  for (const char* t : bad) CHECK(!parseText(g, t), "invalid file accepted:\n%s", t);
  // guide surfaces (version 2)
  CHECK(parseText(g, "NAV 2\nNODE 0 0 0 0 home\nGUIDE 0 1000 3000 1000 0.01 -0.9999\nGUIDE 2000 -500 2000 900 -1 0\nEND\n") &&
        g.nGuides == 2 && g.version == 2, "two guides read");
  CHECK(fabsf(g.guides[0].nx) < 1e-6f && fabsf(g.guides[0].ny + 1) < 1e-6f && fabsf(g.guides[1].nx + 1) < 1e-6f,
        "guide normals are made exact, on the side the file gives");
  {
    CHECK(parseText(g, "NAV 3\nNODE 0 0 0 0 home\nGUIDE 0 1000 3000 1000 0 -1\nDOOR 2000 -400 2000 500 -1 0 1200 front_door|a rather long name here|The first room's name|The second room's name\nEND\n") &&
          g.nDoors == 1 && g.nGuides == 1 && navSurfaces(g) == 3, "a door is read, with the names for the hub behind it");
    NavGuide f1 = navSurface(g, 1), f2 = navSurface(g, 2);
    CHECK(!navIsDoor(g, 0) && navIsDoor(g, 1) && f1.ax == 2000 && f1.nx == -1 && f2.ax == 2050 && f2.nx == 1, "both faces of the door");
    NavPt way[41]; for (int i = 0; i < 41; i++) way[i] = {i * 100.0f, 50.0f};
    NavPt c; float d = 0;
    CHECK(navDoorAhead(g, way, 41, 5, 1, 480, 60, 3000, &c, &d) == 0 && fabsf(c.x - 2000) < 1 && fabsf(d - 1520) < 2, "the door ahead on the route");
    CHECK(navDoorAhead(g, way, 41, 5, 1, 500, 50, 1000, &c, &d) < 0, "a door farther away than asked for is not found");
    CHECK(navDoorAhead(g, way, 41, 21, 1, 2100, 50, 3000, &c, &d) < 0 && navDoorAhead(g, way, 41, 21, -1, 2100, 50, 3000, &c, &d) == 0,
          "a door behind the robot only counts on the way back");
    for (auto& p : way) p.y = 900;
    CHECK(navDoorAhead(g, way, 41, 0, 1, 0, 900, 5000, &c, &d) < 0, "a route past the door does not lead through it");
  }
  CHECK(parseText(g, "NAV 1\nNODE 0 0 0 0 home\nEND\n") && g.nGuides == 0 && g.version == 1, "version 1 is still read");
  {
    std::string t = "NAV 2\nNODE 0 0 0 0 home\n";
    for (int i = 0; i <= NAV_MAX_GUIDES; i++) t += "GUIDE 0 " + std::to_string(i * 100) + " 1000 " + std::to_string(i * 100) + " 0 1\n";
    CHECK(!parseText(g, (t + "END\n").c_str()), "more than NAV_MAX_GUIDES guides refused");
    t = "NAV 3\nNODE 0 0 0 0 home\n";
    for (int i = 0; i <= NAV_MAX_DOORS; i++) t += "DOOR 0 " + std::to_string(i * 100) + " 1000 " + std::to_string(i * 100) + " 0 1 1200\n";
    CHECK(!parseText(g, (t + "END\n").c_str()), "more than NAV_MAX_DOORS doors refused");
  }
  // disconnected node
  CHECK(parseText(g, "NAV 1\nNODE 0 0 0 0 home\nNODE 1 500 0 - Island\nEND\n"), "island file");
  CHECK(navRoute(g, 0, 1, pts, 200, 50.0f, &len) == -2, "no route expected");
  CHECK(navRouteFromPose(g, 0, 0, 1, pts, 200, 50.0f, 800.0f, &len, &sd) == 1, "no paths: a location within reach");
  CHECK(navRouteFromPose(g, 0, 0, 1, pts, 200, 50.0f, 300.0f, &len, &sd) == -2, "no paths: a location out of reach");
  capacityTests();
}

int main(int argc, char** argv) {
  syntheticTests();
  printf("synthetic tests: %s\n", fails ? "FAILED" : "ok");
  if (argc < 2) return fails ? 1 : 0;

  std::string dir = argv[1];
  static NavGraph g;
  bool ok = loadNav(g, dir + "/nav.txt");
  CHECK(ok, "nav.txt: %s (line %d)", g.error, g.errorLine);
  if (!ok) return 1;
  printf("nav.txt: version %d, %d nodes, %d edges, %d vertices, %d guide surfaces, graph %u bytes\n", g.version,
         g.nNodes, g.nEdges, g.nVerts, g.nGuides, (unsigned)sizeof(NavGraph));
  for (int k = 0; k < g.nGuides; k++) {
    const NavGuide& G = g.guides[k];
    float L = hypotf(G.bx - G.ax, G.by - G.ay);
    CHECK(L >= 100 && fabsf(hypotf(G.nx, G.ny) - 1) < 1e-4f && fabsf((G.bx - G.ax) * G.nx + (G.by - G.ay) * G.ny) < 1e-3f * L,
          "guide %d: length or normal", k);
  }
  std::vector<uint8_t> gridData;
  NavGrid grid{};
  bool haveGrid = false;
  if (g.hasGrid) {
    gridData = readFile(dir + "/grid.bin");
    haveGrid = navGridInit(grid, gridData.data(), gridData.size());
    CHECK(haveGrid, "grid.bin invalid");
    if (haveGrid) printf("grid.bin: %u x %u cells of %u mm, %zu bytes\n", grid.w, grid.h, grid.cellMm, gridData.size());
    CHECK(!haveGrid || navGridFree(grid, g, 0, 0), "homebase is not free in the grid");
  }
  static NavPt pts[1500];
  int routes = 0; long offGrid = 0, total = 0;
  for (int a = 0; a < g.nNodes; a++)
    for (int b = 0; b < g.nNodes; b++) {
      if (a == b) continue;
      float len; int n = navRoute(g, a, b, pts, 1500, 50.0f, &len);
      if (n == -2) continue;
      CHECK(n > 1, "route %s -> %s: %d", g.nodes[a].name, g.nodes[b].name, n);
      if (n <= 1) continue;
      routes++;
      CHECK(fabsf(pts[0].x - g.nodes[a].x) < 0.5f && fabsf(pts[0].y - g.nodes[a].y) < 0.5f, "start");
      CHECK(fabsf(pts[n - 1].x - g.nodes[b].x) < 0.5f && fabsf(pts[n - 1].y - g.nodes[b].y) < 0.5f, "goal");
      for (int i = 1; i < n; i++) {
        float d = hypotf(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
        float maxD = i == n - 1 ? 51.01f : 50.01f;                     // the last breadcrumb snaps onto the goal
        CHECK(d <= maxD, "spacing %.2f at %d (%s -> %s)", d, i, g.nodes[a].name, g.nodes[b].name);
        if (d > maxD) break;
      }
      if (haveGrid)
        for (int i = 0; i < n; i++) { total++; if (!navGridFree(grid, g, pts[i].x, pts[i].y)) offGrid++; }
    }
  printf("routes between all location pairs: %d, breadcrumbs on non-free grid cells: %ld of %ld\n",
         routes, offGrid, total);
  if (argc > 2) {                                                     // compare with the editor's lengths
    FILE* f = fopen(argv[2], "r"); int a, b; float L; int cmp = 0;
    while (f && fscanf(f, "%d %d %f", &a, &b, &L) == 3) {
      float len; int n = navRoute(g, a, b, pts, 1500, 50.0f, &len);
      CHECK(L < 0 ? n == -2 : (n > 0 && fabsf(len - L) < 2.0f), "route %d -> %d: editor %.1f, robot %.1f (%d)", a, b, L, len, n);
      cmp++;
    }
    if (f) fclose(f);
    printf("compared with editor: %d routes\n", cmp);
  }
  printf("%s\n", fails ? "FAILED" : "all tests passed");
  return fails ? 1 : 0;
}
