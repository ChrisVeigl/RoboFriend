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

  const char* bad[] = {
      "NAV 2\nEND\n",                                                         // version
      "NODE 0 0 0 0 home\n",                                                  // no header
      "NAV 1\nNODE 0 0 0 0 home\nNODE 2 1 1 - A\nEND\n",                     // id gap
      "NAV 1\nNODE 0 0 0 0 home\nNODE 1 1 1 - A\nEDGE 0 0 1 3\nV 0 0\nV 1 1\nEND\n",   // missing vertex
      "NAV 1\nNODE 0 0 0 0 home\nEDGE 0 0 5 2\nV 0 0\nV 1 1\nEND\n",         // unknown node
      "NAV 1\nNODE 0 0 0 0 home\n",                                           // no END
      "NAV 1\nNODE 0 0 0 0 dock\nEND\n",                                      // node 0 not home
      "NAV 1\nNODE 0 0 0 0 home\nNODE 1 1 1 - ThisNameIsTooLong\nEND\n",     // name > 15
  };
  for (const char* t : bad) CHECK(!parseText(g, t), "invalid file accepted:\n%s", t);
  // disconnected node
  CHECK(parseText(g, "NAV 1\nNODE 0 0 0 0 home\nNODE 1 500 0 - Island\nEND\n"), "island file");
  CHECK(navRoute(g, 0, 1, pts, 200, 50.0f, &len) == -2, "no route expected");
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
  printf("nav.txt: %d nodes, %d edges, %d vertices, graph %u bytes\n", g.nNodes, g.nEdges, g.nVerts,
         (unsigned)sizeof(NavGraph));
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
        CHECK(d <= 50.01f, "spacing %.2f at %d (%s -> %s)", d, i, g.nodes[a].name, g.nodes[b].name);
        if (d > 50.01f) break;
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
