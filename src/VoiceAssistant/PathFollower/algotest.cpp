// Host test of the ToF algorithms (floor fit, obstacle/cliff, pose correction against guide surfaces).
// Build and run from the project folder:
//   g++ -std=gnu++17 -O1 -I test_stubs -I src -I .pio/libdeps/lolin32/ArduinoJson/src -x c++ algotest.cpp -o algotest && ./algotest
#include "soc/gpio_struct.h"
#include <Arduino.h>
#include <Wire.h>
#include <LittleFS.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <vector>
#include <cstdlib>
#include "stubs_impl.h"
#include "src/main.cpp"

// ---------- synthetic world ----------
// Sensor frame: x fwd, y left, z up. Sensor height H, tilted down by pitchDeg (negative = down).
static const float H = 80.0f;
struct World {
  float pitch;                 // rad, + up
  float edgeX;                 // floor ends at this forward distance (<=0: no edge)
  float dropMm;                // depth of the lower floor
  float obstX, obstH;          // obstacle plane at forward distance, height (<=0: none)
};
static void renderFrame(const World& w, bool row0Top) {
  float n[3] = {sinf(w.pitch), 0, cosf(w.pitch)};
  FloorModel m; memset(&m,0,sizeof(m)); m.n[0]=n[0]; m.n[1]=n[1]; m.n[2]=n[2]; m.h0=H; m.row0Top=row0Top; floorBasis(m);
  for (int r=0;r<8;r++) for (int c=0;c<8;c++) {
    int i=r*8+c; float dir[3]; zoneDir(r,c,row0Top,dir);
    float ndu = dot3(n,dir); float best=1e9f;
    if (ndu < -0.01f) {                                    // floor
      float t = H/(-ndu);
      float xe = t*dot3(m.xh,dir);
      if (w.edgeX > 0 && xe > w.edgeX) t = (H+w.dropMm)/(-ndu);   // beyond edge: lower floor
      best = t;
    }
    float xd = dot3(m.xh,dir);
    if (w.obstH > 0 && xd > 0.01f) {                       // obstacle wall at obstX, height 0..obstH
      float t = w.obstX/xd; float z = t*ndu + H;
      if (z >= 0 && z <= w.obstH && t < best) best = t;
    }
    if (best > 4000) { measurementData.distance_mm[i]=0; measurementData.target_status[i]=255; }
    else { measurementData.distance_mm[i]=(int16_t)best; measurementData.target_status[i]=5; }
  }
}
// The floor as the sensor sees it: h0 mm below, tilted pitchDeg; only elevation lines >= firstLine (counted from the
// top line) see it, as on the homebase. Distances perpendicular to the sensor (see zoneDir).
static void floorFrame(float h0, float pitchDeg, bool transposed, bool row0Top, int firstLine, float* md, bool* ok) {
  FloorModel m; memset(&m, 0, sizeof(m));
  float p = pitchDeg * DEG_TO_RAD; m.n[0] = sinf(p); m.n[2] = cosf(p);
  for (int i = 0; i < 64; i++) {
    float d[3]; zoneDir(i / 8, i % 8, row0Top, d, transposed);
    int line = transposed ? i % 8 : i / 8;                   // elevation index of the zone
    int fromTop = row0Top ? line : 7 - line;
    float ndu = dot3(m.n, d);
    ok[i] = ndu < -0.05f && h0 / -ndu < 3500 && fromTop >= firstLine;
    md[i] = ok[i] ? h0 / -ndu + (i % 3 - 1) * 3 : 0;         // a little noise
  }
}
// A frame of a side sensor as it really sits: yaw (robot frame, + = left), pitch (- = down), roll about its view,
// height h0, at (mx, my) on the robot; the robot at (rx, ry, th) in the world; floor z = 0, a wall along the world
// x axis at y = wallY (from the floor up). Board with the pins at the bottom: row 0 looks right, column 0 highest.
// Distances perpendicular to the sensor, with a few mm of noise (seed).
static void sideSimFrame(float yawDeg, float pitchDeg, float rollDeg, float h0, float mx, float my,
                         float rx, float ry, float th, float wallY, int seed, uint16_t* d, uint8_t* st) {
  const float p = pitchDeg * DEG_TO_RAD, w = yawDeg * DEG_TO_RAD, ro = rollDeg * DEG_TO_RAD;
  float sy = ry + mx * sinf(th) + my * cosf(th);                       // the wall runs along x
  for (int i = 0; i < 64; i++) {
    int r = i / 8, c = i % 8;
    float az = (r - 3.5f) * 5.625f * DEG_TO_RAD, el = (3.5f - c) * 5.625f * DEG_TO_RAD;
    float v[3] = {1.0f, tanf(az), tanf(el) / cosf(az)};
    float v1 = v[1] * cosf(ro) - v[2] * sinf(ro), v2 = v[1] * sinf(ro) + v[2] * cosf(ro);
    float xp = v[0] * cosf(p) - v2 * sinf(p), zp = v[0] * sinf(p) + v2 * cosf(p);
    float bx = xp * cosf(w) - v1 * sinf(w), by = xp * sinf(w) + v1 * cosf(w);
    float wx = bx * cosf(th) - by * sinf(th), wy = bx * sinf(th) + by * cosf(th);
    (void)wx;
    float t = 1e9f;
    if (zp < 0) t = h0 / -zp;
    if (wy * (wallY - sy) > 0) {
      float tw = (wallY - sy) / wy;
      if (h0 + tw * zp >= 0 && tw < t) t = tw;
    }
    if (t < 4000) { d[i] = (uint16_t)lroundf(t + ((i * 7 + seed * 3) % 7 - 3)); st[i] = 5; }
    else { d[i] = 0; st[i] = 255; }
  }
}

// floorEvaluate() on these values, as if they were collected over FLOOR_FRAMES frames while standing still
static bool evaluateFloor(const float* md, const bool* ok) {
  memset(&fc, 0, sizeof(fc)); fc.frames = FLOOR_FRAMES;
  for (int i = 0; i < 64; i++) if (ok[i]) { fc.sum[i] = md[i] * FLOOR_FRAMES; fc.cnt[i] = FLOOR_FRAMES; }
  return floorEvaluate();
}

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }
static std::string lastEvent() { return evBuf[(evSeq - 1) % EV_N]; }
static void snapshotToMd(float* md, bool* ok) {
  for (int i=0;i<64;i++){ ok[i] = measurementData.target_status[i]==5; md[i]=measurementData.distance_mm[i]; }
}

int main() {
  srand(1);
  allocBuffers(); settingsDefaults(); paramsDefaults();      // runtime settings must be initialised (setup() does this in the firmware)
  floorRefDefaults();
  int fails = 0;
  auto check = [&](bool c, const char* what){ printf("%s  %s\n", c?"PASS":"FAIL", what); if(!c) fails++; };

  // The four turns of the board (where its pins are): the floor fit finds each one, and left/right follows from
  // it. The frames are made from the physical zone order of each turn (checked on the Robofriend with the pins on
  // top), not from zoneDir: floor 400 mm below, 20 deg down, a panel 600 mm to the right (100 to 600 mm high: the
  // floor fit is not what is tested here).
  {
    struct Turn { const char* pins; bool transposed, row0Top, az0Left; };
    const Turn turns[4] = {{"bottom", true, true, false}, {"left", false, false, false},
                           {"right", false, true, true}, {"top", true, false, true}};
    for (const Turn& t : turns) {
      floorRefDefaults(); floorFallback();                   // the reference says: pins on top
      const float p = -20.0f * DEG_TO_RAD, h0 = 400.0f, wallY = -600.0f;
      const float n[3] = {sinf(p), 0, cosf(p)};
      float md[64]; bool ok[64]; bool wall[64];
      int nWall = 0;
      for (int i = 0; i < 64; i++) {
        int r = i / 8, c = i % 8;
        int ai = t.transposed ? r : c, ei = t.transposed ? c : r;
        float az = (t.az0Left ? (3.5f - ai) : (ai - 3.5f)) * 5.625f * DEG_TO_RAD;
        float el = (t.row0Top ? (3.5f - ei) : (ei - 3.5f)) * 5.625f * DEG_TO_RAD;
        float d[3] = {1.0f, tanf(az), tanf(el) / cosf(az)};
        float ndu = dot3(n, d), best = 1e9f;
        wall[i] = false;
        if (ndu < -0.02f) best = h0 / -ndu;
        if (d[1] < -0.01f) {
          float tw = wallY / d[1], z = tw * ndu + h0;
          if (z > 100 && z < 600 && tw < best) { best = tw; wall[i] = true; }
        }
        ok[i] = best < 3500; md[i] = ok[i] ? best : 0;
        nWall += wall[i] && ok[i];
      }
      bool used = evaluateFloor(md, ok);
      bool turnOk = used && fm.transposed == t.transposed && fm.row0Top == t.row0Top &&
                    has(lastEvent(), (std::string("\"pins\":\"") + t.pins + "\"").c_str());
      float worst = 0;
      for (int i = 0; i < 64; i++) {
        if (!(wall[i] && ok[i])) continue;
        float x, y, z; zoneRobot(fm, i / 8, i % 8, md[i], x, y, z);
        worst = fmaxf(worst, fabsf(y - wallY));
      }
      printf("   pins %-6s: fit %s, %d wall zones, worst wall offset %.0f mm\n", t.pins, turnOk ? "ok" : "WRONG", nWall, worst);
      check(turnOk && nWall >= 4 && worst < 15.0f,
            (std::string("pins ") + t.pins + ": the floor fit finds the turn, the right wall stays on the right").c_str());
    }
    floorRefDefaults(); floorFallback();
  }

  // Side sensors (firmware 0.9.1): geometry from their model, floor fit, yaw calibration. The frames are made
  // from the physical zone order of a board with the pins at the bottom (sideSimFrame), not from zoneDir.
  {
    LittleFS.files.erase("/side.bin");
    sideLoad();                                              // no file: the mounting defaults
    // a wall 1 m beside each side sensor comes out there; for the right sensor its left half (as it looks)
    // sees the part of the wall ahead of the robot, for the left sensor the part behind
    bool geo = true;
    for (int k = 0; k < SIDE_N; k++) {
      float sgn = k == 0 ? -1.0f : 1.0f, my = sideM[k].y, wallY = my + sgn * 1000.0f;
      uint16_t d[64]; uint8_t st[64];
      sideSimFrame(sgn * 90.0f, TOF_SIDE_PITCH_DEG, 0, TOF_SIDE_Z_MM, sideM[k].x, my, 0, 0, 0, wallY, 0, d, st);
      float worst = 0, xl = 0, xr = 0; int n = 0;
      for (int i = 0; i < 64; i++) {
        if (st[i] != 5) continue;
        float x, y, z; sideRobot(k, i / 8, i % 8, d[i], x, y, z);
        if (z < 30) continue;                                  // the floor
        worst = fmaxf(worst, fabsf(y - wallY));
        if (i / 8 >= 4) xl += x; else xr += x;
        n++;
      }
      geo = geo && n >= 16 && worst < 5.0f && (k == 0 ? xl > xr : xl < xr);   // 3 mm noise
    }
    check(geo, "side sensors: a wall 1 m beside each comes out there, the right one sees ahead with its left half");

    // floor fit: 14 deg down, 1.5 deg roll, 415 mm, a wall 1.8 m away
    float trueP = -14.0f, trueR = 1.5f, trueH = 415.0f;
    FloorCollect c; memset(&c, 0, sizeof(c)); c.active = true;
    for (int f = 0; f < FLOOR_FRAMES; f++) {
      uint16_t d[64]; uint8_t st[64];
      sideSimFrame(-90, trueP, trueR, trueH, sideM[0].x, sideM[0].y, 0, 0, 0, sideM[0].y - 1800.0f, f, d, st);
      c.frames++;
      for (int i = 0; i < 64; i++) if (st[i] == 5) { c.sum[i] += d[i]; c.cnt[i]++; }
    }
    bool used = sideFloorEvaluate(0, c);
    const FloorModel& m = sideM[0].fm;
    printf("   side floor fit: %s\n", lastEvent().c_str());
    check(used && m.fitted && fabsf(m.h0 - trueH) < 8 && fabsf(floorPitchDeg(m) - trueP) < 0.7f &&
          fabsf(floorRollDeg(m) - trueR) < 0.7f && m.row0Top && m.transposed && has(lastEvent(), "\"pins\":\"bottom\"") &&
          LittleFS.files.count("/side.bin") == 1 && sideStore.s[0].fitted,
          "side floor fit: height, pitch, roll and the turn of the board found, stored as its reference");
    // beside a wall 0.6 m away little floor is in view: not used, the fit in use stays
    FloorModel keep = sideM[0].fm;
    memset(&c, 0, sizeof(c)); c.active = true;
    for (int f = 0; f < FLOOR_FRAMES; f++) {
      uint16_t d[64]; uint8_t st[64];
      sideSimFrame(-90, trueP, trueR, trueH, sideM[0].x, sideM[0].y, 0, 0, 0, sideM[0].y - 600.0f, f, d, st);
      c.frames++;
      for (int i = 0; i < 64; i++) if (st[i] == 5) { c.sum[i] += d[i]; c.cnt[i]++; }
    }
    bool weak = sideFloorEvaluate(0, c);
    printf("   close wall: %s\n", lastEvent().c_str());
    check((weak && has(lastEvent(), "near_reference")) || (!weak && sideM[0].fm.h0 == keep.h0),
          "side floor fit beside a close wall: only near the reference, else the fit in use stays");
    sideM[0].fm = keep;

    // yaw calibration: the sensor really looks 1.2 deg further forward than believed (-88.8 instead of -90)
    auto drive = [&](float trueYaw, float th, float len, float wallDist) {
      yawCalStart(0);
      float wallY = sideM[0].y - wallDist;
      for (float sd = 0; sd <= len; sd += 30.0f) {
        float rx = sd * cosf(th), ry = sd * sinf(th);
        uint16_t d[64]; uint8_t st[64];
        sideSimFrame(trueYaw, trueP, trueR, trueH, sideM[0].x, sideM[0].y, rx, ry, th, wallY, (int)(sd / 30), d, st);
        yawCalAdd(0, d, st, rx, ry, th);
      }
      yawCalFinish(0);
      printf("   %s\n", lastEvent().c_str());
    };
    sideM[0].yawDeg = sideStore.s[0].yawDeg = -90.0f;
    drive(-88.8f, -1.5f * DEG_TO_RAD, 2400, 1000);
    bool angled = has(lastEvent(), "\"yawcal\":\"done\"") && fabsf(sideM[0].yawDeg + 88.8f) < 0.15f && sideStore.s[0].yawCal;
    sideM[0].yawDeg = -90.0f;
    drive(-88.8f, 0, 2400, 1300);
    bool parallel = has(lastEvent(), "\"yawcal\":\"done\"") && fabsf(sideM[0].yawDeg + 88.8f) < 0.15f;
    float before = sideM[0].yawDeg;
    drive(-88.8f, 0, 800, 1000);
    bool shortRun = has(lastEvent(), "\"why\":\"too_short\"") && sideM[0].yawDeg == before;
    check(angled && parallel && shortRun,
          "yaw calibration: 1.2 deg error found driving at an angle and parallel to the wall; 0.8 m is too short");
    // by hand
    sideOn[0] = true;
    yawCalCommand("right -89.5");
    check(sideM[0].yawDeg == -89.5f && sideStore.s[0].yawDeg == -89.5f && has(lastEvent(), "\"yawcal\":\"set\""),
          "yawcal right <deg> sets the yaw by hand");
    sideOn[0] = false;
    LittleFS.files.erase("/side.bin");
    sideLoad();
  }

  // Side sensors correct the pose while driving (gfSideFrame, firmware 0.9.1): a wall 1 m to the right of the
  // robot, the odometry 100 mm off across it and 2 deg off in heading. Per frame the wall line of the right
  // sensor, as main.cpp makes it (sideWallLine, sideSegRobot).
  {
    auto mkNav = [](NavGraph& gs, const char* guide) {
      navInit(gs);
      const char* nl[] = {"NAV 2", "NODE 0 0 0 0 home", guide, "END"};
      bool okp = true;
      for (const char* l : nl) okp = okp && navParseLine(gs, l);
      return okp && navFinish(gs);
    };
    static NavGraph gs, gw, gw3;
    bool okp = mkNav(gs, "GUIDE -1000 -1000 8000 -1000 0 1");
    okp = okp && mkNav(gw, "GUIDE -1000 -1000 8000 -980 0 1");      // one end drawn 20 mm off (2x GF_MAP_MM)
    okp = okp && mkNav(gw3, "GUIDE -1000 -1000 8000 -953 0 1");     // 47 mm off: 0.3 deg, worse than assumed
    LittleFS.files.erase("/side.bin");
    sideLoad();
    static GuideFix g;
    auto run = [&](const NavGraph& nv, float yawSig, float startY, float startDeg, float trueYawDeg,
                   float& across, float& head, int& fixes) {
      gfInit(g);
      float tx = 0, ex = 0, ey = startY, eth = startDeg * DEG_TO_RAD;
      fixes = 0;
      for (int f = 0; f < 450; f++) {                          // 4.5 m at 10 mm per frame (15 frames per second)
        tx += 10; ex += 10 * cosf(eth); ey += 10 * sinf(eth);
        uint16_t d[64]; uint8_t st[64];
        sideSimFrame(trueYawDeg, TOF_SIDE_PITCH_DEG, 0, TOF_SIDE_Z_MM, sideM[0].x, sideM[0].y, tx, 0, 0, -1000, f, d, st);
        SideLine L; GfSeg seg;
        bool have = sideWallLine(0, d, st, L);
        if (have) sideSegRobot(0, L, seg);
        GfResult r = gfSideFrame(g, nv, 0, ex, ey, eth, have ? &seg : nullptr, yawSig);
        if (r.applied) { ex += r.dx; ey += r.dy; eth += r.dth; fixes++; }
      }
      across = ey; head = eth * RAD_TO_DEG;
      printf("   side wall: across %.1f mm (was %.0f), heading %.2f deg (was %.1f), %d corrections, %lu no trend, "
             "%lu disagree, skipped %lu/%lu small, %lu/%lu implausible\n", across, startY, head, startDeg, fixes,
             (unsigned long)g.st.sideNoTrend, (unsigned long)g.st.sideDisagree, (unsigned long)g.st.smallMm,
             (unsigned long)g.st.smallDeg, (unsigned long)g.st.implMm, (unsigned long)g.st.implDeg);
    };
    const float band = GF_SIG_Z_MM * GF_MAP_MM + 5;            // corrected down to the accuracy of the plan
    float a1, h1; int f1;
    run(gs, 0.2f, 100, 2, -90, a1, h1, f1);
    check(okp && fabsf(a1) < band && fabsf(h1) < 0.5f && f1 >= 2,
          "side sensor lines: a wall beside the robot corrects the distance to it and the heading");
    run(gs, -1, 100, 2, -90, a1, h1, f1);
    check(fabsf(a1) < band && fabsf(h1) < 0.5f,
          "side sensor lines: without a yaw calibration the heading from the distance trend alone");
    run(gs, 0.2f, 100, 2, -89, a1, h1, f1);                      // the calibration is 1 deg off
    check(fabsf(h1) < 0.5f && g.st.sideDisagree > 0,
          "side sensor lines: a wrong yaw calibration is noticed and does not turn the pose");
    run(gs, 0.2f, 0, 0, -90, a1, h1, f1);
    check(f1 == 0 && fabsf(h1) < 1e-4f && fabsf(a1) < 1e-3f,
          "side sensor lines: a pose that is right is left alone");
    run(gw, 0.2f, 0, 0, -90, a1, h1, f1);
    check(fabsf(h1) < 0.02f && fabsf(a1) < band,
          "side sensor lines: a wall drawn within the assumed accuracy of the plan does not turn the pose");
    run(gw3, 0.2f, 0, 0, -90, a1, h1, f1);
    printf("   (a wall drawn 0.3 deg off, worse than GF_MAP_MM: the heading follows the drawing by %.2f deg)\n", h1);
    run(gs, 0.2f, 0, 0, -90, a1, h1, f1);                      // confirmed along 4.5 m: the heading is sure ...
    {
      float sigBefore = g.sigTh;
      float tx = 4500, ex = 4500, ey = 0, eth = 4.0f * DEG_TO_RAD;   // ... then it is 4 deg off at once (a glitch)
      int bad = 0;
      for (int f = 0; f < 200; f++) {
        tx += 10; ex += 10 * cosf(eth); ey += 10 * sinf(eth);
        uint16_t d[64]; uint8_t st[64];
        sideSimFrame(-90, TOF_SIDE_PITCH_DEG, 0, TOF_SIDE_Z_MM, sideM[0].x, sideM[0].y, tx, 0, 0, -1000, f, d, st);
        SideLine L; GfSeg seg;
        bool have = sideWallLine(0, d, st, L);
        if (have) sideSegRobot(0, L, seg);
        GfResult r = gfSideFrame(g, gs, 0, ex, ey, eth, have ? &seg : nullptr, 0.2f);
        if (r.applied) { ex += r.dx; ey += r.dy; eth += r.dth; if (fabsf(r.dth) > 0.5f * DEG_TO_RAD) bad++; }
      }
      printf("   sure heading (sigma %.2f deg), then 4 deg off: %d large turns in 2 m, %lu implausible, heading now %.2f\n",
             sigBefore * RAD_TO_DEG, bad, (unsigned long)g.st.implDeg, eth * RAD_TO_DEG);
      check(bad == 0 && g.st.implDeg > 0, "side sensor lines: while the heading is sure, a sudden 4 deg difference is not taken at once");
    }
  }

  // Heading at the time of a frame (INT): interpolated from the gyro history
  {
    yawHistN = 0;
    for (int k = 0; k < 10; k++) { yawHistUs[k] = 1000000u + k * 5000u; yawHist[k] = 0.01f * k; yawHistN++; }
    g_yaw = 0.09f;
    check(fabsf(yawAt(1000000u + 12500u) - 0.025f) < 1e-5f && yawAt(2000000u) == 0.09f && yawAt(900000u) == 0.09f,
          "yawAt interpolates in the history, the current heading outside of it");
    yawHistN = 0;
  }

  // INT: used only if there are about as many edges as frames
  {
    sideOn[0] = true;
    g_tofFrames[1] = 30; g_intN[1] = 31; tofIntDecided[1] = false;
    tofIntCheck();
    bool good = tofIntOk[1] && has(lastEvent(), "\"tof_int\"") && has(lastEvent(), "\"ok\":1");
    g_tofFrames[1] = 30; g_intN[1] = 400; tofIntDecided[1] = false;
    tofIntCheck();
    bool noise = !tofIntOk[1];
    g_tofFrames[1] = 3; g_intN[1] = 1500; tofIntDecided[1] = false;
    tofIntCheck();
    bool storm = !tofIntOk[1] && tofIntDecided[1];
    check(good && noise && storm, "INT: 31 edges for 30 frames used; 400 edges, or a storm before the frames, not");
    sideOn[0] = false; tofIntOk[1] = false; g_tofFrames[1] = 0; g_intN[1] = 0;
  }

  // 1) floor plane fit
  {
    World w = {-20.0f*DEG_TO_RAD, 0, 0, 0, 0};
    renderFrame(w, true);
    float md[64]; bool ok[64]; snapshotToMd(md, ok);
    FloorModel a, b;
    int ia = fitFloor(true, md, ok, a), ib = fitFloor(false, md, ok, b);
    printf("   inliers right flip=%d wrong flip=%d  height=%.1f pitch=%.1f deg\n", ia, ib, a.h0, asinf(a.n[0])*RAD_TO_DEG);
    check(ia >= 40 && fabsf(a.h0-H) < 4.0f && fabsf(asinf(a.n[0])*RAD_TO_DEG + 20.0f) < 1.5f, "floor fit: height + pitch recovered");
    check(ia > ib + 3, "floor fit: correct row order wins");
  }

  // The sensor reports the distance perpendicular to itself: a flat wall straight ahead has the same value in
  // all zones and must come out flat
  {
    bool flat = true;
    for (int r = 0; r < 8; r++) for (int c = 0; c < 8; c++) {
      float d[3]; zoneDir(r, c, true, d);
      flat = flat && fabsf(1000.0f * d[0] - 1000.0f) < 0.5f;
    }
    float a[3]; zoneDir(3, 0, true, a);
    check(flat && fabsf(atan2f(a[1], a[0]) * RAD_TO_DEG - 3.5f * 5.625f) < 0.01f, "equal distances in all zones are a flat wall");
  }

  // a floor seen by a few zones only: a fit far from the reference is not used, the reference plane is
  {
    FloorModel ref; floorMounting(ref);
    float md[64]; bool ok[64]; int seen = 0;
    for (int i = 0; i < 64; i++) {
      float d[3]; zoneDir(i / 8, i % 8, ref.row0Top, d, ref.transposed);
      float ndu = dot3(ref.n, d);
      ok[i] = ndu < -0.3f && ref.h0 / -ndu < 900;            // near floor only, as on the homebase
      md[i] = ok[i] ? ref.h0 / -ndu + (i % 3 - 1) * 5 : 0;
      seen += ok[i];
    }
    FloorModel m;
    int n = floorFromMounting(md, ok, m);
    check(seen >= 12 && n == seen && m.fitted && m.floorMask != 0 && floorNearRef(m), "the reference is used when the floor in view fits it");
    for (int i = 0; i < 64; i++) md[i] *= 1.3f;
    check(floorFromMounting(md, ok, m) == 0, "... not when it does not fit");
    m = ref; m.h0 = 505; m.n[0] = sinf(-41.7f * DEG_TO_RAD); m.n[2] = cosf(-41.7f * DEG_TO_RAD);
    check(floorNearRef(ref) && !floorNearRef(m), "a plane of 505 mm, -41.7 deg is not near the reference (468 mm, -35 deg)");
  }

  // The floor fit follows the lid: a good fit is used wherever it is (within broad limits) and becomes the
  // reference; a fit from few lines only near the reference; otherwise it is reported and nothing is assumed
  {
    floorRefDefaults(); floorFallback();
    float md[64]; bool ok[64];
    floorFrame(470, -24, true, false, 0, md, ok);
    bool used = evaluateFloor(md, ok);
    check(used && fm.fitted && fabsf(floorPitchDeg(fm) + 24) < 1.0f && fabsf(floorRef.pitchDeg + 24) < 1.0f &&
          fabsf(floorRef.h0 - 470) < 10 && has(lastEvent(), "\"quality\":\"good\"") && has(lastEvent(), "\"ref_saved\":1") &&
          LittleFS.files.count("/floor.bin") == 1,
          "a good fit 11 deg from the reference is used and stored as the new reference");
    FloorModel keep = fm;
    floorFrame(470, -30, true, false, 5, md, ok);           // three lines (homebase), 6 deg from the new reference
    check(!evaluateFloor(md, ok) && fm.h0 == keep.h0 && fm.n[0] == keep.n[0], "three lines 6 deg off: not used, the plane in use stays");
    bool rejected = false;
    for (int k = 1; k <= 3; k++) rejected = rejected || has(evBuf[(evSeq - k) % EV_N], "\"why\":\"too_few_lines\"");
    check(rejected && has(lastEvent(), "\"floor\":\"failed\""), "... reported with the reason (too_few_lines)");
    floorFrame(470, -25, true, false, 5, md, ok);           // three lines, 1 deg from the reference
    check(evaluateFloor(md, ok) && fm.fitted && has(lastEvent(), "near_reference") && fabsf(floorRef.pitchDeg + 24) < 1.0f,
          "three lines near the reference: used, the reference stays");
    floorRefDefaults(); floorFallback();
  }

  // 2) obstacle + cliff detection through processTof()
  {
    FloorModel m; memset(&m,0,sizeof(m));
    float p = -20.0f*DEG_TO_RAD; m.n[0]=sinf(p); m.n[2]=cosf(p); m.h0=H; m.row0Top=true; m.fitted=true;
    floorBasis(m);
    // floor mask: zones hitting the floor when flat
    World flat = {p,0,0,0,0}; renderFrame(flat,true);
    for (int i=0;i<64;i++) if (measurementData.target_status[i]==5) m.floorMask |= (1ULL<<i);
    fm = m;

    processTof();
    check(g_tofMinMm > 9000 && g_cliffMm > 9000, "flat floor: no obstacle, no cliff");

    World ob = {p,0,0,300.0f,150.0f}; renderFrame(ob,true); processTof();
    printf("   obstacle at 300 mm -> %.0f\n", (float)g_tofMinMm);
    check(fabsf(g_tofMinMm-300.0f) < 25.0f && g_cliffMm > 9000, "obstacle 300 mm ahead detected, no false cliff");

    World cl = {p,450.0f,170.0f,0,0}; renderFrame(cl,true); processTof();
    printf("   edge at 450 mm -> cliff distance %.0f\n", (float)g_cliffMm);
    check(g_cliffMm < 450.0f && g_cliffMm > 150.0f && g_tofMinMm > 9000, "stairs edge at 450 mm detected, edge not reported as obstacle");

    World cl2 = {p,450.0f,5000.0f,0,0}; renderFrame(cl2,true); processTof();   // deep stairwell: no return
    printf("   deep drop (no return) -> cliff distance %.0f\n", (float)g_cliffMm);
    check(g_cliffMm < 450.0f, "deep drop without echo detected via floor mask");

    // robot near the edge: edge at 150 mm
    World cl3 = {p,150.0f,170.0f,0,0}; renderFrame(cl3,true); processTof();
    printf("   edge at 150 mm -> cliff distance %.0f\n", (float)g_cliffMm);
    check(g_cliffMm < CLIFF_STOP_MM, "edge at 150 mm is inside the stop distance");
  }

  // 3) pose correction against guide surfaces while driving (guide_fix.h)
  {
    static NavGraph gn; navInit(gn);
    const char* lines[] = {"NAV 2", "NODE 0 0 0 0 home",
                           "GUIDE 0 1000 6000 1000 0 -1",        // wall on the left, 1 m away, facing the robot
                           "GUIDE 6000 -1500 6000 1000 -1 0",    // wall ahead at x = 6 m
                           "END"};
    bool okp = true;
    for (const char* l : lines) okp = okp && navParseLine(gn, l);
    check(okp && navFinish(gn) && gn.nGuides == 2 && fabsf(gn.guides[0].ny + 1) < 1e-4f, "nav.txt version 2 with GUIDE lines is read");

    static GuideFix g; gfInit(g);
    srand(3);
    float tx = 0, ty = 0;                                    // true pose (heading 0)
    float ex = -100, ey = 120, eth = 3.0f * DEG_TO_RAD;      // what odometry believes: off along, across, heading
    int fixes = 0;
    float errAcross = 0, errHead = 0, errAlong = 0;
    for (int f = 0; f < 600; f++) {                          // 6 m at 10 mm per frame
      tx += 10; ex += 10 * cosf(eth); ey += 10 * sinf(eth);
      float zx[64], zy[64], zz[64]; int n = 0;
      auto add = [&](float wx, float wy, float z) {          // world point -> robot frame of the TRUE pose
        if (n >= 64) return;
        float rx = wx - tx, ry = wy - ty;
        if (hyp(rx - 70, ry) > 2400) return;
        zx[n] = rx + ((rand() % 21) - 10); zy[n] = ry + ((rand() % 21) - 10); zz[n] = z; n++;
      };
      for (int k = 0; k < 8; k++) add(tx + 500 + k * 230, 1000, 300);                  // left wall
      for (int k = 0; k < 8; k++) add(6000, -800 + k * 220, 300);                     // wall ahead (when near)
      for (int k = 0; k < 6; k++) add(tx + 800 + (rand() % 1500), -400 + (rand() % 900), 150 + rand() % 400);   // clutter
      for (int k = 0; k < 4; k++) add(tx + 600 + k * 300, -300, 800);                // table top: above the band
      GfResult r = gfFrame(g, gn, ex, ey, eth, zx, zy, zz, n, 70, GF_DEF_RANGE_MM);
      if (r.applied) { ex += r.dx; ey += r.dy; eth += r.dth; fixes++; }
      if (tx == 3500) { errAcross = ey - ty; errHead = eth * RAD_TO_DEG; errAlong = ex - tx; }
    }
    printf("   after 3.5 m along one wall: across %.0f mm (was 120), heading %.2f deg (was 3), along %.0f mm (was -100)\n",
           errAcross, errHead, errAlong);
    printf("   after 6 m, wall ahead seen: across %.0f, heading %.2f deg, along %.0f mm; %d corrections, %lu ambiguous, %lu bad fits\n",
           ey - ty, eth * RAD_TO_DEG, ex - tx, fixes, (unsigned long)g.st.ambiguous, (unsigned long)g.st.badFit);
    check(fabsf(errAcross) < 30 && fabsf(errHead) < 0.7f, "a side wall corrects the distance to it and the heading");
    check(fabsf(errAlong + 100) < 60, "a side wall alone does not move the robot along it");
    check(fabsf(ey - ty) < 30 && fabsf(eth) < 0.7f * DEG_TO_RAD && fabsf(ex - tx) < 40, "a crossing wall ahead corrects the position along the way");

    // a corridor that is 60 mm narrower than drawn, its walls not quite parallel in the plan (0.07 deg):
    // the robot settles in the middle and does not move along the corridor
    static NavGraph gc; navInit(gc);
    for (const char* l : {"NAV 2", "NODE 0 0 0 0 home", "GUIDE -2000 700 8000 712 0 -1", "GUIDE -2000 -700 8000 -700 0 1", "END"})
      navParseLine(gc, l);
    check(navFinish(gc) && gc.nGuides == 2, "the corridor map is read");
    static GuideFix g4; gfInit(g4);
    float cx = 0, cy = 0, cth = 0, maxStep = 0; int nc = 0;
    for (int f = 0; f < 400; f++) {
      cx += 10;
      float zx[64], zy[64], zz[64]; int n = 0;
      for (int k = 0; k < 8; k++) for (int s = -1; s <= 1; s += 2) {
        zx[n] = 600 + k * 200 + ((rand() % 21) - 10); zy[n] = s * 670 + ((rand() % 21) - 10); zz[n] = 300; n++;
      }
      GfResult r = gfFrame(g4, gc, cx, cy, cth, zx, zy, zz, n, 70, GF_DEF_RANGE_MM);
      if (r.applied) { cx += r.dx; cy += r.dy; cth += r.dth; nc++; maxStep = fmaxf(maxStep, hyp(r.dx, r.dy)); }
    }
    printf("   corridor 60 mm too narrow: %d corrections, along %.0f mm, across %.0f mm, largest step %.0f mm\n", nc, cx - 4000, cy, maxStep);
    check(fabsf(cx - 4000) < 60 && fabsf(cy) < 40, "two walls that disagree do not move the robot along them");
    check(maxStep <= GF_MAX_STEP_MM + 1, "while tracking, no step is larger than GF_MAX_STEP_MM");

    // only clutter, and a wall seen from behind: nothing is corrected
    static GuideFix g2; gfInit(g2);
    int wrong = 0;
    for (int f = 0; f < 300; f++) {
      float zx[64], zy[64], zz[64]; int n = 0;
      for (int k = 0; k < 10; k++) { zx[n] = 600 + rand() % 1800; zy[n] = -900 + rand() % 1800; zz[n] = 200 + rand() % 300; n++; }
      for (int k = 0; k < 8; k++) { zx[n] = 600 + k * 200; zy[n] = -1300; zz[n] = 300; n++; }   // a wall at y = -1.3 m
      GfResult r = gfFrame(g2, gn, f * 10.0f, 2300, 0, zx, zy, zz, n, 70, GF_DEF_RANGE_MM);   // behind the y = 1 m guide
      if (r.applied) wrong++;
    }
    printf("   clutter + guide seen from behind: %d corrections, %lu lines without a guide\n", wrong, (unsigned long)g2.st.noGuide);
    check(wrong == 0, "clutter and a guide seen from its back side give no correction");

    // a door 2 m ahead: closed it corrects the position along the way, ajar or open it must not
    static NavGraph gd; navInit(gd);
    for (const char* l : {"NAV 3", "NODE 0 0 0 0 home", "DOOR 2000 -450 2000 450 -1 0 1200 door", "END"}) navParseLine(gd, l);
    check(navFinish(gd) && gd.nDoors == 1, "nav.txt version 3 with a DOOR line is read");
    auto atDoor = [&](float openDeg, float& along, float& head) {      // robot at (800, 0) behind the odometry by 80 mm
      static GuideFix g3; gfInit(g3);
      float px = 880, py = 0, pth = 0; int nfix = 0;
      float a = openDeg * DEG_TO_RAD;
      for (int f = 0; f < 120; f++) {
        float zx[64], zy[64], zz[64]; int n = 0;
        for (int k = 0; k < 16; k++) {                                  // the leaf, hinge at y = -450, opening towards the robot
          float s = 900.0f * (k + 0.5f) / 16, wx = 2000 - s * sinf(a), wy = -450 + s * cosf(a);
          if (fabsf(wy) > (wx - 870) * 0.414f) continue;                // field of view 45 deg
          zx[n] = wx - 800 + ((rand() % 21) - 10); zy[n] = wy + ((rand() % 21) - 10); zz[n] = 300; n++;
        }
        GfResult r = gfFrame(g3, gd, px, py, pth, zx, zy, zz, n, 70, GF_DEF_RANGE_MM);
        if (r.applied) { px += r.dx; py += r.dy; pth += r.dth; nfix++; }
      }
      along = px - 800; head = pth * RAD_TO_DEG;
      return nfix;
    };
    float al, hd;
    int nf = atDoor(0, al, hd);
    printf("   closed door: %d corrections, position off by %.0f mm (was 80), heading %.2f deg\n", nf, al, hd);
    // corrected down to the accuracy of the plan (GF_SIG_Z_MM * GF_MAP_MM), not further
    check(nf >= 1 && fabsf(al) < fmaxf(20.0f, GF_SIG_Z_MM * GF_MAP_MM + 2) && fabsf(hd) < 0.7f, "a closed door ahead corrects the position along the way");
    bool ajarOk = true;
    for (float deg : {1.0f, 2.0f, 3.0f, 5.0f, 8.0f, 20.0f, 90.0f}) {
      int k = atDoor(deg, al, hd);
      printf("   door open by %2.0f deg: %d corrections, position off by %.0f mm (was 80), heading %.2f deg\n", deg, k, al, hd);
      if (deg >= 5) ajarOk = ajarOk && k == 0;
      else ajarOk = ajarOk && fabsf(al) < (deg < 3 ? 35 : 85) && fabsf(hd) < 0.5f;   // 3 deg = the limit: used now and then
    }
    check(ajarOk, "a door ajar by up to 3 deg does not turn the pose or make the position worse, from 5 deg on it is not used");

    // after the pose was set by hand, the old points are forgotten
    gfReset(g2);
    check(g2.nPts == 0 && g2.nFr == 0 && gfBlind(g2) == 0, "gfReset forgets the window");
  }

  printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
