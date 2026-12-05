// Host test of the ToF algorithms (floor fit, obstacle/cliff, RANSAC lines, pose correction).
// Build and run from the project folder:
//   g++ -std=gnu++17 -O1 -I test_stubs -I src -x c++ algotest.cpp -o algotest && ./algotest
#include "soc/gpio_struct.h"
#include <Arduino.h>
#include <Wire.h>
#include <LittleFS.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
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
static void snapshotToMd(float* md, bool* ok) {
  for (int i=0;i<64;i++){ ok[i] = measurementData.target_status[i]==5; md[i]=measurementData.distance_mm[i]; }
}

int main() {
  srand(1);
  settingsDefaults(); paramsDefaults();      // runtime settings must be initialised (setup() does this in the firmware)
  int fails = 0;
  auto check = [&](bool c, const char* what){ printf("%s  %s\n", c?"PASS":"FAIL", what); if(!c) fails++; };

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

  // 3) wall lines + pose correction
  {
    std::vector<Pt> dummy;
    scanN = 0;
    auto addWall = [&](float x0,float y0,float x1,float y1,int n){
      for (int i=0;i<n && scanN<SCAN_MAX_PTS;i++){ float t=(float)i/(n-1);
        float nx=((rand()%2001)-1000)*0.005f, ny=((rand()%2001)-1000)*0.005f;     // +-5 mm noise
        scanPts[scanN].x = x0+t*(x1-x0)+nx; scanPts[scanN].y = y0+t*(y1-y0)+ny; scanN++; } };
    // training frame, scan centre at origin: wall x=1500, wall y=1200, plus clutter
    addWall(1500,-900,1500,900,200); addWall(-800,1200,1400,1200,200);
    for (int i=0;i<40;i++){ scanPts[scanN].x=(rand()%3000)-1500; scanPts[scanN].y=(rand()%3000)-1500; scanN++; }
    Pt trainPts[SCAN_MAX_PTS]; int nTrain = scanN; memcpy(trainPts, scanPts, sizeof(Pt)*nTrain);
    Line st[MAX_LINES]; int ns = extractLines(trainPts, nTrain, 0, 0, st, MAX_LINES);
    printf("   stored lines: %d\n", ns);
    for (int i=0;i<ns;i++) printf("     line %d: normal %.1f deg  dist %.0f  len %.0f pts %u\n", i, st[i].th*RAD_TO_DEG, st[i].rho, st[i].len, st[i].n);
    check(ns >= 2, "RANSAC finds both walls");

    // live frame: odometry is off by rotation 5 deg and shift (-60, 40): x_train = R x_live + t
    float dth = 5.0f*DEG_TO_RAD, tx=-60, ty=40;
    float c=cosf(dth), s=sinf(dth);
    Pt livePts[SCAN_MAX_PTS];
    for (int i=0;i<nTrain;i++){ float X=trainPts[i].x-tx, Y=trainPts[i].y-ty; livePts[i].x= c*X+s*Y; livePts[i].y=-s*X+c*Y; }
    Line lv[MAX_LINES]; int nl = extractLines(livePts, nTrain, 0, 0, lv, MAX_LINES);
    float rdth=0, rtx=0, rty=0, rms=0; int nm=0;
    bool ok = computeCorrection(lv, nl, st, ns, rdth, rtx, rty, nm, rms);
    printf("   recovered: dth=%.2f deg (true 5.00)  t=(%.0f, %.0f) (true -60, 40)  rms=%.1f  matches=%d\n", rdth*RAD_TO_DEG, rtx, rty, rms, nm);
    check(ok && fabsf(rdth*RAD_TO_DEG-5.0f) < 0.7f && fabsf(rtx-tx) < 15 && fabsf(rty-ty) < 15, "pose correction recovered (2 non-parallel walls)");

    // only one wall visible: only the component along its normal is observable
    Line one[1] = { lv[0] };
    float d1=0,x1=0,y1=0,r1=0; int m1=0;
    bool ok1 = computeCorrection(one, 1, st, ns, d1, x1, y1, m1, r1);
    printf("   single line: ok=%d dth=%.2f t=(%.0f, %.0f) matches=%d\n", ok1, d1*RAD_TO_DEG, x1, y1, m1);
    check(ok1 && m1 == 1, "single line still gives a (partial) correction");
  }

  printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
