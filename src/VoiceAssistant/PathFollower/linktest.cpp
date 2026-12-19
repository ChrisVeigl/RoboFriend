// Host test of the hub link (src/main.cpp, section HUB LINK): messages to and from the voice assistant,
// the hand-over between the link task and the main loop, file upload, driving over the map graph
// (with a simple model of the robot's motion), and the conversion of files written by firmware 0.4.
// Build and run from the project folder (ArduinoJson comes from the PlatformIO library folder: run
// "pio pkg install" or build the firmware once):
//   g++ -std=gnu++17 -O1 -I test_stubs -I src -I .pio/libdeps/lolin32/ArduinoJson/src -x c++ linktest.cpp -o linktest && ./linktest
// With a folder as argument, every JSON message the robot sent is written there (one file per type)
// so it can be checked with a JSON parser:  ./linktest /tmp/linkmsgs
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

static int fails = 0;
static void check(bool c, const char* what) { printf("%s  %s\n", c ? "PASS" : "FAIL", what); if (!c) fails++; }
static std::vector<std::string> allTxt;

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }
// last text message of a type, "" if none
static std::string lastOf(const char* type) {
  std::string key = std::string("{\"type\":\"") + type + "\"";
  for (int i = (int)ws.txt.size() - 1; i >= 0; i--) if (ws.txt[i].compare(0, key.size(), key) == 0) return ws.txt[i];
  return "";
}
static int countOf(const char* type) {
  std::string key = std::string("{\"type\":\"") + type + "\""; int n = 0;
  for (auto& t : ws.txt) if (t.compare(0, key.size(), key) == 0) n++;
  return n;
}
static void flush() { for (auto& t : ws.txt) allTxt.push_back(t); ws.clear(); }
static void tick(int n = 1, int ms = 20) { for (int i = 0; i < n; i++) { fakeNow += ms; linkTick(); } }
static uint32_t crcOf(const std::string& s) { return crc32buf((const uint8_t*)s.data(), s.size()); }

static void upload(const char* name, const std::string& data, uint32_t crc, size_t chunk = 1000) {
  char b[160]; snprintf(b, sizeof b, "{\"type\":\"file\",\"name\":\"%s\",\"size\":%zu,\"crc\":%lu}", name, data.size(), (unsigned long)crc);
  ws.text(b);
  for (size_t a = 0; a < data.size() && fileBuf; a += chunk) ws.binary("FILE" + data.substr(a, chunk));
}

static void cmd(const char* c) {                             // a command from the hub, executed by the main loop
  char b[200]; snprintf(b, sizeof b, "{\"type\":\"cmd\",\"c\":\"%s\"}", c);
  ws.text(b); processLinkRequests();
}
static std::string lastEvent() { return evBuf[(evSeq - 1) % EV_N]; }
// The robot does what the follower commands (no slip, free view) until it is idle again. Returns the ticks used.
static int drive(int maxTicks) {
  int i = 0;
  for (; i < maxTicks && state != ST_IDLE; i++) {
    fakeNow += 20; g_tofLastMs = fakeNow; g_tofSeq++;
    runState();
    pose.th += cmdW * 0.02f;
    pose.x += cmdV * cosf(pose.th) * 0.02f; pose.y += cmdV * sinf(pose.th) * 0.02f;
  }
  return i;
}

static const char* NAV_OK =
    "# test\nNAV 1\nMAPPOSE 2000 3000 90\n"
    "NODE 0 0 0 0 home\nNODE 1 1000 0 - Living room\nNODE 2 1000 1000 45.0 Kitchen\n"
    "EDGE 0 0 1 2\nV 0 0\nV 1000 0\n"
    "EDGE 1 1 2 2\nV 1000 0\nV 1000 1000\nEND\n";

int main(int argc, char** argv) {
  allocBuffers(); settingsDefaults(); paramsDefaults(); floorRefDefaults(); floorFallback();

  // ---------- files of firmware 0.4 are converted ----------
  {
    // settings: the same fields followed by 196 bytes of WiFi settings, old magic
    Settings o = cfg; o.magic = SETTINGS_MAGIC_V4; o.vCruise = 222; o.cliffOn = 0; o.resumeMs = 1234;
    std::string f((const char*)&o, sizeof(o)); f.append(SETTINGS_V4_EXTRA, 'w');
    LittleFS.files["/settings.bin"] = f;
    int rc = loadSettings();
    check(rc == 2 && cfg.magic == SETTINGS_MAGIC && fabsf(cfg.vCruise - 222) < 0.01f && cfg.cliffOn == 0 && cfg.resumeMs == 1234,
          "settings.bin of firmware 0.4 is converted (WiFi fields dropped)");
    saveSettings();
    check(LittleFS.files["/settings.bin"].size() == sizeof(Settings) && loadSettings() == 1, "converted settings are stored in the new size");
    {
      Settings o6 = cfg; o6.magic = SETTINGS_MAGIC_V6; o6.guideOn = 0; o6.sideGuideOn = 0; o6.vCruise = 199;
      LittleFS.files["/settings.bin"] = std::string((const char*)&o6, sizeof(o6));
      check(loadSettings() == 3 && cfg.magic == SETTINGS_MAGIC && cfg.guideOn && cfg.sideGuideOn && fabsf(cfg.vCruise - 199) < 0.01f,
            "settings.bin of firmware 0.6.0 is kept; the wall sweep switches become the guide correction (on)");
      o6.magic = SETTINGS_MAGIC_V7; o6.vCruise = 188;
      LittleFS.files["/settings.bin"] = std::string((const char*)&o6, sizeof(o6));
      check(loadSettings() == 3 && cfg.guideOn && fabsf(cfg.vCruise - 188) < 0.01f, "settings.bin of firmware 0.6.1 is converted the same way");
      o6.magic = SETTINGS_MAGIC_V8; o6.guideOn = 0; o6.sideGuideOn = 0; o6.vCruise = 177;
      LittleFS.files["/settings.bin"] = std::string((const char*)&o6, sizeof(o6));
      check(loadSettings() == 4 && cfg.magic == SETTINGS_MAGIC && !cfg.guideOn && cfg.sideGuideOn && fabsf(cfg.vCruise - 177) < 0.01f,
            "settings.bin of firmware 0.7 to 0.9.1 is kept; the side corrections are on");
    }
    LittleFS.files["/settings.bin"] = "garbage";
    check(loadSettings() == 0 && cfg.guideOn && cfg.sideGuideOn, "the guide correction and the side corrections are on by default");
    check(loadSettings() == 0 && fabsf(cfg.vCruise - DEF_V_CRUISE_MM_S) < 0.01f, "unreadable settings fall back to the defaults");

    // path.bin up to firmware 0.6: every mark with a wall scan; 0.4: 16 marks, 0.5 / 0.6: 32 marks
    struct OldLine { float th, rho, len; uint16_t n; };
    struct OldMark { char name[16]; uint16_t idx; float x, y, th; float cx, cy; uint8_t nLines; OldLine lines[6]; };
    struct OldPath { uint32_t magic; uint16_t nPts; uint8_t nMarks; uint8_t runs; Pt pts[MAX_POINTS]; OldMark marks[MAX_MARKS]; };
    static_assert(sizeof(OldMark) == MARK_V6_BYTES, "layout of the marks of firmware 0.6");
    static_assert(offsetof(OldPath, marks) == offsetof(PathData, marks), "the points of path.bin keep their place");
    for (int marks : {16, 32}) {
      static OldPath old; memset(&old, 0, sizeof(old)); old.magic = PATH_MAGIC_V6; old.runs = 2; old.nPts = 40; old.nMarks = marks == 16 ? 16 : 20;
      for (int i = 0; i < 40; i++) { old.pts[i].x = i * 50.0f; old.pts[i].y = 7; }
      for (int i = 0; i < old.nMarks; i++) { snprintf(old.marks[i].name, 16, "m%d", i); old.marks[i].idx = i * 2; old.marks[i].x = i * 100.0f;
                                             old.marks[i].y = -i; old.marks[i].th = 0.01f * i; old.marks[i].nLines = i % 4; old.marks[i].cx = 99; }
      size_t sz = offsetof(OldPath, marks) + marks * sizeof(OldMark);
      LittleFS.files["/path.bin"] = std::string((const char*)&old, sz);
      int pr = loadPath();
      int k = old.nMarks - 1;
      check(pr == (marks == 16 ? 2 : 3) && path.magic == PATH_MAGIC && path.nMarks == old.nMarks && path.nPts == 40 && path.runs == 2 &&
            !strcmp(path.marks[k].name, old.marks[k].name) && path.marks[k].idx == 2 * k && fabsf(path.marks[k].x - 100.0f * k) < 0.01f &&
            fabsf(path.marks[k].y + k) < 0.01f && fabsf(path.marks[k].th - 0.01f * k) < 1e-6f && path.marks[k + 1].name[0] == 0 &&
            fabsf(path.pts[39].x - 1950) < 0.01f,
            marks == 16 ? "path.bin of firmware 0.4 (16 marks) is loaded with all marks and points"
                        : "path.bin of firmware 0.6 (32 marks with wall scans) is loaded with all marks and points");
      savePath();
      check(LittleFS.files["/path.bin"].size() == sizeof(PathData) && loadPath() == 1 && path.nMarks == old.nMarks, "converted path is stored in the new size");
    }
    check(MAX_MARKS == NAV_MAX_NODES && MAX_MARKS == 32, "MAX_MARKS equals NAV_MAX_NODES (32)");
    LittleFS.files["/path.bin"] = std::string(1000, 'x');
    check(loadPath() == 0 && path.nMarks == 0, "a path file of an unknown size is ignored");
  }

  // ---------- a small route for the following tests ----------
  memset(&path, 0, sizeof(path)); path.magic = PATH_MAGIC; path.runs = 1;
  for (int i = 0; i < 900; i++) { path.pts[i].x = i * 50.0f; path.pts[i].y = (i > 30) ? (i - 30) * 50.0f : 0; }
  path.nPts = 900; path.nMarks = 3;
  strcpy(path.marks[0].name, "home");    path.marks[0].idx = 0;
  strcpy(path.marks[1].name, "kitchen"); path.marks[1].idx = 30; path.marks[1].x = 1500; path.marks[1].th = 1.2f;
  strcpy(path.marks[2].name, "bad\"na\\me\n"); path.marks[2].idx = 899; path.marks[2].x = 1500; path.marks[2].y = 1450;
  pose.x = 1234; pose.y = -56; pose.th = 0.5f; state = ST_IDLE; curIdx = 12;
  emit("{\"event\":\"hello\",\"note\":\"quote \\\" and backslash \\\\ inside\"}");

  // ---------- connection ----------
  g_wifiStatus = 0; tick(3);
  check(!wsStarted && ws.host.empty(), "no connection attempt before the WiFi is up");
  g_wifiStatus = WL_CONNECTED; tick(1);
  check(wsStarted && ws.host == SERVER_HOST && ws.port == SERVER_PORT, "connects to the hub from the secrets file");
  ws.connect();
  std::string hello = lastOf("hello");
  check(has(hello, "\"role\":\"robot\"") && has(hello, "\"token\":\"tok\\\"en\"") && has(hello, "\"nodes\":32") &&
        has(hello, "\"edges\":50") && has(hello, "\"marks\":32") && has(hello, "\"fw\":\"" VERSION "\"") && has(hello, "\"guides\":64,\"doors\":24}"),
        "hello carries role, escaped token, firmware version and limits");
  tick(20);
  check(countOf("status") == 0 && countOf("event") == 0, "nothing else is sent before the hub answers");
  ws.text("{\"type\":\"cmd\",\"c\":\"goto kitchen\",\"id\":1}");
  check(!pendingHas, "commands are ignored before the hub has accepted the robot");
  flush();

  ws.text("{\"type\":\"error\",\"message\":\"invalid token\"}");
  processLinkRequests();
  check(!linkUp && has(evBuf[(evSeq - 1) % EV_N], "hub_refused_token"), "a refused token is reported on the console");

  ws.text("{\"type\":\"welcome\",\"sample_rate\":16000,\"mood\":\"neutral\"}");
  check(linkUp, "welcome brings the link up");
  processLinkRequests();
  tick(30);
  std::string st = lastOf("status");
  check(has(st, "\"mem\":{\"free\":151000,\"blk\":98000,\"min\":140000}"), "status reports the heap (free, largest block, lowest)");
  check(has(st, "\"diag\":{\"rst\":") && has(st, "\"stk\":[") && st.back() == '}', "status reports the reset reason and the free stacks, and is complete");
  check(has(st, "\"tofus\":"), "status reports how long a sensor frame takes");
  { // breadcrumb: the newest complete one is used, a half written one is not
    memset(diagRtc, 0, sizeof(diagRtc));
    check(diagNewest(diagRtc) == nullptr, "no breadcrumb after a start without power");
    diagBegin(); fakeNow += 30; diagTick(); fakeNow += 30; diagTick();
    const DiagCrumb* c = diagNewest(diagRtc);
    check(c && c->seq == 2 && c->boots == 1 && c->upMs == fakeNow && c->heapFree == 151000, "the breadcrumb holds the time and the memory");
    diagRtc[0].upMs ^= 1;
    c = diagNewest(diagRtc);
    check(c && c->seq == 1, "a damaged breadcrumb is skipped, the one before is used");
    diagBegin();
    check(diag.boots == 2 && strstr(evBuf[(evSeq - 1) % EV_N], "\"event\":\"before_reset\""), "the next start reports it and counts the starts");
    // a reset on the way: the position comes back, but no goal is taken before it is confirmed
    Pose keep = pose;
    state = ST_FOLLOW; setPose(12471, 2766, 24.4f * DEG_TO_RAD); fakeNow += 30; diagTick();
    state = ST_IDLE; diagBegin();
    diagUnplanned = true; startPose();
    check(poseUnsure == 1 && fabsf(pose.x - 12471) < 1 && fabsf(pose.y - 2766) < 1 && fabsf(pose.th * RAD_TO_DEG - 24.4f) < 0.1f,
          "after a brownout the robot continues at its last position");
    int cal = P.calibrated; bool tofWas = tofAvailable; P.calibrated = 1; tofAvailable = true; fm.fitted = true;
    char g[] = "goto kitchen"; handleCommand(g);
    check(state == ST_IDLE && strstr(evBuf[(evSeq - 1) % EV_N], "position_unconfirmed"), "... but takes no goal yet");
    char cf[] = "confirm"; handleCommand(cf);
    check(poseUnsure == 0, "... until the position is confirmed");
    memset(&diagOld, 0, sizeof(diagOld)); startPose();
    char cf2[] = "confirm"; handleCommand(cf2);
    check(poseUnsure == 2 && navAt == -1, "without a stored state the position is unknown and cannot be confirmed");
    diagUnplanned = false; startPose();
    check(poseUnsure == 0 && pose.x == 0 && pose.y == 0, "a normal start is on the homebase");
    P.calibrated = cal; tofAvailable = tofWas; setPose(keep.x, keep.y, keep.th); curIdx = 12; curIdxStale = false; }
  check(has(st, "\"s\":\"IDLE\"") && has(st, "\"x\":1234") && has(st, "\"y\":-56") && has(st, "\"th\":28.6") && has(st, "\"nm\":3") &&
        has(st, "\"nav\":{\"ok\":0"), "status carries state, pose in mm / degrees and the map state");
  check(countOf("event") >= 2 && has(lastOf("event"), "\\\"link\\\":\\\"up\\\""), "recent events are sent, the link-up note included");
  std::string pth = lastOf("path");
  check(has(pth, "\"n\":900") && has(pth, "\"nb\":0") && has(pth, "\"n\":\"kitchen\"") && has(pth, "\"n\":\"bad_na_me_\"") && has(pth, "\"idx\":899"),
        "path header carries the point count and the marks (names made safe)");
  {
    size_t pts = 0; bool tags = true, order = true; int expectFirst = 0;
    for (auto& b : ws.bin) {
      if (b.compare(0, 4, "PATH")) { tags = false; continue; }
      int first = (uint8_t)b[4] | ((uint8_t)b[5] << 8);
      if (first != expectFirst) order = false;
      size_t n = (b.size() - 6) / 4; pts += n; expectFirst += (int)n;
      if (b.size() > 6 + LINK_CHUNK_PTS * 4) tags = false;
    }
    const std::string& last = ws.bin.back();
    int16_t lx = (int16_t)((uint8_t)last[last.size() - 4] | ((uint8_t)last[last.size() - 3] << 8));
    int16_t ly = (int16_t)((uint8_t)last[last.size() - 2] | ((uint8_t)last[last.size() - 1] << 8));
    check(tags && order && pts == 900 && ws.bin.size() == 3 && lx == 4495 && ly == 4345, "path points arrive in 3 binary frames, in order, in centimetres");
  }
  std::string se = lastOf("settings");
  char vc[64]; snprintf(vc, sizeof vc, "\"vCruise\":{\"v\":%d,\"mn\":40,\"mx\":400}", (int)DEF_V_CRUISE_MM_S);
  check(has(se, vc) && has(se, "\"cliffOn\":{\"v\":1}") && !has(se, "ssid"),
        "settings are sent after the welcome (no WiFi settings any more)");
  check(countOf("scan") == 0, "no wall points are sent while there are none");
  flush();

  // ---------- recording of the distance sensor ("tofrec") ----------
  {
    bool tofWas = tofAvailable; tofAvailable = true;
    flush(); g_tofSeq++; tick(30);
    check(ws.bin.empty() && has(lastOf("status"), "\"rec\":0"), "no sensor frames are sent unless recording is on");
    sideOn[0] = true; sideStore.s[0].yawCal = 1; sideStore.s[0].yawSigDeg = 0.3f; sideM[0].yawDeg = -89.5f;
    cmd("tofrec on");
    check(has(lastEvent(), "\"side\":{\"right\":{\"yaw_deg\":-89.50,\"yawcal\":1,\"yaw_sig_deg\":0.30}}"),
          "tofrec on reports the side sensors' yaw and its calibration (for the recording's header)");
    sideOn[0] = false; sideStore.s[0].yawCal = 0;
    cmd("tofrec on");
    check(has(lastEvent(), "\"side\":{}"), "... nothing without side sensors");
    setPose(1234, -56, 0.5f); g_tofYaw = g_yaw;                          // the heading comes from the gyro at frame time
    g_frameUs[0] = micros();
    floorFallback();
    for (int i = 0; i < 64; i++) { g_tofSnap[i] = 0; g_tofSt[i] = 255; }
    g_tofSnap[3 * 8 + 3] = 1000; g_tofSt[3 * 8 + 3] = 5;                 // one zone near the centre sees something 1 m away
    flush(); g_tofSeq++; tick(3);
    bool one = ws.bin.size() == 1 && ws.bin[0].size() == TOFREC_BYTES && ws.bin[0].substr(0, 4) == "TOFR";
    check(one, "recording on: one frame per sensor frame, 478 bytes");
    if (!one) printf("   %zu frames, first %zu bytes, last event %s\n", ws.bin.size(), ws.bin.empty() ? 0 : ws.bin[0].size(), lastEvent().c_str());
    if (one) {
      const uint8_t* f = (const uint8_t*)ws.bin[0].data();
      auto i16 = [&](int o) { return (int)(int16_t)(f[o] | (f[o + 1] << 8)); };
      auto i32 = [&](int o) { return (int32_t)(f[o] | (f[o + 1] << 8) | (f[o + 2] << 16) | ((uint32_t)f[o + 3] << 24)); };
      const uint8_t* z = f + TOFREC_HEAD + (3 * 8 + 3) * 7;
      int zx = (int16_t)(z[1] | (z[2] << 8)), zy = (int16_t)(z[3] | (z[4] << 8));
      // a 1 m echo near the centre, seen with the reference pitch (+-6 deg for the zone's own angle)
      int zMin = (int)(1000.0f * cosf((fabsf(floorRef.pitchDeg) + 6.0f) * DEG_TO_RAD)) + (int)cfg.tofOffsetX;
      int zMax = 1010 + (int)cfg.tofOffsetX;
      check(i32(8) == 1234 && i32(12) == -56 && abs(i16(16) - (int)lroundf(0.5f * RAD_TO_DEG * 100)) <= 2 && f[18] == (uint8_t)state,
            "the frame carries the pose and the state");
      check(z[0] == 5 && zx > zMin && zx < zMax && abs(zy) < 120 && f[TOFREC_HEAD] == 255 && i16(TOFREC_HEAD + 1) == 0,
            "a valid zone is a point in the robot frame (sensor offset added); zones without a distance are empty");
      if (z[0] != 5 || zx <= zMin || zx >= zMax || abs(zy) >= 120)
        printf("   zone status %d at (%d, %d) mm, expected x %d..%d mm\n", z[0], zx, zy, zMin, zMax);
    }
    check(has(lastOf("status"), "\"rec\":1") || (tick(30), has(lastOf("status"), "\"rec\":1")), "status shows that the recording is on");
    cmd("tofrec off"); flush(); g_tofSeq++; tick(3);
    check(ws.bin.empty() && has(lastEvent(), "\"tofrec\",\"on\":0"), "tofrec off ends it");
    tofAvailable = tofWas;
  }

  // ---------- the pose at the time a frame was measured (INT) ----------
  {
    Pose keepP = pose, keepR = rawPose;
    int keepN = rawHistN;
    rawHistN = 0;
    rawPose = {0, 0, 0};       rawHistAdd(1000000);
    rawPose = {100, 0, 0};     rawHistAdd(1020000);
    rawPose = {200, 0, 0};     rawHistAdd(1040000);
    pose = {5000, 3000, (float)M_PI / 2};                 // corrected: the odometry frame turned by 90 degrees
    Pose p, r;
    poseAt(1010000, p, r);
    check(fabsf(r.x - 50) < 0.01f && fabsf(p.x - 5000) < 0.01f && fabsf(p.y - 2850) < 0.01f,
          "a frame 30 ms old: the pose then, back by what the odometry drove since, in the pose's frame");
    poseAt(1050000, p, r);
    check(fabsf(p.y - 3000) < 0.01f && fabsf(r.x - 200) < 0.01f, "a frame newer than the history: the pose now");
    poseAt(900000, p, r);
    check(fabsf(r.x) < 0.01f && fabsf(p.y - 2800) < 0.01f, "older than the history: its oldest entry");
    pose = keepP; rawPose = keepR; rawHistN = keepN;
  }
  flush();

  // status rate
  tick(100, 20);                                             // 2 s idle
  int idleN = countOf("status"); flush();
  state = ST_FOLLOW; navMark = 1; strcpy(goal.name, "kitchen"); tick(100, 20); int movN = countOf("status");
  check(idleN >= 3 && idleN <= 5 && movN >= 18 && movN <= 21, "status: 2 per second when idle, 10 per second while driving");
  check(has(lastOf("status"), "\"tgt\":\"kitchen\"") && has(lastOf("status"), "\"s\":\"FOLLOW\""), "status names the target while driving");
  int pathFrames = countOf("path"); state = ST_IDLE; flush();
  check(pathFrames == 0, "the path is only sent again when it changes");
  pathVer++; tick(2); check(countOf("path") == 1, "a changed path is sent again"); flush();

  // wall points matched to guide surfaces
  gf->nHits = GF_MAX_HITS; for (int i = 0; i < GF_MAX_HITS; i++) { gf->hits[i].x = i; gf->hits[i].y = -i * 0.5f; }
  hitVer++; tick(2);
  { size_t pts = 0; for (auto& b : ws.bin) if (!b.compare(0, 4, "SCAN")) pts += (b.size() - 6) / 4;
    char want[32]; snprintf(want, sizeof want, "\"n\":%d", GF_MAX_HITS);
    check(has(lastOf("scan"), want) && pts == GF_MAX_HITS, "new wall points are sent with all their points"); }
  flush();
  hitVer++; tick(2);
  check(countOf("scan") == 0, "wall points are sent at most once a second");
  fakeNow += 1000; tick(2);
  check(countOf("scan") == 1, "... and then the newest ones");
  flush();

  // ---------- hand-over: keys, commands, abort ----------
  state = ST_IDLE; teleV = teleW = 0;
  ws.text("{\"type\":\"key\",\"k\":\"8\"}");
  check(g_pendingKey == '8' && state == ST_IDLE && teleV == 0, "a key is queued, not executed by the link task");
  processLinkRequests();
  check(state == ST_MANUAL && teleV > 0, "the main loop executes the key (manual driving when idle)");
  fakeNow += 500; ws.text("{\"type\":\"key\",\"k\":\"8\"}"); processLinkRequests();
  fakeNow += 500; processLinkRequests();
  check(teleV > 0, "repeated keys keep the robot moving");
  fakeNow += 800; processLinkRequests();
  check(teleV == 0 && teleW == 0, "dead-man: the robot stops 0.7 s after the last key");
  ws.text("{\"type\":\"key\",\"k\":\"x\"}"); check(g_pendingKey == 0, "an unknown key is ignored");

  state = ST_IDLE;
  ws.text("{\"type\":\"cmd\",\"c\":\"at kitchen\",\"id\":7}");
  check(pendingHas && has(lastOf("ack"), "\"id\":7,\"ok\":true") && fabsf(pose.x - 1234) < 0.01f, "a command is queued and acknowledged, not executed by the link task");
  ws.text("{\"type\":\"cmd\",\"c\":\"list\",\"id\":8}");
  check(has(lastOf("ack"), "\"id\":8,\"ok\":false,\"err\":\"queue full\""), "a second command is refused while one is queued");
  processLinkRequests();
  check(!pendingHas && fabsf(pose.x - 1500) < 0.01f && curIdx == 30, "the main loop executes the command");
  state = ST_CAL;
  ws.text("{\"type\":\"cmd\",\"c\":\"list\",\"id\":9}");
  check(!pendingHas && has(lastOf("ack"), "\"id\":9,\"ok\":false,\"err\":\"busy\""), "commands are refused while the robot calibrates");
  ws.text("{\"type\":\"key\",\"k\":\"8\"}"); check(g_pendingKey == 0, "keys are refused while the robot calibrates");
  ws.text("{\"type\":\"stop\"}");
  check(g_abortReq, "STOP is accepted while the robot calibrates");
  state = ST_FOLLOW; processLinkRequests();
  check(state == ST_IDLE && !g_abortReq, "the main loop aborts on STOP");
  state = ST_FOLLOW; ws.text("{\"type\":\"cmd\",\"c\":\"!\"}"); processLinkRequests();
  check(state == ST_IDLE, "the command ! stops as well (no id: no acknowledgement needed)");
  ws.text("not json"); ws.text("{\"type\":\"mood\",\"mood\":\"happy\"}"); ws.text("{\"type\":\"state\",\"state\":\"speaking\"}");
  check(!pendingHas && g_pendingKey == 0 && !g_abortReq, "messages for other devices and broken JSON are ignored");
  flush();

  // ---------- settings ----------
  ws.text("{\"type\":\"set\",\"values\":{\"vCruise\":9999,\"cliffOn\":false,\"resumeMs\":1500.4,\"snap\":0,\"nonsense\":5}}");
  check(fabsf(cfg.vCruise - 400.0f) < 0.01f && cfg.cliffOn == 0 && cfg.resumeMs == 1500 && cfg.snap == 0, "settings are limited to their range and applied");
  check(g_settingsDirty, "settings are written to flash by the main loop");
  LittleFS.files.erase("/settings.bin"); processLinkRequests();
  check(!g_settingsDirty && LittleFS.files["/settings.bin"].size() == sizeof(Settings), "the main loop stores the settings");
  tick(2);
  check(has(lastOf("settings"), "\"vCruise\":{\"v\":400,") && has(lastOf("settings"), "\"cliffOn\":{\"v\":0}"), "the robot answers with the values in use");
  flush();
  ws.text("{\"type\":\"get\",\"what\":\"settings\"}"); ws.text("{\"type\":\"get\",\"what\":\"path\"}"); tick(2);
  check(countOf("settings") == 1 && countOf("path") == 1, "settings and path can be requested again");
  flush();

  // ---------- file upload ----------
  std::string navTxt = NAV_OK;
  upload("nav.txt", navTxt, crcOf(navTxt), 50);
  check(has(lastOf("file_ok"), "\"name\":\"nav.txt\"") && LittleFS.files["/nav.txt"] == navTxt && !LittleFS.exists("/nav.txt.tmp"),
        "nav.txt sent in pieces is checked and stored");
  check(g_navReloadReq && !navLoaded, "the main loop is asked to load the new map");
  processLinkRequests();
  check(navLoaded && nav.nNodes == 3 && nav.nEdges == 2 && navCrc == crcOf(navTxt), "the main loop loads the map graph");
  check(has(evBuf[(evSeq - 1) % EV_N], "nav_loaded"), "loading the map is reported as an event");
  tick(30);
  { char want[96]; snprintf(want, sizeof want, "\"nav\":{\"ok\":1,\"crc\":%lu,\"nodes\":3,\"edges\":2,\"grid\":0,\"guides\":0,\"doors\":0}", (unsigned long)crcOf(navTxt));
    check(has(lastOf("status"), want), "status reports the stored map (CRC, size)"); }
  flush();

  upload("nav.txt", navTxt, crcOf(navTxt) + 1);
  check(has(lastOf("file_error"), "crc_mismatch") && LittleFS.files["/nav.txt"] == navTxt, "a wrong CRC is refused, the stored file stays");
  std::string broken = navTxt; broken.replace(broken.find("EDGE 1 1 2 2"), 12, "EDGE 1 1 9 2");
  upload("nav.txt", broken, crcOf(broken));
  check(has(lastOf("file_error"), "\"name\":\"nav.txt\"") && LittleFS.files["/nav.txt"] == navTxt && fileBuf == nullptr, "an invalid map is refused, the stored file stays");
  std::string noEnd = navTxt.substr(0, navTxt.size() - 4);
  upload("nav.txt", noEnd, crcOf(noEnd));
  check(countOf("file_error") == 3 && LittleFS.files["/nav.txt"] == navTxt, "a cut-off map is refused");
  flush();

  ws.text("{\"type\":\"file\",\"name\":\"settings.bin\",\"size\":10,\"crc\":0}");
  check(has(lastOf("file_error"), "unknown_file") && !fileBuf, "only nav.txt and grid.bin can be uploaded");
  ws.text("{\"type\":\"file\",\"name\":\"nav.txt\",\"size\":99999999,\"crc\":0}");
  check(has(lastOf("file_error"), "bad_size") && !fileBuf, "an oversized file is refused");
  state = ST_FOLLOW; upload("nav.txt", navTxt, crcOf(navTxt));
  check(has(lastOf("file_error"), "robot_not_idle") && !fileBuf, "no upload while the robot drives");
  state = ST_IDLE; flush();

  ws.text("{\"type\":\"file\",\"name\":\"nav.txt\",\"size\":100,\"crc\":0}");
  ws.binary("FILE" + std::string(40, 'a'));
  check(fileBuf && fileGot == 40, "an upload in progress collects the pieces");
  tick(10, 100); check(fileBuf != nullptr, "a slow upload is kept for a while");
  tick(60, 100);
  check(!fileBuf && has(lastOf("file_error"), "timeout"), "an upload that stops is dropped after 5 s");
  ws.text("{\"type\":\"file\",\"name\":\"nav.txt\",\"size\":10,\"crc\":0}");
  ws.binary("FILE" + std::string(40, 'a'));
  check(!fileBuf && has(lastOf("file_error"), "too_much_data"), "more data than announced is refused");
  ws.binary("FILE" + std::string(40, 'a')); ws.binary("xx");
  check(!fileBuf, "data without an announced file is ignored");
  flush();

  // grid.bin: header (NAVG, version, width, height, cell mm) + bits, as written by nav_model.export_grid
  {
    NavGrid gr; std::string bad(64, 'z');
    upload("grid.bin", bad, crcOf(bad));
    check(has(lastOf("file_error"), "bad_grid_file"), "an invalid grid is refused");
    if (argc > 2) {
      FILE* f = fopen(argv[2], "rb"); std::string g;
      if (f) { char b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) g.append(b, n); fclose(f); }
      upload("grid.bin", g, crcOf(g), 4096);
      check(has(lastOf("file_ok"), "grid.bin") && LittleFS.files["/grid.bin"] == g, "the exported grid.bin is accepted and stored");
      processLinkRequests();
      check(navGridBytes == g.size() && navGridInit(gr, (const uint8_t*)g.data(), g.size()), "the stored grid is noted");
    }
  }
  flush();

  // ---------- driving over the map graph ----------
  // map: home (0,0) - Living room (1000,0, no heading) - Kitchen (1000,1000, heading 45 deg)
  {
    P.calibrated = 1; tofAvailable = true; cfg.guideOn = 1; cfg.snap = 1; cfg.vCruise = 150; fm.fitted = true;
    g_tofMinMm = 9999; g_cliffMm = 9999;
    state = ST_IDLE; setPose(0, 0, 0); navAtFromPose();
    tick(30);
    check(navAt == 0 && has(lastOf("status"), "\"at\":\"home\""), "status says on which map location the robot stands");
    flush();

    // no floor plane in use: no drive; it is fitted again while the robot stands still
    fm.fitted = false;
    cmd("goto kitchen");
    check(state == ST_IDLE && has(lastEvent(), "floor_not_fitted"), "without a floor plane the robot does not drive by itself");
    {
      FloorModel r; floorMounting(r);
      for (int i = 0; i < 64; i++) {
        float d[3]; zoneDir(i / 8, i % 8, r.row0Top, d, r.transposed);
        float ndu = dot3(r.n, d);
        bool floor = ndu < -0.05f && r.h0 / -ndu < 3500;
        g_tofSnap[i] = floor ? (uint16_t)(r.h0 / -ndu) : 0; g_tofSt[i] = floor ? 5 : 255;
      }
      floorNextMs = fakeNow;
      for (int k = 0; k < 60 && !fm.fitted; k++) { fakeNow += 70; g_tofSeq++; floorRetryTick(); }
      bool ok = false;
      for (int k = 1; k <= 3; k++) ok = ok || has(evBuf[(evSeq - k) % EV_N], "\"floor\":\"retry_ok\"");
      check(fm.fitted && ok, "... until a fit is used, tried again while it stands still");
    }
    cmd("goto kitchen");
    check(state == ST_FOLLOW && navOnMap && routeN == 41 && goal.node == 2 && has(lastEvent(), "\"map\":1") &&
          has(lastEvent(), "\"from\":\"home\"") && has(lastEvent(), "\"len_mm\":2000"),
          "goto finds the way over the map graph (the map comes before the taught route)");
    tick(10);
    { size_t pts = 0; for (auto& b : ws.bin) if (!b.compare(0, 4, "PATH")) pts += (b.size() - 6) / 4;
      check(has(lastOf("path"), "\"src\":\"nav\"") && has(lastOf("path"), "\"n\":41") && pts == 41 &&
            has(lastOf("status"), "\"src\":\"nav\"") && has(lastOf("status"), "\"tgt\":\"Kitchen\""),
            "the hub gets the map route and the name of the goal"); }
    flush();
    int used = drive(4000);
    check(state == ST_IDLE && hyp(pose.x - 1000, pose.y - 1000) < 1.0f && fabsf(wrapPi(pose.th) * RAD_TO_DEG - 45) < 5 && navAt == 2,
          "the robot follows the route, arrives and turns to the heading of the location");
    check(used < 1500 && has(lastEvent(), "\"event\":\"arrived\"") && has(lastEvent(), "\"mark\":\"Kitchen\"") && has(lastEvent(), "\"map\":1"),
          "arrival is reported (2 m in less than 30 s)");
    tick(30);
    check(has(lastOf("path"), "\"src\":\"path\"") && has(lastOf("status"), "\"at\":\"Kitchen\"") && has(lastOf("status"), "\"tgt\":\"\""),
          "after the arrival the hub gets the taught route again");
    flush();

    // stopped on the way: the next goto starts from where the robot stands
    cmd("goto home"); drive((int)((PI / W_MAX + 450.0f / V_CRUISE_MM_S) * 50.0f));   // turn ~180 deg, then ~450 mm (50 ticks/s)
    ws.text("{\"type\":\"stop\"}"); processLinkRequests();
    float sx = pose.x, sy = pose.y;
    check(state == ST_IDLE && navAt < 0 && hyp(sx - 1000, sy - 1000) > 300 && hyp(sx, sy) > 300, "STOP halts the robot between two locations");
    if (!(state == ST_IDLE && navAt < 0 && hyp(sx - 1000, sy - 1000) > 300 && hyp(sx, sy) > 300))
      printf("   state %d, navAt %d, stopped at (%.0f, %.0f): %.0f mm from the start, %.0f mm from home\n", (int)state, navAt, sx, sy, hyp(sx - 1000, sy - 1000), hyp(sx, sy));
    tick(5); check(has(lastOf("path"), "\"src\":\"path\""), "a stopped map route is taken off the hub's map"); flush();
    cmd("goto living room");
    check(state == ST_FOLLOW && has(lastEvent(), "\"from\":\"\"") && routeN > 1 && routeN < 20 &&
          hyp(mapRoute[0].x - sx, mapRoute[0].y - sy) < 150, "a new goto starts at the nearest point of the paths");
    float thBefore = 0; drive(4000); thBefore = pose.th;
    check(state == ST_IDLE && hyp(pose.x - 1000, pose.y) < 1.0f && navAt == 1 && fabsf(pose.th - thBefore) < 1e-6f,
          "a location without a heading is reached without a final turn");
    cmd("goto living room"); drive(50);
    check(state == ST_IDLE && has(lastEvent(), "arrived"), "goto to the location the robot stands on arrives at once");

    // far from every path
    setPose(5000, 5000, 0); navAtFromPose(); cmd("goto home");
    check(state == ST_IDLE && navAt < 0 && has(lastEvent(), "not_near_a_path"), "far from all paths the robot refuses to drive");
    cmd("place 2500 -400 135");
    check(hyp(pose.x - 2500, pose.y + 400) < 0.01f && fabsf(pose.th * RAD_TO_DEG - 135) < 0.01f && poseUnsure == 0 &&
          has(lastEvent(), "relocalized_manually") && has(lastEvent(), "\"to_path_mm\""),
          "place <x> <y> <deg> sets the pose anywhere");
    cmd("place 1000 0 -90");
    check(navAt == 1 && fabsf(pose.th * RAD_TO_DEG + 90) < 0.01f, "place on a location: the robot knows it stands there");
    cmd("place 9000 9000 0");
    check(has(lastEvent(), "too far from the paths"), "place far from all paths: told that it cannot drive by the map");
    cmd("place 1 2");
    check(hyp(pose.x - 9000, pose.y - 9000) < 0.01f && has(lastEvent(), "bad_args"), "place without a heading is refused");
    cmd("at Living room @90");
    check(hyp(pose.x - 1000, pose.y) < 0.01f && fabsf(pose.th * RAD_TO_DEG - 90) < 0.01f && navAt == 1 && has(lastEvent(), "\"heading\":\"given\""),
          "at <location> @<deg> sets position and heading");
    setPose(1, 2, 0.3f); cmd("at kitchen");
    check(hyp(pose.x - 1000, pose.y - 1000) < 0.01f && fabsf(pose.th * RAD_TO_DEG - 45) < 0.01f, "at <location> uses the heading of the location");
    setPose(1, 2, 0.3f); cmd("at 1");
    check(hyp(pose.x - 1000, pose.y) < 0.01f && fabsf(pose.th - 0.3f) < 1e-6f && has(lastEvent(), "\"heading\":\"kept\""),
          "at a location without a heading keeps the heading");
    cmd("goto nowhere"); check(state == ST_IDLE && has(lastEvent(), "unknown_location"), "an unknown location is refused");
    P.calibrated = 0; cmd("goto home"); check(state == ST_IDLE && has(lastEvent(), "run_cal_first"), "no driving before the calibration");
    P.calibrated = 1;

    // names only the taught route knows still work
    strcpy(path.marks[2].name, "garage");
    cmd("goto garage");
    check(state == ST_FOLLOW && !navOnMap && route == path.pts && routeN == 900 && has(lastEvent(), "\"map\":0") && curIdx == 20 && !mapRouteShown,
          "a name the map does not know is looked up in the taught route (starting at its nearest point)");
    ws.text("{\"type\":\"stop\"}"); processLinkRequests();

    // guide surfaces: no snapping to the location on arrival, the counters in the status
    {
      std::string gtxt = navTxt;
      gtxt.replace(gtxt.find("NAV 1"), 5, "NAV 2");
      gtxt.replace(gtxt.find("END"), 3, "GUIDE 0 600 1500 600 0 -1\nEND");
      LittleFS.files["/nav.txt"] = gtxt; loadNavFiles(false);
      check(navLoaded && nav.nGuides == 1 && nav.version == 2, "a map with guide surfaces is loaded");
      tick(60);
      check(has(lastOf("status"), "\"guides\":1,\"doors\":0}") && has(lastOf("status"), "\"gf\":{\"on\":1,"), "status reports the guide surfaces");
      cmd("at home"); cmd("goto living room"); drive(4000);
      check(state == ST_IDLE && navAt == 1 && has(lastEvent(), "\"guide_fixes\":") && hyp(pose.x - 1000, pose.y) < ARRIVE_TOL_MM + 5,
            "with guide surfaces the robot arrives as well (the arrival event counts the corrections)");
      cmd("guide"); check(has(lastEvent(), "\"guide\":{\"on\":1,\"surfaces\":1,"), "guide prints the counters");
      gf->nPts = 5; gf->nFr = 1; cmd("at home");
      check(gf->nPts == 0 && gf->nFr == 0, "at <location> forgets the wall points seen before");
      std::string v1g = navTxt; v1g.replace(v1g.find("END"), 3, "GUIDE 0 600 1500 600 0 -1\nEND");
      LittleFS.files["/nav.txt"] = v1g; loadNavFiles(false);
      check(!navLoaded && nav.nGuides == 0, "GUIDE lines need version 2 of nav.txt");
      LittleFS.files["/nav.txt"] = navTxt; loadNavFiles(false);
      check(navLoaded && nav.nGuides == 0, "a map without guide surfaces has none");
    }

    // names from the editor may contain characters that need escaping in JSON
    // doors: a closed one makes the robot wait at its stop distance, an open one does not
    {
      std::string dtxt = navTxt;                                  // home (0,0) - Living room (1000,0) - Kitchen (1000,1000)
      dtxt.replace(dtxt.find("NAV 1"), 5, "NAV 3");
      dtxt.replace(dtxt.find("END"), 3, "DOOR 550 800 1450 800 0 -1 500 door\nEND");
      LittleFS.files["/nav.txt"] = dtxt; loadNavFiles(false);
      check(navLoaded && nav.nDoors == 1 && nav.version == 3 && nav.doors[0].stop == 500, "a map with a door is loaded");
      tick(60); check(has(lastOf("status"), "\"guides\":0,\"doors\":1}"), "status reports the doors");
      // the sensor sees the closed door (70 mm in front of the axle) once the robot faces it
      auto run = [&](bool closed, int ticks, float poseErr) {
        for (int i = 0; i < ticks && state != ST_IDLE; i++) {
          float ahead = (800 - (pose.y + poseErr)) / fmaxf(sinf(pose.th), 0.1f) - 70;
          g_tofMinMm = sinf(pose.th) > 0.8f && ahead > 0 ? (closed ? ahead : ahead + 900) : 9999;   // open: a wall behind it
          fakeNow += 20; g_tofLastMs = fakeNow; g_tofSeq++; runState();
          pose.th += cmdW * 0.02f; pose.x += cmdV * cosf(pose.th) * 0.02f; pose.y += cmdV * sinf(pose.th) * 0.02f;
        }
      };
      cmd("at home"); cmd("goto kitchen"); run(true, 3000, 0);
      printf("   waits at y = %.0f mm, %.0f mm in front of the door: %s\n", pose.y, 800 - pose.y - 70, lastEvent().c_str());
      check(state == ST_FOLLOW && has(lastEvent(), "\"reason\":\"door\",\"door\":0") && 800 - pose.y - 70 > 480 && 800 - pose.y - 70 < 600,
            "the robot waits at the door's stop distance while it is closed");
      run(false, 4000, 0);
      check(state == ST_IDLE && navAt == 2, "the door opens: the robot drives on and arrives");
      cmd("at home"); uint32_t ev0 = evSeq; cmd("goto kitchen"); run(false, 4000, 0);
      bool waited = false; for (uint32_t e = ev0; e < evSeq; e++) waited |= has(evBuf[e % EV_N], "waiting");
      check(state == ST_IDLE && navAt == 2 && !waited, "an open door with a wall 0.9 m behind it does not stop the robot");
      for (float err : {-250.0f, 250.0f}) {                       // the robot is 25 cm off along the way
        cmd("at home"); cmd("goto kitchen"); run(true, 3000, err);
        float d = 800 - (pose.y + err) - 70;
        printf("   pose off by %.0f mm: waits %.0f mm in front of the door\n", err, d);
        check(state == ST_FOLLOW && d > 300 && d < 600, "with a wrong pose the measured distance still stops the robot in front of the door");
        ws.text("{\"type\":\"stop\"}"); processLinkRequests();
      }
      g_tofMinMm = 9999;
      std::string v2d = dtxt; v2d.replace(v2d.find("NAV 3"), 5, "NAV 2");
      LittleFS.files["/nav.txt"] = v2d; loadNavFiles(false);
      check(!navLoaded && nav.nDoors == 0, "DOOR lines need version 3 of nav.txt");
    }

    std::string odd = "NAV 1\nNODE 0 0 0 0 home\nNODE 1 400 0 - Bad\"na\\me\nEDGE 0 0 1 2\nV 0 0\nV 400 0\nEND\n";
    LittleFS.files["/nav.txt"] = odd; loadNavFiles(false); cmd("at home"); cmd("goto 1"); tick(10);
    check(state == ST_FOLLOW && has(lastOf("status"), "\"tgt\":\"Bad\\\"na\\\\me\""), "location names are escaped in JSON");
    drive(2000); cmd("list"); tick(30);
    check(state == ST_IDLE && has(lastOf("status"), "\"at\":\"Bad\\\"na\\\\me\""), "... also after the arrival");
    flush();
    LittleFS.files["/nav.txt"] = navTxt; loadNavFiles(false);
    tofAvailable = false; state = ST_IDLE; setPose(0, 0, 0); ws.clear();
  }

  LittleFS.failWrites = true;
  upload("nav.txt", navTxt, crcOf(navTxt));
  check(has(lastOf("file_error"), "write_failed") && LittleFS.files["/nav.txt"] == navTxt, "a failed write keeps the stored file");
  LittleFS.failWrites = false; flush();

  // ---------- reboot, disconnect ----------
  ws.text("{\"type\":\"reboot\"}"); processLinkRequests();
  check(g_restarts == 0, "reboot waits half a second (the answer can still be sent)");
  fakeNow += 600; processLinkRequests();
  check(g_restarts == 1, "reboot is executed by the main loop");
  g_rebootReq = false;

  ws.text("{\"type\":\"file\",\"name\":\"nav.txt\",\"size\":100,\"crc\":0}");
  ws.disconnect(); processLinkRequests();
  check(!linkUp && !fileBuf && has(evBuf[(evSeq - 1) % EV_N], "\"link\":\"down\""), "a lost connection is noticed, a running upload dropped");
  flush(); tick(50);
  check(ws.txt.empty() && ws.bin.empty(), "nothing is sent while the link is down");
  ws.text("{\"type\":\"key\",\"k\":\"8\"}"); check(g_pendingKey == 0, "keys are ignored while the link is down");
  ws.connect(); ws.text("{\"type\":\"welcome\"}"); tick(5);
  check(linkUp && countOf("hello") == 1 && countOf("path") == 1 && countOf("settings") == 1 && countOf("scan") == 1,
        "after a reconnect the robot sends hello, path, scan and settings again");
  flush();

  // ---------- the map survives a restart ----------
  navLoaded = false; navCrc = 0; loadNavFiles(false);
  check(navLoaded && nav.nNodes == 3 && navCrc == crcOf(navTxt), "the stored map is loaded at start-up");
  LittleFS.files["/nav.txt"] = "NAV 1\nNODE 0 0 0 0 home\n"; loadNavFiles(false);
  check(!navLoaded && has(evBuf[(evSeq - 1) % EV_N], "nav_file_invalid"), "a damaged stored map is reported and not used");

  if (argc > 1) {                                            // every JSON message, for a check with a real parser
    std::string fn = std::string(argv[1]) + "/messages.jsonl"; FILE* f = fopen(fn.c_str(), "w");
    if (f) { for (auto& t : allTxt) fprintf(f, "%s\n", t.c_str()); fclose(f); printf("wrote %zu messages to %s\n", allTxt.size(), fn.c_str()); }
  }
  printf("%s\n", fails ? "FAILED" : "all tests passed");
  return fails ? 1 : 0;
}
