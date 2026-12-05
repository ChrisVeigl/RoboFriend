// Host test of the web API handlers and the web-to-main-loop hand-over.
// Build and run from the project folder:
//   g++ -std=gnu++17 -O1 -I test_stubs -I src -x c++ webtest.cpp -o webtest && ./webtest
// Responses are written to /tmp/*.json so they can be checked with any JSON parser.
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

static int fails = 0;
static void check(bool c, const char* what){ printf("%s  %s\n", c?"PASS":"FAIL", what); if(!c) fails++; }
static void dump(const char* fn){ FILE* f=fopen(fn,"w"); fwrite(server.out.data(),1,server.out.size(),f); fclose(f); server.out.clear(); }

int main() {
  settingsDefaults(); paramsDefaults();
  memset(&path,0,sizeof(path)); path.magic=PATH_MAGIC; path.runs=1;
  for (int i=0;i<60;i++){ path.pts[i].x=i*50.0f; path.pts[i].y=(i>30)?(i-30)*50.0f:0; } path.nPts=60;
  path.nMarks=3;
  strcpy(path.marks[0].name,"home");    path.marks[0].idx=0;  path.marks[0].nLines=2;
  strcpy(path.marks[1].name,"kitchen"); path.marks[1].idx=30; path.marks[1].x=1500; path.marks[1].th=1.2f; path.marks[1].nLines=3;
  strcpy(path.marks[2].name,"bad\"na\\me\n"); path.marks[2].idx=59; path.marks[2].x=1500; path.marks[2].y=1450;
  pose.x=1234; pose.y=56; pose.th=0.5f; state=ST_FOLLOW; navMark=1; curIdx=12;
  emit("{\"event\":\"hello\",\"note\":\"quote \\\" and backslash \\\\ inside\"}");
  emit("{\"event\":\"arrived\",\"mark\":\"kitchen\",\"scan_corrected\":1}");

  // --- state ---
  server.args["ev"]="0"; apiState(); dump("/tmp/state.json");
  // --- path (idle) ---
  apiPath(); dump("/tmp/path.json");
  // --- path (teaching, with base) ---
  memset(&rec,0,sizeof(rec)); for(int i=0;i<10;i++){rec.pts[i].x=i*50.0f; rec.pts[i].y=0;} rec.nPts=10; rec.nMarks=1; strcpy(rec.marks[0].name,"home");
  state=ST_TEACH; apiPath(); dump("/tmp/path_rec.json");
  // --- scan ---
  scanN=1500; for(int i=0;i<scanN;i++){scanPts[i].x=i; scanPts[i].y=-i*0.5f;} apiScan(); dump("/tmp/scan.json");
  // --- settings get / set ---
  apiSettingsGet(); dump("/tmp/settings.json");
  server.args.clear(); server.args["vCruise"]="9999"; server.args["cliffOn"]="0"; server.args["resumeMs"]="1500.4"; server.args["apPass"]="short";
  apiSettingsSet(); std::string r1=server.out; dump("/tmp/set1.json");
  check(r1.find("\"ok\":false")!=std::string::npos, "AP password shorter than 8 characters is rejected");
  check(fabsf(cfg.vCruise-400.0f)<0.01f && cfg.cliffOn==0 && cfg.resumeMs==1500, "numeric settings clamped / applied");
  server.args.clear(); server.args["apPass"]="longenough"; server.args["staSsid"]="Home\"Net"; server.args["staPass"]="-";
  apiSettingsSet(); std::string r2=server.out; dump("/tmp/set2.json");
  check(r2.find("\"reboot\":1")!=std::string::npos && !strcmp(cfg.apPass,"longenough") && !strcmp(cfg.staSsid,"Home\"Net"), "WiFi settings accepted, reboot requested");
  apiSettingsGet(); dump("/tmp/settings2.json");
  check(g_settingsDirty, "settings are written to flash by the main loop");

  // --- hand-over: keys, commands, abort ---
  state=ST_IDLE; teleV=teleW=0; server.args.clear();
  server.args["k"]="8"; apiKey(); dump("/tmp/key.json");
  check(g_pendingKey=='8', "web key queued, not executed by the web task");
  check(state==ST_IDLE, "web task did not touch the control state");
  processWebRequests();
  check(state==ST_MANUAL && teleV>0, "main loop starts manual driving in idle");
  fakeNow += 900; processWebRequests();
  check(teleV==0 && teleW==0, "dead-man timer stops the robot when keep-alives stop");
  state=ST_FOLLOW; navTarget=30; navDir=1; server.args["k"]="4"; apiKey(); processWebRequests();
  check(state==ST_OVERRIDE, "driving key during a route takes over (override)");
  server.args.clear(); server.args["c"]="mark foo"; apiCmd(); dump("/tmp/cmd.json");
  check(pendingHas, "command queued");
  server.args["c"]="!"; apiCmd(); processWebRequests();
  check(state==ST_IDLE && !pendingHas, "emergency stop aborts everything and drops queued commands");
  state=ST_SCAN; server.args["c"]="teach"; apiCmd(); std::string rb=server.out; dump("/tmp/busy.json");
  check(rb.find("busy")!=std::string::npos && !pendingHas, "commands are refused while the robot is scanning");
  state=ST_IDLE; apiKey(); server.out.clear();
  server.args["c"]="status"; apiCmd(); server.out.clear(); processWebRequests();
  server.args["ev"]="0"; state=ST_IDLE; apiState(); dump("/tmp/state2.json");
  server.args["ev"]="99999"; apiState(); dump("/tmp/state3.json");
  printf("\n%s (%d failed)\n", fails?"SOME TESTS FAILED":"ALL TESTS PASSED", fails);
  return fails?1:0;
}
