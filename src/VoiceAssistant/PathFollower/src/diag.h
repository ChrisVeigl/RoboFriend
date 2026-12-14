// diag.h - why did the robot restart? Reset reason, last state before the reset, stored crash, memory.
//
// Included by main.cpp after emit(). Everything goes out as events / status fields, so the assistant writes it
// to its robot log (AIHub/logs) and nothing has to be connected to the robot while it drives.
//
//   1. {"event":"reset", ...}         the reset reason of the ESP32, at every start
//   2. {"event":"before_reset", ...}  the last "breadcrumb": a few numbers written 50 times a second to the RTC
//                                     memory, which keeps its contents over a crash, a watchdog reset and a restart
//                                     (not when the power or the reset line was the reason)
//   3. {"event":"crash", ...}         the crash stored in the flash partition "coredump": task, cause, call stack.
//                                     fresh 0 = from an earlier start. decode_crash.py turns it into source lines.
//   4. status "diag"                  free stacks, failed allocations, longest pause of the main loop, ...
#pragma once
#ifdef ARDUINO_ARCH_ESP32
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <esp_core_dump.h>
#endif

#define DIAG_MAGIC 0x44494732u

struct DiagCrumb {
  uint32_t magic, seq, boots, upMs;
  uint32_t heapFree, heapBlk, heapMin;       // bytes
  uint32_t stk[3];                           // smallest free stack so far: loop, link, sensors (bytes)
  uint32_t allocFails, allocSize;            // failed memory requests since the start, size of the last one
  uint32_t linkAgoMs, sensAgoMs;             // how long ago these tasks were last alive (a large number: stuck)
  int32_t  x, y, th;                         // mm, 0.01 deg
  uint32_t moving, poseUnsure;
  uint32_t state;
  uint32_t check;                            // sum of the words before it: a half written one is not used
};
static inline float wrapPi(float a);

// Written in turns, so one is complete whenever the reset comes
static RTC_NOINIT_ATTR DiagCrumb diagRtc[2];

static DiagCrumb    diag;                    // the current one
static const char*  diagReason = "?";
static bool         diagUnplanned = false;   // this start follows a crash, a watchdog reset or a brownout: the robot
                                             // is not on the homebase, but where it was then
static DiagCrumb    diagOld;                 // the last state before this start (magic 0: none)
static bool         diagCrashed = false;     // this start follows a crash or a watchdog reset
static TaskHandle_t loopTaskH = nullptr, sensorTaskH = nullptr;
static volatile uint32_t g_linkBeat = 0, g_sensBeat = 0;     // millis() of the last round of these tasks
static volatile uint32_t g_allocFails = 0, g_allocSize = 0;
static volatile uint32_t g_loopMaxMs = 0;    // longest pause between two loop() rounds since the last status

static uint32_t diagSum(const DiagCrumb& c) {
  const uint32_t* w = (const uint32_t*)&c;
  uint32_t s = 0x5A5A5A5Au;
  for (size_t i = 0; i < offsetof(DiagCrumb, check) / 4; i++) s = (s << 5 | s >> 27) ^ w[i];
  return s;
}

// The newest complete breadcrumb, or nullptr
static const DiagCrumb* diagNewest(const DiagCrumb* c) {
  const DiagCrumb* best = nullptr;
  for (int i = 0; i < 2; i++)
    if (c[i].magic == DIAG_MAGIC && c[i].check == diagSum(c[i]) && (!best || (int32_t)(c[i].seq - best->seq) > 0)) best = &c[i];
  return best;
}

#ifdef ARDUINO_ARCH_ESP32
static const char* diagReasonName(bool& crashed) {
  crashed = false;
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power_on";         // also: reset button, USB adapter (the Pi opened the port)
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";         // update, "reboot"
    case ESP_RST_PANIC:     crashed = true; return "crash";
    case ESP_RST_INT_WDT:   crashed = true; return "interrupt_watchdog";
    case ESP_RST_TASK_WDT:  crashed = true; return "task_watchdog";
    case ESP_RST_WDT:       crashed = true; return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";         // supply voltage too low
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

static void diagAllocFailed(size_t size, uint32_t, const char*) { g_allocFails = g_allocFails + 1; g_allocSize = size; }

// The stored crash. It stays in the flash (until the next one), so it can also be read completely over USB.
static void diagCrashReport() {
  if (esp_core_dump_image_check() != ESP_OK) return;
  esp_core_dump_summary_t* s = (esp_core_dump_summary_t*)malloc(sizeof(esp_core_dump_summary_t));
  if (!s) return;
  // an old entry without a plausible code address is not a crash of ours (seen: pc 1ffffffd)
  if (esp_core_dump_get_summary(s) == ESP_OK && (diagCrashed || (s->exc_pc >= 0x40000000u && s->exc_pc < 0x40400000u))) {
    char bt[16 * 9 + 1] = "";
    int n = s->exc_bt_info.depth > 16 ? 16 : (int)s->exc_bt_info.depth, o = 0;
    for (int i = 0; i < n; i++) o += snprintf(bt + o, sizeof(bt) - o, i ? " %08lx" : "%08lx", (unsigned long)s->exc_bt_info.bt[i]);
    emit("{\"event\":\"crash\",\"fresh\":%d,\"task\":\"%.15s\",\"cause\":%lu,\"pc\":\"%08lx\",\"vaddr\":\"%08lx\",\"elf\":\"%.8s\",\"bt\":\"%s\"}",
         diagCrashed ? 1 : 0, s->exc_task, (unsigned long)s->ex_info.exc_cause, (unsigned long)s->exc_pc,
         (unsigned long)s->ex_info.exc_vaddr, (const char*)s->app_elf_sha256, bt);
  }
  free(s);
}
#else
static const char* diagReasonName(bool& crashed) { crashed = false; return "power_on"; }
static void diagCrashReport() {}
#endif

// First thing in setup(), in the loop task
static void diagBegin() {
  loopTaskH = xTaskGetCurrentTaskHandle();
#ifdef ARDUINO_ARCH_ESP32
  heap_caps_register_failed_alloc_callback(diagAllocFailed);
#endif
  diagReason = diagReasonName(diagCrashed);
  diagUnplanned = diagCrashed || !strcmp(diagReason, "brownout");
  const DiagCrumb* old = diagNewest(diagRtc);
  memset(&diagOld, 0, sizeof(diagOld));
  if (old) diagOld = *old;
  memset(&diag, 0, sizeof(diag));
  diag.magic = DIAG_MAGIC;
  diag.seq = old ? old->seq : 0;
  diag.boots = old ? old->boots + 1 : 1;                // starts since the last time without power
  emit("{\"event\":\"reset\",\"reason\":\"%s\",\"crashed\":%d,\"starts\":%lu}", diagReason, diagCrashed ? 1 : 0, (unsigned long)diag.boots);
  if (old)
    emit("{\"event\":\"before_reset\",\"up_s\":%.1f,\"state\":\"%s\",\"x\":%ld,\"y\":%ld,\"free\":%lu,\"blk\":%lu,\"min\":%lu,"
         "\"stk\":[%lu,%lu,%lu],\"alloc_fails\":%lu,\"alloc_size\":%lu,\"link_ago_ms\":%lu,\"sens_ago_ms\":%lu}",
         old->upMs * 0.001f, old->state <= ST_MANUAL ? STATE_NAMES[old->state] : "?", (long)old->x, (long)old->y,
         (unsigned long)old->heapFree, (unsigned long)old->heapBlk, (unsigned long)old->heapMin,
         (unsigned long)old->stk[0], (unsigned long)old->stk[1], (unsigned long)old->stk[2],
         (unsigned long)old->allocFails, (unsigned long)old->allocSize, (unsigned long)old->linkAgoMs, (unsigned long)old->sensAgoMs);
  diagCrashReport();
}

static TaskHandle_t linkTaskHandle = nullptr;

static uint32_t diagStack(TaskHandle_t h) { return h ? (uint32_t)uxTaskGetStackHighWaterMark(h) : 0; }

// Every loop() round: pause of the main loop; every 20 ms the breadcrumb, memory once a second
static void diagTick() {
  static uint32_t last = 0, lastCrumb = 0, lastMem = 0;
  uint32_t now = millis();
  if (last && now - last > g_loopMaxMs) g_loopMaxMs = now - last;
  last = now;
  if (now - lastCrumb < 20) return;
  lastCrumb = now;
  if (!lastMem || now - lastMem >= 1000) {              // these walk through the heap and the stacks
    lastMem = now;
    diag.heapFree = ESP.getFreeHeap(); diag.heapBlk = ESP.getMaxAllocHeap();
    diag.stk[0] = diagStack(loopTaskH); diag.stk[1] = diagStack(linkTaskHandle); diag.stk[2] = diagStack(sensorTaskH);
  }
  diag.heapMin = ESP.getMinFreeHeap();
  diag.upMs = now;
  diag.allocFails = g_allocFails; diag.allocSize = g_allocSize;
  // the other tasks may have set their time after "now" was read
  int32_t la = (int32_t)(now - g_linkBeat), sa = (int32_t)(now - g_sensBeat);
  diag.linkAgoMs = g_linkBeat && la > 0 ? la : 0;
  diag.sensAgoMs = g_sensBeat && sa > 0 ? sa : 0;
  diag.x = (int32_t)lroundf(pose.x); diag.y = (int32_t)lroundf(pose.y);
  diag.th = (int32_t)lroundf(wrapPi(pose.th) * RAD_TO_DEG * 100.0f);
  diag.moving = fabsf(rampV) > 5.0f || fabsf(rampW) > 0.05f;
  diag.poseUnsure = poseUnsure;
  diag.state = (uint32_t)state;
  diag.seq++;
  diag.check = diagSum(diag);
  diagRtc[diag.seq & 1] = diag;
}
