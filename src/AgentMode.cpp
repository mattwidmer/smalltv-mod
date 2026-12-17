// AgentMode.cpp — pi agent state rendering: animated pixel-art faces.
//
// The display is an AGENT_GRID x AGENT_GRID design grid (default 17x17; each
// cell stretches over its rounded share of the 240x240 panel, ~8.3px). Rows
// are streamed through the gfxBlit* fast path.
//
// Each bridge state maps to a weighted set of animation sequences
// (AgentFaces.h, generated from agent-face/Faces): a sequence is a list of
// clips (each a list of 17x17 frames with per-frame durations) plus a pause
// after each clip. The scheduler picks a sequence with the same least->most
// weighted roll as the desktop scheduler.py: p = weight / (sum of remaining
// weights), heaviest guaranteed last. After a sequence finishes it waits a
// random 3-10 s before picking again for the (possibly new) state.
#include "AgentMode.h"
#include <Arduino_GFX_Library.h>
#include <HTTPClient.h>
#include "Gfx.h"
#include "Net.h"
#include "config.h"
#include "AgentFaces.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#ifndef AGENT_POLL_MS
#define AGENT_POLL_MS 2000
#endif
#ifndef AGENT_HTTP_TIMEOUT_MS
#define AGENT_HTTP_TIMEOUT_MS 1500
#endif
#ifndef AGENT_GRID
#define AGENT_GRID 17 // design grid; 240/AGENT_GRID panel px per cell
#endif

// Agent-face palette. The working green is toned down from C_GREEN so the
// orbiting spark and its halo can glow brighter than the rest of the face.
// All go through gfxTint() like the shared colours, for panel matching.
#define C_AGENT_GREEN gfxTint(0x0600) // dimmed base green (ring + face)
#define C_AGENT_HALO  gfxTint(0x06C0) // soft glow on the spark's neighbours
#define C_AGENT_SPARK gfxTint(0x07E0) // the spark itself, brightest
#define C_AGENT_EYE   gfxTint(0x0700) // eye flash on a bound hit (dimmer than spark)
#define AGENT_BOUNCE_PERIOD_MS 1400   // full top-left->top-right->top-left cycle
#define AGENT_EYE_FLASH_MS 180        // eye glow when the spark hits a bound
#define AGENT_ARC_START 56            // kRingPath index of the top-left bound (2,2)

// Clockwise order of the 64 cells of the shared face ring (the spark's path),
// computed once from the outline bitmap; consecutive entries are 8-adjacent.
static const uint8_t kRingPath[][2] = {
    { 8,0 }, { 9,0 }, { 10,0 }, { 10,1 }, { 11,1 }, { 12,1 }, { 12,2 }, { 13,2 },
    { 14,2 }, { 14,3 }, { 14,4 }, { 15,4 }, { 15,5 }, { 15,6 }, { 16,6 }, { 16,7 },
    { 16,8 }, { 16,9 }, { 16,10 }, { 15,10 }, { 15,11 }, { 15,12 }, { 14,12 }, { 14,13 },
    { 14,14 }, { 13,14 }, { 12,14 }, { 12,15 }, { 11,15 }, { 10,15 }, { 10,16 }, { 9,16 },
    { 8,16 }, { 7,16 }, { 6,16 }, { 6,15 }, { 5,15 }, { 4,15 }, { 4,14 }, { 3,14 },
    { 2,14 }, { 2,13 }, { 2,12 }, { 1,12 }, { 1,11 }, { 1,10 }, { 0,10 }, { 0,9 },
    { 0,8 }, { 0,7 }, { 0,6 }, { 1,6 }, { 1,5 }, { 1,4 }, { 2,4 }, { 2,3 },
    { 2,2 }, { 3,2 }, { 4,2 }, { 4,1 }, { 5,1 }, { 6,1 }, { 6,0 }, { 7,0 },
};
static const int kRingPathLen = (int)(sizeof(kRingPath) / sizeof(kRingPath[0]));

// Ring-only mask ('#' = circle-edge cell): the spark's halo may only light
// these, never the black background inside or outside the circle.
static const char kRingMask[AGENT_GRID][AGENT_GRID + 1] = {
    "......#####......",
    "....###...###....",
    "..###.......###..",
    "..#...........#..",
    ".##...........##.",
    ".#.............#.",
    "##.............##",
    "#...............#",
    "#...............#",
    "#...............#",
    "##.............##",
    ".#.............#.",
    ".##...........##.",
    "..#...........#..",
    "..###.......###..",
    "....###...###....",
    "......#####......",
};

AgentMode g_agentMode;

static String jsonStr(const String& body, const char* key); // defined below

const char* AgentMode::id() const { return "agent"; }
uint8_t AgentMode::modeConst() const { return MODE_AGENT; }

static SemaphoreHandle_t s_stateMutex = nullptr; // guards m_state/m_badge/m_dirty

void AgentMode::begin(const Settings&) {
  m_state          = "boot";
  m_badge          = "none";
  m_dirty          = true;
  m_seq            = nullptr;
  m_step           = 0;
  m_frame          = 0;
  m_stepStartMs    = 0;
  m_waitUntilMs    = 0;
  if (!s_stateMutex) s_stateMutex = xSemaphoreCreateMutex();
  static bool s_taskStarted = false;
  if (!s_taskStarted) {
    s_taskStarted = true;
    // Poll the bridge from its own task: the blocking HTTP GET used to stall
    // the render loop every AGENT_POLL_MS, which is what made the spark stutter.
    xTaskCreate(fetchTaskFn, "agentFetch", 16384, this, 1, nullptr);
  }
}

// Background poll loop: fetch + parse here, publish the new state under mutex.
void AgentMode::fetchTaskFn(void* arg) {
  AgentMode* self = static_cast<AgentMode*>(arg);
  for (;;) {
    String body = self->fetchBody(); // blocking, but off the render thread
    String st    = body.length() ? jsonStr(body, "state") : String();
    String badge = body.length() ? jsonStr(body, "badge") : String();
    if (st.length() == 0) st = "disconnected"; // bridge unreachable
    if (badge.length() == 0) badge = "none";
    if (s_stateMutex) xSemaphoreTake(s_stateMutex, portMAX_DELAY);
    if (st != self->m_state || badge != self->m_badge) {
      self->m_state = st;
      self->m_badge = badge;
      self->m_dirty = true;
    }
    if (s_stateMutex) xSemaphoreGive(s_stateMutex);
    vTaskDelay(pdMS_TO_TICKS(AGENT_POLL_MS));
  }
}

// --- sequence player -------------------------------------------------------
// Picks and plays AgentFaces.h sequences per bridge state.

static uint16_t accTotal(const uint16_t* ms, int n) {
  uint16_t t = 0; for (int i = 0; i < n; i++) t += ms[i]; return t;
}

// Pick a sequence for a state with the weighted least->most roll:
// p = weight / (sum of remaining weights); the heaviest always plays if
// every lighter roll before it failed. (Same rule as scheduler.py.)
static const AgentSeq* pickSequence(const char* state, uint32_t* rnd) {
  auto nextRand = [rnd]() { *rnd = *rnd * 1664525UL + 1013904223UL; return *rnd >> 8; };
  uint16_t remaining = 0;
  for (int i = 0; i < AGENT_SEQ_COUNT; i++)
    if (strcmp(kAgentSeqs[i].state, state) == 0) remaining += kAgentSeqs[i].weight;
  if (!remaining) return nullptr;
  for (int i = 0; i < AGENT_SEQ_COUNT; i++) {
    const AgentSeq* s = &kAgentSeqs[i];
    if (strcmp(s->state, state) != 0) continue;
    if (s->weight == remaining || (nextRand() % remaining) < s->weight) return s;
    remaining -= s->weight;
  }
  return &kAgentSeqs[AGENT_SEQ_COUNT - 1];
}

// Render one frame: '#' = state colour (green when good, red when bad,
// gray otherwise), '.' = background. Same cell tiling as the old renderer.
static void renderFrame(Arduino_GFX* g, const char* const* bmp,
                        bool good, bool bad) {
  if (!g) return;
  const uint16_t bg   = C_BLACK;
  const uint16_t face = good ? C_AGENT_GREEN : (bad ? C_RED : C_GRAY);
  const int W = g->width(), H = g->height();
  int bx[AGENT_GRID + 1], by[AGENT_GRID + 1];
  for (int k = 0; k <= AGENT_GRID; k++) {
    bx[k] = (int)(((long)k * W + AGENT_GRID / 2) / AGENT_GRID);
    by[k] = (int)(((long)k * H + AGENT_GRID / 2) / AGENT_GRID);
  }
  static uint16_t rowBuf[512];
  gfxBlitBegin();
  for (int j = 0; j < AGENT_GRID; j++) {
    for (int i = 0; i < AGENT_GRID; i++) {
      const uint16_t c = (bmp[j][i] == '#') ? face : bg;
      for (int x = bx[i]; x < bx[i + 1] && x < W; x++) rowBuf[x] = c;
    }
    for (int y = by[j]; y < by[j + 1] && y < H; y++) gfxBlitRow(rowBuf, (uint32_t)W);
  }
  gfxBlitEnd();
}

static const char* const (*kClipTables[AGENT_CLIP_COUNT])[AGENT_GRID] = {
    kClip_blink,
    kClip_delight,
    kClip_double_blink,
    kClip_doubt,
    kClip_gasp,
    kClip_glance_down,
    kClip_glance_up,
    kClip_long_blink,
    kClip_look_l_down,
    kClip_look_l_up,
    kClip_look_r_down,
    kClip_look_r_up,
    kClip_mouth_blip,
    kClip_mouth_chew,
    kClip_mouth_hum,
    kClip_mouth_sip,
    kClip_mouth_talk,
    kClip_ready_grin,
    kClip_ready_happy,
    kClip_ready_nod,
    kClip_ready_rest,
    kClip_ready_star,
    kClip_ready_tongue,
    kClip_ready_wink,
    kClip_rest,
    kClip_rest_smile,
    kClip_rest_smirk,
    kClip_shrug,
    kClip_side_scan,
    kClip_sleepy_drift,
    kClip_slow_scan_dn,
    kClip_smile_stretch,
    kClip_think,
    kClip_wince,
    kClip_work_aha,
    kClip_work_blink,
    kClip_work_dart,
    kClip_work_excite,
    kClip_work_focus,
    kClip_work_hmm,
    kClip_work_nod,
    kClip_work_sip,
    kClip_work_think,
    kClip_work_type,
    kClip_yawn,
};
static const uint16_t* const kClipMs[AGENT_CLIP_COUNT] = {
    kClip_blink_ms,
    kClip_delight_ms,
    kClip_double_blink_ms,
    kClip_doubt_ms,
    kClip_gasp_ms,
    kClip_glance_down_ms,
    kClip_glance_up_ms,
    kClip_long_blink_ms,
    kClip_look_l_down_ms,
    kClip_look_l_up_ms,
    kClip_look_r_down_ms,
    kClip_look_r_up_ms,
    kClip_mouth_blip_ms,
    kClip_mouth_chew_ms,
    kClip_mouth_hum_ms,
    kClip_mouth_sip_ms,
    kClip_mouth_talk_ms,
    kClip_ready_grin_ms,
    kClip_ready_happy_ms,
    kClip_ready_nod_ms,
    kClip_ready_rest_ms,
    kClip_ready_star_ms,
    kClip_ready_tongue_ms,
    kClip_ready_wink_ms,
    kClip_rest_ms,
    kClip_rest_smile_ms,
    kClip_rest_smirk_ms,
    kClip_shrug_ms,
    kClip_side_scan_ms,
    kClip_sleepy_drift_ms,
    kClip_slow_scan_dn_ms,
    kClip_smile_stretch_ms,
    kClip_think_ms,
    kClip_wince_ms,
    kClip_work_aha_ms,
    kClip_work_blink_ms,
    kClip_work_dart_ms,
    kClip_work_excite_ms,
    kClip_work_focus_ms,
    kClip_work_hmm_ms,
    kClip_work_nod_ms,
    kClip_work_sip_ms,
    kClip_work_think_ms,
    kClip_work_type_ms,
    kClip_yawn_ms,
};

static const char* kFaceOfflineStatic[AGENT_GRID] = {
    "......#####......",
    "....###...###....",
    "..###.......###..",
    "..#...........#..",
    ".##...........##.",
    ".#.............#.",
    "##..#.#...#.#..##",
    "#....#.....#....#",
    "#...#.#...#.#...#",
    "#...............#",
    "##.....###.....##",
    ".#....#...#....#.",
    ".##...........##.",
    "..#...........#..",
    "..###.......###..",
    "....###...###....",
    "......#####......",
};

void AgentMode::service(const Settings&) {
  uint32_t now = millis();
  String st, badge;
  bool dirty;
  if (s_stateMutex) xSemaphoreTake(s_stateMutex, portMAX_DELAY);
  st = m_state; badge = m_badge; dirty = m_dirty; m_dirty = false;
  if (s_stateMutex) xSemaphoreGive(s_stateMutex);
  const bool good = (st == "working" || st == "answer-ready");
  const bool bad  = (st == "disconnected");

  // State changed (or first paint): (re)arm the player for the new state.
  if (dirty || st != m_lastState) {
    m_lastState = st;
    if (bad || st == "boot") {           // no sequence for these: static face
      renderFrame(gfxDev(), kFaceOfflineStatic, good, bad);
      m_seq = nullptr; m_waitUntilMs = 0;
      return;
    }
    m_seq = pickSequence(st.c_str(), &m_rand);
    m_step = 0; m_frame = 1; m_stepStartMs = now;
    if (m_seq) renderFrame(gfxDev(), kClipTables[m_seq->clip[0]][0], good, bad);
    return;
  }
  if (!m_seq) {
    // waiting out the 3-10 s gap between sequences
    if (m_waitUntilMs && now >= m_waitUntilMs) {
      m_waitUntilMs = 0;
      m_seq = pickSequence(m_lastState.c_str(), &m_rand);
      m_step = 0; m_frame = 1; m_stepStartMs = now;
      if (m_seq) renderFrame(gfxDev(), kClipTables[m_seq->clip[0]][0], good, bad);
    }
    return;
  }

  // Advance the current step: its clip frames on their timers, then its pause.
  const int clip = m_seq->clip[m_step];
  const int nframes = m_seq->nframes[m_step];
  const uint32_t el = now - m_stepStartMs;
  uint16_t acc = 0;
  for (int k = 0; k < m_frame && k < nframes; k++) acc += kClipMs[clip][k];
  if (m_frame < nframes) {
    if (el >= acc) {
      renderFrame(gfxDev(), kClipTables[clip][m_frame], good, bad);
      m_frame++;
    }
  } else if (el >= acc + m_seq->pause[m_step]) {
    m_step++;
    if (m_step >= m_seq->n) {            // sequence done: wait 3-10 s
      m_rand = m_rand * 1664525UL + 1013904223UL;
      m_waitUntilMs = now + 3000 + (m_rand >> 8) % 7001;
      m_seq = nullptr;
    } else {
      m_stepStartMs = now; m_frame = 1;
      renderFrame(gfxDev(), kClipTables[m_seq->clip[m_step]][0], good, bad);
    }
  }
}

void AgentMode::invalidate(const Settings&) { m_dirty = true; }
void AgentMode::wake(const Settings&) {
  String st, badge;
  if (s_stateMutex) xSemaphoreTake(s_stateMutex, portMAX_DELAY);
  st = m_state; badge = m_badge;
  if (s_stateMutex) xSemaphoreGive(s_stateMutex);
  m_dirty = true; // the player repaints on its next service() tick
  (void)st; (void)badge;
}

// --- minimal HTTP + JSON-string parsing (payload is two flat string fields) ---

String AgentMode::fetchBody() {
  if (!netConnected()) return String();
  HTTPClient http;
  http.setTimeout(AGENT_HTTP_TIMEOUT_MS);
  if (!http.begin(String(AGENT_STATE_URL))) return String();
  String out;
  if (http.GET() == 200) out = http.getString();
  http.end();
  return out;
}

static String jsonStr(const String& body, const char* key) {
  String pat = String("\"") + key + "\"";
  int i = body.indexOf(pat);
  if (i < 0) return String();
  i = body.indexOf(':', i + (int)pat.length());
  if (i < 0) return String();
  int q1 = body.indexOf('"', i + 1);
  int q2 = (q1 >= 0) ? body.indexOf('"', q1 + 1) : -1;
  if (q1 < 0 || q2 <= q1) return String();
  return body.substring(q1 + 1, q2);
}
