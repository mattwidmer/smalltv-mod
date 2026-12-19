// AgentMode.cpp — pi agent state rendering: animated pixel-art faces.
//
// The display is an AGENT_GRID x AGENT_GRID design grid (default 17x17; each
// cell stretches over its rounded share of the 240x240 panel, ~8.3px). Rows
// are streamed through the gfxBlit* fast path.
//
// While the face is green (working / answer-ready), a glowing spark pixel
// bounces back and forth along the forehead: it glides smoothly between the
// two top corners and pauses at each for AGENT_SPARK_PAUSE_MS, its
// neighbouring ring cells brightening as it passes. Only ring cells ever
// change (kRingMask); black pixels and interior features stay as drawn.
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
// bouncing spark and its halo can glow brighter than the rest of the face.
// All go through gfxTint() like the shared colours, for panel matching.
#define C_AGENT_GREEN gfxTint(0x0600) // dimmed base green (ring + face)
#define C_AGENT_HALO  gfxTint(0x07A0) // bright glow on the spark's neighbours
#define C_AGENT_SPARK gfxTint(0x07E0) // the spark itself, brightest green
#define AGENT_SPARK_TRAVEL_MS 700     // top-left -> top-right glide time
#define AGENT_SPARK_PAUSE_MS  500     // hold at either bound
#define AGENT_ARC_START 56            // kRingPath index of the top-left bound (2,2)

// Clockwise order of the 64 cells of the shared face ring (the spark's
// track), computed once from the outline bitmap; consecutive entries are
// 8-adjacent. The spark only travels the forehead sub-arc, indices
// AGENT_ARC_START .. 8 (see kForeheadArc).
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

// --- the working-state spark ----------------------------------------------
// While the face is green, one ring cell carries a glowing dot that bounces
// back and forth along the forehead (kForeheadArc: top-left -> top-right and
// back), easing between the two bounds and pausing at each for
// AGENT_SPARK_PAUSE_MS. The ring cells around it brighten as it passes: a
// full halo within ~2.5 cells of the dot along the ring, fading out one
// cell further — the glow wraps past the corners, never cutting off at the
// ends of the forehead arc. The glow only ever lights ring
// cells, and only the dot is drawn even on frames whose mouth or eyes break
// the ring; black pixels and interior features are never touched.

// The forehead sub-arc: kRingPath indices AGENT_ARC_START (top-left, 2,2)
// through 8 (top-right, 14,2), passing over the top (8,0) — the cells
// between the two bounds.
static const uint8_t kForeheadArc[] = {
    56, 57, 58, 59, 60, 61, 62, 63, 0, 1, 2, 3, 4, 5, 6, 7, 8,
};
#define AGENT_ARC_LEN ((int)(sizeof(kForeheadArc) / sizeof(kForeheadArc[0])) - 1)

// Ease one RGB565 colour toward another: num/den of the way from a to b.
static inline uint16_t sparkMix(uint16_t a, uint16_t b, int num, int den) {
  int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
  int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
  int rr = (ar * (den - num) + br * num) / den;
  int rg = (ag * (den - num) + bg * num) / den;
  int rb = (ab * (den - num) + bb * num) / den;
  return (uint16_t)((rr << 11) | (rg << 5) | rb);
}

// Fractional position (0.0 .. 1.0) of the spark along the forehead arc at
// time `nowMs`, smoothstep-eased between the AGENT_SPARK_PAUSE_MS holds at
// either bound. Returns -1 when the face is not green (no spark).
static float sparkPos(uint32_t nowMs, bool good) {
  if (!good) return -1.0f;
  const uint32_t legMs = AGENT_SPARK_PAUSE_MS + AGENT_SPARK_TRAVEL_MS;
  const uint32_t t = nowMs % (2 * legMs); // hold-L, ->R, hold-R, <-L
  if (t < AGENT_SPARK_PAUSE_MS) return 0.0f;
  if (t < legMs) {
    float u = (float)(t - AGENT_SPARK_PAUSE_MS) / (float)AGENT_SPARK_TRAVEL_MS;
    return u * u * (3.0f - 2.0f * u); // smoothstep: ease in and out
  }
  if (t < legMs + AGENT_SPARK_PAUSE_MS) return 1.0f;
  float u = (float)(t - legMs - AGENT_SPARK_PAUSE_MS) / (float)AGENT_SPARK_TRAVEL_MS;
  return 1.0f - u * u * (3.0f - 2.0f * u);
}

// The dot's own cell (so it can be forced even where a frame breaks the
// ring), or {-1,-1} when there is no spark.
static void sparkDot(float pos, int* x, int* y) {
  if (pos < 0.0f) { *x = *y = -1; return; }
  const int i = kForeheadArc[(int)(pos * AGENT_ARC_LEN + 0.5f)];
  *x = kRingPath[i][0];
  *y = kRingPath[i][1];
}

// Spark overlay for one design-grid cell (i = column, j = row). Returns the
// colour to paint: C_AGENT_SPARK for the dot itself, a mix of the base green
// and C_AGENT_HALO for the neighbours it glows past, or `base` untouched.
// The halo only tints cells the frame paints green (faceGreen), so black
// pixels stay black; the dot itself is handled by the caller (sparkDot),
// which forces it even where a frame's mouth breaks the ring.
static uint16_t sparkCell(int i, int j, uint16_t base, float pos, bool faceGreen) {
  if (pos < 0.0f || !faceGreen) return base;
  // Distance is measured ALONG THE RING from the dot, not just along the
  // forehead arc: the glow wraps past the two corners and stays visible
  // down the sides of the circle instead of cutting off at the arc ends.
  float dotRing = (float)AGENT_ARC_START + pos * AGENT_ARC_LEN;
  if (dotRing >= 64.0f) dotRing -= 64.0f; // arc indices wrap past 63
  for (int m = 0; m < kRingPathLen; m++) {
    if (kRingPath[m][0] != i || kRingPath[m][1] != j) continue;
    float d = fabsf(dotRing - (float)m);
    if (d > 32.0f) d = 64.0f - d;         // shortest way around the ring
    if (d >= 3.5f) continue;              // beyond the glow's reach
    // Full halo out to 2.5 cells from the dot, fading to the base green at
    // 3.5 cells along the ring.
    float w = 3.5f - d; // 1 at d <= 2.5, 0 at d = 3.5
    if (w > 1.0f) w = 1.0f;
    return sparkMix(C_AGENT_GREEN, C_AGENT_HALO, (int)(w * 3.0f + 0.5f), 3);
  }
  return base;
}

AgentMode g_agentMode;

// The frame last drawn + the spark position it was drawn at, so service()
// can keep the spark bouncing between clip-frame changes. -2 = no spark.
static const char* const* s_shown = nullptr;
static bool s_shownGood = false, s_shownBad = false;
static int  s_sparkSig = -2;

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
// nowMs places the working-state spark (see sparkCell); 0 = no spark.
static void renderFrame(Arduino_GFX* g, const char* const* bmp,
                        bool good, bool bad, uint32_t nowMs = 0) {
  if (!g) return;
  const uint16_t bg   = C_BLACK;
  const uint16_t face = good ? C_AGENT_GREEN : (bad ? C_RED : C_GRAY);
  const float pos = (nowMs && good) ? sparkPos(nowMs, true) : -1.0f;
  s_shown = bmp; s_shownGood = good; s_shownBad = bad;
  s_sparkSig = pos < 0.0f ? -1 : (int)(pos * AGENT_ARC_LEN * 8.0f);
  int dotX = -1, dotY = -1;
  sparkDot(pos, &dotX, &dotY);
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
      uint16_t c = (bmp[j][i] == '#') ? face : bg;
      if (pos >= 0.0f) {
        // The dot itself always shows on its ring cell; the halo only
        // tints cells this frame paints green. Black stays black.
        c = (i == dotX && j == dotY)
                ? C_AGENT_SPARK
                : sparkCell(i, j, c, pos, bmp[j][i] == '#');
      }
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
    kClip_work_frown,
    kClip_work_purse,
    kClip_work_up,
    kClip_work_up_left,
    kClip_work_up_right,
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
    kClip_work_frown_ms,
    kClip_work_purse_ms,
    kClip_work_up_ms,
    kClip_work_up_left_ms,
    kClip_work_up_right_ms,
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

  // Spark tick: while the face is green the dot keeps bouncing between
  // clip frames too. Redraw only when its eased position actually moved
  // (quantised to 1/8 cell) — the bounds pauses then cost nothing.
  if (good && s_shown) {
    const int sig = (int)(sparkPos(now, true) * AGENT_ARC_LEN * 8.0f);
    if (sig != s_sparkSig) renderFrame(gfxDev(), s_shown, s_shownGood, s_shownBad, now);
  }

  // State changed (or first paint): (re)arm the player for the new state.
  if (dirty || st != m_lastState) {
    m_lastState = st;
    if (bad || st == "boot") {           // no sequence for these: static face
      renderFrame(gfxDev(), kFaceOfflineStatic, good, bad, now);
      m_seq = nullptr; m_waitUntilMs = 0;
      return;
    }
    m_seq = pickSequence(st.c_str(), &m_rand);
    m_step = 0; m_frame = 1; m_stepStartMs = now;
    if (m_seq) renderFrame(gfxDev(), kClipTables[m_seq->clip[0]][0], good, bad, now);
    return;
  }
  if (!m_seq) {
    // waiting out the 3-10 s gap between sequences
    if (m_waitUntilMs && now >= m_waitUntilMs) {
      m_waitUntilMs = 0;
      m_seq = pickSequence(m_lastState.c_str(), &m_rand);
      m_step = 0; m_frame = 1; m_stepStartMs = now;
      if (m_seq) renderFrame(gfxDev(), kClipTables[m_seq->clip[0]][0], good, bad, now);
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
      renderFrame(gfxDev(), kClipTables[clip][m_frame], good, bad, now);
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
      renderFrame(gfxDev(), kClipTables[m_seq->clip[m_step]][0], good, bad, now);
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
