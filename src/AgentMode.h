// AgentMode.h — pi agent state on the clock (pixel-art status circle).
//
// Polls the read-only clock-state-bridge (smart-weather-clock-jailbreak/bridge/)
// every couple of seconds and paints the derived state on an AGENT_GRID x
// AGENT_GRID pixel grid (default 17x17, stretched over the 240x240 panel):
//   working / answer-ready -> green, happy
//   idle / boot            -> grey,  indifferent
//   disconnected           -> red,   frowning
// A badge ("READY" sign) rides below the circle from answer-ready until the
// answer has actually been seen (the pi-online UI POSTs /seen to the bridge,
// which clears the badge); it survives the ready->idle expiry so a missed
// answer still shows on the clock afterwards.
#pragma once
#include <Arduino.h>
#include "AgentFaces.h"
#include "Mode.h"

#ifndef AGENT_STATE_URL
#define AGENT_STATE_URL "http://192.168.1.164:8790/state"
#endif

class AgentMode : public DisplayMode {
 public:
  const char* id() const override;
  uint8_t modeConst() const override;

  void begin(const Settings& s) override;
  void service(const Settings& s) override;
  void invalidate(const Settings& s) override;
  void wake(const Settings& s) override;

 private:
  String fetchBody();
  static void fetchTaskFn(void* arg); // background poll: keeps HTTP off the render thread

  String   m_state       = "boot";
  String   m_badge       = "none";
  bool     m_dirty       = true;
  String   m_lastState;              // state the player is armed for
  const AgentSeq* m_seq = nullptr; // sequence being played (null = waiting)
  uint8_t  m_step = 0;               // current step in the sequence
  uint8_t  m_frame = 0;              // next frame of the current clip to show
  uint32_t m_stepStartMs = 0;        // when the current step began
  uint32_t m_waitUntilMs = 0;        // end of the 3-10 s gap between sequences
  uint32_t m_rand = 0x12345678UL;    // RNG for sequence picks and gaps
};

extern AgentMode g_agentMode;