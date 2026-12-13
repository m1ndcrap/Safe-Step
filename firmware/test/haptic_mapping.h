// haptic_mapping.h: Safe-Step distance-to-haptic mapping module v1.0.
// Hardware-independent logic that can be unit-tested on a PC and reused by the ESP32 firmware.
#pragma once
#include <stdint.h>

namespace hm
{
  constexpr uint16_t MIN_VALID_MM = 50;
  constexpr uint16_t MAX_VALID_MM = 3500;
  constexpr uint16_t NO_VIBE_THRESHOLD_MM = 1000; // alert distance (1 m)
  constexpr uint16_t HYSTERESIS_MM = 80;          // additional distance before switching off
  constexpr uint8_t MIN_FELT_INTENSITY = 25;      // minimum reliable motor intensity
  constexpr uint8_t MAX_INTENSITY = 90;
  constexpr uint32_t STALE_FRAME_MS = 500;
  constexpr uint16_t NO_TARGET = 0xFFFF;
  constexpr int NUM_ZONES = 64; // 8x8 grid

  struct Mapper
  {
    bool active = false;
  };

  // Checks target count, status and distance to determine if a zone is valid.
  inline bool zoneValid(uint8_t nbTargets, uint8_t targetStatus, int16_t distMm)
  {
    bool statusOk = nbTargets > 0 && (targetStatus == 5 || targetStatus == 6 || targetStatus == 9);
    return statusOk && distMm >= MIN_VALID_MM && distMm <= MAX_VALID_MM;
  }

  // Returns the nearest valid distance, or NO_TARGET if none are valid.
  inline uint16_t nearestValid(const int16_t *dist, const uint8_t *status, const uint8_t *nb, int n = NUM_ZONES)
  {
    uint16_t nearest = NO_TARGET;

    for (int i = 0; i < n; i++)
    {
      if (!zoneValid(nb[i], status[i], dist[i]))
        continue;

      if ((uint16_t)dist[i] < nearest)
        nearest = (uint16_t)dist[i];
    }

    return nearest;
  }

  // Maps distance to motor intensity using a cubic curve and hysteresis.
  inline uint8_t intensity(Mapper &m, uint16_t nearestMm)
  {
    if (nearestMm < NO_VIBE_THRESHOLD_MM)
      m.active = true;
    else if (nearestMm > NO_VIBE_THRESHOLD_MM + HYSTERESIS_MM)
      m.active = false;

    if (!m.active || nearestMm == NO_TARGET)
      return 0;

    float n = (float)(NO_VIBE_THRESHOLD_MM - (int)nearestMm) / NO_VIBE_THRESHOLD_MM;

    if (n < 0.0f)
      n = 0.0f;

    if (n > 1.0f)
      n = 1.0f;

    return MIN_FELT_INTENSITY + (uint8_t)((MAX_INTENSITY - MIN_FELT_INTENSITY) * n * n * n);
  }

  // Checks for stale sensor frames while accounting for millis() rollover.
  inline bool frameStale(uint32_t nowMs, uint32_t lastFrameMs)
  {
    return (nowMs - lastFrameMs) > STALE_FRAME_MS;
  }
}