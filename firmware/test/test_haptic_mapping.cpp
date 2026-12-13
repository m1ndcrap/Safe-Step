// test_haptic_mapping.cpp: Safe-Step haptic mapping unit tests v1.0.
// Build and run on a PC (no hardware needed):
// g++ -std=c++17 -Wall -Wextra test_haptic_mapping.cpp -o test_haptic_mapping
// TZ=America/New_York ./test_haptic_mapping
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "haptic_mapping.h"

using namespace hm;

static int g_checks = 0, g_fails = 0;

#define CHECK(cond, ...)                         \
  do                                             \
  {                                              \
    g_checks++;                                  \
    if (!(cond))                                 \
    {                                            \
      g_fails++;                                 \
      printf("      FAIL  line %d: ", __LINE__); \
      printf(__VA_ARGS__);                       \
      printf("\n");                              \
    }                                            \
  } while (0)

// UT-01: Idle output (no target or beyond alert range)
static void ut01()
{
  Mapper m;
  CHECK(intensity(m, NO_TARGET) == 0, "no target should give 0");

  Mapper a;
  CHECK(intensity(a, 1500) == 0, "1500 mm should give 0");

  Mapper b;
  CHECK(intensity(b, 3500) == 0, "3500 mm should give 0");

  Mapper c;
  CHECK(intensity(c, 1081) == 0, "1081 mm should give 0");
}

// UT-02: Alert threshold at 1000 mm
static void ut02()
{
  Mapper a;
  CHECK(intensity(a, 1000) == 0, "1000 mm should be off");

  Mapper b;
  CHECK(intensity(b, 1001) == 0, "1001 mm should be off");

  Mapper c;
  CHECK(intensity(c, 999) == 25, "999 mm should be 25");

  Mapper d;
  CHECK(intensity(d, 1080) == 0, "1080 mm (fresh) should be off");
}

// UT-03: Minimum felt intensity floor (no drive levels below 25 while active)
static void ut03()
{
  Mapper m;
  int below = 0, outOfRange = 0;

  for (int mm = 999; mm >= 0; mm--)
  {
    uint8_t v = intensity(m, (uint16_t)mm);

    if (v < MIN_FELT_INTENSITY)
      below++;

    if (v < MIN_FELT_INTENSITY || v > MAX_INTENSITY)
      outOfRange++;
  }

  Mapper f;
  CHECK(intensity(f, 999) == MIN_FELT_INTENSITY, "999 mm should equal floor 25");
  CHECK(below == 0, "%d outputs below 25 inside alert range", below);
  CHECK(outOfRange == 0, "%d outputs outside 25..90", outOfRange);
}

// UT-04: Maximum intensity cap
static void ut04()
{
  Mapper m;
  CHECK(intensity(m, 0) == MAX_INTENSITY, "0 mm should equal cap 90");

  Mapper s;
  int over = 0, maxSeen = 0;

  for (int mm = 999; mm >= 0; mm--)
  {
    uint8_t v = intensity(s, (uint16_t)mm);

    if (v > maxSeen)
      maxSeen = v;

    if (v > MAX_INTENSITY)
      over++;
  }

  CHECK(over == 0, "%d outputs above 90", over);
  CHECK(maxSeen == MAX_INTENSITY, "peak %d, expected 90", maxSeen);
}

// UT-05: Cubic curve values (25 + trunc(65 * n^3), n = (1000 - mm) / 1000)
static void ut05()
{
  struct
  {
    uint16_t mm;
    uint8_t expect;
  } t[] = {
      {500, 33}, {250, 52}, {100, 72}, {50, 80}};

  for (auto &c : t)
  {
    Mapper m;
    uint8_t v = intensity(m, c.mm);
    CHECK(v == c.expect, "%u mm gave %u, expected %u", c.mm, v, c.expect);
  }
}

// UT-06: Monotonic ramp (closer = stronger, farther = weaker)
static void ut06()
{
  Mapper m;
  int upViol = 0, downViol = 0;
  uint8_t prev = 0;

  // Object approaching
  for (int mm = 999; mm >= 0; mm--)
  {
    uint8_t v = intensity(m, (uint16_t)mm);

    if (v < prev)
      upViol++;
    prev = v;
  }

  // Object retreating
  for (int mm = 0; mm <= 999; mm++)
  {
    uint8_t v = intensity(m, (uint16_t)mm);

    if (v > prev)
      downViol++;
    prev = v;
  }

  CHECK(upViol == 0, "%d decreases while approaching", upViol);
  CHECK(downViol == 0, "%d increases while retreating", downViol);
}

// UT-07: Hysteresis around the 1 m threshold
static void ut07()
{
  Mapper m;

  CHECK(intensity(m, 990) == 25, "990 mm should switch on at 25");
  CHECK(intensity(m, 1000) == 25, "1000 mm (active) should hold 25");
  CHECK(intensity(m, 1050) == 25, "1050 mm (active) should hold 25");
  CHECK(intensity(m, 1080) == 25, "1080 mm (active) should hold 25");
  CHECK(intensity(m, 1081) == 0, "1081 mm should switch off");
  CHECK(intensity(m, 1050) == 0, "1050 mm (after off) should stay off");
  CHECK(intensity(m, 999) == 25, "999 mm should switch back on");
}

// UT-08: Zone validity filter (target count, status and range)
static void ut08()
{
  const uint8_t good[] = {5, 6, 9};

  for (uint8_t s : good)
    CHECK(zoneValid(1, s, 500), "status %u should be valid", s);

  const uint8_t bad[] = {0, 1, 2, 3, 4, 7, 8, 10, 12, 255};
  int badAccepted = 0;

  for (uint8_t s : bad)
    if (zoneValid(1, s, 500))
      badAccepted++;

  CHECK(badAccepted == 0, "%d invalid statuses accepted", badAccepted);

  CHECK(!zoneValid(0, 5, 500), "0 targets should be rejected");
  CHECK(!zoneValid(1, 5, 49), "49 mm should be rejected");
  CHECK(zoneValid(1, 5, 50), "50 mm should be accepted");
  CHECK(zoneValid(1, 5, 3500), "3500 mm should be accepted");
  CHECK(!zoneValid(1, 5, 3501), "3501 mm should be rejected");
  CHECK(!zoneValid(1, 5, 0), "0 mm should be rejected");
  CHECK(!zoneValid(1, 5, -1), "-1 mm should be rejected");
}

// UT-09: Nearest-zone selection ignores invalid readings
static void ut09()
{
  int16_t dist[NUM_ZONES];
  uint8_t st[NUM_ZONES], nb[NUM_ZONES];

  for (int i = 0; i < NUM_ZONES; i++)
  {
    dist[i] = 2000;
    st[i] = 5;
    nb[i] = 1;
  }

  dist[10] = 700; // nearest valid object
  dist[20] = 30;  // too close

  dist[30] = 400;
  st[30] = 4; // invalid status

  dist[40] = 450;
  nb[40] = 0; // no target

  dist[50] = 800; // valid, farther away

  CHECK(nearestValid(dist, st, nb) == 700, "expected 700");

  int16_t d2[NUM_ZONES];
  uint8_t s2[NUM_ZONES], n2[NUM_ZONES];

  for (int i = 0; i < NUM_ZONES; i++)
  {
    d2[i] = 500;
    s2[i] = 255;
    n2[i] = 1;
  }

  CHECK(nearestValid(d2, s2, n2) == NO_TARGET, "all invalid should give NO_TARGET");

  for (int i = 0; i < NUM_ZONES; i++)
  {
    d2[i] = 3000;
    s2[i] = 5;
  }

  d2[63] = 1234;
  CHECK(nearestValid(d2, s2, n2) == 1234, "last zone (63) should be scanned");

  d2[63] = 3000;
  d2[0] = 600;
  CHECK(nearestValid(d2, s2, n2) == 600, "first zone (0) should be scanned");
}

// UT-10: Stale-frame fail-safe + millis() rollover
static void ut10()
{
  CHECK(!frameStale(1000, 1000), "0 ms old should be fresh");
  CHECK(!frameStale(1500, 1000), "500 ms old should be fresh");
  CHECK(frameStale(1501, 1000), "501 ms old should be stale");
  CHECK(frameStale(0x00000100u, 0xFFFFFF00u), "512 ms across rollover should be stale");
  CHECK(!frameStale(0x00000010u, 0xFFFFFFF0u), "32 ms across rollover should be fresh");
}

// Test runner
struct Test
{
  const char *id, *name;
  void (*fn)();
};

int main()
{
  const Test tests[] = {
      {"UT-01", "Idle output (no target / beyond range)", ut01},
      {"UT-02", "Alert threshold boundary", ut02},
      {"UT-03", "Minimum felt intensity floor", ut03},
      {"UT-04", "Maximum intensity cap", ut04},
      {"UT-05", "Cubic curve spot values", ut05},
      {"UT-06", "Monotonic ramp", ut06},
      {"UT-07", "Hysteresis (no chatter)", ut07},
      {"UT-08", "Zone validity filter", ut08},
      {"UT-09", "Nearest-zone selection", ut09},
      {"UT-10", "Stale-frame fail-safe", ut10},
  };

  time_t now = time(nullptr);
  char stamp[64];

  strftime(stamp, sizeof stamp, "%m/%d/%Y %I:%M %p %Z", localtime(&now));
  printf("haptic_mapping.h unit tests -- run %s\n\n", stamp);

  int totalFail = 0;

  for (const Test &t : tests)
  {
    int c0 = g_checks, f0 = g_fails;
    t.fn();

    int checks = g_checks - c0, fails = g_fails - f0;
    totalFail += fails;

    printf("%s  %-4s  %d/%d checks  %s\n", t.id, fails ? "FAIL" : "PASS", checks - fails, checks, t.name);
  }

  printf("\n%d checks, %d failed -> %s\n", g_checks, g_fails, totalFail ? "OVERALL FAIL" : "OVERALL PASS");

  return totalFail ? 1 : 0;
}