// Safe-Step single unit: one VL53L5CX + one DRV2605L + one ERM motor (no multiplexer).
// Uses the same distance-to-haptic mapping logic as the 4-station sketch.
// Motor intensity increases as objects approach within 1 m, with a stale-frame fail-safe.
// Wiring: 3.3 V -> 3V3, GND -> GND, SDA -> D21, SCL -> D22.
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "Adafruit_DRV2605.h"

// Mapping module
namespace hm
{
  const uint16_t MIN_VALID_MM = 50;
  const uint16_t MAX_VALID_MM = 3500;
  const uint16_t NO_VIBE_THRESHOLD_MM = 1000; // alert distance (1 m)
  const uint16_t HYSTERESIS_MM = 80;
  const uint8_t MIN_FELT_INTENSITY = 25;
  const uint8_t MAX_INTENSITY = 90;
  const uint32_t STALE_FRAME_MS = 500;
  const uint16_t NO_TARGET = 0xFFFF;
  const int NUM_ZONES = 64;

  struct Mapper { bool active = false; };

  inline bool zoneValid(uint8_t nbTargets, uint8_t targetStatus, int16_t distMm)
  {
    bool statusOk = nbTargets > 0 && (targetStatus == 5 || targetStatus == 6 || targetStatus == 9);
    return statusOk && distMm >= MIN_VALID_MM && distMm <= MAX_VALID_MM;
  }

  inline uint16_t nearestValid(const int16_t *dist, const uint8_t *status, const uint8_t *nb, int n = NUM_ZONES)
  {
    uint16_t nearest = NO_TARGET;

    for (int i = 0; i < n; i++)
    {
      if (!zoneValid(nb[i], status[i], dist[i])) continue;
      if ((uint16_t)dist[i] < nearest) nearest = (uint16_t)dist[i];
    }

    return nearest;
  }

  inline uint8_t intensity(Mapper &m, uint16_t nearestMm)
  {
    if (nearestMm < NO_VIBE_THRESHOLD_MM) m.active = true;
    else if (nearestMm > NO_VIBE_THRESHOLD_MM + HYSTERESIS_MM) m.active = false;

    if (!m.active || nearestMm == NO_TARGET) return 0;

    float n = (float)(NO_VIBE_THRESHOLD_MM - (int)nearestMm) / NO_VIBE_THRESHOLD_MM;

    if (n < 0.0f) n = 0.0f;
    if (n > 1.0f) n = 1.0f;

    return MIN_FELT_INTENSITY + (uint8_t)((MAX_INTENSITY - MIN_FELT_INTENSITY) * n * n * n);
  }

  inline bool frameStale(uint32_t nowMs, uint32_t lastFrameMs)
  {
    return (nowMs - lastFrameMs) > STALE_FRAME_MS;
  }
}

// Hardware config
const uint32_t MOTOR_REFRESH_MS = 15;

SparkFun_VL53L5CX imager;
VL53L5CX_ResultsData data;
Adafruit_DRV2605 drv;
hm::Mapper mapper;

bool drvOk = false, sensorOk = false;
uint8_t outLevel = 0;
uint16_t nearestMm = hm::NO_TARGET;
uint32_t lastFrameMs = 0, lastRefreshMs = 0, lastPrintMs = 0;

// Device helpers
void refreshMotor()
{
  uint32_t now = millis();
  if (!drvOk || now - lastRefreshMs < MOTOR_REFRESH_MS) return;

  lastRefreshMs = now;
  drv.setRealtimeValue(outLevel);
}

void pulseMotor(uint8_t level, uint32_t ms)
{
  uint32_t t = millis();

  while (millis() - t < ms)
  {
    drv.setRealtimeValue(level);
    delay(MOTOR_REFRESH_MS);
  }

  drv.setRealtimeValue(0);
}

bool initSensor()
{
  Wire.beginTransmission(0x29);
  Serial.println(Wire.endTransmission() == 0 ? "  probe 0x29: ACK" : "  probe 0x29: NO ACK");

  uint32_t t0 = millis();
  bool ok = imager.begin(); // uploads ~90 KB of firmware (takes a few seconds)
  Serial.print("  begin() ");
  Serial.print(ok ? "true" : "false");
  Serial.print(" after ");
  Serial.print(millis() - t0);
  Serial.println(" ms");

  if (!ok)
  {
    Serial.print("    lib error code ");
    Serial.print((int)imager.lastError.lastErrorCode);
    Serial.print(", value ");
    Serial.println(imager.lastError.lastErrorValue);
    return false;
  }

  imager.setResolution(8 * 8);
  imager.setRangingFrequency(15);
  delay(300);

  for (int attempt = 1; attempt <= 3; attempt++)
  {
    Serial.print("  attempt ");
    Serial.print(attempt);
    Serial.println(imager.startRanging() ? ": startRanging ok" : ": startRanging FAILED");

    uint32_t w0 = millis();

    while (millis() - w0 < 3000)
    {
      if (imager.isDataReady())
      {
        Serial.print("  first frame after ");
        Serial.print(millis() - w0);
        Serial.println(" ms");
        lastFrameMs = millis();
        return true;
      }

      delay(5);
    }

    Serial.println("  no frame in 3 s");
    imager.stopRanging();
    delay(500);
  }

  return false;
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Safe-Step single unit (no mux)");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(400000); // reduce to 100 kHz if initialization fails on long cables

  drvOk = drv.begin();
  Serial.println(drvOk ? "Haptic driver OK" : "Haptic driver NOT FOUND at 0x5A");

  if (drvOk)
  {
    drv.selectLibrary(1);
    drv.setMode(DRV2605_MODE_REALTIME);
    drv.setRealtimeValue(0);
    Serial.println("Self-test buzz");
    pulseMotor(70, 400);
  }

  delay(1500);
  Serial.println("Starting sensor (takes a few seconds)...");
  sensorOk = initSensor();
  Serial.println(sensorOk ? "Sensor OK" : "Sensor FAILED: motor stays off");
  Serial.println("Running.");
}

void loop()
{
  if (sensorOk)
  {
    if (imager.isDataReady() && imager.getRangingData(&data))
    {
      lastFrameMs = millis();
      nearestMm = hm::nearestValid(data.distance_mm, data.target_status, data.nb_target_detected);
      outLevel = hm::intensity(mapper, nearestMm);
    }

    if (hm::frameStale(millis(), lastFrameMs)) // fail-safe for stale sensor frames
    {
      outLevel = 0;
      nearestMm = hm::NO_TARGET;
    }
  }
  else
  {
    outLevel = 0;
  }

  refreshMotor();

  if (millis() - lastPrintMs >= 250)
  {
    lastPrintMs = millis();
    Serial.print("nearest ");

    if (nearestMm == hm::NO_TARGET) Serial.print("----");
    else Serial.print(nearestMm);

    Serial.print(" mm   intensity ");
    Serial.println(outLevel);
  }

  delay(2);
}