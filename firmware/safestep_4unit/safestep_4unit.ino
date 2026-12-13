// Safe-Step prototype v5: 4x VL53L5CX + 4x DRV2605L + 4x ERM motors behind one PCA9548A mux.
// v5 logs ESP32 reset reasons and driver status, retries missing drivers, and speeds up sensor firmware uploads (400 kHz, fallback to 100 kHz).
// Driver recovery: restores reset drivers to realtime mode every 250 ms and counts recoveries (rc= in the log).
// Bus recovery: clears a stuck bus, retries the mux, and supports swapped SDA/SCL pins at 100 kHz.
// Mux channel 0 = FRONT, 1 = REAR, 2 = LEFT, 3 = RIGHT. Each sensor drives only its own motor.
// Missing units are reported at start-up, so this sketch also runs with fewer than four stations.
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "Adafruit_DRV2605.h"
#include <esp_system.h>

// Mapping module (v1.0, 10/10 tests passed)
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
const uint8_t MUX_ADDR = 0x70;
const uint8_t NUM_UNITS = 4;
const uint8_t MUX_CH[NUM_UNITS] = {0, 1, 2, 3};
const char *UNIT_NAME[NUM_UNITS] = {"FRONT", "REAR", "LEFT", "RIGHT"}; // swap FRONT and REAR names if mounted in reverse
const uint32_t MOTOR_REFRESH_MS = 10; // faster refresh for four slow sensor reads (previously 15 ms)

SparkFun_VL53L5CX imager[NUM_UNITS];
VL53L5CX_ResultsData data; // shared buffer, each frame is used immediately
Adafruit_DRV2605 drv[NUM_UNITS];
hm::Mapper mapper[NUM_UNITS];

bool drvOk[NUM_UNITS], sensorOk[NUM_UNITS];
uint8_t outLevel[NUM_UNITS];
uint16_t nearestMm[NUM_UNITS];
uint32_t lastFrameMs[NUM_UNITS];
uint32_t lastRefreshMs = 0, lastPrintMs = 0, lastHealthMs = 0;
uint16_t drvRecoveries[NUM_UNITS];
uint16_t drvLost[NUM_UNITS];
uint32_t lastRetryMs = 0;

// Bus start
// Clocks SCL up to 9 times to release a device holding SDA low.
void busClear(int sda, int scl)
{
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delay(2);

  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++)
  {
    pinMode(scl, OUTPUT);
    digitalWrite(scl, LOW);
    delayMicroseconds(10);
    pinMode(scl, INPUT_PULLUP);
    delayMicroseconds(10);
  }
}

// Starts I2C and checks for the mux for up to 1 s.
bool startBus(int sda, int scl)
{
  busClear(sda, scl);
  Wire.begin(sda, scl);
  Wire.setClock(100000); // reliable with the replacement mux and long cables

  for (int i = 0; i < 10; i++)
  {
    Wire.beginTransmission(MUX_ADDR);
    if (Wire.endTransmission() == 0) return true;
    delay(100);
  }

  Wire.end();
  return false;
}

// Mux + device helpers
// Select the mux channel before accessing its devices.
bool muxSelect(uint8_t ch)
{
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1 << ch));
  return Wire.endTransmission() == 0;
}

bool waitForFrame(uint8_t u, uint32_t timeoutMs)
{
  muxSelect(MUX_CH[u]);
  uint32_t t = millis();

  while (millis() - t < timeoutMs)
  {
    if (imager[u].isDataReady()) return true;
    delay(5);
  }

  return false;
}

bool initDriver(uint8_t u)
{
  if (!muxSelect(MUX_CH[u])) return false;
  if (!drv[u].begin()) return false;

  drv[u].selectLibrary(1);
  drv[u].setMode(DRV2605_MODE_REALTIME);
  drv[u].setRealtimeValue(0);

  return true;
}

// Reads the driver's MODE register (mux channel must already be selected).
// 0x05 = realtime playback; anything else means the driver reset or went to standby.
bool driverInRealtime()
{
  Wire.beginTransmission(0x5A);
  Wire.write(0x01);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x5A, 1) != 1) return false;

  return Wire.read() == 0x05;
}

// Checks drivers every 250 ms and restores realtime mode if needed.
// Marks unresponsive drivers as LOST and retries missing drivers every 1 s.
void checkDriverHealth()
{
  uint32_t now = millis();
  if (now - lastHealthMs >= 250)
  {
    lastHealthMs = now;

    for (uint8_t u = 0; u < NUM_UNITS; u++)
    {
      if (!drvOk[u]) continue;
      muxSelect(MUX_CH[u]);
      if (driverInRealtime()) continue;
      if (initDriver(u))
      {
        drvRecoveries[u]++; // back into realtime mode
      }
      else
      {
        drvOk[u] = false;
        drvLost[u]++;
        Serial.print(">>> ");
        Serial.print(UNIT_NAME[u]);
        Serial.println(" haptic driver LOST (stopped answering)");
      }
    }
  }

  if (now - lastRetryMs >= 1000)
  {
    lastRetryMs = now;

    for (uint8_t u = 0; u < NUM_UNITS; u++)
    {
      if (drvOk[u]) continue;
      if (initDriver(u))
      {
        drvOk[u] = true;
        Serial.print(">>> ");
        Serial.print(UNIT_NAME[u]);
        Serial.println(" haptic driver found (late)");
      }
    }
  }
}

void printResetReason()
{
  Serial.print("Last restart reason: ");

  switch (esp_reset_reason())
  {
    case ESP_RST_POWERON:
      Serial.println("POWER-ON or RESET PIN (power was lost, cable replugged, or EN/reset pressed)");
      break;

    case ESP_RST_BROWNOUT:
      Serial.println("BROWNOUT (supply voltage sagged too low - power problem)");
      break;

    case ESP_RST_PANIC:
      Serial.println("CRASH (software exception)");
      break;

    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      Serial.println("WATCHDOG (code stuck)");
      break;

    case ESP_RST_SW:
      Serial.println("SOFTWARE RESTART");
      break;

    default:
      Serial.println("OTHER");
      break;
  }
}

void printSensorError(uint8_t u)
{
  Serial.print("    lib error code ");
  Serial.print((int)imager[u].lastError.lastErrorCode);
  Serial.print(", value ");
  Serial.println(imager[u].lastError.lastErrorValue);
}

bool initSensor(uint8_t u)
{
  if (!muxSelect(MUX_CH[u]))
  {
    Serial.println("  mux select failed");
    return false;
  }

  Wire.beginTransmission(0x29);
  Serial.println(Wire.endTransmission() == 0 ? "  probe 0x29: ACK" : "  probe 0x29: NO ACK");

  uint32_t t0 = millis();
  Wire.setClock(400000); // faster firmware upload
  bool ok = imager[u].begin(); // uploads ~90 KB of firmware

  if (!ok)
  {
    Serial.println("  begin() failed at 400 kHz, retrying at 100 kHz");
    Wire.setClock(100000);
    muxSelect(MUX_CH[u]);
    ok = imager[u].begin();
  }

  Wire.setClock(100000); // normal running speed

  Serial.print("  begin() ");
  Serial.print(ok ? "true" : "false");
  Serial.print(" after ");
  Serial.print(millis() - t0);
  Serial.println(" ms");

  if (!ok)
  {
    printSensorError(u);
    return false;
  }

  Serial.println(imager[u].setResolution(8 * 8) ? "  setResolution ok" : "  setResolution FAILED");
  Serial.println(imager[u].setRangingFrequency(15) ? "  setRangingFrequency ok" : "  setRangingFrequency FAILED");
  delay(300);

  for (int attempt = 1; attempt <= 3; attempt++)
  {
    Serial.print("  attempt ");
    Serial.print(attempt);
    Serial.print(": startRanging ");
    bool started = imager[u].startRanging();
    Serial.println(started ? "ok" : "FAILED");
    if (!started) printSensorError(u);

    uint32_t w0 = millis();

    if (waitForFrame(u, 3000))
    {
      Serial.print("  frame after ");
      Serial.print(millis() - w0);
      Serial.println(" ms");
      lastFrameMs[u] = millis();
      return true;
    }

    Serial.println("  no frame in 3 s");
    imager[u].stopRanging();
    delay(500);
  }

  return false;
}

void pulseMotor(uint8_t u, uint8_t level, uint32_t ms)
{
  muxSelect(MUX_CH[u]);
  uint32_t t = millis();

  while (millis() - t < ms)
  {
    drv[u].setRealtimeValue(level);
    delay(MOTOR_REFRESH_MS);
  }

  drv[u].setRealtimeValue(0);
}

void refreshMotors()
{
  uint32_t now = millis();
  if (now - lastRefreshMs < MOTOR_REFRESH_MS) return;
  lastRefreshMs = now;

  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    if (!drvOk[u]) continue;
    muxSelect(MUX_CH[u]);
    drv[u].setRealtimeValue(outLevel[u]);
  }
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Safe-Step 4-station prototype v5");
  printResetReason();

  if (startBus(21, 22))
  {
    Serial.println("Mux found at 0x70 (SDA = D21, SCL = D22)");
  }
  else if (startBus(22, 21))
  {
    Serial.println("Mux found at 0x70 with SDA/SCL SWAPPED (SDA = D22, SCL = D21).");
    Serial.println("Running this way. To fix properly, swap the two wires at the mux.");
  }
  else
  {
    Serial.println("Mux not found at 0x70 on either pin order - check mux power, RST and the 4 wires");

    while (1) delay(1000);
  }

  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    drvOk[u] = initDriver(u);
    Serial.print(UNIT_NAME[u]);
    Serial.println(drvOk[u] ? " haptic driver OK" : " haptic driver NOT FOUND");
  }

  // Motor self-test: each motor buzzes in turn so you can confirm which is which.
  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    if (!drvOk[u]) continue;
    Serial.print("Buzzing ");
    Serial.println(UNIT_NAME[u]);
    pulseMotor(u, 70, 400);
    delay(300);
  }

  delay(1500); // let the sensors settle after power-up

  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    Serial.print("Starting sensor ");
    Serial.print(UNIT_NAME[u]);
    Serial.println(" (takes a few seconds)...");
    sensorOk[u] = initSensor(u);
    Serial.println(sensorOk[u] ? "  sensor OK" : "  sensor FAILED - unit will stay off");
    nearestMm[u] = hm::NO_TARGET;
  }

  Serial.println("Summary:");

  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    Serial.print("  ");
    Serial.print(UNIT_NAME[u]);
    Serial.print(": driver ");
    Serial.print(drvOk[u] ? "OK" : "MISSING");
    Serial.print(", sensor ");
    Serial.println(sensorOk[u] ? "OK" : "FAILED");
  }

  Serial.println("Running.");
}

void loop()
{
  for (uint8_t u = 0; u < NUM_UNITS; u++)
  {
    if (sensorOk[u])
    {
      muxSelect(MUX_CH[u]);

      if (imager[u].isDataReady() && imager[u].getRangingData(&data))
      {
        lastFrameMs[u] = millis();
        nearestMm[u] = hm::nearestValid(data.distance_mm, data.target_status, data.nb_target_detected);
        outLevel[u] = hm::intensity(mapper[u], nearestMm[u]);
      }

      if (hm::frameStale(millis(), lastFrameMs[u]))
      { // fail-safe: sensor went quiet
        outLevel[u] = 0;
        nearestMm[u] = hm::NO_TARGET;
      }
    }
    else
    {
      outLevel[u] = 0;
    }
    refreshMotors(); // keep all motors alive between the slow sensor reads
  }

  checkDriverHealth();

  if (millis() - lastPrintMs >= 250)
  {
    lastPrintMs = millis();

    for (uint8_t u = 0; u < NUM_UNITS; u++)
    {
      Serial.print(UNIT_NAME[u]);
      Serial.print(" ");

      if (nearestMm[u] == hm::NO_TARGET) Serial.print("----");
      else Serial.print(nearestMm[u]);

      Serial.print("mm int=");
      Serial.print(outLevel[u]);
      Serial.print(drvOk[u] ? " drv=ok" : " drv=MISSING");
      Serial.print(" rc=");
      Serial.print(drvRecoveries[u]);

      if (drvLost[u])
      {
        Serial.print(" lost=");
        Serial.print(drvLost[u]);
      }

      Serial.print("   ");
    }

    Serial.println();
  }

  delay(2);
}