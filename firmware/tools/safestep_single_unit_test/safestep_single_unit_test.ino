// Safe-Step single-station test (no multiplexer).
// Tests one station directly connected to the ESP32 using four diagnostic steps:
// 1. Bus scan: checks for the sensor (0x29) and haptic driver (0x5A).
// 2. Driver ID: verifies the DRV2605/DRV2605L chip.
// 3. Load test: runs the motor for 5 s and checks for driver resets.
// 4. Live test: maps sensor distance to motor intensity within 1 m.
// Uses direct register access instead of a driver library.
//
// Wiring: black = GND, red = 3V3, blue = SDA (D21), yellow = SCL (D22).
// Disconnect power before swapping stations.
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

// Hardware config
const int SDA_PIN = 21, SCL_PIN = 22;
const uint8_t SENSOR_ADDR = 0x29, DRV_ADDR = 0x5A;

// DRV2605 registers
const uint8_t REG_STATUS = 0x00, REG_MODE = 0x01, REG_RTP = 0x02, REG_LIBRARY = 0x03, REG_FEEDBACK = 0x1A, REG_CONTROL3 = 0x1D;
const uint8_t MODE_REALTIME = 0x05;

// Mapping config
const uint16_t MIN_VALID_MM = 50, MAX_VALID_MM = 3500, ALERT_MM = 1000, HYST_MM = 80;
const uint8_t MIN_LEVEL = 25, MAX_LEVEL = 90;
const uint16_t NO_TARGET = 0xFFFF;

SparkFun_VL53L5CX imager;
VL53L5CX_ResultsData data;

bool sensorFound = false, driverFound = false, sensorOk = false;
bool alertOn = false;
uint32_t driverResets = 0, driverLostReads = 0;
uint8_t level = 0;
uint16_t nearestMm = NO_TARGET;
uint32_t lastFrameMs = 0, lastHealthMs = 0, lastRtpMs = 0, lastPrintMs = 0;

// Raw register access
bool probe(uint8_t addr)
{
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(DRV_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t reg) // returns -1 if the driver does not answer
{
  Wire.beginTransmission(DRV_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)DRV_ADDR, 1) != 1) return -1;

  return Wire.read();
}

// Configures the driver for ERM open-loop realtime playback.
bool driverSetup()
{
  if (!writeReg(REG_MODE, 0x00)) return false; // out of standby

  delay(5);
  writeReg(REG_RTP, 0);
  writeReg(REG_LIBRARY, 1); // ERM library

  int fb = readReg(REG_FEEDBACK);
  if (fb >= 0) writeReg(REG_FEEDBACK, fb & 0x7F); // ERM, not LRA

  int c3 = readReg(REG_CONTROL3);
  if (c3 >= 0) writeReg(REG_CONTROL3, c3 | 0x20); // ERM open loop

  return writeReg(REG_MODE, MODE_REALTIME);
}

// Checks driver health and restores realtime mode if needed.
void driverHealth()
{
  int mode = readReg(REG_MODE);

  if (mode < 0)
  {
    driverLostReads++;
    return;
  }

  if (mode != MODE_REALTIME)
  {
    driverResets++;
    driverSetup();
  }
}

void setLevel(uint8_t v)
{
  writeReg(REG_RTP, v);
}

// Mapping module
uint16_t nearestValid()
{
  uint16_t best = NO_TARGET;

  for (int i = 0; i < 64; i++)
  {
    uint8_t st = data.target_status[i];
    bool ok = data.nb_target_detected[i] > 0 && (st == 5 || st == 6 || st == 9);
    int16_t d = data.distance_mm[i];

    if (ok && d >= MIN_VALID_MM && d <= MAX_VALID_MM && (uint16_t)d < best) best = d;
  }

  return best;
}

uint8_t mapLevel(uint16_t mm)
{
  if (mm < ALERT_MM) alertOn = true;
  else if (mm > ALERT_MM + HYST_MM) alertOn = false;

  if (!alertOn || mm == NO_TARGET) return 0;

  float n = (float)(ALERT_MM - (int)mm) / ALERT_MM;

  if (n < 0) n = 0;
  if (n > 1) n = 1;

  return MIN_LEVEL + (uint8_t)((MAX_LEVEL - MIN_LEVEL) * n * n * n);
}

// Test steps
void step1Scan()
{
  Serial.println("STEP 1 - bus scan");

  int count = 0;

  for (uint8_t a = 1; a < 127; a++)
  {
    if (!probe(a)) continue;
    count++;

    Serial.print("  found 0x");

    if (a < 16) Serial.print("0");

    Serial.print(a, HEX);

    if (a == SENSOR_ADDR) Serial.print("  <- distance sensor");
    if (a == DRV_ADDR) Serial.print("  <- haptic driver");

    Serial.println();
  }

  if (count == 0) Serial.println("  nothing found: check the cable's 4 wires and that red goes to 3V3");

  sensorFound = probe(SENSOR_ADDR);
  driverFound = probe(DRV_ADDR);

  Serial.print("  sensor: ");
  Serial.println(sensorFound ? "PASS" : "FAIL (sensor or its cable)");
  Serial.print("  driver: ");
  Serial.println(driverFound ? "PASS" : "FAIL (wires from the sensor's side pins to the driver: SDA, SCL, VIN, GND)");
}

void step2DriverId()
{
  Serial.println("STEP 2 - driver identity");

  if (!driverFound)
  {
    Serial.println("  skipped (driver not found)");
    return;
  }

  int st = readReg(REG_STATUS);

  if (st < 0)
  {
    Serial.println("  FAIL: driver answered the scan but not a register read (loose SDA/SCL?)");
    driverFound = false;
    return;
  }

  int id = (st >> 5) & 0x07;

  Serial.print("  status 0x");
  Serial.print(st, HEX);
  Serial.print(", device id ");
  Serial.print(id);

  if (id == 7) Serial.println(" = DRV2605L  PASS");
  else if (id == 3) Serial.println(" = DRV2605  PASS");
  else Serial.println(" = unexpected  CHECK (wrong chip or bad read)");

  if (!driverSetup())
  {
    Serial.println("  FAIL: could not set realtime mode");
    driverFound = false;
  }
}

void step3LoadTest()
{
  Serial.println("STEP 3 - load test: motor at FULL strength for 5 s (it should buzz hard)");

  if (!driverFound)
  {
    Serial.println("  skipped (driver not found)");
    return;
  }

  driverResets = 0;
  driverLostReads = 0;
  uint32_t t0 = millis();

  while (millis() - t0 < 5000)
  {
    setLevel(MAX_LEVEL);
    delay(10);

    if ((millis() - t0) % 100 < 10) driverHealth();
  }

  setLevel(0);

  Serial.print("  driver resets under load: ");
  Serial.print(driverResets);
  Serial.print(", missed reads: ");
  Serial.println(driverLostReads);

  if (driverResets == 0 && driverLostReads == 0)
    Serial.println("  PASS: driver stayed stable at full load");
  else
    Serial.println("  FAIL: driver drops out when the motor runs -> weak VIN/GND to the driver, or motor leads shorting");

  Serial.println("  Did the motor buzz strongly? If not, check the motor's 2 wires on the driver's +/- pads.");
}

void step4StartSensor()
{
  Serial.println("STEP 4 - starting the sensor (about 3 s)...");

  if (!sensorFound)
  {
    Serial.println("  skipped (sensor not found)");
    return;
  }

  Wire.setClock(400000);
  bool ok = imager.begin();

  if (!ok)
  {
    Wire.setClock(100000);
    ok = imager.begin();
  }

  Wire.setClock(100000);

  if (!ok)
  {
    Serial.println("  FAIL: sensor did not start");
    return;
  }

  imager.setResolution(8 * 8);
  imager.setRangingFrequency(15);
  sensorOk = imager.startRanging();
  lastFrameMs = millis();

  Serial.println(sensorOk ? "  PASS: sensor running. Move your hand toward it." : "  FAIL: startRanging");

  driverResets = 0;
  driverLostReads = 0;
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Safe-Step single-station test (no multiplexer)");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(200);

  step1Scan();
  step2DriverId();
  step3LoadTest();
  step4StartSensor();

  Serial.println("LIVE: distance, motor level, driver resets (should stay 0), missed reads");
}

void loop()
{
  uint32_t now = millis();

  if (sensorOk && imager.isDataReady() && imager.getRangingData(&data))
  {
    lastFrameMs = now;
    nearestMm = nearestValid();
    level = mapLevel(nearestMm);
  }

  if (sensorOk && now - lastFrameMs > 500) // stale-frame fail-safe
  {
    level = 0;
    nearestMm = NO_TARGET;
  }

  if (driverFound && now - lastRtpMs >= 10)
  {
    lastRtpMs = now;
    setLevel(level);
  }

  if (driverFound && now - lastHealthMs >= 250)
  {
    lastHealthMs = now;
    driverHealth();
  }

  if (now - lastPrintMs >= 250)
  {
    lastPrintMs = now;
    Serial.print("dist ");

    if (nearestMm == NO_TARGET) Serial.print("----");
    else Serial.print(nearestMm);

    Serial.print(" mm  level ");
    Serial.print(level);
    Serial.print("  resets ");
    Serial.print(driverResets);
    Serial.print("  missed ");
    Serial.print(driverLostReads);

    if (!driverFound) Serial.print("  (no driver)");
    if (!sensorOk) Serial.print("  (no sensor)");

    Serial.println();
  }

  delay(2);
}