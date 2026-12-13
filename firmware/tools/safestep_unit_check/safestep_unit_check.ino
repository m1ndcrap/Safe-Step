// Safe-Step unit check (no multiplexer).
// Checks for the VL53L5CX sensor (0x29) and DRV2605L driver (0x5A).
// Expected driver ID is 7, with three motor buzzes every 5 s.
// Wiring: 3.3 V -> 3V3, GND -> GND, SDA -> D21, SCL -> D22.
#include <Wire.h>
#include "Adafruit_DRV2605.h"

// Hardware config
const uint8_t SENSOR_ADDR = 0x29;
const uint8_t DRV_ADDR = 0x5A;

Adafruit_DRV2605 drv;
bool drvReady = false;

// Device helpers
bool present(uint8_t addr)
{
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t addr, uint8_t reg)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)addr, 1) != 1) return -1;

  return Wire.read();
}

void scanBus()
{
  Serial.println("I2C scan:");
  int found = 0;

  for (uint8_t a = 1; a < 127; a++)
  {
    if (!present(a)) continue;
    found++;

    Serial.print("  0x");

    if (a < 16) Serial.print('0');

    Serial.print(a, HEX);

    if (a == SENSOR_ADDR) Serial.print("  <- VL53L5CX distance sensor");
    if (a == DRV_ADDR) Serial.print("  <- DRV2605L haptic driver");
    if (a == 0x70) Serial.print("  <- multiplexer");

    Serial.println();
  }

  if (found == 0) Serial.println("  nothing found: check 3V3/GND, and SDA on D21, SCL on D22");
}

void buzz(uint8_t level, uint32_t ms)
{
  uint32_t t = millis();

  while (millis() - t < ms) // realtime mode needs regular refresh
  {
    drv.setRealtimeValue(level);
    delay(10);
  }

  drv.setRealtimeValue(0);
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Safe-Step unit check (no mux)");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000); // lower bus speed for initial testing

  scanBus();

  Serial.print("Sensor 0x29: ");
  Serial.println(present(SENSOR_ADDR) ? "FOUND" : "MISSING");

  Serial.print("Driver 0x5A: ");

  if (!present(DRV_ADDR))
  {
    Serial.println("MISSING");
    return;
  }

  Serial.println("FOUND");

  int status = readReg(DRV_ADDR, 0x00);

  if (status >= 0)
  {
    Serial.print("  driver device ID = ");
    Serial.print(status >> 5);
    Serial.println("  (7 = DRV2605L, 3 = DRV2605)");
  }

  drvReady = drv.begin();

  if (!drvReady)
  {
    Serial.println("  drv.begin() failed");
    return;
  }

  drv.selectLibrary(1);
  drv.setMode(DRV2605_MODE_REALTIME);
  drv.setRealtimeValue(0);

  Serial.println("  driver ready: motor will buzz 3 times every 5 s");
}

void loop()
{
  if (!drvReady)
  {
    delay(1000);
    return;
  }

  for (int i = 0; i < 3; i++)
  {
    Serial.print("buzz ");
    Serial.println(i + 1);
    buzz(70, 300);
    delay(250);
  }

  delay(5000);
}