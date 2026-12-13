// Safe-Step buzz dropout test (no multiplexer or driver library).
// Checks whether the haptic driver stops responding when the motor turns on.
// Each write is checked during the buzz, and the driver is checked again afterward.
// Wiring: 3.3 V -> 3V3, GND -> GND, SDA -> D21, SCL -> D22.
// Start from a fresh power-up by unplugging and reconnecting USB.
#include <Wire.h>

const uint8_t DRV = 0x5A;

// Device helpers
bool present(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool wr(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(DRV);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int rd(uint8_t reg)
{
  Wire.beginTransmission(DRV);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)DRV, 1) != 1) return -1;

  return Wire.read();
}

void printHex(const char *label, int v)
{
  Serial.print(label);

  if (v < 0)
  {
    Serial.println("no answer");
    return;
  }

  Serial.print("0x");

  if (v < 16) Serial.print('0');

  Serial.println(v, HEX);
}

bool initDriver()
{
  bool ok = true;
  ok &= wr(0x01, 0x00); // out of standby
  ok &= wr(0x02, 0x00);
  ok &= wr(0x0D, 0x00);
  ok &= wr(0x0E, 0x00);
  ok &= wr(0x0F, 0x00);
  ok &= wr(0x10, 0x00);
  ok &= wr(0x13, 0x64);

  int fb = rd(0x1A);
  ok &= fb >= 0 && wr(0x1A, fb & 0x7F); // ERM

  int c3 = rd(0x1D);
  ok &= c3 >= 0 && wr(0x1D, c3 | 0x20); // ERM open loop

  ok &= wr(0x03, 0x01); // library 1

  return ok;
}

// Reports sensor and driver status.
void report(const char *when)
{
  Serial.print(when);
  Serial.print(": sensor ");
  Serial.print(present(0x29) ? "OK" : "MISSING");
  Serial.print(", driver ");
  Serial.println(present(DRV) ? "OK" : "MISSING");

  printHex("   status reg = ", rd(0x00)); // bit 0 = over-current, bit 1 = over-temp
  printHex("   mode reg   = ", rd(0x01)); // 0x05 = realtime, 0x40+ = standby/reset
}

// Runs the motor and tracks failed driver writes.
void buzzOnce(uint8_t level, uint32_t ms)
{
  Serial.print("Buzzing at level ");
  Serial.print(level);
  Serial.println("...");

  wr(0x01, 0x05); // realtime mode

  int okWrites = 0, badWrites = 0, firstBad = -1;
  uint32_t t = millis();

  while (millis() - t < ms)
  {
    if (wr(0x02, level)) okWrites++;
    else
    {
      if (firstBad < 0) firstBad = (int)(millis() - t);
      badWrites++;
    }

    delay(10);
  }

  wr(0x02, 0);

  Serial.print("   writes OK: ");
  Serial.print(okWrites);
  Serial.print("   writes FAILED: ");
  Serial.println(badWrites);

  if (firstBad >= 0)
  {
    Serial.print("   first failure ");
    Serial.print(firstBad);
    Serial.println(" ms after the motor was switched on");
  }
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("Safe-Step buzz dropout test");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);

  report("Before anything");

  if (!present(DRV))
  {
    Serial.println("Driver missing before any buzz: unplug USB, replug, try again.");
    while (1) delay(1000);
  }

  Serial.println(initDriver() ? "Driver set up for ERM" : "Some setup writes FAILED");
  report("After setup");
}

void loop()
{
  buzzOnce(127, 800);
  report("After buzz");

  Serial.println("--- next buzz in 4 s ---");
  delay(4000);
}