// Safe-Step soft-start buzz test (no multiplexer or driver library).
// Gradually increases motor intensity, restores realtime mode when needed,
// and counts driver resets (mode register falls back to 0x40 after a reset).
// Wiring: 3.3 V -> 3V3, GND -> GND, SDA -> D21, SCL -> D22.
#include <Wire.h>

const uint8_t DRV = 0x5A;

// Driver helpers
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

void setupDriver()
{
  wr(0x01, 0x00); // out of standby

  int fb = rd(0x1A);
  if (fb >= 0) wr(0x1A, fb & 0x7F); // ERM

  int c3 = rd(0x1D);
  if (c3 >= 0) wr(0x1D, c3 | 0x20); // ERM open loop

  wr(0x01, 0x05); // realtime mode
  wr(0x02, 0);
}

// Holds a motor intensity and returns the number of driver resets.
int hold(uint8_t level, uint32_t ms)
{
  int resets = 0;
  uint32_t t = millis();

  while (millis() - t < ms)
  {
    if (rd(0x01) != 0x05) // driver reset or dropped to standby
    {
      resets++;
      setupDriver();
    }

    wr(0x02, level);
    delay(10);
  }

  return resets;
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("Safe-Step soft-start buzz test");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);
  setupDriver();
}

void loop()
{
  Serial.println("Ramp 10 -> 127 over 1 s, hold 1 s:");

  int resets = 0;

  for (int level = 10; level <= 127; level += 10) resets += hold(level, 85);

  resets += hold(127, 1000);
  wr(0x02, 0);

  Serial.print("   driver resets during this buzz: ");
  Serial.println(resets);

  Serial.println("Steady level 60 for 2 s:");

  resets = hold(60, 2000);
  wr(0x02, 0);

  Serial.print("   driver resets during this buzz: ");
  Serial.println(resets);

  Serial.println("--- next round in 3 s ---");
  delay(3000);
}