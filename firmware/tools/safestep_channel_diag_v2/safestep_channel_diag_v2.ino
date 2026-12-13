// Safe-Step per-channel driver check v2 (REAR on mux channel 7, matching safestep_4unit_v3).
// Each motor runs for 1.5 s at level 90 while the driver's mode register is checked every 10 ms.
// If a driver leaves realtime mode, over-current and over-temperature flags are recorded
// before restoring the driver to realtime mode.
#include <Wire.h>

// Hardware config
const uint8_t MUX = 0x70, DRV = 0x5A;
const uint8_t CH[4] = {0, 7, 2, 3};
const char *NAME[4] = {"FRONT (ch 0)", "REAR (ch 7)", "LEFT (ch 2)", "RIGHT (ch 3)"};

// Mux + driver helpers
void muxSelect(uint8_t ch)
{
  Wire.beginTransmission(MUX);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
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

void setupDriver()
{
  wr(0x01, 0x00); // out of standby

  int fb = rd(0x1A);
  if (fb >= 0) wr(0x1A, fb & 0x7F); // ERM

  int c3 = rd(0x1D);
  if (c3 >= 0) wr(0x1D, c3 | 0x20); // ERM open loop

  wr(0x03, 0x01); // library 1
  wr(0x01, 0x05); // realtime mode
  wr(0x02, 0);
}

// Driver health test
void testUnit(uint8_t u)
{
  muxSelect(CH[u]);
  Serial.print(NAME[u]);

  if (rd(0x00) < 0)
  {
    Serial.println(": driver NOT answering");
    return;
  }

  setupDriver();

  int drops = 0, oc = 0, ot = 0, lostBus = 0;
  uint32_t t = millis();

  while (millis() - t < 1500)
  {
    wr(0x02, 90);
    delay(10);

    int mode = rd(0x01);

    if (mode < 0)
    {
      lostBus++;
      continue;
    }

    if (mode != 0x05) // driver left realtime mode
    {
      drops++;
      int st = rd(0x00);

      if (st >= 0 && (st & 0x01)) oc++;
      if (st >= 0 && (st & 0x02)) ot++;

      setupDriver();
    }
  }

  wr(0x02, 0);

  Serial.print(": drop-outs ");
  Serial.print(drops);
  Serial.print("  over-current ");
  Serial.print(oc);
  Serial.print("  over-temp ");
  Serial.print(ot);
  Serial.print("  lost on bus ");
  Serial.print(lostBus);
  Serial.println(drops == 0 && lostBus == 0 ? "   -> HEALTHY" : "   -> PROBLEM");
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);

  Serial.println();
  Serial.println("Safe-Step per-channel driver check");
}

void loop()
{
  for (uint8_t u = 0; u < 4; u++)
  {
    testUnit(u);
    delay(500);
  }

  Serial.println("----");
  delay(3000);
}