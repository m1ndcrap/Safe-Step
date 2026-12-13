// Safe-Step haptic driver diagnostic v2 (no multiplexer or driver library).
// Communicates directly with the DRV2605L through I2C register writes.
// Retries the driver connection, runs the built-in diagnostic and performs two tests:
// Test A: built-in strong buzz effect 47
// Test B: realtime mode at levels 60, 90 and 127
// Wiring: 3.3 V -> 3V3, GND -> GND, SDA -> D21, SCL -> D22.
#include <Wire.h>

const uint8_t DRV = 0x5A;

// Driver helpers
bool present()
{
  Wire.beginTransmission(DRV);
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
    Serial.println("read failed");
    return;
  }

  Serial.print("0x");

  if (v < 16) Serial.print('0');

  Serial.println(v, HEX);
}

// Mirrors the Adafruit library's register setup for an ERM motor.
bool initDriver()
{
  bool ok = true;
  ok &= wr(0x01, 0x00); // out of standby, internal trigger
  ok &= wr(0x02, 0x00); // realtime input = 0
  ok &= wr(0x04, 0x01); // waveform slot 1 = strong click
  ok &= wr(0x05, 0x00); // end of sequence
  ok &= wr(0x0D, 0x00); // no overdrive offset
  ok &= wr(0x0E, 0x00);
  ok &= wr(0x0F, 0x00);
  ok &= wr(0x10, 0x00);
  ok &= wr(0x13, 0x64);

  int fb = rd(0x1A);
  ok &= fb >= 0 && wr(0x1A, fb & 0x7F); // ERM, not LRA

  int c3 = rd(0x1D);
  ok &= c3 >= 0 && wr(0x1D, c3 | 0x20); // ERM open loop

  ok &= wr(0x03, 0x01); // effect library 1 (ERM)

  return ok;
}

// Built-in motor diagnostic
void runDiagnostic()
{
  Serial.println("Built-in motor diagnostic...");
  wr(0x01, 0x06); // auto-diagnostic mode
  wr(0x0C, 0x01); // start diagnostic

  uint32_t t = millis();

  while ((rd(0x0C) & 0x01) && millis() - t < 2000) delay(10);

  int status = rd(0x00);
  printHex("  status register = ", status);

  if (status < 0) return;

  if (status & 0x08) Serial.println("  RESULT: FAIL -> driver sees the motor as open or shorted");
  else Serial.println("  RESULT: PASS -> driver sees a motor on its + and - pads");

  if (status & 0x01) Serial.println("  over-current flag set");
  if (status & 0x02) Serial.println("  over-temperature flag set");

  wr(0x01, 0x00); // back to internal trigger mode
}

// Motor tests
void testEffect()
{
  Serial.println("Test A: built-in effect 47 (strong buzz), 3 times");
  wr(0x01, 0x00); // internal trigger mode
  wr(0x04, 47);
  wr(0x05, 0);

  for (int i = 0; i < 3; i++)
  {
    wr(0x0C, 0x01); // trigger effect
    delay(700);
  }
}

void testRealtime()
{
  Serial.println("Test B: realtime mode at 60, 90, 127 (1 s each)");
  wr(0x01, 0x05); // realtime mode

  const uint8_t levels[3] = {60, 90, 127};

  for (int i = 0; i < 3; i++)
  {
    uint32_t t = millis();

    while (millis() - t < 1000)
    {
      wr(0x02, levels[i]);
      delay(10);
    }

    Serial.print("  level ");
    Serial.print(levels[i]);
    printHex("   mode reg = ", rd(0x01)); // expect 0x05
  }

  wr(0x02, 0);
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("Safe-Step driver diagnostic v2");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);

  for (int attempt = 1; !present(); attempt++)
  {
    Serial.print("  driver not answering at 0x5A, attempt ");
    Serial.println(attempt);

    if (attempt == 10)
    {
      Serial.println("Giving up: the bus connection to the driver is not reliable.");
      while (1) delay(1000);
    }

    delay(500);
  }

  Serial.println("Driver answers at 0x5A");
  printHex("Status at start = ", rd(0x00));
  Serial.println(initDriver() ? "Driver set up for ERM motor" : "Some register writes FAILED");
  printHex("Feedback reg    = ", rd(0x1A)); // bit 7 = 0 means ERM

  runDiagnostic();
}

void loop()
{
  testEffect();
  delay(500);
  testRealtime();

  Serial.println("--- repeat in 4 s ---");
  delay(4000);
}