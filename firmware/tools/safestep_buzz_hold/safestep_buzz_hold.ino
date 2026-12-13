// Safe-Step buzz hold: runs each motor for 6 s to allow voltage measurements.
// Motor order: FRONT, REAR, LEFT, RIGHT, then repeats.
#include <Wire.h>
#include "Adafruit_DRV2605.h"

// Hardware config
const uint8_t MUX = 0x70;
const char *NAME[4] = {"FRONT (ch 0)", "REAR (ch 1)", "LEFT (ch 2)", "RIGHT (ch 3)"};
const uint8_t LEVEL = 90; // same intensity for every motor

Adafruit_DRV2605 drv[4];
bool ok[4];

// Mux + driver helpers
void muxSelect(uint8_t ch)
{
  Wire.beginTransmission(MUX);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

bool startDriver(uint8_t u)
{
  muxSelect(u);
  if (!drv[u].begin()) return false;

  drv[u].selectLibrary(1);
  drv[u].setMode(DRV2605_MODE_REALTIME);
  drv[u].setRealtimeValue(0);

  return true;
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);

  Serial.println();
  Serial.println("Safe-Step buzz hold");

  for (uint8_t u = 0; u < 4; u++)
  {
    ok[u] = startDriver(u);
    Serial.print(NAME[u]);
    Serial.println(ok[u] ? ": driver OK" : ": driver NOT FOUND");
  }
}

void loop()
{
  for (uint8_t u = 0; u < 4; u++)
  {
    if (!ok[u]) continue;

    Serial.print(">>> ");
    Serial.print(NAME[u]);
    Serial.println(" buzzing for 6 s: measure this unit now");

    muxSelect(u);
    uint32_t t = millis();

    while (millis() - t < 6000)
    {
      drv[u].setRealtimeValue(LEVEL);
      delay(10);
    }

    drv[u].setRealtimeValue(0);
    delay(1500);
  }
}