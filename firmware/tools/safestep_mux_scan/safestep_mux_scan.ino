// Safe-Step multiplexer channel scan.
// Scans all 8 mux channels for sensors (0x29) and haptic drivers (0x5A).
// Channel 0 = FRONT, 1 = REAR, 2 = LEFT, 3 = RIGHT.
// Repeats every 3 s to monitor device connections.
#include <Wire.h>

// Hardware config
const uint8_t MUX = 0x70;
const char *NAME[4] = {"FRONT", "REAR", "LEFT", "RIGHT"};

// Mux + device helpers
bool present(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool muxSelect(int ch) // negative channel disables all channels
{
  Wire.beginTransmission(MUX);
  Wire.write(ch < 0 ? 0 : (uint8_t)(1 << ch));
  return Wire.endTransmission() == 0;
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);

  Serial.println();
  Serial.println("Safe-Step mux channel scan");
}

void loop()
{
  if (!present(MUX))
  {
    Serial.println("Mux NOT found at 0x70: check wires 1-9 (power, D21/D22 to the mux)");
    delay(3000);
    return;
  }

  for (int ch = 0; ch < 8; ch++)
  {
    if (!muxSelect(ch))
    {
      Serial.print("ch ");
      Serial.print(ch);
      Serial.println(": mux select FAILED");
      continue;
    }

    bool s = present(0x29), d = present(0x5A);

    if (ch >= 4 && !s && !d) continue; // skip empty unused channels

    Serial.print("ch ");
    Serial.print(ch);

    if (ch < 4)
    {
      Serial.print(" (");
      Serial.print(NAME[ch]);
      Serial.print(")");
    }

    Serial.print(": sensor ");
    Serial.print(s ? "OK     " : "MISSING");
    Serial.print("  driver ");
    Serial.println(d ? "OK" : "MISSING");
  }

  muxSelect(-1);
  Serial.println("----");
  delay(3000);
}