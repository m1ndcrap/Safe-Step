// Safe-Step bus check: verifies I2C line health and detects the multiplexer.
// Checks SDA (D21) and SCL (D22) idle levels, then scans all I2C addresses at 100 kHz.
// Both lines should be HIGH when idle.
#include <Wire.h>

// Checks the idle level of an I2C line.
void lineCheck(int pin, const char *name)
{
  pinMode(pin, INPUT); // no internal pull-up, checks the bus pull-ups
  delay(5);

  int v = digitalRead(pin);

  Serial.print("  ");
  Serial.print(name);
  Serial.print(" idle level: ");
  Serial.println(v ? "HIGH (pull-up present, OK)" : "LOW  (no pull-up, or line shorted to GND)");
}

// Arduino entry points
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Safe-Step bus check");

  lineCheck(21, "SDA (D21)");
  lineCheck(22, "SCL (D22)");

  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);
  Serial.println("Scan:");

  int found = 0;

  for (uint8_t a = 1; a < 127; a++)
  {
    Wire.beginTransmission(a);

    if (Wire.endTransmission() != 0) continue;
    found++;

    Serial.print("  0x");

    if (a < 16) Serial.print('0');

    Serial.print(a, HEX);

    if (a >= 0x70 && a <= 0x77) Serial.print("  <- multiplexer (expected 0x70)");
    if (a == 0x29) Serial.print("  <- a sensor on an open channel");
    if (a == 0x5A) Serial.print("  <- a haptic driver on an open channel");

    Serial.println();
  }

  if (found == 0) Serial.println("  nothing found");
}

void loop()
{
}