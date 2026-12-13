// Safe-Step live bus check: prints every second whether the sensor (0x29) and the haptic driver (0x5A) answer
#include <Wire.h>

bool present(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Wire.begin(); // SDA = D21, SCL = D22
  Wire.setClock(100000);
  Serial.println("Live scan: sensor 0x29 / driver 0x5A");
}

void loop()
{
  Serial.print("sensor 0x29: ");
  Serial.print(present(0x29) ? "OK     " : "MISSING");
  Serial.print("   driver 0x5A: ");
  Serial.println(present(0x5A) ? "OK" : "MISSING");
  delay(1000);
}