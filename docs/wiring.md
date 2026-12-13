# Wiring reference

## I2C and addresses

| Device | Address | Notes |
| --- | --- | --- |
| PCA9548A multiplexer | 0x70 | On the ESP32's main I2C bus |
| VL53L5CX sensor | 0x29 | Same on every station, so each sits on its own mux channel |
| DRV2605L haptic driver | 0x5A | Same on every station, same reason |

- **ESP32 pins:** SDA = **D21**, SCL = **D22**.
- **Bus speed:** 100 kHz for normal running (reliable with long cables and the multiplexer). The sensor firmware upload at start-up runs at 400 kHz and falls back to 100 kHz if it fails.
- The sketch accepts the mux with SDA and SCL swapped (D22 / D21) and says so in the log, but the wires should be fixed.

## Mux channels

| Channel | Station |
| --- | --- |
| 0 | FRONT |
| 1 | REAR |
| 2 | LEFT |
| 3 | RIGHT |

Each channel carries one station's sensor and haptic driver (SDx / SCx pins on the mux to SDA / SCL on both).

## Station cable (4 leads)

| Color | Signal |
| --- | --- |
| Black | GND |
| Red | 3.3 V (`3V3_SENS` in the schematics) |
| Blue | SDA (mux channel SDx) |
| Yellow | SCL (mux channel SCx) |

Each station board holds the VL53L5CX sensor, a DRV2605L driver, and an ERM coin motor on M+ / M-.

## Rules that mattered

- The **DRV2605L VIN is 3.3 V, never 5 V.** Leave the driver's IN pad open.
- The mux, ESP32, and every station must **share one common ground**.
- Use insulated wire for signals. Keep solder joints and connectors tight: almost every fault during bring-up was a loose contact or a weak ground, not code.
- Use a USB **data** cable (not charge-only) to program the ESP32.

## Power

```
LiPo 3.7 V 5000 mAh -> USB-C charge/boost module (5 V OUT) -> switch -> Schottky diode -> ESP32 VIN
ESP32 3V3 -> JP1 (shunt) -> 3V3_SENS rail -> mux VIN, every sensor, every haptic driver
```

- The charge/boost module charges the battery from USB-C and boosts it to 5 V.
- The power switch goes on the module's 5 V output line. Measure the voltage drop under load.
- A Schottky diode (stripe toward the ESP32) sits between the switch and the ESP32 VIN pin so the battery and a USB cable plugged into the ESP32 cannot back-feed each other. Without the diode, keep the switch OFF whenever USB is plugged in.
- JP1 is a shunt jumper on the 3.3 V line. Pull it to isolate the stations from the ESP32 when debugging.
- The ESP32's on-board regulator supplies the whole 3V3_SENS rail. After running all four stations for a few minutes, check that the regulator near the USB port is not too hot to touch. If it is, add a separate 3.3 V regulator.
- The worst-case load is roughly 0.9 A at 5 V (ESP32 about 150 mA, sensors about 400 mA, motors about 320 mA, other about 20 mA). That is an estimate, so measure the real draw for your build.
- Measured battery life: about 9 h in typical use. Continuous vibration on all four motors has not been measured and would be shorter.

## Schematics

The wiring diagrams are in [`../hardware/schematics/`](../hardware/schematics/):

- `SafeStep_Schematic_Stage1.png` and `SafeStep_Schematic_Stage2.png`: controller wiring (mux, drivers, sensor and motor connectors). Stage 2 shows channels 0 and 1; channels 2 and 3 repeat the same wiring.
- `SafeStep_Protoboard1_Controller.png` and `SafeStep_Protoboard2-3_SensorUnit.png`: protoboard layouts.
