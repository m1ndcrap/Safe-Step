# Bring-up and troubleshooting

Lessons from building the belt. Almost every fault we hit was **hardware** (a weak ground, a loose contact, a bad solder joint), not code. Work from the simplest test upward.

## Recommended order

1. **Meter checks before power.** With nothing plugged in, 5 V to GND, 3V3_SENS to GND, SDA to SCL, SDA to GND, and SCL to GND should all read open. See the notes on `hardware/schematics/SafeStep_Schematic_Stage1.png`.
2. **Bus check.** Run `firmware/tools/safestep_bus_check/`. SDA (D21) and SCL (D22) should both read HIGH (pulled up), and the scan should show the mux at 0x70.
3. **Mux scan.** Run `firmware/tools/safestep_mux_scan/`. Each station's channel should list **0x29** (sensor) and **0x5A** (haptic driver). It repeats every 3 s, so you can wiggle a cable and watch its channel change.
4. **One station at a time, no mux.** Plug a single station straight into the ESP32 (black = GND, red = 3V3, blue = SDA on D21, yellow = SCL on D22) and run `firmware/tools/safestep_single_unit_test/`. It prints PASS or FAIL for the bus scan, driver ID, a 5 s motor load test, and the live sensor-to-motor loop.
   - If a station fails alone, suspect that station's soldering or wiring.
   - If every station passes alone but fails behind the mux, suspect power, ground, or current distribution.
5. **Full belt.** Run `firmware/safestep_4unit/`.

## Reading the main sketch's log

At start-up the sketch prints the **last restart reason** (power-on or reset pin, brownout, crash, watchdog, software restart), whether the mux was found, and a summary of each station's driver and sensor. While running, each status line shows the nearest distance per station, the motor level, the driver state (`drv=`), and how many times that driver had to be recovered (`rc=`).

- **Brownout** as the restart reason means the supply voltage sagged. Check power wiring, the diode drop, and the battery.
- **Power-on or reset pin** is also what you see when you press the EN button or replug USB.
- `>>> <STATION> haptic driver LOST` means a driver stopped answering mid-run (usually a loose connection). `found (late)` means it came back.
- A station whose sensor failed to start stays off, and the others keep working.

## Haptic driver (DRV2605L) behavior

- Realtime mode is `MODE = 0x05` with the level written to RTP register `0x02`.
- If the driver resets (for example from a power dip when the motor starts), its MODE register falls back to `0x40` (standby) and the motor goes silent. The main sketch checks every 250 ms, puts the driver back into realtime mode, and counts the resets in `rc=`. A rising `rc=` count points to a power or ground problem.
- `firmware/tools/safestep_channel_diag_v2/`, `safestep_buzz_dropout/`, and `safestep_buzz_ramp/` help find out why a motor stays silent by reading the MODE and status registers while the motor runs.
- `firmware/tools/safestep_buzz_hold/` runs one motor at a time for 6 s so you can measure its voltages with a meter while it buzzes. The driver VIN should read about 3.2 V against the ESP32 GND, and the driver GND about 0 V. A GND pin above about 0.3 V means a broken ground.

## I2C bus

- The sketch frees a stuck bus by clocking SCL up to 9 times, then retries the mux.
- If the mux only answers with SDA and SCL swapped, the sketch runs that way and prints a warning. Swap the two wires to fix it properly.
- The bus runs at 100 kHz. Only the sensor firmware upload at start-up uses 400 kHz (about 10 s total for four sensors instead of about 40 s), and it falls back to 100 kHz if that fails.
- A 3.3 V pull-up of about 4.7 kohm on SDA and SCL is needed if the mux breakout has no pull-ups on the board (about 10 kohm from SDA to VIN means they are present).

## Other tips

- Solder each wire onto the pin's own pad, never the neighboring hole.
- Keep the switch OFF whenever USB is plugged in unless the Schottky diode is fitted.
- If the ESP32's regulator near the USB port is too hot to touch after a few minutes with all four stations running, add a separate 3.3 V regulator.
- Use a USB data cable, not a charge-only cable.
