# Safe-Step: A Hands-Free Haptic Obstacle-Detection Belt

![Safe-Step belt and poster at the Senior Design Expo](docs/images/expo_display.png)

Safe-Step is a wearable belt that helps people who are blind or have low vision sense obstacles around them. Four sensor stations at the **front, rear, left, and right** of the waist detect objects within **1 m** and vibrate on the side where the object is. The vibration gets stronger as the object gets closer.

There is **no audio**, so the user's ears stay free for traffic and other sounds, and **both hands stay free** for a white cane or guide dog. The belt is meant to add to those tools, not replace them.

**Result:** named among the top 17 teams (finalists) at the University of Toledo Senior Design Expo, December 2026.

## Why

White canes and guide dogs find obstacles mainly at ground level and within arm's reach. In a survey of people with visual impairments, 13% reported a head-level accident at least once a month, and 86% of head-level accidents happened outdoors [1]. Audio-based aids can mask the traffic sounds people rely on.

## How it works

![System architecture](docs/images/architecture.png)

1. Each station has a **VL53L5CX** multizone time-of-flight sensor that measures an 8 x 8 grid (64 zones) at 15 Hz (about 67 ms per frame).
2. The **ESP32** reads the four sensors through a **PCA9548A I2C multiplexer**. Every VL53L5CX shares one I2C address (0x29) and every DRV2605L shares another (0x5A), so each station gets its own mux channel.
3. Firmware discards bad zones (bad status, or outside 5 to 350 cm) and keeps the **nearest valid distance** per station.
4. Inside **1 m**, that station's **DRV2605L** haptic driver turns on its **ERM coin motor**, and the drive level grows on a **cubic curve** as the object gets closer. An 80 mm hysteresis band stops the motor from chattering at the 1 m edge.
5. **Fail-safes:** a motor switches off if its sensor stops reporting for 0.5 s, and a haptic driver that resets is put back into realtime mode within 250 ms.

![Distance-to-vibration mapping](docs/images/intensity_curve.png)

| Station | Mux channel |
| ------- | ----------- |
| FRONT   | 0           |
| REAR    | 1           |
| LEFT    | 2           |
| RIGHT   | 3           |

Four channels are still free, so more stations can be added.

## Results

Final prototype against the project requirements:

| Requirement    | Target              | Final prototype                                              | Status      |
| -------------- | ------------------- | ------------------------------------------------------------ | ----------- |
| Alert distance | Obstacle ahead      | Alerts within 1 m                                            | Met         |
| Coverage       | 120 degrees or more | 4 x 45 degrees (180 degrees)                                 | Met         |
| Response time  | 200 ms or less      | 67 ms sensor frame time                                      | Met         |
| Haptic zones   | 6 or more           | 4                                                            | **Not met** |
| Weight         | 400 g or less       | 605 g                                                        | **Not met** |
| Battery life   | 8 h or more         | About 9 h in typical use (motors not vibrating continuously) | Met         |

The battery figure is from typical use, not continuous vibration on all four motors, which would be shorter. No formal user trial has been run yet.

## Repository layout

```
firmware/
  safestep_4unit/        Main sketch: 4 stations behind the mux (open this one)
  tools/                 Bring-up and diagnostic sketches (bus scan, per-unit tests, buzz tests)
  test/                  haptic_mapping.h + PC unit tests (10 test cases, 47 checks) + test matrix
  archive/               Earlier iterations and the original YDLIDAR X4 prototype
hardware/
  3D/                   3D-printable cases: sensor unit (v2) and controller (options A and C)
  schematics/            Wiring diagrams and protoboard layouts
  BOM.md                 Parts list for the final build
docs/
  wiring.md              Pinout, addresses, cable colors
  bringup-and-troubleshooting.md   How to debug the I2C bus, mux, and haptic drivers
  poster/                Final Expo poster (PPTX and PDF)
  images/                Diagrams and photos used in this README
```

## Build it

1. **Parts:** see [`hardware/BOM.md`](hardware/BOM.md).
2. **Print the cases:** see [`hardware/3D/README.md`](hardware/3D/README.md).
3. **Wire it:** see [`docs/wiring.md`](docs/wiring.md) and [`hardware/schematics/`](hardware/schematics/).
4. **Flash it:** see below.

### Flash the firmware

1. Install the Arduino IDE and add ESP32 board support (board: "ESP32 Dev Module").
2. Install these libraries from the Library Manager:
   - **SparkFun VL53L5CX Arduino Library**
   - **Adafruit DRV2605 Library**
3. Open `firmware/safestep_4unit/safestep_4unit.ino`, select your board and port, and upload.
4. Open the Serial Monitor at **115200 baud**. The sketch prints the last restart reason, whether the mux and each station's driver and sensor were found, then a status line per station several times a second. Start-up takes about 10 s because each sensor's firmware is uploaded at boot.

The sketch also runs with fewer than four stations. Missing stations are reported at start-up and stay off.

### Test one station by itself

If a station does not work, plug it straight into the ESP32 (no mux) and run `firmware/tools/safestep_single_unit_test/`. It scans the bus, checks the driver ID, runs a 5 s motor load test, then runs the live sensor-to-motor loop, and prints PASS or FAIL for each step. See [`docs/bringup-and-troubleshooting.md`](docs/bringup-and-troubleshooting.md).

### Run the unit tests (no hardware needed)

```bash
cd firmware/test
g++ -std=c++17 -Wall -Wextra test_haptic_mapping.cpp -o test_haptic_mapping
./test_haptic_mapping
```

Expected: `47 checks, 0 failed -> OVERALL PASS`. The tests cover the zone filter, nearest-zone selection, cubic curve, hysteresis, and the stale-frame fail-safe. The main sketch contains a copy of the same logic.

## Tunable settings

These constants are at the top of `firmware/safestep_4unit/safestep_4unit.ino`:

| Constant                               | Value     | Meaning                                               |
| -------------------------------------- | --------- | ----------------------------------------------------- |
| `NO_VIBE_THRESHOLD_MM`                 | 1000      | Alert distance                                        |
| `HYSTERESIS_MM`                        | 80        | Extra distance needed to switch a motor off           |
| `MIN_FELT_INTENSITY` / `MAX_INTENSITY` | 25 / 90   | Motor drive range (ERM motors stutter below about 25) |
| `MIN_VALID_MM` / `MAX_VALID_MM`        | 50 / 3500 | Zones outside this range are ignored                  |
| `STALE_FRAME_MS`                       | 500       | Fail-safe timeout                                     |

## Known limitations and future work

- Only 4 haptic zones were built (target was 6 or more). The mux has 4 free channels, so 6 to 8 zones is a hardware add-on.
- The belt weighs 605 g (target was 400 g). Lighter cases and a custom PCB are the main ways to reduce it.
- The ESP32 and multiplexer are left unsoldered (on a development board and mini breadboard) so either part can be swapped. A custom PCB would be more robust.
- User trials with blind and low-vision users have not been done yet.

## Project history

The project started with a YDLIDAR X4 2D LiDAR (sketches in `firmware/archive/`). It was replaced with four VL53L5CX multizone sensors, which see a grid of 64 zones instead of a single plane. A custom PCB was planned but hand-soldered protoboards were used for the final build.

## Team

University of Toledo, Department of Electrical Engineering and Computer Science, Senior Design (EECS 4020).

- **Emaad Khan** (Computer Science and Engineering): system design, firmware, wiring and soldering, case design, integration, testing, documentation
- **Harun Musa:** parts research, bill of materials, ordering, testing, PCB design
- **Walid Kachour:** battery and power module research
- **Hamza Hamdallah:** breadboard prototyping
- **Alexander Gorovoy:** concept art

Project advisor: Dr. Ahmad Javaid. Senior Design professor: Dr. Ashish Kharel.

## References

[1] R. Manduchi and S. Kurniawan, "Watch your head, mind your step: Mobility-related accidents experienced by people with visual impairment," Tech. Rep. UCSC-SOE-10-24, University of California, Santa Cruz, 2010.
[2] STMicroelectronics, VL53L5CX 8 x 8 multizone time-of-flight sensor, datasheet.
[3] Texas Instruments, DRV2605L haptic driver for ERM and LRA, datasheet.

## License

MIT. See [`LICENSE`](LICENSE).
