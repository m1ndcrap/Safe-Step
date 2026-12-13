# Firmware

All sketches target the **ESP32 Dev Module** and use the Arduino IDE (115200 baud). Each sketch sits in a folder with the same name, as the Arduino IDE requires.

Libraries: **SparkFun VL53L5CX Arduino Library** and **Adafruit DRV2605 Library**. Some diagnostic sketches use only `Wire` and plain register writes.

## `safestep_4unit/`: the main sketch

Four stations behind the PCA9548A mux. Channel 0 = FRONT, 1 = REAR, 2 = LEFT, 3 = RIGHT. Each sensor drives only its own motor. Includes driver self-recovery, bus recovery, a restart-reason print, and a per-station status line.

## `tools/`: bring-up and diagnostics

| Sketch | Purpose |
| --- | --- |
| `safestep_bus_check` | Checks the SDA and SCL lines and scans the bus (use after replacing the mux) |
| `safestep_mux_scan` | Lists what answers on each of the 8 mux channels, every 3 s |
| `safestep_live_scan` | Prints every second whether the sensor (0x29) and driver (0x5A) answer. Wiggle wires to find a bad joint |
| `safestep_unit_check` | One station, no mux: finds 0x29 and 0x5A, reads the driver ID, buzzes the motor |
| `safestep_single_unit` | One station, no mux: full sensor-to-motor behavior |
| `safestep_single_unit_test` | One station, no mux: PASS/FAIL for bus scan, driver ID, motor load test, and live test |
| `safestep_drv_diag` | Haptic driver diagnostic without the driver library |
| `safestep_buzz_ramp` | Soft-start buzz test that counts driver resets |
| `safestep_buzz_dropout` | Checks whether the driver stops answering when the motor switches on |
| `safestep_buzz_hold` | Runs one motor at a time for 6 s so you can measure voltages |
| `safestep_channel_diag_v2` | Per-channel driver check that captures over-current and over-temperature flags |

## `test/`: unit tests

`haptic_mapping.h` is the distance-to-vibration logic with no hardware dependencies. `test_haptic_mapping.cpp` runs 10 test cases (47 checks) on a PC. `Unit_Test_Matrix.docx` documents each case. Build and run:

```bash
g++ -std=c++17 -Wall -Wextra test_haptic_mapping.cpp -o test_haptic_mapping
./test_haptic_mapping
```

The main sketch contains a copy of this logic (the `hm` namespace). If you change one, change the other.

## `archive/`: earlier work

| Sketch | What it was |
| --- | --- |
| `safestep_proto_4sensor` | First four-station prototype (TCA9548A mux) |
| `safestep_4unit_v2`, `v3`, `v4` | Earlier versions of the main sketch (driver self-healing, mux bus recovery) |
| `safestep_channel_diag` | First per-channel driver diagnostic |
| `ydlidar_x4_zone_parser`, `ydlidar_x4_forward_arc` | Original YDLIDAR X4 2D LiDAR prototype, replaced by the VL53L5CX sensors |
