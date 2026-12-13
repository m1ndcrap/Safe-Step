# 3D-printable cases

All parts are provided as `.stl` (ready to slice). Dimensions below are the bounding boxes of the STL files, in mm.

## Sensor unit case (v2): print 4 sets

Holds one sensor station: a 6 cm x 4 cm protoboard with the VL53L5CX sensor, DRV2605L driver, and ERM motor.

| File                                          | Size (x y z)   | Qty | Orientation                                      |
| --------------------------------------------- | -------------- | --- | ------------------------------------------------ |
| `unit_case_v2/SafeStep_UnitCase_v2_front.stl` | 55 x 65 x 12.5 | 4   | Open face up                                     |
| `unit_case_v2/SafeStep_UnitCase_v2_lid.stl`   | 55 x 65 x 9.3  | 4   | Full-shell side on the build plate, open face up |

`archive_unit_case_v1/` is the first version. It is kept for reference, and v2 supersedes it.

## Controller case: choose one option

Holds the ESP32 and multiplexer. See `SafeStep_ControllerCase_options.png` for a side-by-side.

**Option A, one enclosure** (`controller_case_A/`)

| File                                 | Size (x y z)    | Qty |
| ------------------------------------ | --------------- | --- |
| `SafeStep_ControllerCase_A_body.stl` | 130 x 70 x 48.4 | 1   |
| `SafeStep_ControllerCase_A_lid.stl`  | 130 x 70 x 5.0  | 1   |

**Option C, separate controller and power cases** (`controller_case_C/`)

| File                                       | Size (x y z)    | Qty |
| ------------------------------------------ | --------------- | --- |
| `SafeStep_ControllerCase_C_brain_body.stl` | 130 x 70 x 48.4 | 1   |
| `SafeStep_ControllerCase_C_brain_lid.stl`  | 130 x 70 x 5.0  | 1   |
| `SafeStep_ControllerCase_C_power_body.stl` | 99 x 57 x 22.4  | 1   |
| `SafeStep_ControllerCase_C_power_lid.stl`  | 99 x 57 x 5.0   | 1   |

Print the bodies with the open face up and the lids flat on the plate. Preview renders are in each folder.
