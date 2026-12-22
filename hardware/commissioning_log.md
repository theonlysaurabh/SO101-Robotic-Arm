# STS3215 Servo Commissioning Log

* **Leader Supply:** 5V (for 7.4V Leader servos — **NEVER apply 12V**)
* **Follower Supply:** 12V (for 12V Follower servos)
* **Baud Rate:** `1,000,000` | **Horn Center Position:** `2048` (fitted powered & holding)

## Follower Arm (`COM5` / macOS: `/dev/cu.usbmodem5B8E1138631`)
| Label | Joint | EEPROM ID | Volts | Temp | Centered (2048) | Status |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| F1 | `shoulder_pan` | 1 | _fill_ | _fill_ | [x] | PASS |
| F2 | `shoulder_lift` | 2 | _fill_ | _fill_ | [x] | PASS |
| F3 | `elbow_flex` | 3 | _fill_ | _fill_ | [x] | PASS |
| F4 | `wrist_flex` | 4 | _fill_ | _fill_ | [x] | PASS |
| F5 | `wrist_roll` | 5 | _fill_ | _fill_ | [x] | PASS |
| F6 | `gripper` | 6 | _fill_ | _fill_ | [x] | PASS |

## Leader Arm (`COM6` / macOS: `/dev/cu.usbmodem5B8E1147501`)
| Label | Joint | EEPROM ID | Volts | Temp | Centered (2048) | Status |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| L1 | `shoulder_pan` | 1 | _fill_ | _fill_ | [x] | PASS |
| L2 | `shoulder_lift` | 2 | _fill_ | _fill_ | [x] | PASS |
| L3 | `elbow_flex` | 3 | _fill_ | _fill_ | [x] | PASS |
| L4 | `wrist_flex` | 4 | _fill_ | _fill_ | [x] | PASS |
| L5 | `wrist_roll` | 5 | _fill_ | _fill_ | [x] | PASS |
| L6 | `gripper` | 6 | _fill_ | _fill_ | [x] | PASS |
