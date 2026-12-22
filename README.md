# SO-101 6-DOF Robotic Arm: Simulation, Kinematics & Leader–Follower Deployment

![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20macOS%20%7C%20Raspberry%20Pi%20(Planned)-blue)
![Simulator](https://img.shields.io/badge/Simulator-MuJoCo-green)
![Framework](https://img.shields.io/badge/Framework-Hugging%20Face%20LeRobot-yellow)
![Hardware](https://img.shields.io/badge/Actuators-Feetech%20STS3215%20(x12)-orange)

## Project Description

This repository documents the complete, end-to-end engineering development of the **SO-101 6-DOF Leader–Follower Robotic Arm**—spanning physics simulation, mathematical kinematics, closed-loop autonomous pick-and-place, real-world servo commissioning, 3D-printed mechanical assembly, and live **Hugging Face LeRobot** teleoperation.

Rather than presenting only final polished scripts, this project serves as a **complete engineering reference and troubleshooting log**. Every environment conflict, kinematics edge case, collision-mesh limitation, servo hardware trap, and dependency crash encountered is documented alongside its root cause and verified fix in [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md).

### End-to-End Engineering Pipeline

```text
[1. MuJoCo Physics & Dynamics]     --> Model inspection, 500 Hz physics, step-response overshoot analysis
               │
               ▼
[2. Custom Kinematics & Control]   --> Cosine-blended toolkit (arm.py), 2D/3D FK validation, Jacobian IK
               │
               ▼
[3. Autonomous Pick & Place (6B)]  --> Dynamic MjSpec scene, magnet hook, closed-loop drop-off correction
               │
               ▼
[4. STS3215 Servo Bench Testing]   --> One-at-a-time scan, EEPROM ID write (1–6), powered 2048 horn zeroing
               │
               ▼
[5. Mechanical Assembly & Safety]  --> Bottom-to-top 6-DOF build, SO-101 cable guides, 10-point power-on check
               │
               ▼
[6. LeRobot Teleoperation & Edge]  --> Calibration JSON backups, real-time mirroring -> Raspberry Pi
```

---

## SO-101 Specifications & Joint Limits

Simulation physics timestep: `0.002 s` (`500` physics steps/second).

| Joint Name | Primary Function | Min Limit | Max Limit | Total Sweep |
| :--- | :--- | :---: | :---: | :---: |
| `shoulder_pan` | Horizontal azimuth base sweep | `-110.0°` (`-1.92 rad`) | `+110.0°` (`+1.92 rad`) | `220.0°` (`3.84 rad`) |
| `shoulder_lift` | Pitch elevation of upper arm | `-100.0°` (`-1.75 rad`) | `+100.0°` (`+1.75 rad`) | `200.0°` (`3.49 rad`) |
| `elbow_flex` | Forearm pitch fold/unfold | `-96.8°` (`-1.69 rad`) | `+96.8°` (`+1.69 rad`) | `193.6°` (`3.38 rad`) |
| `wrist_flex` | End-effector vertical pitch | `-95.0°` (`-1.66 rad`) | `+95.0°` (`+1.66 rad`) | `190.0°` (`3.32 rad`) |
| `wrist_roll` | Axial end-effector rotation | `-157.2°` (`-2.74 rad`) | `+162.8°` (`+2.84 rad`) | `320.0°` (`5.58 rad`) |
| `gripper` | Single-actuator linked jaw pinch | `-10.0°` (`-0.17 rad`) | `+100.0°` (`+1.75 rad`) | `110.0°` (`1.92 rad`) |

* **Zero-Pose Link Lengths:** $L_1 = 116.0\text{ mm}$, $L_2 = 135.0\text{ mm}$, $L_3 = 159.4\text{ mm}$ ($R_{\max} = 410.4\text{ mm}$)
* **Zero-Pose Angles:** $\phi_1 = 76.0^\circ$, $\phi_2 = 2.2^\circ$, $\phi_3 = -2.8^\circ$
* **Workspace Dead Cone:** `shoulder_pan` is bounded to $\pm 110^\circ$, creating an unreachable `140°` cylindrical wedge behind the base.

---

## Simulation Missions & Milestones

| Mission | Script | Key Technical Outcome | Evidence |
| :--- | :--- | :--- | :--- |
| **Setup & Wave** | `simulation/wave_demo.py` | Phase-shifted sinusoidal wave across all 6 actuators (`AMPLITUDE`/`SPEED` edit-save-run loop). | Interactive viewer |
| **Mission 1** | `simulation/m1_inspect.py` | Parsed `scene.xml` joints, limits (deg + rad), rigid body masses & `500 Hz` timestep. | `evidence/m1_output.txt` |
| **Mission 2** | `simulation/m2_step_test.py` | Headless `10°`/`30°`/`60°` step-response tests (`30°` step -> `34.97°` peak, `16.6%` overshoot, `148 ms` to `90%`). | `evidence/m2_output_30.txt`, `step_*.png` |
| **Mission 3** | `simulation/arm.py`, `m3_routine.py` | Cosine-blended S-curve motion toolkit (`arm.py`) with `nod()`, `0.75 s` moves & headless fast mode. | `evidence/m3_nod.png` |
| **Mission 4** | `simulation/m4_fk_check.py` | Custom `fk_planar()` verified over 100 poses (`0.082 mm` max error at `wrist_roll=0`; `~15.5 mm` 3D axial tip offset). | `evidence/m4_output.txt` |
| **Mission 5** | `simulation/m5_ik_test.py`, `m5_goto.py` | Damped least-squares Jacobian IK (`solve_ik`), unreachable bounds, damping trade-offs & current-pose seeding. | `evidence/m5_output.txt` |
| **Mission 6A** | `simulation/m6a_draw_circle.py` | 60-point circular trajectory drawing with live tip tracing & sideways/Z-sag error plotting. | `evidence/circle_top_view.png` |
| **Mission 6B** | `simulation/m6b_pick_place.py` | Dynamic `MjSpec` pick-and-place with `AFTER_STEP` magnet hook + closed-loop `(dx, dy)` drop-off correction. | `evidence/m6b_output.txt`, `m6b_carry.png` |

---

## Hardware Bench Testing & LeRobot Teleoperation

### Critical Hardware Safety Rules
* **Voltage Separation:** Use a **5V supply** for the **7.4V Leader motors**—connecting 12V to 7.4V motors will permanently burn them.
* **One Motor at a Time:** Connect strictly **one** STS3215 servo to the USB bus adapter during EEPROM ID assignment to prevent bus collisions.
* **Powered 2048 Centering:** Fit every splined servo horn while the motor is powered and actively holding **`2048`**. Never force the shaft by hand while powered.

### Bench Test Loop (Repeat for All 12 Servos: `F1–F6`, `L1–L6`)
```powershell
python hardware/bench_scan.py COM5      # Ping bus: ID, position, voltage, temp
python hardware/bench_setid.py COM5 3   # Permanently write joint ID (1–6) to EEPROM
python hardware/bench_check.py COM5 3   # Sweep test & park/hold at 2048
```

### LeRobot Calibration & Teleoperation
```powershell
# Install LeRobot (quotes required in PowerShell)
python -m pip install "lerobot[core_scripts,feetech]"

# Find serial ports & calibrate
lerobot-find-port
lerobot-calibrate --robot.type=so101_follower --robot.port=COM5 --robot.id=my_awesome_follower_arm
lerobot-calibrate --teleop.type=so101_leader --teleop.port=COM6 --teleop.id=my_awesome_leader_arm

# Launch live teleoperation (manually match arm poses first!)
lerobot-teleoperate \
    --robot.type=so101_follower --robot.port=COM5 --robot.id=my_awesome_follower_arm \
    --teleop.type=so101_leader --teleop.port=COM6 --teleop.id=my_awesome_leader_arm
```

---

## Quick Start (Simulation)

```powershell
# 1. Clone the official upstream SO-101 MuJoCo model
git clone [https://github.com/TheRobotStudio/SO-ARM100.git](https://github.com/TheRobotStudio/SO-ARM100.git)

# 2. Create & activate Python 3.13 (64-bit) virtual environment
py -3.13 -m venv env
.\env\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install --only-binary=:all: -r requirements-sim.txt

# 3. Point scripts to your local scene.xml
$env:SO101_SCENE_XML = "C:\so101sim\SO-ARM100-main\Simulation\SO101\scene.xml"

# 4. Run any mission
cd simulation
python m6b_pick_place.py
```

---

## Additional Documentation
* **Full Problem-to-Solution Log:** [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md)
* **Hardware Commissioning Log:** [`hardware/commissioning_log.md`](hardware/commissioning_log.md)
* **Calibration Backup Guide:** [`calibration/README.md`](calibration/README.md)
* **Mission Technical Q&A:** [`evidence/answers.txt`](evidence/answers.txt)

## Roadmap
- [x] MuJoCo setup, viewer exploration & Missions 1–6B
- [x] 12x STS3215 servo bench testing, EEPROM IDs & 2048 centering
- [x] Leader–Follower calibration & LeRobot teleoperation (Windows & macOS)
- [ ] Local deployment on Raspberry Pi
- [ ] Imitation learning & real-world autonomous pick-and-place
