# Troubleshooting Log: Every Problem Encountered & Verified Solution

## 1. Windows, PowerShell & Python Environment Issues

| Problem / Error Message | Root Cause | Verified Solution |
| :--- | :--- | :--- |
| `Activate.ps1 cannot be loaded because running scripts is disabled on this system` | Default Windows PowerShell execution policy blocks local `.ps1` scripts. | Run `Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser` and confirm `Y` (or use CMD with `env\Scripts\activate.bat`). |
| `No module named pip` inside `.venv` | Corrupted virtual environment missing `pip`. | Run `deactivate`, remove `.venv` (`Remove-Item -Recurse -Force .\.venv`), recreate with `py -3.13 -m venv env`, activate, and run `python -m pip install --upgrade pip`. |
| `Unknown compiler(s)` or `No matching distribution found for mujoco` | Experimental free-threaded Python build, wrong Python version, or missing prebuilt wheel. | Use standard 64-bit Python 3.13 (3.12 for PyTorch/LeRobot) without free-threaded binaries and install with `--only-binary=:all:`. |
| Architecture check reports `ARM64` instead of `AMD64` | ARM64 Python installed on a Snapdragon/ARM Windows laptop; MuJoCo wheels target x64. | Install **x64 Python 3.13 ("Windows installer (64-bit)")** (runs via Windows 11 emulation) and rebuild `env`. |
| `'py' is not recognized` | `py launcher` or PATH option unchecked during Python setup. | Reopen terminal; if unresolved, rerun Python installer → **Modify** → enable `py launcher` and **Add Python to environment variables**. |
| PowerShell error during `pip install lerobot[core_scripts,feetech]` | PowerShell interprets unquoted `[...]` as wildcard syntax. | Wrap in double quotes: `python -m pip install "lerobot[core_scripts,feetech]"`. |

## 2. MuJoCo Simulation & Kinematics Issues

| Problem / Behavior | Root Cause | Verified Solution |
| :--- | :--- | :--- |
| `ValueError: ParseXML: Error opening file 'scene.xml'` | Cloned `johannstark/so-101-mujoco` (`assets/so101.xml`) instead of `TheRobotStudio/SO-ARM100`, or ran from the wrong CWD. | Use `TheRobotStudio/SO-ARM100`, verify `Simulation/SO101/scene.xml` exists, and set `SO101_SCENE_XML`. |
| `IndentationError` / `wait()` running outside `move()` in `arm.py` | Copying code from PDF dropped leading spaces. | Indent `wait(...)` properly inside `def move(...)` after the `for` loop. |
| `fk_planar` error jumps from `0.082 mm` to `~15.5 mm` when `wrist_roll` rotates | Planar 2D FK ignores `wrist_roll`; the gripper tip sits slightly offset from the roll axis and traces a `~15.5 mm` radius circle in 3D. | Fix `q[4] = 0` for 2D planar verification, or upgrade to full 3D homogeneous transformation matrices. |
| FK outputs `z = -106 mm` (below floor) with no warning | `mj_kinematics()` computes pure trigonometry without physics or collision detection. | Run full physics steps (`mj_step`) or enforce workspace Z-floor bounds. |
| Simulated gripper jaws push away the 25 mm cube instead of pinching | MJCF wraps jaws in simplified convex hulls, making the interior gap effectively solid. | Implemented Mission 6B idealized magnet: `spec.add_exclude` + `arm.AFTER_STEP` hook + zeroing `data.qvel` every physics tick. |
| `~6 mm` sideways placement drift in Mission 6B drop-off | Fixed local magnet offset shifts sideways as the gripper naturally tilts during IK lowering. | Added a closed-loop `(dx, dy)` correction move right before `magnet_off()`. |
| Targets like `[500, 0, 100]` or `[150, -200]` fail IK | Outside reachable workspace (max reach `~390–410 mm`; `shoulder_pan` capped at `±110°`). | Check `ok` returned by `arm.solve_ik(...)` and try `arm.READY` as a fallback seed. |

## 3. Hardware Bench Testing & LeRobot Teleoperation Issues

| Problem / Error Message | Root Cause | Verified Solution |
| :--- | :--- | :--- |
| `ModuleNotFoundError: No module named 'scservo_sdk'` | Wrong environment active, global pip mismatch, or missing SDK package. | Activate `(env)`, run `python -m pip install feetech-servo-sdk scservo_sdk`, and verify `sys.executable` matches your venv. |
| Multiple motors respond at once during ID setup | Daisy-chained factory motors share the same default ID on the shared bus. | Power down and connect strictly **one** STS3215 servo at a time during `bench_scan` → `bench_setid` → `bench_check`. |
| `lerobot-find-port` lists no ports | No power to controller board, charge-only USB cable, or missing USB-serial driver. | Check **Device Manager → Ports** (unknown device = driver; missing device = power/cable). |
| `Could not connect on port COM5` | Another terminal or earlier Python bench script is holding the port. | Close all other terminals/Python processes using `COM5` and retry. |
| Connects to port, but zero motors found | Power supply off, loose 3-pin connector, or Waveshare jumpers not set to **B / USB**. | Verify power, reseat 3-pin plugs, set Waveshare jumpers to **B / USB**, and re-run `bench_scan.py`. |
| Motor feels hot to the touch | Joint fighting a mechanical hard stop or binding under load. | Power down immediately and check mechanical motion by hand while unpowered. |
| `'lerobot-find-port' is not recognized` | `(lerobot-env)` not activated or `core_scripts` extra failed to install. | Activate `(lerobot-env)` and reinstall `"lerobot[core_scripts,feetech]"`. |
| `AttributeError: module 'torch' has no attribute 'xpu'` on macOS (`lerobot-teleoperate`) | Newer `diffusers` imports `torch.xpu`, which is absent in PyTorch 2.2. | Run `pip install --no-deps diffusers==0.29.2`, then verify with `python -c "from diffusers.optimization import get_scheduler; print('OK')"`. |
| Follower arm jumps aggressively when teleoperation starts | Leader and Follower start in mismatched physical poses. | Manually place both arms in matching poses before running `lerobot-teleoperate`. |
