"""wave_demo.py — Sinusoidal phase-shifted wave across all 6 SO-101 actuators."""

import os
import time
import numpy as np
import mujoco
import mujoco.viewer

SCENE = os.environ.get(
    "SO101_SCENE_XML",
    r"C:\so101sim\SO-ARM100-main\Simulation\SO101\scene.xml",
)
AMPLITUDE = 0.35      # Fraction of each joint's range to sweep (keep < 0.5)
SPEED = 0.8           # Radians per second

model = mujoco.MjModel.from_xml_path(SCENE)
data = mujoco.MjData(model)

print(f"Loaded {SCENE}: {model.nu} actuators")
for i in range(model.nu):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    lo, hi = model.actuator_ctrlrange[i]
    print(f"  [{i}] {name:<16} range {lo:+.2f} to {hi:+.2f}")

with mujoco.viewer.launch_passive(model, data) as viewer:
    start = time.time()
    while viewer.is_running():
        t = time.time() - start
        for i in range(model.nu):
            lo, hi = model.actuator_ctrlrange[i]
            mid = 0.5 * (lo + hi)
            amp = AMPLITUDE * (hi - lo)
            data.ctrl[i] = mid + amp * np.sin(SPEED * t - 0.9 * i)
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
