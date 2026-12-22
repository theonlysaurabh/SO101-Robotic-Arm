"""Mission 4 — Validate custom planar Forward Kinematics against MuJoCo over 100 poses."""

import numpy as np
import mujoco
import arm

model, data = arm.load()
geo = arm.measure_geometry(model)
print("Link lengths (mm):", np.round(geo["L"], 1))
print("Zero-pose angles (deg):", np.round(np.degrees(geo["phi"]), 1), "\n")

rng = np.random.default_rng(1)
low, high = np.degrees(model.jnt_range[:6].T)
errors = []

for trial in range(100):
    q = rng.uniform(low, high)
    q[4] = 0  # Lock wrist_roll = 0 for 2D check (comment out to see ~15.5 mm 3D offset)
    data.qpos[:6] = np.radians(q)
    mujoco.mj_kinematics(model, data)
    mine = arm.fk_planar(q, geo)
    theirs = arm.tip(data)
    errors.append(np.linalg.norm(mine - theirs))
    if trial < 3:
        print(f"pose {np.round(q[:4])}  mine {np.round(mine)}  MuJoCo {np.round(theirs)}")

print(f"\nLargest disagreement over 100 poses: {max(errors):.3f} mm")
