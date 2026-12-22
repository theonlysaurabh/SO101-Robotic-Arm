"""Mission 5 — Validate Jacobian IK accuracy, unreachable bounds & multi-solution seeding."""

import numpy as np
import mujoco
import arm

model, data = arm.load()
targets = [
    [250, 0, 100],
    [200, 150, 50],
    [300, -100, 150],
    [150, 0, 20],
    [500, 0, 100],      # Beyond physical reach (~390–410 mm)
]

print("target (mm)          ok?    error   iters   angles (deg)")
for t in targets:
    q, ok, err, iters = arm.solve_ik(model, t, arm.READY)
    data.qpos[:6] = np.radians(q)
    mujoco.mj_kinematics(model, data)
    angles_now = np.round(q[:4]).astype(int)
    print(f"{str(t):<20} {str(ok):<6} {err:6.2f}   {iters:4d}    {angles_now}   -> tip {arm.tip(data).round()}")

print("\n--- Task 2: Multiple IK Solutions ---")
t2_target = [150, 0, 20]
q1, _, _, _ = arm.solve_ik(model, t2_target, arm.READY)
q2, _, _, _ = arm.solve_ik(model, t2_target, [0, -41, 41, 49, 0, 0])
print(f"Start from READY:             Angles {np.round(q1[:4]).astype(int)}")
print(f"Start from [0,-41,41,49,0,0]: Angles {np.round(q2[:4]).astype(int)}")
