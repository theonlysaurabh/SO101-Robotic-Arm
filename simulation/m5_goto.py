"""Mission 5 — Drive the arm across 3D waypoints seeded from current joint angles."""

import mujoco.viewer
import arm

model, data = arm.load()
arm.command(data, arm.READY)
arm.wait(model, data, 0.5)

targets = [
    [250, 0, 100],
    [200, 150, 50],
    [300, -100, 150],
    [150, 0, 20],
    [200, 200, 200],
    [100, -100, 50],
    [600, 0, 100],      # Unreachable
]

with mujoco.viewer.launch_passive(model, data) as viewer:
    for t in targets:
        q, ok, _, _ = arm.solve_ik(model, t, arm.angles(data))
        if not ok:
            print("Cannot reach", t, "- skipping")
            continue
        arm.move(model, data, q, viewer=viewer)
        print("asked for", t, " arrived at", arm.tip(data).round())
    while viewer.is_running():
        arm.step(model, data, viewer)
