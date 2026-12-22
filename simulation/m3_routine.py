"""Mission 3 — Cosine-blended routine with wrist nod() at 0.75 s per move."""

import mujoco.viewer
import arm

model, data = arm.load()
arm.command(data, arm.READY)
arm.wait(model, data, 0.5)

with mujoco.viewer.launch_passive(model, data) as viewer:
    arm.move(model, data, [0, 20, -10, 60, 0, 60], seconds=0.75, viewer=viewer)   # Reach & open
    arm.move(model, data, [0, 20, -10, 60, 0, 0], seconds=0.75, viewer=viewer)    # Close
    arm.nod(model, data, 3, viewer)                                               # Nod 3x
    arm.move(model, data, [70, -10, 0, 40, 90, 0], seconds=0.75, viewer=viewer)   # Turn & roll
    arm.move(model, data, arm.READY, seconds=0.75, viewer=viewer)

    print("Routine finished. Tip at", arm.tip(data).round(), "mm")
    while viewer.is_running():
        arm.step(model, data, viewer)
