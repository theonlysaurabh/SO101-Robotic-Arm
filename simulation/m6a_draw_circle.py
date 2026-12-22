"""Mission 6A — Draw a 60 mm radius circle in 3D space and plot tracking accuracy."""

import numpy as np
import matplotlib.pyplot as plt
import mujoco.viewer
import arm

HEIGHT, CENTER_X, CENTER_Y, RADIUS, SECONDS_PER_POINT = 60, 260, 0, 60, 0.15

path = [
    [CENTER_X + RADIUS * np.cos(a), CENTER_Y + RADIUS * np.sin(a), HEIGHT]
    for a in np.linspace(0, 2 * np.pi, 60, endpoint=False)
]
path.append(path[0])

model, data = arm.load()
solutions, guess = [], arm.READY
for p in path:
    q, ok, _, _ = arm.solve_ik(model, p, guess)
    if not ok:
        raise SystemExit(f"Point {p} is unreachable - make the circle smaller")
    solutions.append(q)
    guess = q

arm.command(data, arm.READY)
arm.wait(model, data, 0.5)
trace = []
with mujoco.viewer.launch_passive(model, data) as viewer:
    arm.move(model, data, solutions[0], seconds=2, viewer=viewer)
    for q in solutions[1:]:
        arm.move(model, data, q, seconds=SECONDS_PER_POINT, viewer=viewer, settle=0, trace=trace)
    print("Finished drawing - close the viewer to see the graph")
    while viewer.is_running():
        arm.step(model, data, viewer)

trace, ideal = np.array(trace), np.array(path)
worst = max(abs(np.hypot(t[0] - CENTER_X, t[1] - CENTER_Y) - RADIUS) for t in trace)
print(f"Largest sideways error: {worst:.1f} mm | Height: {trace[:, 2].min():.1f}–{trace[:, 2].max():.1f} mm")

plt.figure(figsize=(6, 6))
plt.plot(ideal[:, 1], ideal[:, 0], "o", markersize=3, color="grey", label="target")
plt.plot(trace[:, 1], trace[:, 0], color="tab:blue", label="actual tip")
plt.xlabel("y (mm)")
plt.ylabel("x (mm)")
plt.axis("equal")
plt.title(f"Circle at {HEIGHT} mm, {SECONDS_PER_POINT} s/pt")
plt.legend()
plt.savefig("circle_top_view.png", dpi=120)
print("Saved circle_top_view.png")
