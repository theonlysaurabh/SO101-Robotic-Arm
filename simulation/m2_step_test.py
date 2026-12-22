"""Mission 2 — Headless 10° / 30° / 60° step-response experiments (CSVs + PNG plots)."""

import numpy as np
import matplotlib.pyplot as plt
import mujoco
import arm

JOINT = 0  # 0 = shoulder_pan, 1 = shoulder_lift
table_lines = ["step    overshoot %    time to 90 % (ms)"]

for STEP_DEG in [10, 30, 60]:
    model, data = arm.load()
    mujoco.mj_step(model, data, nstep=250)  # Settle 0.5 s

    data.ctrl[JOINT] = np.radians(STEP_DEG)
    times, angles = [], []
    for _ in range(500):                    # 500 x 2 ms = 1.0 s
        mujoco.mj_step(model, data)
        times.append(len(times) * model.opt.timestep)
        angles.append(np.degrees(data.qpos[JOINT]))

    angles = np.array(angles)
    peak = angles.max()
    overshoot = (peak - STEP_DEG) / STEP_DEG * 100
    t90_ms = times[np.argmax(angles >= 0.9 * STEP_DEG)] * 1000
    table_lines.append(f"{STEP_DEG:<8d}{overshoot:<15.1f}{t90_ms:<17.0f}")

    print(f"Commanded:            {STEP_DEG} deg")
    print(f"Final angle:          {angles[-1]:.2f} deg")
    print(f"Peak angle:           {peak:.2f} deg  (overshoot {overshoot:.1f} %)")
    print(f"Time to reach 90 %:   {t90_ms:.0f} ms")

    np.savetxt(
        f"step_{STEP_DEG}deg.csv",
        np.column_stack([times, angles]),
        delimiter=",",
        header="time_s,angle_deg",
        comments="",
    )
    plt.figure()
    plt.plot(times, angles, label="actual angle")
    plt.axhline(STEP_DEG, linestyle="--", color="grey", label="commanded")
    plt.xlabel("time (s)")
    plt.ylabel("angle (deg)")
    plt.title(f"{model.joint(JOINT).name}: step of {STEP_DEG} deg")
    plt.legend()
    plt.savefig(f"step_{STEP_DEG}deg.png", dpi=120)
    plt.close()
    print(f"Saved step_{STEP_DEG}deg.csv and step_{STEP_DEG}deg.png\n")

print("\n".join(table_lines))
