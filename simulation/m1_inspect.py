"""Mission 1 — Inspect SO-101 joints, limits (deg & rad), body masses & timestep."""

import numpy as np
import arm

model, _ = arm.load()

print("Joints:", model.njnt, "  Motors:", model.nu, "  Bodies:", model.nbody)
print("Physics timestep:", model.opt.timestep, "seconds\n")

print("Joint            min (deg)   max (deg)   min (rad)   max (rad)")
for i in range(model.njnt):
    name = model.joint(i).name
    low_rad, high_rad = model.jnt_range[i]
    low_deg, high_deg = np.degrees((low_rad, high_rad))
    print(f"{name:<15} {low_deg:>9.1f}   {high_deg:>9.1f}   {low_rad:>9.2f}   {high_rad:>9.2f}")

print("\nBodies:")
for i in range(model.nbody):
    print(f"  {model.body(i).name:<22} mass {model.body_mass[i] * 1000:6.1f} g")

print(f"\nTotal mass: {np.sum(model.body_mass) * 1000:.1f} g")
