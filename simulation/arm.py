"""arm.py — Unified control & kinematics toolkit for the SO-101 simulation (Missions 3–6B)."""

import os
import time
import numpy as np
import mujoco

MODEL_PATH = os.environ.get(
    "SO101_SCENE_XML",
    r"C:\so101sim\SO-ARM100-main\Simulation\SO101\scene.xml",
)
READY = [0, -30, 20, 30, 0, 0]          # Safe starting pose (degrees)
ARM_JOINTS = [0, 1, 2, 3]               # Pan, lift, elbow, wrist_flex
AFTER_STEP = []                         # Callbacks invoked after every mj_step()


# ---------------------------------------------------------------- Mission 3
def load(path=MODEL_PATH):
    """Load the arm from its MJCF XML file. Returns (model, data)."""
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)
    return model, data


def command(data, angles_deg):
    """Set target angles of all six actuators, given in degrees."""
    data.ctrl[:6] = np.radians(angles_deg)


def step(model, data, viewer=None):
    """Advance physics by one timestep (2 ms) and run AFTER_STEP hooks."""
    mujoco.mj_step(model, data)
    for hook in AFTER_STEP:
        hook(model, data)
    if viewer is not None and round(data.time / model.opt.timestep) % 5 == 0:
        viewer.sync()
        time.sleep(5 * model.opt.timestep)


def wait(model, data, seconds, viewer=None):
    """Continue simulating for the given duration with commands unchanged."""
    for _ in range(round(seconds / model.opt.timestep)):
        step(model, data, viewer)


def move(model, data, goal_deg, seconds=1.5, viewer=None, settle=0.3, trace=None):
    """Move smoothly from current command to goal_deg using a cosine S-curve."""
    start = np.degrees(data.ctrl[:6]).copy()
    goal = np.array(goal_deg, dtype=float)
    n = max(1, round(seconds / model.opt.timestep))
    for k in range(1, n + 1):
        s = 0.5 - 0.5 * np.cos(np.pi * k / n)
        command(data, start + s * (goal - start))
        step(model, data, viewer)
        if trace is not None:
            trace.append(tip(data))
    if settle > 0:
        wait(model, data, settle, viewer)


def tip(data):
    """Position of the gripper tip in millimetres, as [x, y, z]."""
    return np.round(data.site("gripperframe").xpos * 1000, 1) + 0.0


def angles(data):
    """Actual joint angles in degrees."""
    return np.degrees(data.qpos[:6])


def nod(model, data, times, viewer=None):
    """Nod wrist_flex down and up a specified number of times."""
    start = np.degrees(data.ctrl[:6]).copy()
    down_position = start.copy()
    down_position[3] += 40
    for _ in range(times):
        move(model, data, down_position, seconds=0.4, viewer=viewer)
        move(model, data, start, seconds=0.4, viewer=viewer)


# ---------------------------------------------------------------- Mission 4
def measure_geometry(model):
    """Measure link lengths (mm) and zero-pose angles (rad) from the model."""
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    pan = d.joint("shoulder_pan").xanchor * 1000
    points = [
        d.joint("shoulder_lift").xanchor,
        d.joint("elbow_flex").xanchor,
        d.joint("wrist_flex").xanchor,
        d.site("gripperframe").xpos,
    ]
    rz = [np.array([p[0] * 1000 - pan[0], p[2] * 1000]) for p in points]
    lengths, zero_angles = [], []
    for a, b in zip(rz[:-1], rz[1:]):
        dr, dz = b - a
        lengths.append(np.hypot(dr, dz))
        zero_angles.append(np.arctan2(dz, dr))
    return {"pan_x": pan[0], "shoulder": rz[0], "L": lengths, "phi": zero_angles}


def fk_planar(q_deg, geo):
    """Custom planar Forward Kinematics: joint angles (deg) -> tip [x, y, z] (mm)."""
    pan, lift, elbow, wrist = np.radians(q_deg[:4])
    L1, L2, L3 = geo["L"]
    p1, p2, p3 = geo["phi"]

    a1 = p1 - lift
    a2 = p2 - lift - elbow
    a3 = p3 - lift - elbow - wrist
    r = geo["shoulder"][0] + L1 * np.cos(a1) + L2 * np.cos(a2) + L3 * np.cos(a3)
    z = geo["shoulder"][1] + L1 * np.sin(a1) + L2 * np.sin(a2) + L3 * np.sin(a3)

    x = geo["pan_x"] + r * np.cos(pan)
    y = -r * np.sin(pan)
    return np.array([x, y, z])


# ---------------------------------------------------------------- Mission 5
def solve_ik(model, target_mm, start_deg, tolerance_mm=0.5, max_iterations=200, damping=1e-4):
    """Damped least-squares Jacobian Inverse Kinematics solver.
    Returns (angles_deg, success, error_mm, iterations)."""
    scratch = mujoco.MjData(model)
    scratch.qpos[:6] = np.radians(start_deg)
    target = np.array(target_mm) / 1000.0
    site = model.site("gripperframe").id
    jac = np.zeros((3, model.nv))
    low, high = model.jnt_range[:6].T

    for iteration in range(max_iterations + 1):
        mujoco.mj_kinematics(model, scratch)
        mujoco.mj_comPos(model, scratch)
        error = target - scratch.site_xpos[site]
        error_mm = np.linalg.norm(error) * 1000.0
        if error_mm < tolerance_mm or iteration == max_iterations:
            break
        mujoco.mj_jacSite(model, scratch, jac, None, site)
        J = jac[:, ARM_JOINTS]
        nudge = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(3), error)
        scratch.qpos[ARM_JOINTS] += nudge
        scratch.qpos[:6] = np.clip(scratch.qpos[:6], low, high)

    return np.degrees(scratch.qpos[:6]), error_mm < tolerance_mm, error_mm, iteration
