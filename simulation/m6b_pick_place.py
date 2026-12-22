"""Mission 6B — Autonomous IK Pick-and-Place with magnet hook & closed-loop drop correction."""

import numpy as np
import mujoco
import mujoco.viewer
import arm

CUBE_START, TARGET, CUBE_HALF = [250, 0], [150, 200], 12.5

spec = mujoco.MjSpec.from_file(arm.MODEL_PATH)
cube_body = spec.worldbody.add_body(
    name="cube",
    pos=[CUBE_START[0] / 1000, CUBE_START[1] / 1000, CUBE_HALF / 1000],
)
cube_body.add_freejoint()
cube_body.add_geom(
    type=mujoco.mjtGeom.mjGEOM_BOX,
    size=[CUBE_HALF / 1000] * 3,
    mass=0.02,
    rgba=[0.95, 0.55, 0.1, 1],
)
spec.worldbody.add_geom(
    type=mujoco.mjtGeom.mjGEOM_CYLINDER,
    size=[0.02, 0.001, 0],
    pos=[TARGET[0] / 1000, TARGET[1] / 1000, 0.001],
    rgba=[0.2, 0.8, 0.3, 0.6],
    contype=0,
    conaffinity=0,
)
for part in ["gripper", "moving_jaw_so101_v1"]:
    spec.add_exclude(bodyname1=part, bodyname2="cube")

model = spec.compile()
data = mujoco.MjData(model)

cube_joint = model.body("cube").jntadr[0]
cube_q = model.jnt_qposadr[cube_joint]
cube_v = model.jnt_dofadr[cube_joint]
magnet = {"offset": None}


def magnet_on(model, data):
    R = data.site("gripperframe").xmat.reshape(3, 3)
    magnet["offset"] = R.T @ (data.body("cube").xpos - data.site("gripperframe").xpos)


def magnet_off(model, data):
    magnet["offset"] = None


def magnet_update(model, data):
    if magnet["offset"] is not None:
        R = data.site("gripperframe").xmat.reshape(3, 3)
        data.qpos[cube_q:cube_q + 3] = data.site("gripperframe").xpos + R @ magnet["offset"]
        data.qvel[cube_v:cube_v + 6] = 0


arm.AFTER_STEP.append(magnet_update)


def go(point, gripper_deg, viewer, seconds=1.5):
    q, ok, _, _ = arm.solve_ik(model, point, arm.angles(data))
    if not ok:
        q, ok, _, _ = arm.solve_ik(model, point, arm.READY)
    if not ok:
        raise SystemExit(f"Cannot reach {point}")
    q[4], q[5] = 0, gripper_deg
    arm.move(model, data, q, seconds=seconds, viewer=viewer)


arm.command(data, arm.READY)
arm.wait(model, data, 0.5)

with mujoco.viewer.launch_passive(model, data) as viewer:
    go([CUBE_START[0], CUBE_START[1], 80], 40, viewer)
    go([CUBE_START[0], CUBE_START[1], 30], 40, viewer)
    magnet_on(model, data)
    go([CUBE_START[0], CUBE_START[1], 120], 0, viewer)
    go([TARGET[0], TARGET[1], 120], 0, viewer)
    go([TARGET[0], TARGET[1], 35], 0, viewer)

    # Closed-loop drop-off correction (eliminates ~6 mm tilt-offset error)
    cube_now = data.body("cube").xpos * 1000
    tip_now = arm.tip(data)
    go(
        [tip_now[0] + (TARGET[0] - cube_now[0]), tip_now[1] + (TARGET[1] - cube_now[1]), 35],
        0,
        viewer,
        seconds=0.6,
    )

    magnet_off(model, data)
    arm.wait(model, data, 0.5, viewer)
    go([TARGET[0], TARGET[1], 120], 40, viewer)

    cube = data.body("cube").xpos * 1000
    miss = np.hypot(cube[0] - TARGET[0], cube[1] - TARGET[1])
    print(f"Cube finished at x={cube[0]:.0f} y={cube[1]:.0f} z={cube[2]:.0f} mm")
    print(f"Distance from target centre: {miss:.1f} mm -> {'SUCCESS' if miss < 15 else 'try again'}")

    while viewer.is_running():
        arm.step(model, data, viewer)
