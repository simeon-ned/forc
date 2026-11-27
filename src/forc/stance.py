"""Single-support G1 model and disturbance used in the LQR lecture and practice."""
import json
from pathlib import Path

import mujoco
import numpy as np

from .numerics import tangent_error


def stance_reference(*, visual=False):
    assets = Path(__file__).resolve().parents[2] / "site/public/experiments/control/data"
    if visual:
        from .scenes import load_robot, torque_actuators

        model = load_robot("unitree_g1")
        model.opt.timestep = 0.002
        legs = [model.actuator(f"{side}_{joint}_joint").id for side in ("left", "right")
                for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
        torque_actuators(model, legs)
    else:
        model = mujoco.MjModel.from_xml_path(str(assets / "g1-balance-live.xml"))
    preset = json.loads((assets / "stance.json").read_text())
    ref = mujoco.MjData(model)
    ref.qpos[:] = preset["qpos"]
    ref.ctrl[:] = preset["trim"]
    mujoco.mj_forward(model, ref)
    return model, ref


def stance_weights(model):
    pose = np.r_[[400, 600, 500, 250, 200, 60], np.full(model.nu, 8.0)]
    velocity = np.r_[np.full(6, 8.0), np.full(model.nu, 0.15)]
    torque_motor = model.actuator_gainprm[:, 0] == 1
    return np.diag(np.r_[pose, velocity]), np.diag(np.where(torque_motor, 0.001, 8.0))


def stance_rollout(model, ref, feedback, push_n=15.0):
    """Return post-step time, lateral COM offset, right sole clearance, and support flag."""
    data = mujoco.MjData(model)
    data.qpos[:] = ref.qpos
    pelvis = model.body("pelvis").id
    left = model.body("left_ankle_roll_link").id
    right = model.body("right_ankle_roll_link").id
    floor = model.geom("floor").id
    pads = np.flatnonzero(model.geom_bodyid == right)
    dt = model.opt.timestep
    trace = []
    for k in range(round(8 / dt)):
        error = tangent_error(model, ref.qpos, data.qpos, ref.qvel, data.qvel)
        data.ctrl[:] = np.clip(feedback(error), *model.actuator_ctrlrange.T)
        data.xfrc_applied[pelvis, 1] = push_n if round(1 / dt) <= k < round(1.1 / dt) else 0
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        supported_by = {model.geom_bodyid[g] for c in data.contact if floor in c.geom
                        for g in c.geom if g != floor and c.efc_address >= 0}
        clearance = np.min(data.geom_xpos[pads, 2] - model.geom_size[pads, 0])
        trace.append((data.time, data.subtree_com[pelvis, 1] - ref.subtree_com[pelvis, 1],
                      clearance, supported_by == {left}))
    return np.asarray(trace)
