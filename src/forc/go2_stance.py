"""Go2 front-foot handstand and measurements shared by the P04 push trials."""
import mujoco
import numpy as np

from .scenes import load_robot


def stance_reference():
    model = load_robot("unitree_go2")
    trim = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, trim, 0)

    # Independent reference for the stationary, 85-degree nose-down handstand.
    pitch = np.deg2rad(85)
    trim.qpos[3:7] = [np.cos(pitch / 2), 0., np.sin(pitch / 2), 0.]
    trim.qpos[2] = 0.43137035383518546
    for leg in ("RL", "RR"):
        trim.joint(f"{leg}_thigh_joint").qpos[:] = 2.25
        trim.joint(f"{leg}_calf_joint").qpos[:] = -1.2
    for leg in ("FL", "FR"):
        trim.joint(f"{leg}_thigh_joint").qpos[:] = -0.39684586839114205
        trim.joint(f"{leg}_calf_joint").qpos[:] = -2.0
    trim.joint("FR_calf_joint").qpos[:] = -2.0000001886570975
    trim.qacc[:] = 0
    mujoco.mj_inverse(model, trim)
    # Each actuator is a unit-gear torque motor on a single hinge.
    motor_dofs = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    trim.ctrl[:] = trim.qfrc_inverse[motor_dofs]
    mujoco.mj_forward(model, trim)
    return model, trim


def stance_weights(model):
    # World translation, local trunk rotation, then FL, FR, RL, RR joint angles.
    # Let the front knees flex to catch a push while the hind legs hold posture.
    pose_weights = np.r_[[250, 150, 50, 120, 60, 120], [10, 10, 1] * 2, [30] * 6]
    # Vertical speed and local pitch rate dominate a fore-aft recovery.
    velocity_weights = np.r_[[1, 1, 80, 4, 80, 3], [0.3, 0.1, 0.1] * 2, [0.75] * 6]
    Q = np.diag(np.r_[pose_weights, velocity_weights])
    R = np.diag([0.03, 0.03, 0.003] * 2 + [0.3] * 6)
    return Q, R


def push_trial(model, trim, control, push_x, push_y):
    """Apply a 100 ms horizontal trunk force and observe all floor contacts."""
    state = mujoco.MjData(model)
    state.qpos[:] = trim.qpos
    base = model.body("base").id
    floor = model.geom("floor").id
    stance_feet = {model.geom(leg).id for leg in ("FL", "FR")}
    swing_feet = [model.geom(leg).id for leg in ("RL", "RR")]
    dt = model.opt.timestep
    start, stop = round(1 / dt), round(1.1 / dt)
    rows = []
    force = np.array([push_x, push_y])
    rotation_error = np.empty(3)
    for step in range(round(8 / dt)):
        control(state)
        state.xfrc_applied[base, :2] = force if start <= step < stop else 0.
        mujoco.mj_step(model, state)
        mujoco.mj_forward(model, state)

        support = set()
        for contact in state.contact:
            a, b = contact.geom
            if contact.efc_address >= 0 and floor in (a, b):
                support.add(b if a == floor else a)
        clearance = state.geom_xpos[swing_feet, 2] - model.geom_size[swing_feet, 0]
        com_xy = state.subtree_com[base, :2] - trim.subtree_com[base, :2]
        mujoco.mju_subQuat(rotation_error, state.qpos[3:7], trim.qpos[3:7])
        tilt = np.rad2deg(np.linalg.norm(rotation_error))
        rows.append([push_x, push_y, state.time, *com_xy, *clearance, tilt, support == stance_feet])

    trace = np.asarray(rows)
    displacement = np.linalg.norm(trace[:, 3:5], axis=1)
    metrics = {
        "push_x_N": push_x, "push_y_N": push_y,
        "peak_COM_mm": float(1000 * displacement.max()),
        "final_COM_mm": float(1000 * displacement[-1]),
        "min_clearance_cm": float(100 * trace[:, 5:7].min()),
        "peak_orientation_error_deg": float(trace[:, 7].max()),
        "final_orientation_error_deg": float(trace[-1, 7]),
        "front_feet_only": bool(trace[:, 8].all()),
    }
    return metrics, rows
