"""Student exercise: design discrete LQR for Go2 holding a handstand on its two front feet."""
import argparse
import json
from pathlib import Path

import mujoco
import mujoco_menagerie as menagerie
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.optimize import least_squares



def stance_reference():
    """Find a stationary pose on the two front feet and its motor torques."""
    scene = menagerie.get("unitree_go2").spec()
    model = scene.compile()
    trim = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, trim, model.key("home").id)
    # A positive rotation about world y points the nose toward the floor.
    pitch = np.deg2rad(85)
    trim.qpos[3:7] = [np.cos(pitch / 2), 0., np.sin(pitch / 2), 0.]
    for leg in ("RL", "RR"):
        trim.joint(f"{leg}_thigh_joint").qpos[:] = 2.25
        trim.joint(f"{leg}_calf_joint").qpos[:] = -1.2
    for leg in ("FL", "FR"):
        trim.joint(f"{leg}_thigh_joint").qpos[:] = 1.0 - pitch
        trim.joint(f"{leg}_calf_joint").qpos[:] = -2.0

    # Seed both front foot spheres just inside the compliant floor contact.
    mujoco.mj_forward(model, trim)
    sole_height = trim.geom("FL").xpos[2] - model.geom("FL").size[0]
    trim.qpos[2] -= sole_height + 0.007

    # The floating base has no motors. At rest, gravity and the two contact
    # forces must leave zero net force and moment on those six coordinates.
    def base_wrench(pose):
        height, stance_thigh, right_calf = pose
        trim.qpos[2] = height
        for leg in ("FL", "FR"):
            trim.joint(f"{leg}_thigh_joint").qpos[:] = stance_thigh
        trim.joint("FR_calf_joint").qpos[:] = right_calf
        trim.qacc[:] = 0
        mujoco.mj_inverse(model, trim)
        return trim.qfrc_inverse[:6].copy()

    guess = [trim.qpos[2], trim.joint("FL_thigh_joint").qpos[0],
             trim.joint("FR_calf_joint").qpos[0]]
    fit = least_squares(base_wrench, guess)
    # Evaluate at the fitted pose so qfrc_inverse also holds its joint torques.
    if np.linalg.norm(base_wrench(fit.x)) > 1e-6:
        raise ValueError("The two-foot pose requires an external wrench on the base.")

    # Go2 has one unit-gear torque motor per hinge. Map the remaining
    # inverse-dynamics forces into actuator order to obtain the trim input.
    motor_joints = model.actuator_trnid[:, 0]
    trim.ctrl[:] = trim.qfrc_inverse[model.jnt_dofadr[motor_joints]]
    mujoco.mj_forward(model, trim)
    return model, trim


def linearize_at_stance(model, trim):
    """Return A and B for one 2 ms step at the front-foot handstand equilibrium."""
    # TODO 1. Use the notebook's cart-pole and hover linearizations as guides.
    # Position perturbations live in the tangent space. There are model.nv
    # position errors and model.nv velocity errors, with model.nu inputs.
    # Prepare the trim with mj_forward, then use mjd_transitionFD with
    # centered differences. Return both sampled transition matrices.
    return None  # The starter runs with zero actuator torque.


def design_gain(A, B, Q, R):
    """Return K with actuator commands in rows and local state errors in columns."""
    # TODO 2. Compute the stabilizing discrete Riccati solution P with
    # solve_discrete_are. Use np.linalg.solve for the gain equation from
    # the notebook. The controller below supplies the minus sign.
    return None  # Replace with the computed gain.


def prepare_stance():
    model, trim = stance_reference()
    nv, nu = model.nv, model.nu
    dt = model.opt.timestep
    print(f"Go2 trim: {nv} local pose errors, {nv} velocities, {nu} inputs, {dt:g} s per step.")

    # World translation, local trunk rotation, then FL, FR, RL, RR joint angles.
    # Let the front knees flex to catch a push while the hind legs hold posture.
    pose_weights = np.r_[[250, 150, 50, 120, 60, 120], [10, 10, 1] * 2, [30] * 6]
    # Vertical speed and local pitch rate dominate a fore-aft recovery.
    velocity_weights = np.r_[[1, 1, 80, 4, 80, 3], [0.3, 0.1, 0.1] * 2, [0.75] * 6]
    Q = np.diag(np.r_[pose_weights, velocity_weights])
    R = np.diag([0.03, 0.03, 0.003] * 2 + [0.3] * 6)

    matrices = linearize_at_stance(model, trim)
    K = None
    radius = None
    if matrices is not None:
        A, B = matrices
        if A.shape != (2 * nv, 2 * nv) or B.shape != (2 * nv, nu):
            raise ValueError(f"Expected A {(2 * nv, 2 * nv)} and B {(2 * nv, nu)}.")
        K = design_gain(A, B, Q, R)

    if K is None:
        print("Running the zero-torque baseline. Complete both TODOs to enable LQR.")
    else:
        if K.shape != (nu, 2 * nv):
            raise ValueError(f"Expected a gain of shape {(nu, 2 * nv)}.")
        radius = float(np.max(np.abs(np.linalg.eigvals(A - B @ K))))
        print(f"Largest closed-loop pole magnitude: {radius:.10f}")
        if radius > 1 + 1e-8:  # Allow roundoff for nearly stationary contact modes.
            raise ValueError("The sampled closed loop is unstable. Check the gain and sign convention.")

    mujoco.mj_forward(model, trim)
    return model, trim, K, radius


def stance_controller(model, trim, gain):
    dq = np.empty(model.nv)

    def control(state):
        if gain is None:
            state.ctrl[:] = 0.0
        else:
            mujoco.mj_differentiatePos(model, dq, 1., trim.qpos, state.qpos)
            error = np.r_[dq, state.qvel - trim.qvel]
            state.ctrl[:] = np.clip(trim.ctrl - gain @ error, *model.actuator_ctrlrange.T)

    return control


def interactive_stance():
    from forc.live_viewer import run_viewer

    model, trim, gain, _ = prepare_stance()
    model.light_castshadow[:] = False
    target = trim.subtree_com[model.body("base").id]
    run_viewer(model, trim, stance_controller(model, trim, gain),
               lookat=target, distance=1.85, azimuth=120, elevation=-9, mouse_disturbance_scale=0.05)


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


# Fore-aft (world x) and sideways (world y) trunk pushes, in newtons.
PUSH_X_N = 6.0
PUSH_Y_N = 20.0


def experiment():
    """Run the Go2 handstand exercise with fore-aft and sideways push trials."""
    model, trim, gain, radius = prepare_stance()
    control = stance_controller(model, trim, gain)
    metrics = {"controller": "zero_torque" if gain is None else "lqr",
               "closed_loop_spectral_radius": radius, "trials": []}
    rows = []
    for push_x, push_y in ((PUSH_X_N, 0), (-PUSH_X_N, 0), (0, PUSH_Y_N), (0, -PUSH_Y_N)):
        trial, samples = push_trial(model, trim, control, push_x, push_y)
        metrics["trials"].append(trial)
        rows.extend(samples)
    columns = ["push_x_N", "push_y_N", "time_s", "COM_x_m", "COM_y_m", "RL_clearance_m",
               "RR_clearance_m", "orientation_error_deg", "front_feet_only"]
    return metrics, (columns, rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=experiment.__doc__)
    parser.add_argument("--headless", action="store_true", help="Run the push trials instead of the viewer.")
    parser.add_argument("--output", type=Path, help="Directory for metrics.json and trajectory.csv.")
    args = parser.parse_args()
    if not args.headless and args.output is None:
        interactive_stance()
    else:
        metrics, (columns, rows) = experiment()
        print(json.dumps(metrics, indent=2))
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            (args.output / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
            np.savetxt(args.output / "trajectory.csv", rows, delimiter=",", header=",".join(columns), comments="")
