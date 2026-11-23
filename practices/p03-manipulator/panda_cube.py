"""P03 after the notebook: implement student_torque, then run this file.

The default viewer has a draggable orange target. For repeatable measurements:
python practices/p03-manipulator/panda_cube.py --headless --secondary posture
"""
import argparse
from collections import deque
from contextlib import nullcontext
import time

import mujoco
import numpy as np

from forc.manipulator import (
    PANDA_POSTURE, PANDA_START, arm_camera, arm_model, at_pose,
    Target, scripted_target, tool_pose,
)
from forc.numerics import quat_exp, quat_mul


def tool_jacobian(model, data, site):
    """World-frame linear rows first, angular rows second."""
    J = np.empty((6, model.nv))
    mujoco.mj_jacSite(model, data, J[:3], J[3:], site)
    return J


def local_rotation_error(R, desired_quat):
    """Shortest correction expressed in the current tool frame (radians)."""
    current_quat, local = np.empty(4), np.empty(3)
    mujoco.mju_mat2Quat(current_quat, R.ravel())
    mujoco.mju_subQuat(local, desired_quat, current_quat)
    return local


def pose_error(data, site, goal):
    """Worked example for the PD controller and the experiment measurements."""
    position, desired_quat = goal
    R = data.site_xmat[site].reshape(3, 3)
    return np.r_[position - data.site_xpos[site], R @ local_rotation_error(R, desired_quat)]


def jacobian_drift(model, data, site):
    """Evaluate Jdot at the tool origin on its parent body, then multiply by v."""
    Jdot = np.empty((6, model.nv))
    mujoco.mj_jacDot(model, data, Jdot[:3], Jdot[3:],
                     data.site_xpos[site], model.site_bodyid[site])
    return Jdot @ data.qvel


def pose_pd(model, data, site, target, secondary):
    """Worked primary task: a Cartesian spring and damper plus model bias."""
    J = tool_jacobian(model, data, site)
    error = pose_error(data, site, (target.position, target.quaternion))
    twist_error = target.twist - J @ data.qvel
    stiffness = np.array([400, 400, 400, 28, 28, 28])
    damping = np.array([40, 40, 40, 5, 5, 5])
    wrench = stiffness * error + damping * twist_error
    return J.T @ wrench + data.qfrc_bias


def student_torque(model, data, site, target, secondary):
    """Implement inverse dynamics here. Return seven motor torques in N m."""
    J = tool_jacobian(model, data, site)
    position = data.site_xpos[site]
    R = data.site_xmat[site].reshape(3, 3)
    local = local_rotation_error(R, target.quaternion)
    drift = jacobian_drift(model, data, site)
    M = np.empty((model.nv, model.nv))
    mujoco.mj_fullM(model, data, M)  # unpack the simulator's inertia matrix

    # 1. Define world pose and twist errors using position, R, local, J and target.
    #    A target 0.08 m along world +y should give e_p = [0, +0.08, 0].
    #    Then command a = target.acceleration + Kp*pose_error + Kd*twist_error.
    #    Start with Kp = 64 s^-2 and Kd = 16 s^-1.
    # 2. Solve for joint acceleration: qdd_task = J_damped @ (a - drift).
    #    J_damped = J.T @ inv(J @ J.T + lambda**2 * I6).
    #    Use np.linalg.solve for the small linear system. Try lambda = 0.03.
    # 3. Add (I7 - J_damped @ J) @ z before mapping acceleration to torque.
    #    none: z = 0; damping: z = -5*qvel;
    #    posture: z = 8*(PANDA_POSTURE - qpos) - 5*qvel.
    # 4. Replace the zero command with M @ qdd + qfrc_bias - qfrc_passive.
    return np.zeros(model.nu)



CONTROLS = ("off", "pose", "student")
MOTIONS = ("manual", "hold", "translate", "rotate", "scripted")
SECONDARY = ("none", "damping", "posture")


def next_choice(choices, current):
    return choices[(choices.index(current) + 1) % len(choices)]


def cube_target(data, cube, origin, motion, elapsed):
    if motion == "manual":
        return Target(data.mocap_pos[cube].copy(), data.mocap_quat[cube].copy(),
                      np.zeros(6), np.zeros(6))
    if motion == "scripted":
        target = scripted_target(origin, elapsed)
    else:
        position, quat = origin
        if motion == "translate":
            position = position + [0, 0.08, 0]
        if motion == "rotate":
            quat = quat_mul(quat_exp([0, 0, np.deg2rad(20)]), quat)
        target = Target(position, quat, np.zeros(6), np.zeros(6))
    data.mocap_pos[cube], data.mocap_quat[cube] = target.position, target.quaternion
    return target


def run(controller, *, headless, motion, secondary, seconds, control="student"):
    model = arm_model("Panda", 0.002, target_cube=True)
    data = at_pose(model, PANDA_START)
    site = model.site("attachment_site").id
    cube = model.body("target_cube").mocapid[0]
    origin = tool_pose(data, site)
    data.mocap_pos[cube] = origin[0]
    if motion == "manual":
        data.mocap_pos[cube] += [-0.04, 0.08, 0.05]
    data.mocap_quat[cube] = origin[1]
    mujoco.mj_forward(model, data)
    lower, upper = model.actuator_ctrlrange.T

    keys = deque()  # The viewer thread only queues keys. The physics loop handles them.
    target_start = 0.0
    window = nullcontext(None)
    if not headless:
        import mujoco.viewer as viewer
        window = viewer.launch_passive(model, data, key_callback=keys.append,
                                       show_left_ui=False, show_right_ui=False)

    samples = clipped = 0
    squared_position = squared_rotation = max_joint_travel = 0.0
    with window as view:
        if view:
            camera = arm_camera("Panda")
            with view.lock():
                view.opt.frame = mujoco.mjtFrame.mjFRAME_SITE
                view.cam.lookat[:] = camera.lookat
                view.cam.azimuth, view.cam.elevation = camera.azimuth, camera.elevation
                view.cam.distance = camera.distance
            view.sync()
        start = time.monotonic()
        while (seconds is None or samples * model.opt.timestep < seconds) and (
                view is None or view.is_running()):
            while keys:
                key = keys.popleft()
                if key == ord("C"):
                    control = next_choice(CONTROLS, control)
                elif key == ord("T"):
                    motion = next_choice(MOTIONS, motion)
                    target_start = data.time
                elif key == ord("N"):
                    secondary = next_choice(SECONDARY, secondary)
                elif key == ord("R"):
                    mujoco.mj_resetData(model, data)
                    data.qpos[:] = PANDA_START
                    data.mocap_pos[cube], data.mocap_quat[cube] = origin
                    target_start = 0.0
            target = cube_target(data, cube, origin, motion, data.time - target_start)
            mujoco.mj_forward(model, data)
            error = pose_error(data, site, (target.position, target.quaternion))
            if control == "off":
                tau = np.zeros(model.nu)
            elif control == "pose":
                tau = pose_pd(model, data, site, target, secondary)
            else:
                tau = controller(model, data, site, target, secondary)
            tau = np.asarray(tau, dtype=float)
            if tau.shape != (model.nu,) or not np.all(np.isfinite(tau)):
                raise ValueError("Return one finite torque for each of the seven Panda motors.")
            data.ctrl[:] = np.clip(tau, lower, upper)
            squared_position += error[:3] @ error[:3]
            squared_rotation += error[3:] @ error[3:]
            max_joint_travel = max(max_joint_travel, abs(data.qpos[2] - PANDA_START[2]))
            clipped += int(np.any(data.ctrl != tau))
            samples += 1
            mujoco.mj_step(model, data)
            if view and samples % 8 == 0:  # Exchange mouse input at about 60 Hz.
                view.set_texts((None, None, "C  controller\nT  target\nN  student strategy\nR  reset pose",
                                f"{control}\n{motion}\n{secondary}\n{data.time:.1f} s"))
                view.sync()
                time.sleep(max(0.0, start + samples * model.opt.timestep - time.monotonic()))
    if samples:
        return {
            "position RMS (mm)": 1000 * np.sqrt(squared_position / samples),
            "orientation RMS (deg)": np.rad2deg(np.sqrt(squared_rotation / samples)),
            "peak joint 3 excursion (deg)": np.rad2deg(max_joint_travel),
            "steps clipped (%)": 100 * clipped / samples,
        }
    return {}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a viewer.")
    parser.add_argument("--motion", choices=MOTIONS,
                        help="Default: manual in the viewer, scripted when headless.")
    parser.add_argument("--control", choices=CONTROLS,
                        help="Default: motors off in the viewer, student controller when headless.")
    parser.add_argument("--secondary", choices=SECONDARY, default="none")
    parser.add_argument("--seconds", type=float, help="Simulation duration (headless default: 8 s).")
    args = parser.parse_args()
    motion = args.motion or ("scripted" if args.headless else "manual")
    if args.headless and motion == "manual":
        parser.error("Manual target motion requires the viewer. Use --motion scripted.")
    if args.seconds is not None and (not np.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be finite and positive.")
    seconds = 8.0 if args.headless and args.seconds is None else args.seconds
    control = args.control or ("student" if args.headless else "off")
    print(f"Controller: {control} | target: {motion} | student strategy: {args.secondary}", flush=True)
    if motion == "manual":
        print("Double-click the cube. Ctrl + right drag translates it. Ctrl + left drag rotates it.",
              flush=True)
    metrics = run(student_torque, headless=args.headless, motion=motion,
                  secondary=args.secondary, seconds=seconds, control=control)
    for name, value in metrics.items():
        print(f"{name}: {value:.3f}")
