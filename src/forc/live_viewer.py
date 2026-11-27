"""Real-time pacing and native mouse interaction for the P04 regulators."""
import time
from collections import deque

import mujoco


MOUSE_DISTURBANCE_SCALE = 0.1


def run_viewer(model, reference, control_step, *, lookat, distance, azimuth=135, elevation=-16,
               initial_qpos=None, mouse_disturbance_scale=MOUSE_DISTURBANCE_SCALE):
    """Call control_step(data) at the physics rate until the native window closes."""
    import mujoco.viewer

    state = mujoco.MjData(model)
    pose = reference.qpos if initial_qpos is None else initial_qpos

    def reset():
        mujoco.mj_resetData(model, state)
        state.qpos[:] = pose
        state.qvel[:] = reference.qvel
        control_step(state)
        mujoco.mj_forward(model, state)

    keys = deque()
    reset()
    print(f"Double-click the robot. Ctrl + right-drag pushes and Ctrl + left-drag twists "
          f"at {mouse_disturbance_scale:g}× strength. R resets the experiment.", flush=True)
    with mujoco.viewer.launch_passive(model, state, key_callback=keys.append,
                                      show_left_ui=False, show_right_ui=False) as view:
        with view.lock():
            view.cam.lookat[:] = lookat
            view.cam.distance = distance
            view.cam.azimuth, view.cam.elevation = azimuth, elevation
        steps_per_frame = max(1, round(1 / (60 * model.opt.timestep)))
        period = steps_per_frame * model.opt.timestep
        deadline = time.monotonic()
        while view.is_running():
            while keys:
                if keys.popleft() == ord("R"):
                    reset()
            view.sync()
            # Scale the fresh mouse force and torque once, then hold them across substeps.
            state.xfrc_applied[:] *= mouse_disturbance_scale
            for _ in range(steps_per_frame):
                control_step(state)
                mujoco.mj_step(model, state)
            deadline += period
            now = time.monotonic()
            if deadline > now:
                time.sleep(deadline - now)
            else:
                deadline = now
