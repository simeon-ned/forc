"""Explore a zero-torque Menagerie robot in the interactive MuJoCo viewer."""
import argparse
import time

import mujoco
import mujoco.viewer
import mujoco_menagerie as menagerie


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", nargs="?", default="universal_robots_ur5e",
                        choices=("universal_robots_ur5e", "unitree_g1", "unitree_go2"))
    args = parser.parse_args()
    model = menagerie.get(args.robot).spec().compile()
    model.opt.timestep = 0.001

    for i in range(model.nu):
        joint = model.actuator_trnid[i, 0]
        model.actuator_gainprm[i] = 0
        model.actuator_gainprm[i, 0] = 1
        model.actuator_biasprm[i] = 0
        model.actuator_biastype[i] = mujoco.mjtBias.mjBIAS_NONE
        if model.actuator_forcelimited[i]:
            model.actuator_ctrlrange[i] = model.actuator_forcerange[i]
        elif model.jnt_actfrclimited[joint]:
            model.actuator_ctrlrange[i] = model.jnt_actfrcrange[joint]
        else:
            model.actuator_ctrlrange[i] = [-100, 100]

    data = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    data.ctrl[:] = 0
    mujoco.mj_forward(model, data)
    print(f"{args.robot}: nq={model.nq}, nv={model.nv}, nu={model.nu}")
    print("Zero-torque control; physics 1 kHz; viewer synchronization 50 Hz.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = data.subtree_com[0]
        viewer.cam.distance = 1.8 * model.stat.extent
        next_update = time.perf_counter()
        for step in range(1, 1_000_000_000):
            if not viewer.is_running():
                break
            mujoco.mj_step(model, data)
            if step % 20 == 0:
                viewer.sync()
            next_update += model.opt.timestep
            delay = next_update - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_update = time.perf_counter()


if __name__ == "__main__":
    main()
