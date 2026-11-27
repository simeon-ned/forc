"""Open a native viewer using the X2 model and LQR gain saved by the notebook."""
import argparse
from pathlib import Path

import mujoco
import numpy as np

from forc.live_viewer import run_viewer


def main(snapshot):
    model = mujoco.MjModel.from_binary_path(str(snapshot / "hover.mjb"))
    ref = mujoco.MjData(model)
    with np.load(snapshot / "regulator.npz") as values:
        ref.qpos[:] = values["qpos"]
        ref.qvel[:] = values["qvel"]
        ref.ctrl[:] = values["ctrl"]
        gain = values["gain"]
        release = ref.qpos.copy()
        mujoco.mj_integratePos(model, release, values["offsets"], 1.)
    dq = np.empty(model.nv)

    def hover_control(state):
        mujoco.mj_differentiatePos(model, dq, 1., ref.qpos, state.qpos)
        error = np.r_[dq, state.qvel - ref.qvel]
        state.ctrl[:] = np.clip(ref.ctrl - gain @ error, *model.actuator_ctrlrange.T)

    run_viewer(model, ref, hover_control, initial_qpos=release, lookat=ref.qpos[:3], distance=1.45)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    main(parser.parse_args().snapshot)
