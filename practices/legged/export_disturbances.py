"""Export physics-only G1 models and sampled states/commands for interactive playback.

Run with the legged environment and the Unitree policy checkout used by g1_balance.
Each little-endian float32 row holds qpos, qvel and one command per physics substep.
"""
import argparse
from pathlib import Path
import mujoco_menagerie as menagerie
from forc.scenes import studio_spec
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import g1_balance
import g1_flip
from export_examples import DEST


def physics_xml(model, name):
    spec = (studio_spec("unitree_g1") if name == "g1-balance-live" else
            mujoco.MjSpec.from_file(str(g1_flip.G1), assets=menagerie.get("unitree_g1").assets()))
    spec.compile()
    root = ET.ElementTree(ET.fromstring(spec.to_xml()))
    root.find("option").set("timestep", str(model.opt.timestep))
    for i, el in enumerate(root.find("actuator")):
        if model.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_NONE:
            for key in ("kp", "kv", "gainprm", "biasprm", "biastype"):
                el.attrib.pop(key, None)
            el.tag = "general"
            el.set("biastype", "none")
            el.set("gainprm", " ".join(map(str, model.actuator_gainprm[i])))
            el.set("biasprm", " ".join(map(str, model.actuator_biasprm[i])))
            el.set("ctrlrange", " ".join(map(str, model.actuator_ctrlrange[i])))
    for parent in root.iter():
        for el in list(parent):
            if el.tag in {"mesh", "material", "texture"} or (el.tag == "geom" and el.get("mesh")):
                parent.remove(el)
            else:
                el.attrib.pop("material", None)
    path = DEST / (name + ".xml")
    root.write(path, encoding="unicode")
    lean = mujoco.MjModel.from_xml_path(str(path))
    for key in ("body_mass", "body_inertia", "jnt_range", "actuator_gainprm", "actuator_biasprm"):
        np.testing.assert_allclose(getattr(lean, key), getattr(model, key), atol=1e-5, rtol=1e-5)


def export_balance(checkout, method):
    states, commands = [], []
    def record(i, model, data):
        if i == 0:
            physics_xml(model, "g1-balance-live")
        if i % 10 == 0:
            states.append(np.r_[data.qpos, data.qvel])
        commands.append(data.ctrl.copy())
    result = g1_balance.episode(checkout, method == "PPO", before_step=record)
    # The first displayed frame is at 20 ms. The last frame has no successor.
    rows = np.c_[states, np.array(commands).reshape(len(states), -1)][1:]
    assert len(rows) + 1 == len(result["frames"])
    rows.astype("<f4").tofile(DEST / ("g1-balance-" + method + ".bin"))


def export_flip():
    model = g1_flip.build_model()
    physics_xml(model, "g1-flip-live")
    plan = np.load(g1_flip.PLAN)
    data = mujoco.MjData(model)
    data.qpos[:] = plan["xs"][0, :model.nq]
    data.qvel[:] = plan["xs"][0, model.nq:]
    rows = []
    for state, nominal, gain in zip(plan["xs"], plan["us"], plan["K"]):
        dq = np.zeros(model.nv)
        mujoco.mj_differentiatePos(model, dq, 1, state[:model.nq], data.qpos)
        delta = np.r_[dq, data.qvel - state[model.nq:]]
        data.ctrl[:] = np.clip(nominal + gain @ delta, *model.actuator_ctrlrange.T)
        rows.append(np.r_[data.qpos, data.qvel, np.tile(data.ctrl, g1_flip.SUB)])
        mujoco.mj_step(model, data, nstep=g1_flip.SUB)
    np.asarray(rows, dtype="<f4").tofile(DEST / "g1-flip.bin")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    args = parser.parse_args()
    export_flip()
    for name in ("MPC", "PPO"):
        export_balance(args.checkout, name)
