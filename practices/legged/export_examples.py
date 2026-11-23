"""Regenerate lightweight teaching assets after solving G1 or training Go2."""

from pathlib import Path
import json
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import torch

import g1_flip as g1
import go2_joystick as go2

DEST = Path(__file__).resolve().parents[2] / "site/public/experiments/control/data"


def write_json(name, content):
    (DEST / name).write_text(
        json.dumps(content, separators=(",", ":"), allow_nan=False) + "\n"
    )


def export_g1():
    model = g1.build_model()
    clip = g1.Clip(g1.CLIP, model)
    plan = np.load(g1.PLAN)
    d, ref = mujoco.MjData(model), mujoco.MjData(model)
    tracker = g1.Tracker(model, clip)
    d.qpos[:], d.qvel[:] = clip.qpos[0], clip.qvel[0]
    frames = []
    for t in range(len(plan["us"]) + 1):
        mujoco.mj_forward(model, d)
        ref.qpos[:] = clip.qpos[t]
        mujoco.mj_kinematics(model, ref)
        loads = [0.0, 0.0]
        for contact_id in range(d.ncon):
            contact = d.contact[contact_id]
            for geom in (contact.geom1, contact.geom2):
                body = model.body(model.geom_bodyid[geom]).name
                if body.startswith(("left_ankle", "right_ankle")):
                    wrench = np.zeros(6)
                    mujoco.mj_contactForce(model, d, contact_id, wrench)
                    loads[int(body.startswith("right"))] += wrench[0]
        frames.append(
            dict(
                footLoad=loads,
                body=d.xpos.round(5).tolist(),
                rotation=d.xquat.round(5).tolist(),
                refRotation=ref.xquat.round(5).tolist(),
                ref=ref.xpos.round(5).tolist(),
                contacts=d.ncon,
                torque=float(np.linalg.norm(d.ctrl)),
            )
        )
        if t < len(plan["us"]):
            state = np.r_[d.qpos, d.qvel]
            error = tracker.difference(plan["xs"][t : t + 1], state[None])[0]
            d.ctrl[:] = np.clip(
                plan["us"][t] + plan["K"][t] @ error, tracker.lo, tracker.hi
            )
            mujoco.mj_step(model, d, nstep=g1.SUB)
    write_json(
        "g1.json",
        dict(
            dt=clip.dt,
            parents=model.body_parentid.tolist(),
            frames=frames,
            windows=plan["windows"].round(5).tolist(),
            pelvis=model.body("pelvis").id,
            horizon=g1.HORIZON,
            commit=g1.STEP,
        ),
    )
    print("G1 final pelvis height:", d.qpos[2], "m")


def export_go2():
    net = go2.ActorCritic()
    net.load_state_dict(torch.load(go2.POLICY, map_location="cpu", weights_only=True))
    layers = [
        dict(w=l.weight.detach().tolist(), b=l.bias.detach().tolist())
        for l in net.actor
        if isinstance(l, torch.nn.Linear)
    ]
    write_json(
        "go2-policy.json",
        dict(
            mean=net.mean.tolist(),
            var=net.var.tolist(),
            layers=layers,
            mirror=go2.MIRROR.tolist(),
            sign=go2.SIGN.tolist(),
            legs=go2.LEGS.tolist(),
            legSign=go2.LEG_SIGN.tolist(),
            stand=go2.STAND.tolist(),
        ),
    )
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "go2.xml")
        model = go2.build_model(path)
        xml = ET.parse(path)
    defaults = xml.getroot().find("default")
    for nested in defaults.findall("default"):
        if not nested.get("class"):
            defaults.extend(list(nested))
            defaults.remove(nested)
    xml.write(DEST / "go2-native.xml", encoding="unicode")
    # Physics-only WASM export with separate body-frame visual meshes.
    for parent in xml.iter():
        for child in list(parent):
            if child.tag in ("mesh", "material", "texture") or (
                child.tag == "geom" and child.get("mesh")
            ):
                parent.remove(child)
            else:
                child.attrib.pop("material", None)
    out = DEST / "go2.xml"
    xml.write(out, encoding="unicode")
    lean = mujoco.MjModel.from_xml_path(str(out))
    for name in ("body_mass", "body_inertia", "actuator_forcerange", "jnt_range"):
        np.testing.assert_allclose(
            getattr(lean, name), getattr(model, name), rtol=2e-5, atol=1e-6
        )
    print("Go2 actuator and rigid-body checks passed")


if __name__ == "__main__":
    export_g1()
    export_go2()
