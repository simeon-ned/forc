"""Build P03's browser physics and visual meshes from the notebook's Menagerie arms."""
import json
import shutil
import xml.etree.ElementTree as ET

import mujoco
import mujoco_menagerie as menagerie
import numpy as np
import yaml
from scipy.spatial import ConvexHull

from export_robot_meshes import DEST, ROOT, export
from forc.manipulator import ARM_VIEWS, PANDA_START, PANDA_POSTURE, arm_model, joint_reference


def collision_vertices(path):
    if path.suffix == ".obj":
        points = [[float(x) for x in line.split()[1:4]]
                  for line in path.read_text().splitlines() if line.startswith("v ")]
    else:
        triangles = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("tag", "<u2")])
        points = np.fromfile(path, dtype=triangles, offset=84)["vertices"].reshape(-1, 3)
    points = np.unique(points, axis=0)
    return points[ConvexHull(points).vertices]


def build(robot, package, cfg):
    name = robot.lower()
    model = arm_model(robot, cfg["dt"])
    asset = menagerie.get(package)
    doc = ET.fromstring((asset.spec("panda_nohand") if robot == "Panda" else asset.spec()).to_xml())
    collision = {model.mesh(model.geom_dataid[g]).name for g in range(model.ngeom)
                 if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                 and (model.geom_contype[g] or model.geom_conaffinity[g])}
    for parent in doc.iter():
        for el in list(parent):
            if el.tag in ("material", "texture") or (el.tag == "geom" and
                    "mesh" in el.attrib and el.get("mesh") not in collision):
                parent.remove(el)
            elif el.tag == "mesh":
                if el.get("name") in collision:
                    vertices = collision_vertices(asset.path() / "assets" / el.attrib.pop("file"))
                    el.set("vertex", " ".join(f"{v:.9g}" for v in vertices.ravel()))
                else:
                    parent.remove(el)
            else:
                el.attrib.pop("material", None)
    if robot == "Panda":
        ET.SubElement(doc.find("worldbody"), "geom", name="floor", type="plane", size="0 0 .1")
    doc.find("option").set("timestep", str(cfg["dt"]))
    for i, motor in enumerate(doc.findall("actuator/general")):
        motor.attrib.update(biastype="none", gainprm="1", biasprm="0 0 0",
                            ctrlrange=" ".join(map(str, model.actuator_ctrlrange[i])))
    xml = ET.tostring(doc, encoding="unicode")
    lean = mujoco.MjModel.from_xml_string(xml)
    for field in ("body_mass", "body_inertia", "actuator_ctrlrange", "dof_damping"):
        np.testing.assert_allclose(getattr(lean, field), getattr(model, field), rtol=1e-5, atol=1e-7)
    (DEST / f"{name}.xml").write_text(xml)
    export(model, name)
    q0 = model.key("home").qpos.copy() if robot == "UR5e" else PANDA_START
    goal = joint_reference(q0, 1, 1)[0] if robot == "UR5e" else PANDA_POSTURE
    (DEST / f"{name}.json").write_text(json.dumps(dict(cfg=cfg, camera=ARM_VIEWS[robot], start=q0.tolist(), goal=goal.tolist())))
    shutil.copyfile(asset.path() / "LICENSE", DEST / f"LICENSE-{robot}.txt")


if __name__ == "__main__":
    config = dict(seed=7, dt=0.002, steps=2500, reach_time=1.5,
                  torque_limit=100, kp=65, kd=14, acc_kp=64, acc_kd=16,
                  position_kp=400, position_kd=40, rotation_kp=28,
                  rotation_kd=5, posture_kp=12, posture_kd=5)
    build("UR5e", "universal_robots_ur5e", config)
    build("Panda", "franka_emika_panda", config)
