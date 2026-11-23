"""Export the same model, feedback gain and plans used in the Python notebooks."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from forc.labs import dlqr, linearize_equilibrium
from forc.models import cartpole, quadrotor
from forc.scenes import studio_spec
from forc.swingup import SwingUp

DEST = Path(__file__).resolve().parents[1] / "site/public/experiments/control/data"


def xml(model, name):
    mujoco.mj_saveLastXML(str(DEST / (name + ".xml")), model)


def export_hover():
    model = quadrotor()
    # WASM simulates the Menagerie rigid body and contact geoms. The separate
    # GLB provides its visual mesh. Zero-mass visual geometry has no dynamics.
    spec = studio_spec("skydio_x2")
    spec.body("x2").pos = [0, 0, 1]
    tree = ET.fromstring(spec.to_xml())
    # The default MJCF writer rounds the keyframe thrust to six significant digits.
    tree.find("keyframe/key[@name='hover']").set(
        "ctrl", " ".join(map(str, model.key("hover").ctrl))
    )
    for parent in tree.iter():
        for element in list(parent):
            if element.tag in ("texture", "material", "mesh") or (
                element.tag == "geom" and "mesh" in element.attrib
            ):
                parent.remove(element)
            else:
                element.attrib.pop("material", None)
    ET.ElementTree(tree).write(DEST / "quadrotor.xml", encoding="unicode")
    lean = mujoco.MjModel.from_xml_path(str(DEST / "quadrotor.xml"))
    for field in (
        "body_mass",
        "body_inertia",
        "actuator_gear",
        "site_pos",
        "actuator_ctrlrange",
    ):
        np.testing.assert_allclose(
            getattr(lean, field), getattr(model, field), rtol=1e-5, atol=1e-9
        )
    ref = mujoco.MjData(model)
    ref.ctrl[:] = model.key("hover").ctrl
    A, B = linearize_equilibrium(model, ref)
    Q = np.diag([20, 20, 40, 10, 10, 5, 2, 2, 4, 1, 1, 1])
    K, _ = dlqr(A, B, Q, 0.1 * np.eye(4))
    effort_gain, _ = dlqr(A, B, Q, 0.8 * np.eye(4))
    (DEST / "hover.json").write_text(
        json.dumps(
            {
                "gain": K.tolist(),
                "effortGain": effort_gain.tolist(),
                "trim": ref.ctrl.tolist(),
                "bounds": model.actuator_ctrlrange.tolist(),
            }
        )
    )


def main():
    export_hover()
    model = cartpole()
    xml(model, "cartpole")
    problem = SwingUp(knots=45)
    xc, uc, defect = problem.collocation()
    xi, ui, cost = problem.ilqr()
    result = {
        "dt": problem.dt,
        "collocation": {"x": xc.tolist(), "u": uc.tolist(), "defect": defect},
        "ilqr": {"x": xi.tolist(), "u": ui.tolist(), "cost": cost.tolist()},
    }
    (DEST / "cartpole.json").write_text(json.dumps(result))


if __name__ == "__main__":
    main()
