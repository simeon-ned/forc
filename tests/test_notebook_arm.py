from pathlib import Path
from runpy import run_path

import mujoco
import numpy as np

from forc.manipulator import PANDA_START, arm_model, at_pose
from forc.notebook_arm import ArmWidget


TEMPLATE = Path(__file__).resolve().parents[1] / "practices/p03-manipulator/panda_cube.py"


def test_panda_target_changes_reach_the_bound_python_controller_without_reset():
    model = arm_model("Panda", 0.002)
    observations = []

    def controller(target):
        def command(data):
            observations.append((target.position.copy(), target.twist.copy()))
            return data.qfrc_bias.copy()
        return command

    widget = ArmWidget(model, PANDA_START, {"reach_time": 1.5, "torque_limit": 100},
                       {"My controller": controller}, robot="Panda", pose=True)
    try:
        widget.advance(4)
        initial, state, t = observations[-1][0], widget.data.qpos.copy(), widget.data.time
        widget.apply(("target", "Translate"))
        np.testing.assert_array_equal(widget.data.qpos, state)
        assert widget.data.time == t
        widget.advance(1)
        np.testing.assert_allclose(observations[-1][0]-initial, [0, .08, 0])
        widget.apply(("target", "Moving cube"))
        widget.advance(10)
        assert np.linalg.norm(observations[-1][1]) > 0
        widget.apply(("reset", None))
        assert widget.data.time == 0
        np.testing.assert_array_equal(widget.data.qpos, PANDA_START)
        np.testing.assert_allclose(widget.target.position, initial)
    finally:
        widget.close()


def test_student_release_and_live_controller_handover():
    exercise = run_path(str(TEMPLATE))
    model = arm_model("Panda", 0.002)
    site = model.site("attachment_site").id

    def bind(fn):
        return lambda goal: lambda data: fn(model, data, site, goal, "none")

    widget = ArmWidget(model, PANDA_START, {"reach_time": 1.5, "torque_limit": 100},
                       {"Student": bind(exercise["student_torque"]), "Pose": bind(exercise["pose_pd"])},
                       robot="Panda", pose=True, reset_on_switch=False)
    try:
        height = widget.data.site_xpos[site, 2]
        widget.advance(125)
        np.testing.assert_array_equal(widget.data.qfrc_actuator, np.zeros(7))
        assert height - widget.data.site_xpos[site, 2] > .25
        q, v, t = widget.data.qpos.copy(), widget.data.qvel.copy(), widget.data.time
        widget.apply(("controller", "Pose"))
        widget.apply(("target", "Translate"))
        np.testing.assert_array_equal(widget.data.qpos, q)
        np.testing.assert_array_equal(widget.data.qvel, v)
        assert widget.data.time == t
        widget.advance(1)
        assert np.linalg.norm(widget.data.ctrl) > 1
    finally:
        widget.close()


def test_student_jacobian_and_drift_at_a_moving_configuration():
    exercise = run_path(str(TEMPLATE))
    m = arm_model("Panda", .002)
    site = m.site("attachment_site").id
    d = at_pose(m, PANDA_START + np.linspace(-.1, .2, m.nv))
    d.qvel[:] = np.linspace(.6, -.4, m.nv)
    mujoco.mj_forward(m, d)
    J = exercise["tool_jacobian"](m, d, site)
    eps = 1e-6
    ahead = at_pose(m, d.qpos + eps*d.qvel)
    behind = at_pose(m, d.qpos - eps*d.qvel)
    velocity = (ahead.site_xpos[site] - behind.site_xpos[site]) / (2*eps)
    np.testing.assert_allclose(J[:3] @ d.qvel, velocity, atol=1e-8)
    derivative = (exercise["tool_jacobian"](m, ahead, site)
                  - exercise["tool_jacobian"](m, behind, site)) / (2*eps)
    np.testing.assert_allclose(exercise["jacobian_drift"](m, d, site), derivative @ d.qvel, atol=1e-8)
