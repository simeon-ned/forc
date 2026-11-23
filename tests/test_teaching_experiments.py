import numpy as np
import mujoco
from forc.models import cartpole
from forc.swingup import SwingUp
from forc.joystick import Joystick
from forc.balance import pressure_plan


def test_planning_dynamics_match_cartpole_mjcf():
    problem = SwingUp()
    model = cartpole()
    data = mujoco.MjData(model)
    for angle in (-2.1, 0.6, 2.9):
        data.qpos[:] = [0.3, angle]
        data.qvel[:] = [0.5, -0.7]
        data.ctrl[:] = 3.2
        mujoco.mj_forward(model, data)
        velocity = problem.derivative(np.r_[data.qpos, data.qvel], 3.2)
        np.testing.assert_allclose(velocity, np.r_[data.qvel, data.qacc], atol=1e-11)


def test_exported_go2_actor_responds_to_command():
    robot = Joystick(seed=43)
    speed = np.asarray([robot.step([0.7, 0, 0]) for _ in range(100)])
    assert abs(speed[-30:, 0].mean() - 0.7) < 0.25
    assert robot.data.sensor("up").data[2] > 0.9


def test_scheduled_single_support():
    bounds = [(-0.12, 0.12)] * 8 + [(0.03, 0.09)] * 8
    p, _, _ = pressure_plan([0, 0.18], bounds)
    lower, upper = np.array(bounds).T
    assert (p >= lower - 1e-9).all() and (p <= upper + 1e-9).all()


def test_browser_hover_matches_native_x2_under_asymmetric_thrust():
    from pathlib import Path
    from forc.models import quadrotor

    native = quadrotor()
    data_dir = Path(__file__).resolve().parents[1] / "site/public/experiments/control/data"
    browser = mujoco.MjModel.from_xml_path(str(data_dir / "quadrotor.xml"))
    accelerations = []
    for model in (native, browser):
        assert model.body("x2").mass.item() == 1.325
        state = mujoco.MjData(model)
        state.ctrl[:] = model.key("hover").ctrl + [0.5, 0.5, -0.5, -0.5]
        mujoco.mj_forward(model, state)
        accelerations.append(state.qacc.copy())
    np.testing.assert_allclose(*accelerations, rtol=1e-6, atol=1e-8)
    assert accelerations[0][4] > 10
