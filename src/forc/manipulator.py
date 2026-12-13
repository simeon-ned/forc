"""Torque-controlled, fixed-base arms used in the P03 notebook and reference run."""
from dataclasses import dataclass

import mujoco
import mujoco_menagerie as menagerie
import numpy as np

from .numerics import quat_exp, quat_mul
from .scenes import THEME, load_robot, torque_actuators


# Eye and target in world metres, shared with the lecture viewer export.
ARM_VIEWS = {
    "UR5e": ([1.25, -0.39, 0.9], [-0.07, 0.23, 0.4]),
    "Panda": ([1.46, -0.53, 1.03], [0.25, 0, 0.47]),
}


def arm_camera(robot):
    eye, target = ARM_VIEWS[robot]
    direction = np.subtract(target, eye)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = target
    camera.distance = np.linalg.norm(direction)
    camera.azimuth = np.degrees(np.arctan2(direction[1], direction[0]))
    camera.elevation = np.degrees(np.arcsin(direction[2] / camera.distance))
    return camera


def arm_model(robot, dt, *, target_cube=False):
    if robot == "UR5e":
        model = load_robot("universal_robots_ur5e")
    elif robot == "Panda":
        arm = menagerie.get("franka_emika_panda").spec("panda_nohand")
        for light in arm.lights:
            light.active = False
        scene = mujoco.MjSpec.from_file(str(THEME))
        scene.option.integrator = arm.option.integrator
        scene.option.impratio = arm.option.impratio
        scene.attach(arm, prefix="", frame=scene.worldbody.add_frame())
        if target_cube:
            # A selectable mocap body, as in the legacy UR5e task-space scene.
            cube = scene.worldbody.add_body(name="target_cube", mocap=True)
            cube.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.036]*3,
                          rgba=[1, 0.57, 0.12, 0.55], contype=0, conaffinity=0)
            for axis, color in zip(np.eye(3), np.eye(3)):
                cube.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.003, 0, 0],
                              fromto=np.r_[np.zeros(3), 0.06*axis],
                              rgba=[*color, 1], contype=0, conaffinity=0)
        model = scene.compile()
    else:
        raise ValueError(f"Unknown arm: {robot}")
    model.vis.global_.fovy = 39
    model.vis.headlight.ambient[:] = [0.34, 0.34, 0.35]
    model.vis.headlight.diffuse[:] = [0.28, 0.29, 0.30]
    model.vis.headlight.specular[:] = 0.09
    model.light_diffuse[0] = [0.55, 0.57, 0.58]
    model.light_specular[0] = 0.10
    floor_material = model.geom_matid[model.geom("floor").id]
    model.mat_texrepeat[floor_material] = [1.25, 1.25]
    # A single directional sun matches the course viewer. The source scenes
    # also include lights aimed at the robot from directly overhead.
    model.light_active[1:] = False
    model.light_type[0] = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    model.light_targetbodyid[0] = -1
    model.light_mode[0] = mujoco.mjtCamLight.mjCAMLIGHT_FIXED
    model.light_dir[0] = np.array([-3.5, 2.5, -5.0]) / np.linalg.norm([3.5, 2.5, 5.0])
    model.opt.timestep = dt
    torque_actuators(model)
    return model


def at_pose(model, q):
    d = mujoco.MjData(model)
    d.qpos[:] = q
    mujoco.mj_forward(model, d)
    return d


def joint_reference(q0, t, duration):
    """A rest-to-rest quintic reach followed by a static hold."""
    delta = np.array([0.15, -0.22, 0.30, 0.12, -0.15, 0.08])
    s = np.clip(t / duration, 0, 1)
    h = 10*s**3 - 15*s**4 + 6*s**5
    dh = 30*s**2*(1-s)**2 / duration
    ddh = 60*s*(1-s)*(1-2*s) / duration**2
    return q0 + h*delta, dh*delta, ddh*delta


def tool_pose(d, site):
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, d.site_xmat[site])
    return d.site_xpos[site].copy(), quat


PANDA_START = np.array([0.0, -0.5, 0.2, -2.0, 0.2, 1.65, 0.6])
PANDA_POSTURE = PANDA_START + [-0.55, 0, 0.55, 0, 0, 0, 0]


@dataclass
class Target:
    position: np.ndarray
    quaternion: np.ndarray  # MuJoCo wxyz, tool orientation in world
    twist: np.ndarray       # world linear velocity first, angular velocity second
    acceleration: np.ndarray  # time derivative of the world twist


def scripted_target(origin, t):
    """One four-second out-and-back reach with a simultaneous world-z rotation."""
    position, quat = origin
    omega = 2 * np.pi / 4.0
    phase = 0.5 * (1 - np.cos(omega * t))
    speed = 0.5 * omega * np.sin(omega * t)
    accel = 0.5 * omega**2 * np.cos(omega * t)
    displacement = np.array([-0.06, 0.09, 0.05])
    rotation = np.array([0.0, 0.0, np.deg2rad(20)])
    direction = np.r_[displacement, rotation]
    return Target(position + phase * displacement, quat_mul(quat_exp(phase * rotation), quat),
                  speed * direction, accel * direction)
