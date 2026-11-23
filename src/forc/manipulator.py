"""Torque-controlled, fixed-base arms used in the P03 notebook and reference run."""
from dataclasses import dataclass

import mujoco
import mujoco_menagerie as menagerie
import numpy as np

from .numerics import dense_mass, quat_exp, quat_mul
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


def gravity(model, scratch, q):
    """Evaluate the bias at the current configuration and zero velocity."""
    scratch.qpos[:] = q
    scratch.qvel[:] = 0
    mujoco.mj_forward(model, scratch)
    return scratch.qfrc_bias.copy()


def joint_reference(q0, t, duration):
    """A rest-to-rest quintic reach followed by a static hold."""
    delta = np.array([0.15, -0.22, 0.30, 0.12, -0.15, 0.08])
    s = np.clip(t / duration, 0, 1)
    h = 10*s**3 - 15*s**4 + 6*s**5
    dh = 30*s**2*(1-s)**2 / duration
    ddh = 60*s*(1-s)*(1-2*s) / duration**2
    return q0 + h*delta, dh*delta, ddh*delta


def joint_trial(model, cfg, method):
    q0 = model.key("home").qpos.copy()
    scratch = mujoco.MjData(model)

    def command(d):
        qd, vd, ad = joint_reference(q0, d.time, cfg["reach_time"])
        error, rate_error = qd - d.qpos, vd - d.qvel
        if method == "computed_torque":
            acc = ad + cfg["acc_kp"]*error + cfg["acc_kd"]*rate_error
            return dense_mass(model, d) @ acc + d.qfrc_bias - d.qfrc_passive
        tau = cfg["kp"]*error + cfg["kd"]*rate_error
        if method == "gravity_pd":
            return tau + gravity(model, scratch, d.qpos)
        if method == "pd":
            return tau
        raise ValueError(f"Unknown joint controller: {method}")

    return rollout(model, q0, cfg, command)


def tool_pose(d, site):
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, d.site_xmat[site])
    return d.site_xpos[site].copy(), quat


def pose_error(d, site, target):
    position, quat = tool_pose(d, site)
    local = np.empty(3)
    mujoco.mju_subQuat(local, target[1], quat)
    world = d.site_xmat[site].reshape(3, 3) @ local
    return np.r_[target[0] - position, world]


def tool_jacobian(model, d, site):
    J = np.empty((6, model.nv))
    mujoco.mj_jacSite(model, d, J[:3], J[3:], site)
    return J


def project_posture(J, mass, tau):
    """Remove the task acceleration caused by a candidate posture torque."""
    JM_inv = np.linalg.solve(mass, J.T).T
    return tau - J.T @ np.linalg.solve(JM_inv @ J.T, JM_inv @ tau)


def rollout(model, q0, cfg, command, target=None):
    """Sample all states at common times. Torques label the following interval."""
    d = at_pose(model, q0)
    site = model.site("attachment_site").id
    steps = cfg["steps"]
    limits = np.minimum(cfg["torque_limit"], model.actuator_ctrlrange[:, 1])
    if cfg["torque_limit"] <= 0 or steps < 1:
        raise ValueError("Provide a positive torque limit and at least one time step.")
    history = {"time": np.arange(steps + 1)*model.opt.timestep,
               "q": np.empty((steps + 1, model.nq)), "v": np.empty((steps + 1, model.nv))}
    if target is not None:
        history["tool_error"] = np.empty((steps + 1, 6))
    history["u"] = np.empty((steps, model.nu))
    history["requested"] = np.empty_like(history["u"])
    for k in range(steps + 1):
        mujoco.mj_forward(model, d)
        history["q"][k], history["v"][k] = d.qpos, d.qvel
        if target is not None:
            history["tool_error"][k] = pose_error(d, site, target)
        if k == steps:
            break
        requested = command(d)
        d.ctrl[:] = np.clip(requested, -limits, limits)
        history["requested"][k], history["u"][k] = requested, d.ctrl
        mujoco.mj_step(model, d)
    return history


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


def task_trial(model, q0, target, cfg, posture=None, project=True):
    site = model.site("attachment_site").id
    scratch = mujoco.MjData(model)
    stiffness = np.array([cfg["position_kp"]]*3 + [cfg["rotation_kp"]]*3)
    damping = np.array([cfg["position_kd"]]*3 + [cfg["rotation_kd"]]*3)

    def command(d):
        J = tool_jacobian(model, d, site)
        wrench = stiffness*pose_error(d, site, target) - damping*(J @ d.qvel)
        tau = gravity(model, scratch, d.qpos) + J.T @ wrench
        if posture is not None:
            secondary = cfg["posture_kp"]*(posture - d.qpos) - cfg["posture_kd"]*d.qvel
            if project:
                secondary = project_posture(J, dense_mass(model, d), secondary)
            tau += secondary
        return tau

    return rollout(model, q0, cfg, command, target)


def clip_fraction(history):
    return float(np.any(np.abs(history["requested"] - history["u"]) > 1e-9, axis=1).mean())


def moving_metrics(history, q0, duration, reference=joint_reference):
    """Price tracking during the reach, excluding the final hold."""
    t = history["time"]
    moving = t <= duration + 1e-10
    ref = np.array([reference(q0, ti, duration)[0] for ti in t[moving]])
    error = np.linalg.norm(ref - history["q"][moving], axis=1)
    intervals = t[:-1] < duration - 1e-10
    applied = history["u"][intervals]
    clipped = np.any(np.abs(applied - history["requested"][intervals]) > 1e-9, axis=1)
    return dict(moving_rms_rad=float(np.sqrt(np.mean(error**2))),
                moving_peak_rad=float(error.max()), moving_peak_torque_nm=float(np.abs(applied).max()),
                moving_clipped_fraction=float(clipped.mean()))


def manipulator(cfg):
    # Earlier P03 YAML files only configured joint PD, timing and motor limits.
    cfg = {"reach_time": 1.5, "acc_kp": 64, "acc_kd": 16,
           "position_kp": 400, "position_kd": 40, "rotation_kp": 28, "rotation_kd": 5,
           "posture_kp": 12, "posture_kd": 5, **cfg}
    ur = arm_model("UR5e", cfg["dt"])
    q0 = ur.key("home").qpos.copy()
    metrics = {}
    for method in ("pd", "gravity_pd", "computed_torque"):
        h = joint_trial(ur, cfg, method)
        reference = np.array([joint_reference(q0, t, cfg["reach_time"])[0] for t in h["time"]])
        errors = np.linalg.norm(reference - h["q"], axis=1)
        metrics[method] = dict(final_joint_error=float(errors[-1]),
                               rms_joint_error=float(np.sqrt(np.mean(errors**2))),
                               saturation_fraction=clip_fraction(h), **moving_metrics(h, q0, cfg["reach_time"]))
    # Preserve the joint-state/torque CSV shape of the reference entry point.
    rows = np.column_stack((h["time"][1:], h["q"][1:], h["v"][1:], h["u"]))
    columns = ["time", *[f"{p}{i+1}" for p in ("q", "v", "u") for i in range(ur.nu)]]
    panda = arm_model("Panda", cfg["dt"])
    end, _, _ = joint_reference(q0, cfg["reach_time"], cfg["reach_time"])
    for name, model, start, goal, posture, project in [
        ("ur_pose", ur, q0, end, None, False),
        ("panda_hold", panda, PANDA_START, PANDA_START, None, False),
        ("panda_unprojected", panda, PANDA_START, PANDA_START, PANDA_POSTURE, False),
        ("panda_posture", panda, PANDA_START, PANDA_START, PANDA_POSTURE, True),
    ]:
        site = model.site("attachment_site").id
        target = tool_pose(at_pose(model, goal), site)
        history = task_trial(model, start, target, cfg, posture, project)
        position = np.linalg.norm(history["tool_error"][:, :3], axis=1)
        rotation = np.linalg.norm(history["tool_error"][:, 3:], axis=1)
        rank = np.linalg.matrix_rank(tool_jacobian(model, at_pose(model, start), site))
        metrics[name] = dict(task_rank=int(rank), nullity=int(model.nv-rank),
                             final_position_m=float(position[-1]), peak_position_m=float(position.max()),
                             final_rotation_rad=float(rotation[-1]), peak_rotation_rad=float(rotation.max()),
                             joint_motion_rad=float(np.linalg.norm(history["q"][-1]-start)),
                             saturation_fraction=clip_fraction(history))
        if model is panda:
            final = at_pose(model, history["q"][-1])
            initial = at_pose(model, start)
            metrics[name]["elbow_displacement_m"] = float(np.linalg.norm(
                final.body("link4").xpos - initial.body("link4").xpos))
    return metrics, (columns, rows)
