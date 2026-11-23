"""Interactive P03 cell output. Physics and editable callbacks run in the kernel."""
from io import BytesIO
from pathlib import Path

import anywidget
import mujoco
import numpy as np
import traitlets
from PIL import Image

from .manipulator import Target, arm_camera, at_pose, joint_reference, pose_error, scripted_target, tool_pose
from .numerics import quat_exp, quat_matrix, quat_mul


class ArmWidget(anywidget.AnyWidget):
    _esm = Path(__file__).with_name("notebook_arm.mjs")
    _css = Path(__file__).with_name("notebook_arm.css")
    settings = traitlets.Dict().tag(sync=True)

    def __init__(self, model, start, cfg, controllers, *, robot, pose=False,
                 initial_goal=None, controller=None, torque_limit=None, reset_on_switch=True):
        super().__init__()
        self.model, self.start, self.controllers = model, start.copy(), controllers
        self.reset_on_switch = reset_on_switch
        self.pose = pose
        self.site = model.site("attachment_site").id
        self.body = model.site_bodyid[self.site]
        self.scratch = mujoco.MjData(model)
        self.cam = arm_camera(robot)
        self.renderer = None
        self.duration = cfg["reach_time"]
        self.limit = cfg["torque_limit"] if torque_limit is None else torque_limit
        self.method = controller or next(iter(controllers))
        self.origin = tool_pose(at_pose(model, start), self.site)
        self.lesson_goal = initial_goal
        self.target_name = "Lesson pose" if initial_goal is not None else "Hold"
        self.target = Target(*[v.copy() for v in self.origin], np.zeros(6), np.zeros(6))
        targets = ["Hold", "Translate", "Rotate", "Moving cube"] if pose else []
        if initial_goal is not None:
            targets.insert(0, "Lesson pose")
        self.settings = dict(robot=robot, controllers=list(controllers), controller=self.method,
                             targets=targets, target=self.target_name, limit=self.limit,
                             duration=self.duration)
        self.reset()
        self.on_msg(self._request)

    def reset(self):
        self.data = at_pose(self.model, self.start)
        self.target_epoch = 0.
        self.pulse_until = 0.
        self.squared_error = self.peak_torque = 0.
        self.samples = self.moving_steps = self.clipped = 0
        self._update_target()
        if self.pose:
            self.command = self.controllers[self.method](self.target)

    def _update_target(self):
        if not self.pose:
            return
        t = self.target
        if self.target_name == "Moving cube":
            goal = scripted_target(self.origin, self.data.time - self.target_epoch)
            t.position[:], t.quaternion[:] = goal.position, goal.quaternion
            t.twist[:], t.acceleration[:] = goal.twist, goal.acceleration
            return
        pos, quat = self.lesson_goal if self.target_name == "Lesson pose" else self.origin
        t.position[:], t.quaternion[:] = pos, quat
        t.twist[:] = t.acceleration[:] = 0
        if self.target_name == "Translate":
            t.position[1] += 0.08
        elif self.target_name == "Rotate":
            t.quaternion[:] = quat_mul(quat_exp([0, 0, np.deg2rad(20)]), quat)

    def apply(self, action):
        kind, value = action
        if kind == "target" and value in self.settings["targets"]:
            self.target_name, self.target_epoch = value, self.data.time
            self._update_target()
        elif kind == "controller" and value in self.controllers:
            self.method = value
            if self.reset_on_switch:
                self.reset()
            elif self.pose:
                self.command = self.controllers[value](self.target)
        elif kind == "duration" and value in (0.75, 1.5):
            self.duration = value
            self.reset()
        elif kind == "limit":
            self.limit = np.clip(float(value), 1, 100)
            self.reset()
        elif kind == "reset":
            self.reset()
        elif kind == "orbit":
            self.cam.azimuth -= value[0] * 0.5
            self.cam.elevation = np.clip(self.cam.elevation + value[1]*0.4, -85, 85)
        elif kind == "push":
            self.data.xfrc_applied[self.body, 1] = np.clip(value, -25, 25)
            self.pulse_until = self.data.time + 0.15

    def advance(self, steps):
        d, m = self.data, self.model
        lower, upper = m.actuator_ctrlrange.T
        for _ in range(steps):
            if d.time >= self.pulse_until:
                d.xfrc_applied[self.body] = 0
            self._update_target()
            mujoco.mj_forward(m, d)
            tau = self.command(d) if self.pose else self.controllers[self.method](d, self.duration)
            tau = np.asarray(tau, dtype=float)
            if tau.shape != (m.nu,) or not np.all(np.isfinite(tau)):
                raise ValueError(f"Controller must return {m.nu} finite motor torques.")
            d.ctrl[:] = np.clip(tau, np.maximum(-self.limit, lower), np.minimum(self.limit, upper))
            if not self.pose and d.time <= self.duration + 1e-10:
                qd, _, _ = joint_reference(self.start, d.time, self.duration)
                self.squared_error += np.sum((qd - d.qpos)**2)
                self.samples += 1
                if d.time < self.duration - 1e-10:
                    self.peak_torque = max(self.peak_torque, np.abs(d.ctrl).max())
                    self.clipped += int(np.any(d.ctrl != tau))
                    self.moving_steps += 1
            mujoco.mj_step(m, d)
        self._update_target()
        mujoco.mj_forward(m, d)

    def status(self):
        if self.pose:
            e = pose_error(self.data, self.site, (self.target.position, self.target.quaternion))
            return (f"{1000*np.linalg.norm(e[:3]):.1f} mm position error · "
                    f"{np.rad2deg(np.linalg.norm(e[3:])):.2f}° orientation error · "
                    f"{np.rad2deg(self.data.qpos[2]-self.start[2]):.1f}° joint 3 travel")
        rms = np.sqrt(self.squared_error / max(1, self.samples))
        return (f"{1000*rms:.2f} mrad reach RMS · {self.peak_torque:.2f} N m peak · "
                f"{100*self.clipped/max(1,self.moving_steps):.1f}% clipped")

    def frame(self):
        if self.renderer is None:
            # The studio also supports large exports. Size this context for one cell.
            vis = self.model.vis
            width, height, samples = vis.global_.offwidth, vis.global_.offheight, vis.quality.offsamples
            try:
                vis.global_.offwidth, vis.global_.offheight, vis.quality.offsamples = 512, 288, 2
                self.renderer = mujoco.Renderer(self.model, height=288, width=512)
            finally:
                vis.global_.offwidth, vis.global_.offheight = width, height
                vis.quality.offsamples = samples
        self.renderer.update_scene(self.data, camera=self.cam)
        if self.pose:
            pos, quat = self.target.position, self.target.quaternion
        else:
            self.scratch.qpos[:], _, _ = joint_reference(self.start, self.data.time, self.duration)
            mujoco.mj_kinematics(self.model, self.scratch)
            pos, quat = tool_pose(self.scratch, self.site)
        scene = self.renderer.scene
        rotation = quat_matrix(quat)
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX, [0.024]*3, pos,
                            rotation.ravel(), [1, 0.58, 0.15, 0.5])
        scene.ngeom += 1
        for axis, color in zip(rotation.T, np.eye(3)):
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3),
                                pos, rotation.ravel(), [*color, 1])
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.003, pos, pos+0.065*axis)
            scene.ngeom += 1
        out = BytesIO()
        Image.fromarray(self.renderer.render()).save(out, format="JPEG", quality=80)
        return out.getvalue()

    def _release_renderer(self):
        if getattr(self, "renderer", None) is not None:
            self.renderer.close()
            self.renderer = None

    def _request(self, widget, msg, buffers):
        if msg.get("type") == "idle":
            self._release_renderer()
            return
        if msg.get("type") != "frame":
            return
        reply = {"view": msg["view"]}
        try:
            for action in msg.get("actions", []):
                self.apply(action)
            # One outstanding request per view bounds both work and queued frames.
            seconds = np.clip(float(msg["seconds"]), 0, 0.12)
            self.advance(round(seconds/self.model.opt.timestep))
            self.send({**reply, "time": self.data.time, "status": self.status()},
                      buffers=[self.frame()])
        except Exception as exc:
            self.send({**reply, "error": f"{type(exc).__name__}: {exc}"})

    def close(self):
        self._release_renderer()
        super().close()
