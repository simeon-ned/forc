"""Evaluate the course's Go2 PPO actor using only NumPy and MuJoCo."""

import json
from pathlib import Path

import mujoco
import numpy as np

DATA = Path(__file__).resolve().parents[2] / "site/public/experiments/control/data"
COMMANDS = ((0, 0, 0), (0.7, 0, 0), (0, 0.35, 0), (0, 0, 0.8), (0, 0, 0))


class Joystick:
    def __init__(self, seed=0, friction=0.8, data_dir=DATA):
        import mujoco_menagerie as menagerie

        native = data_dir / "go2-native.xml"
        if native.is_file():
            self.model = mujoco.MjModel.from_xml_string(
                native.read_text(), assets=menagerie.get("unitree_go2").assets()
            )
        else:
            self.model = mujoco.MjModel.from_xml_path(str(data_dir / "go2.xml"))
        self.data = mujoco.MjData(self.model)
        with (data_dir / "go2-policy.json").open() as stream:
            policy = json.load(stream)
        self.layers = [
            (np.array(l["w"]), np.array(l["b"])) for l in policy.pop("layers")
        ]
        self.weights = {k: np.array(v) for k, v in policy.items()}
        d, m = self.data, self.model
        mujoco.mj_resetDataKeyframe(m, d, 0)
        rng = np.random.default_rng(seed)
        d.qpos[7:] = self.weights["stand"] + rng.uniform(-0.02, 0.02, m.nu)
        for name in ("FL", "FR", "RL", "RR"):
            m.geom(name).friction[0] = friction
        self.action = np.zeros(m.nu)
        self.phase = 0.0
        mujoco.mj_forward(m, d)
        d.qpos[2] += 0.023 - min(
            d.site(name).xpos[2] for name in ("FL", "FR", "RL", "RR")
        )
        mujoco.mj_forward(m, d)

    def step(self, command):
        d, w = self.data, self.weights
        moving = np.linalg.norm(command) > 0.01
        obs = np.r_[
            d.sensor("vel").data,
            d.sensor("gyro").data,
            d.sensor("up").data,
            d.qpos[7:] - w["stand"],
            d.qvel[6:],
            self.action,
            command,
            moving * np.sin(self.phase),
            moving * np.cos(self.phase),
        ]

        def actor(x):
            x = (x - w["mean"]) / (np.sqrt(w["var"]) + 1e-5)
            for weight, bias in self.layers[:-1]:
                x = weight @ x + bias
                x = np.maximum(x, 0) + np.expm1(np.minimum(x, 0))
            weight, bias = self.layers[-1]
            return weight @ x + bias

        mirror = actor(obs[w["mirror"]] * w["sign"])
        self.action = (actor(obs) + mirror[w["legs"]] * w["legSign"]) / 2
        d.ctrl[:] = w["stand"] + 0.5 * self.action
        mujoco.mj_step(self.model, d, nstep=5)
        mujoco.mj_forward(self.model, d)
        self.phase = (self.phase + 2 * np.pi * 2 * 0.02) % (2 * np.pi)
        return np.r_[d.sensor("vel").data[:2], d.sensor("gyro").data[2]]


def evaluate(seed=41, friction=0.8, commands=COMMANDS, steps=100):
    robot = Joystick(seed, friction)
    rows = []
    for command in commands:
        for _ in range(steps):
            measured = robot.step(command)
            rows.append([robot.data.time, *command, *measured, robot.data.qpos[2]])
            if robot.data.sensor("up").data[2] < 0:
                return np.asarray(rows), True
    return np.asarray(rows), False
