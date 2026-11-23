"""Compare a supplied G1 stepping policy and a balance controller after the same push.

Pass a checkout of unitreerobotics/unitree_rl_gym at the revision in README.md.
"""

import argparse
from pathlib import Path
import json
import numpy as np
import torch
import mujoco
from forc.balance import pressure_plan
from forc.scenes import load_robot, torque_actuators

KP = np.tile([100, 100, 100, 150, 40, 40], 2)
KD = np.tile([2, 2, 2, 4, 2, 2], 2)
REST = np.tile([-0.1, 0, 0, 0.3, -0.2, 0], 2)


def episode(root, learned, push=60.0, before_step=None):
    m = load_robot("unitree_g1")
    m.opt.timestep = 0.002
    legs = [m.actuator(f"{side}_{joint}_joint").id
            for side in ("left", "right")
            for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
    torque_actuators(m, legs)
    joints = m.actuator_trnid[legs, 0]
    qadr, vadr = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    # The pretrained actor commands the legs. The Menagerie upper-body servos hold home.
    d.ctrl[:] = d.qpos[m.jnt_qposadr[m.actuator_trnid[:, 0]]]
    pelvis = m.body("pelvis").id
    policy = (
        torch.jit.load(
            str(root / "deploy/pre_train/g1/motion.pt"), map_location="cpu"
        ).eval()
        if learned
        else None
    )
    target, action = REST.copy(), np.zeros(12)
    trace, frames, rotations = [], [], []
    ankle_torque = np.zeros(2)
    previous = None
    for i in range(3000):
        time = i * 0.002
        torque = KP * (target - d.qpos[qadr]) - KD * d.qvel[vadr]
        if not learned:
            torque[[4, 10]] = ankle_torque[0]
            torque[[5, 11]] = ankle_torque[1]
        d.ctrl[legs] = torque
        d.xfrc_applied[pelvis, 1] = push if 2 <= time < 2.1 else 0.0
        if before_step is not None:
            before_step(i, m, d)
        mujoco.mj_step(m, d)
        if (i + 1) % 10:
            continue
        mujoco.mj_forward(m, d)
        qw, qx, qy, qz = d.qpos[3:7]
        up = [
            2 * (-qz * qx + qw * qy),
            -2 * (qz * qy + qw * qx),
            1 - 2 * (qw * qw + qz * qz),
        ]
        if learned:
            phase = 2 * np.pi * d.time / 0.8
            obs = np.r_[
                0.25 * d.qvel[3:6],
                up,
                [0, 0, 0],
                d.qpos[qadr] - REST,
                0.05 * d.qvel[vadr],
                action,
                np.sin(phase),
                np.cos(phase),
            ]
            with torch.no_grad():
                action = (
                    policy(torch.tensor(obs[None], dtype=torch.float32)).numpy().ravel()
                )
            target = REST + 0.25 * action
        else:
            feet = [
                d.body(f"{side}_ankle_roll_link").xpos for side in ("left", "right")
            ]
            com = d.subtree_com[pelvis, :2].copy()
            pos = com - np.mean(feet, axis=0)[:2]
            velocity = (com - previous) / 0.02 if previous is not None else np.zeros(2)
            previous = com
            desired = [
                pressure_plan([pos[j], velocity[j]], [bounds] * 12, dt=0.02)[0][0]
                for j, bounds in enumerate([(-0.045, 0.11), (-0.105, 0.105)])
            ]
            ankle_torque = (
                0.5
                * m.body_subtreemass[pelvis]
                * 9.81
                * np.array([desired[0], -desired[1]])
            )
        trace.append(
            [d.time, d.subtree_com[pelvis, 1], d.qpos[2], np.linalg.norm(d.qfrc_actuator)]
        )
        frames.append(d.xpos.round(5).tolist())
        rotations.append(d.xquat.round(5).tolist())
        if d.qpos[2] < 0.45:
            break
    return dict(
        trace=trace,
        frames=frames,
        rotations=rotations,
        parents=m.body_parentid.tolist(),
        fell=bool(d.qpos[2] < 0.45),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("--push", type=float, default=60.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    results = {
        name: episode(args.checkout, learned, args.push)
        for name, learned in [("MPC", False), ("PPO", True)]
    }
    args.output.write_text(json.dumps(results, separators=(",", ":")))
    print({k: (len(v["trace"]), v["fell"]) for k, v in results.items()})
