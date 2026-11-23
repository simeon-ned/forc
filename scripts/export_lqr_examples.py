"""Build and verify the two lecture 5 presets and their response figures.

From the repository root on a headless Linux machine:
MUJOCO_GL=egl uv run --extra p04 --extra notebooks python scripts/export_lqr_examples.py
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.optimize import least_squares

from forc.labs import dlqr, linearize_equilibrium
from forc.scenes import load_robot
from forc.models import cartpole
from forc.numerics import tangent_error

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "site/public/experiments/control/data"
FIGURES = ROOT / "modules/05-lqr/images"


def export(name, model, trim, Q, R):
    A, B = linearize_equilibrium(model, trim)
    mujoco.mj_forward(model, trim)
    K, _ = dlqr(A, B, Q, R)
    radius = max(abs(np.linalg.eigvals(A - B @ K)))
    print(name, "qacc norm", np.linalg.norm(trim.qacc), "closed-loop radius", radius)
    assert np.linalg.norm(trim.qacc) < 1e-4 and radius < 1
    preset = dict(qpos=trim.qpos.tolist(), trim=trim.ctrl.tolist(), gain=K.tolist(),
                  bounds=model.actuator_ctrlrange.tolist(), radius=float(radius))
    (DEST / (name + ".json")).write_text(json.dumps(preset, separators=(",", ":")) + "\n")
    return K


def stance_trim(m):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    def joint(name):
        return m.joint(name + "_joint").qposadr[0]
    # A lifted knee and counterposed arms. Let the supporting leg position
    # the torso, leaving the pelvis free in all six directions.
    for name, angle in {"left_knee": 0.22, "right_hip_pitch": -1.02,
                        "right_hip_roll": -0.31, "right_hip_yaw": -0.16,
                        "right_knee": 1.72, "right_ankle_pitch": -0.48,
                        "waist_yaw": 0.12, "left_shoulder_roll": 1.08,
                        "left_shoulder_pitch": -0.30, "left_elbow": 0.30,
                        "right_shoulder_roll": -0.78, "right_shoulder_pitch": -0.68,
                        "right_elbow": 0.64}.items():
        d.qpos[joint(name)] = angle
    foot = m.body("left_ankle_roll_link").id
    pads = np.flatnonzero(m.geom_bodyid == foot)
    def geometry(x):
        d.qpos[2] = x[0]
        for name, value in zip(["hip_pitch", "hip_roll", "ankle_pitch", "ankle_roll"], x[1:]):
            d.qpos[joint("left_" + name)] = value
        mujoco.mj_forward(m, d)
        center = d.geom_xpos[pads].mean(axis=0)
        return np.r_[center[2] - m.geom_size[pads[0], 0],
                     d.xmat[foot].reshape(3, 3)[2, :2],
                     d.subtree_com[m.body("pelvis").id, :2] - center[:2]]
    pose = least_squares(geometry, [0.8, -0.15, -0.15, -0.1, 0.15], gtol=1e-13)
    assert np.linalg.norm(geometry(pose.x)) < 1e-7
    nominal = d.qpos.copy()
    def residual(delta):
        d.qpos[:] = nominal
        dq = np.zeros(m.nv)
        dq[2:5] = delta
        mujoco.mj_integratePos(m, d.qpos, dq, 1.0)
        d.qacc[:] = 0
        mujoco.mj_inverse(m, d)
        return d.qfrc_inverse[:6].copy()
    fit = least_squares(residual, [-0.0005, 0, 0], xtol=1e-14, gtol=1e-13)
    assert np.linalg.norm(residual(fit.x)) < 1e-5
    # Invert each unit-gear actuator's static affine force law.
    joints = m.actuator_trnid[:, 0]
    q = d.qpos[m.jnt_qposadr[joints]]
    tau = d.qfrc_inverse[m.jnt_dofadr[joints]]
    d.ctrl[:] = (tau - m.actuator_biasprm[:, 1]*q) / m.actuator_gainprm[:, 0]
    assert np.all((d.ctrl >= m.actuator_ctrlrange[:, 0]) & (d.ctrl <= m.actuator_ctrlrange[:, 1]))
    mujoco.mj_forward(m, d)
    return d


def cart_response(m, ref, gain):
    d = mujoco.MjData(m)
    d.qpos[:] = [0.15, 0.12]
    trace = []
    for _ in range(round(4 / m.opt.timestep) + 1):
        error = np.r_[d.qpos - ref.qpos, d.qvel]
        d.ctrl[:] = np.clip(ref.ctrl - gain @ error, *m.actuator_ctrlrange.T)
        trace.append([d.time, *d.qpos, d.ctrl[0]])
        mujoco.mj_step(m, d)
    t, cart, angle, force = np.asarray(trace).T
    assert np.max(np.abs([cart[-1], angle[-1]])) < 0.005
    fig, axes = plt.subplots(1, 3, figsize=(10.2, 2.8), layout="constrained")
    for ax, values, title, color in zip(axes, [cart, angle, force],
            ["Cart position (m)", "Pole angle (rad)", "Cart force (N)"],
            ["#165ba4", "#176e78", "#a35424"]):
        ax.axhline(0, color="#8394a6", lw=0.9)
        ax.plot(t, values, color=color, lw=2.4)
        ax.set(title=title, xlabel="Time (s)", xlim=(0, 4))
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(FIGURES / "upright-cart-response.png", dpi=160)
    plt.close(fig)


def stance_figure(ref, trace):
    model = load_robot("unitree_g1")
    d = mujoco.MjData(model)
    d.qpos[:] = ref.qpos
    mujoco.mj_forward(model, d)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.04, 0, 0.64]
    camera.distance, camera.azimuth, camera.elevation = 2.08, 210, -8
    model.vis.global_.offwidth, model.vis.global_.offheight = 720, 600
    with mujoco.Renderer(model, width=720, height=600) as renderer:
        renderer.update_scene(d, camera=camera)
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        pose_image = renderer.render().copy()
    fig, (pose, ax) = plt.subplots(1, 2, figsize=(9, 3.7), layout="constrained")
    pose.imshow(pose_image)
    pose.axis("off")
    t, offset, _ = trace.T
    ax.axhline(0, color="#8394a6", lw=0.9)
    ax.axvspan(1, 1.1, color="#fabf74", alpha=.75)
    ax.annotate("15 N push", xy=(1.05, .6), xytext=(2.2, 1.4),
                arrowprops={"arrowstyle": "->", "color": "#a35424"}, color="#984813")
    ax.plot(t, 1000*offset, lw=2.5, color="#165ba4")
    ax.set(xlabel="Time (s)", ylabel="Lateral COM displacement (mm)", xlim=(0, 8))
    ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(FIGURES / "g1-single-support.png", dpi=170)
    plt.close(fig)


def main():
    cart = cartpole()
    trim = mujoco.MjData(cart)
    K = export("upright", cart, trim, np.diag([15, 50, 2, 3]), np.eye(1)*0.1)
    cart_response(cart, trim, K)
    m = mujoco.MjModel.from_xml_path(str(DEST / "g1-balance-live.xml"))
    ref = stance_trim(m)
    Q = np.diag(np.r_[[400, 600, 500, 250, 200, 60], np.full(m.nu, 8.0),
                      np.full(6, 8.0), np.full(m.nu, 0.15)])
    R = np.diag(np.where(m.actuator_gainprm[:, 0] == 1, 0.001, 8.0))
    gain = export("stance", m, ref, Q, R)
    stance_figure(ref, verify_stance(m, ref, gain))


def verify_stance(m, ref, gain):
    d = mujoco.MjData(m)
    d.qpos[:] = ref.qpos
    pelvis = m.body("pelvis").id
    left, right = [m.body(side + "_ankle_roll_link").id for side in ("left", "right")]
    pads = np.flatnonzero(m.geom_bodyid == right)
    trace = []
    for k in range(4000):
        e = tangent_error(m, ref.qpos, d.qpos, ref.qvel, d.qvel)
        d.ctrl[:] = np.clip(ref.ctrl - gain @ e, *m.actuator_ctrlrange.T)
        d.xfrc_applied[pelvis, 1] = 15 if 500 <= k < 550 else 0
        mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)
        contact_bodies = {m.geom_bodyid[g] for c in d.contact for g in c.geom}
        assert left in contact_bodies and contact_bodies <= {0, left}, (k, contact_bodies)
        clearance = min(d.geom_xpos[pads, 2] - m.geom_size[pads, 0])
        trace.append([d.time, d.subtree_com[pelvis, 1]-ref.subtree_com[pelvis, 1], clearance])
    trace = np.asarray(trace)
    print("15 N lateral push: peak COM error, min clearance, final COM error",
          abs(trace[:, 1]).max(), trace[:, 2].min(), trace[-1, 1])
    assert trace[:, 2].min() > 0.18 and abs(trace[-1, 1]) < 0.001
    return trace


if __name__ == "__main__":
    main()
