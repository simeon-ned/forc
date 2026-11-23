"""Render the P01 model comparison and P05 flip sequence with the P01 environment.

On a headless machine: MUJOCO_GL=egl python scripts/lecture_robot_plate.py
See practices/p01-simulation/README.md for the model prefetch command.
"""

import json

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import mujoco_menagerie as menagerie
from forc.models import quadrotor
from forc.scenes import load_robot, robot_image
from teaching_figures import GOLD, ROOT, OCEAN, save


def main():
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.25), constrained_layout=True)
    examples = [
        ("UR5e", "universal_robots_ur5e", 1.45, [0, 0, 0.40]),
        ("Go2", "unitree_go2", 1.05, [0, 0, 0.25]),
        ("G1", "unitree_g1", 1.95, [0, 0, 0.70]),
    ]
    for ax, (label, model_name, distance, center) in zip(axes, examples):
        model = load_robot(model_name)
        data = mujoco.MjData(model)
        if model.nkey:
            mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        camera = mujoco.MjvCamera()
        camera.distance, camera.azimuth, camera.elevation = distance, 135, -15
        camera.lookat[:] = center
        with mujoco.Renderer(model, width=480, height=400) as renderer:
            renderer.update_scene(data, camera=camera)
            ax.imshow(renderer.render())
        ax.set_title(label)
        ax.set_xlabel(f"nq = {model.nq}     nv = {model.nv}     nu = {model.nu}")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
    save(fig, "01-modeling", "practice-robots.png")


def flip_plate():
    """Match planned poses to the two foot-load traces from the tracking replay."""
    assets = ROOT / "practices/legged/assets"
    spec = mujoco.MjSpec.from_file(
        str(assets / "g1.xml"), assets=menagerie.get("unitree_g1").assets()
    )
    model = spec.compile()
    model.vis.headlight.ambient[:] = 0.55
    model.vis.headlight.diffuse[:] = 0.5
    data = mujoco.MjData(model)
    with np.load(assets / "g1_flip_plan.npz") as plan:
        states = plan["xs"]
    log = json.loads(
        (ROOT / "site/public/experiments/control/data/g1.json").read_text()
    )
    dt = log["dt"]
    fig = plt.figure(figsize=(10, 4.6), constrained_layout=True)
    grid = fig.add_gridspec(2, 6, height_ratios=[1.65, 1])
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 2.8, 14, -4
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    with mujoco.Renderer(model, width=300, height=460) as renderer:
        for col, k in enumerate([85, 100, 110, 120, 130, 145]):
            data.qpos[:] = states[k, : model.nq]
            mujoco.mj_forward(model, data)
            camera.lookat[:] = [*data.qpos[:2], 0.80]
            renderer.update_scene(data, camera=camera, scene_option=options)
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            ax = fig.add_subplot(grid[0, col])
            ax.imshow(renderer.render())
            ax.set_title(f"{k * dt:.1f} s", fontsize=11)
            ax.set_axis_off()
    ax = fig.add_subplot(grid[1, :])
    forces = np.array([frame["footLoad"] for frame in log["frames"]])
    t = np.arange(len(forces)) * dt
    for i, (name, color) in enumerate([("Left", OCEAN), ("Right", GOLD)]):
        ax.plot(t, forces[:, i], label=name, color=color)
    ax.set(xlim=(1.5, 3.15), xlabel="Time (s)", ylabel="Foot load (N)")
    ax.legend(ncol=2)
    save(fig, "07-trajectory-optimization", "g1-flight.png")


if __name__ == "__main__":
    main()
    flip_plate()
    model = quadrotor()
    state = mujoco.MjData(model)
    state.ctrl[:] = model.key("hover").ctrl
    mujoco.mj_forward(model, state)
    fig, ax = plt.subplots(figsize=(6, 3.6))
    ax.imshow(robot_image(model, state, state.qpos[:3], .9, azimuth=125, elevation=-20))
    ax.axis("off")
    save(fig, "05-lqr", "skydio-x2.png")
