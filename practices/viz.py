"""Shared notebook visualization; algorithms stay in the practice notebooks."""
import os

import matplotlib.pyplot as plt
import mediapy
import mujoco
import numpy as np


def free_camera(data, target=None, distance=2.0, azimuth=135.0, elevation=-20.0):
    camera = mujoco.MjvCamera()
    camera.lookat[:] = data.subtree_com[0] if target is None else target
    camera.distance = distance
    camera.azimuth = azimuth
    camera.elevation = elevation
    return camera


def show_robot(model, data, *, camera=None, width=800, height=500):
    if os.environ.get("FORC_HEADLESS") == "1":
        return None
    mujoco.mj_forward(model, data)
    camera = free_camera(data) if camera is None else camera
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        renderer.update_scene(data, camera=camera)
        frame = renderer.render().copy()
    mediapy.show_image(frame)
    return frame


def show_motion(model, configurations, *, fps=50, camera=None, width=800, height=500, stride=1):
    if os.environ.get("FORC_HEADLESS") == "1":
        return None
    data = mujoco.MjData(model)
    camera = free_camera(data) if camera is None else camera
    frames = []
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        for qpos in configurations[::stride]:
            data.qpos[:] = qpos
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            frames.append(renderer.render().copy())
    mediapy.show_video(frames, fps=fps / stride)
    return frames


def plot_series(time, values, labels, *, ylabel, title=None, ax=None):
    ax = plt.subplots(figsize=(8, 3.2))[1] if ax is None else ax
    values = np.asarray(values)
    for column, label in zip(values.T, labels, strict=True):
        ax.plot(time, column, label=label)
    ax.set(xlabel="Time (s)", ylabel=ylabel, title=title)
    ax.legend()
    return ax
