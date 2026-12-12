"""Regenerate the lecture case studies with the course Python environment.

Run from the repository root with python scripts/lecture_case_figures.py.
All robot trajectories come from the course experiments. The low-dimensional
examples use the assumptions and units stated in their respective chapters.
"""

import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.integrate import solve_ivp
from teaching_figures import GOLD, ROOT, OCEAN, save

from forc.balance import recovery
from forc.labs import imitation

DATA = ROOT / "site/public/experiments/control/data"
BLUE = "#385b93"
DARK = "#28394a"


def record(name):
    return json.loads((DATA / (name + ".json")).read_text())


def pair():
    return plt.subplots(1, 2, figsize=(9.4, 3.35))


def initial_value(rhs, initial, time):
    return solve_ivp(
        rhs, (time[0], time[-1]), initial, t_eval=time, rtol=1e-9, atol=1e-11
    ).y


def pendulum_states():
    fig, axes = pair()
    time = np.linspace(0, 0.22, 70)
    for ax, speed in zip(axes, [-2.0, 2.0]):
        q, _ = initial_value(
            lambda t, x: [x[1], -9.81 * np.sin(x[0])], [0.45, speed], time
        )
        x, y = np.sin(q), -np.cos(q)
        ax.plot(x, y, color=OCEAN, lw=3)
        for i, col in [(0, DARK), (-1, GOLD)]:
            ax.plot([0, x[i]], [0, y[i]], "o-", color=col, lw=2)
        ax.set_aspect("equal")
        ax.set(
            xlim=(-0.4, 1),
            ylim=(-1.2, 0.12),
            title=f"Initial speed {speed:+.0f} rad/s",
            xlabel="Horizontal position (m)",
            ylabel="Vertical position (m)",
        )
    save(fig, "01-modeling", "same-angle.png")


def feedback():
    fig, (position, torque) = pair()
    time = np.linspace(0, 2, 320)
    for bound, label, color in [(np.inf, "Unlimited", OCEAN), (3, "3 N m limit", GOLD)]:

        def command(q, v, bound=bound):
            return np.clip(-8 * q - 3.2 * v, -bound, bound)

        q, v = initial_value(lambda t, x: [x[1], command(*x) / 0.5], [1, 0], time)
        position.plot(time, q, label=label, color=color)
        torque.plot(time, command(q, v), label=label, color=color)
    position.set(xlabel="Time (s)", ylabel="Angle error (rad)")
    torque.set(xlabel="Time (s)", ylabel="Applied torque (N m)")
    torque.axhline(-3, ls=":", color=DARK, lw=1)
    position.legend()
    save(fig, "02-feedback", "torque-limit.png")


def local_prediction():
    fig, axes = pair()
    time = np.linspace(0, 2.1, 320)
    for ax, deg in zip(axes, [5, 90]):
        angle = np.deg2rad(deg)
        q, _ = initial_value(
            lambda t, x: [x[1], -9.81 * np.sin(x[0])], [angle, 0], time
        )
        ax.plot(time, np.rad2deg(q), color=OCEAN, label="Pendulum")
        ax.plot(
            time,
            deg * np.cos(np.sqrt(9.81) * time),
            "--",
            color=GOLD,
            label="Linear model",
        )
        ax.set(xlabel="Time (s)", ylabel="Angle (deg)", title=f"Release from {deg}°")
    axes[1].legend()
    save(fig, "03-nonlinear", "two-releases.png")


def payload():
    fig, (angle, torque) = pair()
    time = np.linspace(0, 2.5, 400)
    for mass, label, color in [
        (1, "Design mass: 1 kg", OCEAN),
        (1.5, "Payload: 1.5 kg", GOLD),
    ]:

        def command(q, v):
            return 0.25 * (16 * (np.pi / 4 - q) - 8 * v) + 4.905 * np.sin(q)

        def rhs(t, x, mass=mass):
            q, v = x
            return [v, (command(q, v) - mass * 4.905 * np.sin(q)) / (mass * 0.25)]

        q, v = initial_value(rhs, [0, 0], time)
        angle.plot(time, np.rad2deg(q), label=label, color=color)
        torque.plot(time, command(q, v), color=color)
    angle.axhline(45, ls=":", color=DARK)
    angle.set(xlabel="Time (s)", ylabel="Joint angle (deg)")
    torque.set(xlabel="Time (s)", ylabel="Motor torque (N m)")
    angle.legend()
    save(fig, "04-inverse-dynamics", "payload.png")


def balance():
    fig, axes = pair()
    for ax, width in zip(axes, [0.10, 0.05]):
        t, y, _, p = recovery(velocity=0.24, half_width=width, steps=22).T
        ax.axhspan(-width, width, color="#e0edf8", label="Available support")
        ax.plot(t, y, label="COM position", color=GOLD)
        ax.step(t, p, where="post", label="Pressure command", color=OCEAN)
        ax.set(
            xlabel="Time (s)",
            ylabel="Lateral position (m)",
            title=f"Support half-width {100 * width:.0f} cm",
        )
    axes[0].legend(fontsize=9)
    save(fig, "06-mpc", "support-width.png")


def temperature():
    fig, (prob, action) = pair()
    lam = np.geomspace(0.1, 20, 240)
    w = 1 / (1 + np.exp(-2 / lam))
    prob.semilogx(lam, w, color=OCEAN, label="Cost 2")
    prob.semilogx(lam, 1 - w, color=GOLD, label="Cost 4")
    action.semilogx(lam, 2 * w - 1, color=BLUE)
    prob.set(xlabel="Temperature", ylabel="Normalized weight")
    prob.legend()
    action.set(xlabel="Temperature", ylabel="First input correction")
    for ax in [prob, action]:
        ax.axvline(1, color=DARK, ls=":", lw=1)
    save(fig, "08-mppi", "temperature.png")


def observations():
    fig, (blind, full) = pair()
    q = np.linspace(-1.25, 1.25, 100)
    for v, color in [(-0.6, OCEAN), (0.6, GOLD)]:
        u = np.clip(-2 * q - 1.5 * v, -1.5, 1.5)
        blind.plot(q, u, color=color, label=f"v = {v:+.1f} m/s")
    blind.plot(
        q,
        (np.clip(-2 * q + 0.9, -1.5, 1.5) + np.clip(-2 * q - 0.9, -1.5, 1.5)) / 2,
        ":",
        color=DARK,
        label="Mean label",
    )
    blind.set(xlabel="Position (m)", ylabel="Expert acceleration (m/s²)")
    blind.legend(fontsize=9)
    p, v = np.meshgrid(q, np.linspace(-1, 1, 100))
    im = full.pcolormesh(
        p, v, np.clip(-2 * p - 1.5 * v, -1.5, 1.5), cmap="RdBu", shading="auto"
    )
    full.set(xlabel="Position (m)", ylabel="Velocity (m/s)")
    fig.colorbar(im, ax=full, label="Acceleration (m/s²)")
    save(fig, "09-behavior-cloning", "hidden-velocity.png")


def aggregation():
    cfg = dict(seed=7, dt=0.05, steps=100, episodes=12, rounds=3, ridge=0.01)
    result, _ = imitation(cfg)
    history = result["iterations"]
    n = [h["expert_labels"] for h in history]
    fig, (loss, cost) = pair()
    for ax, key, label, color in [
        (loss, "expert_validation_mse", "Expert validation MSE", GOLD),
        (cost, "rollout_cost", "Mean rollout cost per step", OCEAN),
    ]:
        ax.plot(n, [h[key] for h in history], "o-", color=color)
        ax.set(xlabel="Cumulative expert labels", ylabel=label, xticks=n)
    cost.axhline(
        result["expert_rollout_cost"],
        linestyle=":",
        color=DARK,
        label="Expert on same starts",
    )
    cost.legend(fontsize=9)
    save(fig, "10-dagger", "aggregation.png")


def ppo():
    fig, axes = pair()
    ratio = np.linspace(0.45, 1.55, 200)
    for ax, advantage in zip(axes, [1, -1]):
        raw = ratio * advantage
        ax.axvspan(0.8, 1.2, color="#e0edf8")
        ax.plot(ratio, raw, "--", color=GOLD, label="Ratio × advantage")
        ax.plot(
            ratio,
            np.minimum(raw, np.clip(ratio, 0.8, 1.2) * advantage),
            color=OCEAN,
            label="PPO objective",
        )
        ax.set(
            title=f"Advantage {advantage:+d}",
            xlabel="New / old action probability density",
            ylabel="Objective contribution",
        )
    axes[1].legend(fontsize=9)
    save(fig, "11-reinforcement-learning", "ppo-update.png")


def push():
    fig, (com, height) = pair()
    for name, color in [("MPC", GOLD), ("PPO", OCEAN)]:
        t, y, z, _ = np.array(record("g1-balance")[name]["trace"]).T
        for ax, values in [(com, y), (height, z)]:
            ax.plot(t, values, label=name, color=color)
    for ax in [com, height]:
        ax.axvspan(2, 2.1, color=DARK, alpha=0.16)
        ax.set_xlabel("Time (s)")
    com.set_ylabel("Lateral COM position (m)")
    com.legend()
    height.set_ylabel("Pelvis height (m)")
    height.axhline(0.45, color=DARK, linestyle=":", label="Episode cutoff")
    height.legend(fontsize=9)
    save(fig, "12-control-systems", "push-recovery.png")


def windows():
    data = record("g1")
    fig, ax = plt.subplots(figsize=(8, 3.25))
    dt = data["dt"]
    observed = [frame["body"][data["pelvis"]][2] for frame in data["frames"]]
    ax.plot(
        np.arange(len(observed)) * dt,
        observed,
        color=DARK,
        label="Realized pelvis height",
        lw=2.5,
    )
    for i, color in [(9, GOLD), (10, OCEAN)]:
        prediction = np.asarray(data["windows"][i])[:, 2]
        t = (i * data["commit"] + np.arange(len(prediction))) * dt
        ax.plot(t, prediction, "--", color=color, label=f"Plan from {t[0]:.1f} s")
        ax.scatter(t[0], prediction[0], color=color, zorder=3)
    ax.axvspan(1.8, 2, color=GOLD, alpha=0.13)
    ax.set(xlim=(1.75, 3), xlabel="Simulation time (s)", ylabel="Pelvis height (m)")
    ax.legend(fontsize=9)
    save(fig, "06-mpc", "planning-windows.png")


def sampled_flight():
    from forc.labs import dlqr

    config = dict(seed=7, dt=0.05, samples=256, horizon=20, noise=1.5,
                  acceleration_bounds=[-4, 4], target_height=0.5,
                  initial_height=1.6)
    rng = np.random.default_rng(config["seed"])
    dt = config["dt"]
    A = np.array([[1, dt], [0, 1]])
    B = np.array([[dt**2 / 2], [dt]])
    Q = np.diag([12.0, 2.0])
    _, terminal = dlqr(A, B, Q, np.array([[0.2]]))
    count, horizon = config["samples"], config["horizon"]
    controls = np.clip(
        rng.normal(0, config["noise"], (count, horizon)), *config["acceleration_bounds"]
    )
    target = config["target_height"]
    x = np.tile([config["initial_height"] - target, 0.0], (count, 1))
    states = np.zeros((count, horizon + 1))
    states[:, 0] = x[:, 0] + target
    scores = np.zeros(count)
    for k in range(horizon):
        x = x @ A.T + controls[:, k, None] * B[:, 0]
        states[:, k + 1] = x[:, 0] + target
        height = states[:, k + 1]
        lo, hi = config["height_bounds"]
        violation = np.maximum(lo - height, 0) + np.maximum(height - hi, 0)
        scores += (
            np.einsum("ni,ij,nj->n", x, Q, x)
            + 0.2 * controls[:, k] ** 2
            + 1e4 * violation**2
        )
    scores += np.einsum("ni,ij,nj->n", x, terminal, x)
    weights = np.exp(-(scores - scores.min()) / config["temperature"])
    weights /= weights.sum()
    fig, (rollout, mass) = pair()
    t = np.arange(horizon + 1) * dt
    rollout.plot(t, states[::4].T, color="#cbd3d0", alpha=0.6, lw=0.8)
    rollout.plot(t, states[np.argmin(scores)], color=GOLD, label="Lowest cost")
    rollout.plot(t, weights @ states, color=OCEAN, ls="--", label="Weighted plan")
    rollout.axhline(target, color=DARK, ls=":", lw=1)
    rollout.set(xlabel="Prediction time (s)", ylabel="Altitude (m)")
    rollout.legend(fontsize=9)
    order = np.argsort(-weights)
    mass.plot(np.arange(1, count + 1), np.cumsum(weights[order]), color=OCEAN)
    mass.set(
        xscale="log",
        xlabel="Number of top-ranked samples",
        ylabel="Cumulative update weight",
        ylim=(0, 1.05),
    )
    save(fig, "08-mppi", "sampled-flight.png")


if __name__ == "__main__":
    for experiment in (
        pendulum_states,
        feedback,
        local_prediction,
        payload,
        balance,
        temperature,
        observations,
        aggregation,
        ppo,
        push,
        windows,
        sampled_flight,
    ):
        experiment()
