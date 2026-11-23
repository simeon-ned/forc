"""Regenerate course figures from the same equations and experiments as the notebooks."""

from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from forc.swingup import SwingUp
from forc.joystick import evaluate

ROOT = Path(__file__).resolve().parents[1]
OCEAN, GOLD = "#205b95", "#ad551a"
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": 11,
        "figure.constrained_layout.use": True,
    }
)


def save(fig, module, file):
    path = ROOT / "modules" / module / "images" / file
    path.parent.mkdir(exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def lqr_value_contours():
    position, velocity = np.meshgrid(np.linspace(-2, 2, 150), np.linspace(-2, 2, 150))
    value = (np.sqrt(3) * (position**2 + velocity**2) + 2 * position * velocity) / 2
    fig, ax = plt.subplots(figsize=(6.5, 3.7))
    levels = ax.contour(position, velocity, value, levels=[0.25, 0.75, 1.5, 2.75, 4, 6],
                        colors="#789ab6", linewidths=1)
    ax.clabel(levels, fmt="%g", fontsize=8)
    ax.axvline(1, ls=":", color="#8194a5", lw=1)
    for speed, color, label in [(1, GOLD, "Moving away"), (-1, OCEAN, "Returning")]:
        ax.scatter([1], [speed], color=color, zorder=3)
        ax.annotate(label, (1, speed), xytext=(-8, 7), textcoords="offset points",
                    ha="right", color=color, weight="bold", backgroundcolor="white")
    ax.plot(0, 0, "+", color="#172c46", ms=10)
    ax.set(xlabel="Position error (normalized)", ylabel="Velocity error (normalized)",
           xlim=(-2, 2), ylim=(-2, 2), aspect="equal")
    save(fig, "05-lqr", "value-contours.png")


def six_axis_hover():
    import mujoco
    from forc.models import quadrotor
    from forc.labs import dlqr, linearize_equilibrium
    from forc.numerics import tangent_error

    model = quadrotor()
    ref, data = mujoco.MjData(model), mujoco.MjData(model)
    ref.ctrl[:] = model.key("hover").ctrl
    A, B = linearize_equilibrium(model, ref)
    gain, _ = dlqr(A, B, np.diag([20,20,40,10,10,5,2,2,4,1,1,1]), 0.1*np.eye(4))
    mujoco.mj_integratePos(model, data.qpos, np.array([.15,-.1,.12,.12,.2,-.15]), 1.0)
    history = []
    for _ in range(400):
        error = tangent_error(model, ref.qpos, data.qpos, ref.qvel, data.qvel)
        history.append(error[:6])
        data.ctrl[:] = np.clip(ref.ctrl - gain @ error, *model.actuator_ctrlrange.T)
        mujoco.mj_step(model, data)
    time = np.arange(len(history)) * model.opt.timestep
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.35))
    for i, (ax, unit) in enumerate(zip(axes, ["World position error (m)", "Local rotation error (rad)"])):
        ax.axhline(0, color="#94a3b0", linewidth=.8)
        for j, (color, style) in enumerate([(OCEAN, "-"), (GOLD, "--"), ("#237466", "-.")]):
            ax.plot(time, np.asarray(history)[:, 3*i+j], style, color=color, label="xyz"[j])
        ax.set(xlabel="Time (s)", ylabel=unit)
        ax.legend(frameon=False, ncol=3)
    save(fig, "05-lqr", "six-axis-hover.png")


def main():
    six_axis_hover()
    lqr_value_contours()
    fig, ax = plt.subplots(figsize=(7, 3.8))
    q, v = np.meshgrid(
        np.linspace(-np.pi * 1.1, np.pi * 1.1, 81), np.linspace(-7, 7, 81)
    )
    energy = v**2 / 2 + 9.81 * (1 - np.cos(q))
    ax.contour(q, v, energy, levels=[1, 5, 10, 15, 19.62, 25, 30], colors=OCEAN)
    ax.streamplot(
        q, v, v, -9.81 * np.sin(q), color="#92abc1", density=0.55, linewidth=0.65
    )
    ax.scatter([0, -np.pi, np.pi], [0, 0, 0], color=GOLD)
    ax.set(xlabel="Angle from hanging (rad)", ylabel="Angular speed (rad/s)")
    save(fig, "03-nonlinear", "phase.png")
    s = SwingUp(knots=45)
    xc, uc, _ = s.collocation()
    snapshots = []
    xi, ui, cost = s.ilqr(observe=lambda x: snapshots.append(x.copy()))
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.5))
    ax = axes[0]
    k = 15
    theta = xc[k : k + 2, 1]
    t = np.linspace(0, 1, 60)
    slopes = s.derivative(xc[k : k + 2], uc[k : k + 2])[:, 1]
    cubic = (
        (2 * t**3 - 3 * t**2 + 1) * theta[0]
        + (t**3 - 2 * t**2 + t) * s.dt * slopes[0]
        + (-2 * t**3 + 3 * t**2) * theta[1]
        + (t**3 - t**2) * s.dt * slopes[1]
    )
    ax.plot(t, cubic, color=OCEAN)
    ax.scatter([0, 1], theta, color=OCEAN, label="Knot states")
    ax.scatter(0.5, np.interp(0.5, t, cubic), color=GOLD, label="Midpoint")
    ax.set(
        xlabel="Fraction of one interval",
        ylabel="Pole angle (rad)",
        title="Collocation geometry",
    )
    ax.legend()
    for index, label, color in [
        (0, "Initial", "#909d99"),
        (1, "First update", GOLD),
        (-1, "Final", OCEAN),
    ]:
        axes[1].plot(s.time, snapshots[index][:, 1], label=label, color=color)
    axes[1].set(
        xlabel="Time (s)", ylabel="Pole angle (rad)", title="Accepted iLQR rollouts"
    )
    axes[1].legend()
    save(fig, "07-trajectory-optimization", "two-methods.png")
    trace, _ = evaluate(seed=41)
    fig, axes = plt.subplots(3, 1, figsize=(8, 5), sharex=True)
    for i, (ax, unit) in enumerate(
        zip(axes, ["Forward (m/s)", "Lateral (m/s)", "Yaw (rad/s)"])
    ):
        ax.plot(trace[:, 0], trace[:, 4 + i], label="Measured", color=OCEAN)
        ax.plot(trace[:, 0], trace[:, 1 + i], label="Command", color=GOLD)
        ax.set_ylabel(unit)
    axes[0].legend(ncol=2)
    axes[-1].set_xlabel("Time (s)")
    save(fig, "11-reinforcement-learning", "joystick.png")


if __name__ == "__main__":
    main()
