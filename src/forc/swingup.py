"""Two ways to plan the same cart-pole maneuver. State order is x, angle, vx, omega."""

import numpy as np
from scipy.optimize import minimize

from forc.models import cartpole

Q = np.diag([0.8, 0.8, 0.05, 0.03])
FINAL = np.diag([160.0, 500.0, 40.0, 45.0])
R = 0.012
START = np.array([0.0, np.pi, 0.0, 0.0])


class SwingUp:
    """Read the masses and COM inertia from the same MJCF used in practice 4."""

    def __init__(self, knots=61, seconds=2.4):
        model = cartpole()
        self.mass = model.body("pole").mass.item()
        self.cart = model.body("cart").mass.item()
        self.length = model.body("pole").ipos[2]
        self.inertia = model.body("pole").inertia[1] + self.mass * self.length**2
        self.time = np.linspace(0, seconds, knots)
        self.dt = self.time[1]

    def derivative(self, state, force):
        _, angle, velocity, omega = np.moveaxis(state, -1, 0)
        ml = self.mass * self.length
        coupling = ml * np.cos(angle)
        horizontal = force + ml * np.sin(angle) * omega**2
        moment = ml * 9.81 * np.sin(angle)
        total = self.cart + self.mass
        determinant = total * self.inertia - coupling**2
        return np.stack(
            (
                velocity,
                omega,
                (self.inertia * horizontal - coupling * moment) / determinant,
                (total * moment - coupling * horizontal) / determinant,
            ),
            axis=-1,
        )

    def step(self, x, u):
        h = self.dt
        a = self.derivative(x, u)
        b = self.derivative(x + h * a / 2, u)
        c = self.derivative(x + h * b / 2, u)
        d = self.derivative(x + h * c, u)
        return x + h * (a + 2 * b + 2 * c + d) / 6

    def cost(self, x, u):
        running = np.sum((x[:-1] @ Q) * x[:-1]) + R * (u @ u)
        return (self.dt * running + x[-1] @ FINAL @ x[-1]) / 2

    def collocation(self, rail=1.5, limit=20.0):
        """Trapezoidal defects with hard rail and force limits at the knots."""
        n = len(self.time)

        def unpack(z):
            return z[: 4 * n].reshape(n, 4), z[4 * n :]

        def objective(z):
            x, u = unpack(z)
            running = self.dt * (
                np.sum((x[:-1] @ Q) * x[:-1])
                + R * (u @ u - (u[0] ** 2 + u[-1] ** 2) / 2)
            )
            return (running + x[-1] @ FINAL @ x[-1]) / 2

        def gradient(z):
            x, u = unpack(z)
            gx = self.dt * x @ Q
            gx[-1] = FINAL @ x[-1]
            gu = self.dt * R * u
            gu[[0, -1]] *= 0.5
            return np.r_[gx.ravel(), gu]

        def jacobian(z):
            x, u = unpack(z)
            eps = 1e-18j
            fx = np.stack(
                [self.derivative(x + eps * dx, u).imag / eps.imag for dx in np.eye(4)],
                axis=-1,
            )
            fu = self.derivative(x, u + eps).imag / eps.imag
            jac = np.zeros((4 * n, 5 * n))
            jac[:4, :4] = np.eye(4)
            for t in range(n - 1):
                row = slice(4 * t + 4, 4 * t + 8)
                jac[row, 4 * t : 4 * t + 4] = -np.eye(4) - self.dt * fx[t] / 2
                jac[row, 4 * t + 4 : 4 * t + 8] = np.eye(4) - self.dt * fx[t + 1] / 2
                jac[row, 4 * n + t : 4 * n + t + 2] = -self.dt * fu[t : t + 2].T / 2
            return jac

        def defects(z):
            x, u = unpack(z)
            slope = self.derivative(x, u)
            return np.r_[
                x[0] - START,
                (np.diff(x, axis=0) - self.dt * (slope[:-1] + slope[1:]) / 2).ravel(),
            ]

        guess = np.linspace(START, np.zeros(4), n)
        bounds = [(-rail, rail), (None, None), (None, None), (None, None)] * n + [
            (-limit, limit)
        ] * n
        result = minimize(
            objective,
            np.r_[guess.ravel(), np.zeros(n)],
            method="SLSQP",
            jac=gradient,
            bounds=bounds,
            constraints=[dict(type="eq", fun=defects, jac=jacobian)],
            options=dict(maxiter=700, ftol=1e-7),
        )
        if not result.success:
            raise RuntimeError(result.message)
        x, u = unpack(result.x)
        return x, u, float(np.max(np.abs(defects(result.x))))

    def ilqr(self, iterations=65, observe=None):
        """Time-varying Riccati sweep followed by a nonlinear line search."""
        n = len(self.time) - 1
        u = 2 * np.sin(2 * np.pi * self.time[:-1] / self.time[-1])
        x = np.empty((n + 1, 4))
        x[0] = START
        for t in range(n):
            x[t + 1] = self.step(x[t], u[t])
        if observe is not None:
            observe(x)
        history = [self.cost(x, u)]
        damping = 0.1
        for _ in range(iterations):
            eps = 1e-5
            A = np.stack(
                [
                    (self.step(x[:-1] + dx, u) - self.step(x[:-1] - dx, u)) / (2 * eps)
                    for dx in eps * np.eye(4)
                ],
                axis=-1,
            )
            B = (self.step(x[:-1], u + eps) - self.step(x[:-1], u - eps)) / (2 * eps)
            V, v = FINAL.copy(), FINAL @ x[-1]
            k, K = np.empty(n), np.empty((n, 4))
            for t in reversed(range(n)):
                a, b = A[t], B[t]
                h = self.dt * R + b @ V @ b + damping
                cross = b @ V @ a
                g = self.dt * R * u[t] + b @ v
                k[t], K[t] = -g / h, -cross / h
                v = self.dt * Q @ x[t] + a.T @ v + cross * k[t]
                V = self.dt * Q + a.T @ V @ a + np.outer(cross, K[t])
                V = (V + V.T) / 2
            for alpha in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625):
                new_x, new_u = x.copy(), u.copy()
                for t in range(n):
                    new_u[t] += alpha * k[t] + K[t] @ (new_x[t] - x[t])
                    if abs(new_u[t]) > 1e4 or np.max(np.abs(new_x[t])) > 1e3:
                        new_x[-1] = np.inf
                        break
                    new_x[t + 1] = self.step(new_x[t], new_u[t])
                value = (
                    self.cost(new_x, new_u) if np.isfinite(new_x[-1]).all() else np.inf
                )
                if value < history[-1]:
                    x, u = new_x, new_u
                    history.append(value)
                    if observe is not None:
                        observe(x)
                    damping = max(1e-7, damping / 2)
                    break
            else:
                damping *= 8
                continue
            if history[-2] - value < 1e-6:
                break
        return x, u, np.array(history)


def replay(problem, forces, linear=False, substeps=8):
    """Replay in MuJoCo. iLQR holds each command; collocation interpolates."""
    import mujoco

    m = cartpole(problem.dt / substeps)
    d = mujoco.MjData(m)
    d.qpos[:] = START[:2]
    states = [START.copy()]
    for t in range(len(problem.time) - 1):
        for j in range(substeps):
            d.ctrl[0] = (
                forces[t] + (forces[t + 1] - forces[t]) * j / substeps
                if linear
                else forces[t]
            )
            mujoco.mj_step(m, d)
        states.append(np.r_[d.qpos, d.qvel])
    return np.asarray(states)
