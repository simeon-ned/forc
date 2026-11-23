"""Finite-horizon lateral balance with a fixed or scheduled support interval."""

import numpy as np
from scipy.optimize import lsq_linear


def pressure_plan(state, support, height=0.75, dt=0.04):
    """Optimize the lateral center of pressure over a sequence of stance intervals."""
    omega = np.sqrt(9.81 / height)
    c, s = np.cosh(omega * dt), np.sinh(omega * dt)
    A = np.array([[c, s / omega], [omega * s, c]])
    B = np.array([1 - c, -omega * s])
    n = len(support)
    base, jac = np.array(state), np.zeros((2, n))
    rows, target = [], []
    for k in range(n):
        base = A @ base
        jac = A @ jac
        jac[:, k] += B
        weight = np.array([4.0, 1.0]) * (3 if k == n - 1 else 1)
        rows.extend(weight[:, None] * jac)
        target.extend(-weight * base)
    lower, upper = np.asarray(support).T
    solve = lsq_linear(
        np.vstack([rows, 0.15 * np.eye(n)]),
        np.r_[target, np.zeros(n)],
        bounds=(lower, upper),
    )
    if not solve.success:
        raise RuntimeError(solve.message)
    return solve.x, A, B


def recovery(velocity=0.24, half_width=0.1, height=0.75, steps=40):
    x = np.array([0.0, velocity])
    trace = []
    for k in range(steps):
        p, A, B = pressure_plan(x, [(-half_width, half_width)] * 12, height)
        trace.append([k * 0.04, *x, p[0]])
        x = A @ x + B * p[0]
    return np.array(trace)


def contact_trajectory(robot="Go2", dt=0.04):
    """Plan planar COM motion with prescribed contact phases and load fractions."""
    from scipy.optimize import Bounds, LinearConstraint, minimize

    if robot == "Go2":
        feet = np.array([[0.21, 0.13], [0.21, -0.13], [-0.21, 0.13], [-0.21, -0.13]])
        phases = [(0, 1, 2, 3)] * 4 + [(0, 3)] * 8 + [(0, 1, 2, 3)] * 3 + [(1, 2)] * 8
        # Each foot remains fixed throughout its stance phase.
        locations = np.repeat(feet[None], len(phases), axis=0)
        locations[12:, [1, 2], 0] += 0.10
        height = 0.32
    elif robot == "G1":
        feet = np.array([[0, 0.10], [0, -0.10]])
        phases = [(0, 1)] * 7 + [(0,)] * 9 + [(0, 1)] * 7
        locations = np.repeat(feet[None], len(phases), axis=0)
        locations[16:, 1, 0] += 0.18
        height = 0.75
    else:
        raise ValueError("Select Go2 or G1")
    n, nf = len(phases), len(feet)
    omega = np.sqrt(9.81 / height)
    c, s = np.cosh(omega * dt), np.sinh(omega * dt)
    A = np.array([[c, s / omega], [omega * s, c]])
    B = np.array([1 - c, -omega * s])
    # Each column maps one stance-load decision to all subsequent COM states.
    J = np.zeros((2, 2, n * nf))
    rows, goals = [], []
    active = np.zeros((n, nf))
    for t, stance in enumerate(phases):
        active[t, list(stance)] = 1.0
        J = np.einsum("ij,jan->ian", A, J)
        J[:, :, nf * t : nf * (t + 1)] += B[:, None, None] * locations[t].T
        target = locations[t, list(stance)].mean(axis=0)
        w = 3.0 if t == n - 1 else 1.0
        rows.extend(w * J[0])
        goals.extend(w * target)
        rows.extend(0.25 * w * J[1])
        goals.extend([0.0, 0.0])
    M = np.array(rows)
    goal = np.array(goals)
    guess = (active / active.sum(axis=1, keepdims=True)).ravel()
    eq = LinearConstraint(np.kron(np.eye(n), np.ones(nf)), 1.0, 1.0)

    def objective(load):
        error = M @ load - goal
        return 0.5 * (error @ error + 0.0002 * np.sum((load - guess) ** 2))

    fit = minimize(
        objective,
        guess,
        jac=lambda load: M.T @ (M @ load - goal) + 0.0002 * (load - guess),
        bounds=Bounds(np.zeros(n * nf), active.ravel()),
        constraints=[eq],
        method="SLSQP",
        options={"ftol": 1e-9, "maxiter": 300},
    )
    if not fit.success:
        raise RuntimeError(fit.message)
    weights = fit.x.reshape(n, nf)
    pressure = np.einsum("tf,tfa->ta", weights, locations)
    state = np.zeros((2, 2))
    com = [state[0].copy()]
    for p in pressure:
        state = A @ state + B[:, None] * p
        com.append(state[0].copy())
    return dict(
        feet=locations,
        active=active,
        loads=weights,
        pressure=pressure,
        com=np.array(com),
    )
