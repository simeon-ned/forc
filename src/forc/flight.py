"""Worked one-axis TH1 maneuver on the full floating-base P04 quadrotor."""

import mujoco
import numpy as np
from scipy.optimize import least_squares, lsq_linear
from forc.models import quadrotor
from forc.labs import dlqr, linearize_equilibrium
from forc.numerics import tangent_error


def flight_reference(distance=0.45, blocks=8, hold=8, dt=0.025):
    """Shoot bounded rotor thrusts. Symmetry leaves horizontal and pitch motion free."""
    m = quadrotor(dt)
    hover = m.key("hover").ctrl[0]

    def expand(parameters):
        rear, front = parameters.reshape(-1, 2).T
        return np.repeat(np.column_stack([rear, rear, front, front]), hold, axis=0)

    def rollout(controls):
        d = mujoco.MjData(m)
        states = [np.r_[d.qpos, d.qvel]]
        for u in controls:
            d.ctrl[:] = u
            mujoco.mj_step(m, d)
            states.append(np.r_[d.qpos, d.qvel])
        return np.array(states)

    def residual(params):
        u = expand(params)
        x = rollout(u)
        end = x[-1]
        return np.r_[
            200 * (end[:3] - [distance, 0, 1]),
            200 * end[4:7],
            100 * end[7:],
            0.1 * (params - hover),
            0.012 * (x[:, 2] - 1),
            0.04 * np.diff(params.reshape(-1, 2), axis=0).ravel(),
        ]

    fit = least_squares(
        residual, np.full(2 * blocks, hover), bounds=tuple(m.actuator_ctrlrange[0]), max_nfev=100
    )
    if not fit.success:
        raise RuntimeError(fit.message)
    u = expand(fit.x)
    return m, rollout(u), u


def track(m, ref, inputs, push=0.18, horizon=8, predictive=True):
    """Replan bounded rotor corrections around the finite reference; log realized motion."""
    d = mujoco.MjData(m)
    weights = np.array([9.0, 9.0, 12.0, 6.0, 6.0, 3.0, 2.0, 2.0, 3.0, 1.0, 1.0, 1.0])
    hover = m.key("hover").ctrl.copy()
    d.ctrl[:] = hover
    A, B = linearize_equilibrium(m, d)
    K, _ = dlqr(A, B, np.diag(weights**2), 0.12 * np.eye(4))
    transitions = []
    if predictive:
        for x, u in zip(ref, inputs):
            d.qpos[:], d.qvel[:], d.ctrl[:] = x[:7], x[7:], u
            transitions.append(linearize_equilibrium(m, d))
    mujoco.mj_resetData(m, d)
    trace = []
    for t in range(len(inputs)):
        if t == len(inputs) // 3:
            d.qvel[0] += push
        error = tangent_error(m, ref[t, :7], d.qpos, ref[t, 7:], d.qvel)
        if predictive:
            count = min(horizon, len(inputs) - t)
            influence = np.zeros((12, 4 * count))
            rows, targets = [], []
            for k in range(count):
                a, b = transitions[t + k]
                error = a @ error
                influence = a @ influence
                influence[:, 4 * k : 4 * k + 4] += b
                w = weights * (3 if k == count - 1 else 1)
                rows.extend(w[:, None] * influence)
                targets.extend(-w * error)
            nominal = inputs[t : t + count].ravel()
            result = lsq_linear(
                np.vstack([rows, 0.35 * np.eye(4 * count)]),
                np.r_[targets, np.zeros(4 * count)],
                bounds=(np.tile(m.actuator_ctrlrange[:, 0], count) - nominal,
                        np.tile(m.actuator_ctrlrange[:, 1], count) - nominal),
            )
            if not result.success:
                raise RuntimeError(result.message)
            u = inputs[t] + result.x[:4]
        else:
            # Fixed hover gain around the current reference pose, using hover feedforward.
            u = np.clip(
                hover - K @ tangent_error(m, ref[t, :7], d.qpos, ref[t, 7:], d.qvel),
                *m.actuator_ctrlrange.T,
            )
        d.ctrl[:] = u
        mujoco.mj_step(m, d)
        trace.append([d.time, *d.qpos[:3], *u])
    return np.asarray(trace)
