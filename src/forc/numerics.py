"""Numerical and MuJoCo utilities, local to this course repository."""
import numpy as np

def dense_mass(model, data):
    """Dense inertia for small examples. Call mj_forward before requesting derived quantities."""
    import mujoco

    result = np.empty((model.nv, model.nv))
    mujoco.mj_fullM(model, data, result)
    return result

def tangent_error(model, reference_q, q, reference_v, v):
    import mujoco

    dq = np.empty(model.nv)
    mujoco.mj_differentiatePos(model, dq, 1.0, reference_q, q)
    return np.concatenate((dq, v - reference_v))

def quat_mul(a, b):
    w, v = a[0], np.asarray(a[1:])
    s, r = b[0], np.asarray(b[1:])
    return np.r_[w*s-v@r, w*r+s*v+np.cross(v,r)]

def quat_exp(phi):
    phi = np.asarray(phi, dtype=float)
    theta = np.linalg.norm(phi)
    # np.sinc(t) = sin(pi*t)/(pi*t)
    return np.r_[np.cos(theta/2), 0.5*np.sinc(theta/(2*np.pi))*phi]

def quat_matrix(q):
    import mujoco

    out = np.empty(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, dtype=float))
    return out.reshape(3, 3)

def rk4(f, x, dt):
    k1=f(x); k2=f(x+dt*k1/2); k3=f(x+dt*k2/2); k4=f(x+dt*k3)
    return x+dt*(k1+2*k2+2*k3+k4)/6
