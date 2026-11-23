"""Recompute one short iLQR window from the G1 takeoff plan."""

import argparse
import numpy as np
import g1_flip as g1


def run(start=85, length=10):
    if not (1 <= length <= g1.HORIZON and 0 <= start <= g1.END - length):
        raise ValueError("Choose a window inside the supplied clip, at most 50 knots.")
    model = g1.build_model()
    clip = g1.Clip(g1.CLIP, model)
    tracker = g1.Tracker(model, clip)
    tracker.window(start, length)
    with np.load(g1.PLAN) as plan:
        x0 = plan["xs"][start]
        u = plan["us"][start : start + length] * 0.9
    nominal, _, cost = tracker.rollout(x0, u)
    x, u, _, new_cost = g1.ilqr(tracker, x0, u, nominal[:, 0], lambda _: None)
    return dict(
        initial_cost=float(cost[0]),
        final_cost=float(new_cost),
        pelvis_rms_m=float(
            np.mean((x[:, 2] - clip.qpos[start : start + length + 1, 2]) ** 2) ** 0.5
        ),
        peak_torque_Nm=float(abs(u).max()),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--start", type=int, default=85)
    p.add_argument("--length", type=int, default=10)
    print(run(**vars(p.parse_args())))
