# P05 · G1 iLQR, trajectory optimization, MPC, and sampling

The core tutorial is `g1_flip.ipynb`: a complete G1 backflip-tracking practice using iterative Linear Quadratic Regulation with MuJoCo 4 native batching. It derives and implements tangent-space state errors, batched transition Jacobians, box-constrained control corrections, Gauss–Newton tracking costs, nonlinear line search, and receding-horizon planning. The classroom run optimizes a short takeoff window and renders both optimized and reference motions.

Allow about two hours for the core tutorial.

## Run

```bash
uv sync --locked --extra all
uv run --locked --extra all jupyter lab practices/p05-predictive-control/g1_flip.ipynb
uv run --locked --extra all python scripts/run_practices.py --practice p05
```

With conda, use `python scripts/setup_conda.py all` and open the notebook with `python -m jupyterlab`.

Other tutorials in this practice:

- `predictive.ipynb`: clipped LQR, constrained MPC, and weighted stochastic sampling with native `Batch.rollout`, plus support-feasibility analysis.
- `swingup.ipynb`: cart-pole iLQR and direct collocation with independent MuJoCo replay.
- `flight.ipynb`: full twelve-state X2 reference optimization and sequential linear predictive tracking.

The longer full-clip solve and interactive replay remain available in `practices/legged/g1_flip.py`. The notebook contains the solver implementation and does not import that program.

## Submit

Complete the G1 exercises. Report initial/final cost, pelvis error in metres, actuator torques in N m, constraint and solver checks, wall time, and one failure or unrecoverable case. For a predictive-control comparison, sweep one horizon, timestep, temperature, or sample count at a time and include effective sample size where relevant.

Include the controller card and distinguish predicted constraints, realized motion, solver status, and fallback behavior. Weighted-shooting height penalties are soft; they do not guarantee feasibility.
