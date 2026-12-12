# P04 · LQR for cart-pole and six-DOF hover

`hover.ipynb` derives sampled LQR, checks Bellman's equation, stabilizes the upright cart-pole, constructs a twelve-coordinate tangent error for the Skydio X2, and compares two rotor-effort weights on identical nonlinear releases. The notebook defines its own cart model, linearization, tangent error, Riccati solve, and rollout.

Allow about two hours.

## Run

```bash
uv sync --locked --extra p04
uv run --locked --extra p04 jupyter lab practices/p04-lqr/hover.ipynb
uv run --locked --extra p04 python scripts/run_practices.py --practice p04
```

With conda, use `python scripts/setup_conda.py p04` and open the notebook with `python -m jupyterlab`.

## Optional Go2 stance exercise

`run.py` asks you to complete the sampled transition matrices and discrete LQR gain for Go2 balancing on its front feet:

```bash
uv run --locked --extra p04 python practices/p04-lqr/run.py
uv run --locked --extra p04 python practices/p04-lqr/run.py --headless --output outputs/p04-lqr/lqr
```

Use `mjpython` for the desktop viewer on macOS. Keep the trim contact assumptions and four push trials explicit in the report.

## Submit

Include the controller card, sampled closed-loop poles, requested/applied actuator commands, tracking and saturation comparisons, exact commands, and one failure case. TH1 starts from this notebook's twelve-state X2 plant and four rotor limits.
