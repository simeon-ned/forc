## Aim

Build the same local stabilization pipeline for the cart-pole and Menagerie Skydio X2. The X2 trim, rotor sites and 0–13 N thrust bounds come from its MJCF.

**Time:** about 120 minutes. Start with the linked lectures and the course notation contract. The reference program is complete and runnable; your work is to explain it, modify it, and test the results.

## Run from this repository

Run from the repository root. See the [shared setup guide](../README.md) for uv, conda, rendering, and installing all practices.

~~~bash
uv sync --locked --extra p04
uv run --locked --extra p04 python practices/p04-lqr/run.py
~~~

For the notebook, start JupyterLab with the plotting and simulation dependencies from the repository root.

~~~bash
uv run --locked --extra p04 --extra notebooks jupyter lab practices/p04-lqr/hover.ipynb
~~~

With the course conda environment activated:

~~~bash
python scripts/setup_conda.py p04
python practices/p04-lqr/run.py
~~~

The program writes configuration, MuJoCo version, and metrics to outputs/p04-lqr/metrics.json. Experiments with a time history also write trajectory.csv. These are generated results and are not source material.

Use a separate configuration and output directory for each variation:

~~~bash
uv run --locked --extra p04 python practices/p04-lqr/run.py --config practices/p04-lqr/config.yml --output outputs/p04-lqr/baseline
~~~

Keep the original configuration as the baseline. Record all changes in your report; avoid changing several physical and numerical parameters at once.

## Tasks

1. Verify the nominal cart-pole and quadrotor states are equilibria before differentiating.
2. Inspect A and B dimensions and compute the closed-loop eigenvalues.
3. Run small-error nonlinear rollouts with actuator clipping and report initial/final tangent error.
4. Increase the initial pole angle or vehicle tilt. Identify where the local controller fails.

## Expected checks

The full vehicle uses a 12-dimensional tangent error, 13 stored qpos-plus-qvel entries, and four thrust inputs. The closed-loop spectral radius should be below one near the tested equilibrium.

## Submission

Submit your YAML configuration, a short explanation of the equations and assumptions, labeled plots or numerical comparisons with units, and a paragraph explaining a failure or limitation. Include the exact run command. The weekly practice rubric awards 40% for correctness and checks, 30% for the controlled comparison, 20% for interpretation, and 10% for reproducibility.

## Extension

Implement finite-horizon time-varying LQR around a feasible reference. Compare with the fixed hover gain using paired disturbances.

## Reading

[@mit-lqr] · [@cmu-index] · [@mujoco-api]

## Six-degree-of-freedom hover and actuator limits

[Open the practice notebook](hover.ipynb). Start from a coupled translation and rotation, vary the target heading, and verify a column of the tangent-space Jacobian.

[Open the hover browser experiment](https://simeon-ned.github.io/forc/experiments/control/?task=hover).


## Compare three equilibria

Begin with the [upright cart-pole](https://simeon-ned.github.io/forc/experiments/control/?task=upright). Predict the first force from the four signed state errors and the gain given in lecture 5. Follow the pole angle and cart displacement separately. In the hover notebook, identify which part of that feedback calculation changes when the configuration contains a quaternion.

Finish with [G1 single-leg balance](https://simeon-ned.github.io/forc/experiments/control/?task=stance). Compare the center-of-mass excursion after the standard 15 N pulse with the excursion after a pulse of your choice. Record the minimum clearance of the raised foot. Explain why the gain was computed with the left foot already loaded.
