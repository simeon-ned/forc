# P01 · Robot models and MuJoCo basics

Build the modeling workflow directly in `tutorial.ipynb`: compile a Menagerie scene, inspect configuration and velocity coordinates, check a Jacobian, account for generalized forces and energy, inspect Go2 contact, compare initial conditions and timesteps, and edit damping with `MjSpec`.

The notebook contains all calculations and uses MuJoCo/Menagerie directly. Allow about two hours.

## Run

```bash
uv sync --locked --extra p01
uv run --locked --extra p01 jupyter lab practices/p01-simulation/tutorial.ipynb
uv run --locked --extra p01 python scripts/run_practices.py --practice p01
```

With conda, use `python scripts/setup_conda.py p01` and `python -m jupyterlab ...`.

For an optional zero-torque desktop viewer:

```bash
uv run --locked --extra p01 python practices/p01-simulation/run.py unitree_go2
```

On macOS, replace `python` with `mjpython`. Choose `universal_robots_ur5e`, `unitree_g1`, or `unitree_go2`.

## Submit

Complete the notebook exercises. Include exact commands, MuJoCo/Menagerie versions, coordinate conventions, numerical checks with units, one controlled timestep or model-parameter comparison, and one limitation. Expected model dimensions are UR5e `(nq,nv,nu)=(6,6,6)`, G1 `(36,35,29)`, and Go2 `(19,18,12)`.

The weekly rubric awards 40% for correctness and checks, 30% for controlled comparison, 20% for interpretation, and 10% for reproducibility.
