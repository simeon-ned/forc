# Practice setup

The practices are **tutorial-first**: each notebook states the theory, defines its own models and algorithms, runs numerical checks, and finishes with controlled experiments. The code uses MuJoCo 4 and NumPy/SciPy directly. There are no `forc` imports or hidden practice libraries.

The shortest setup is `make setup`. Run `make practices` for all tutorials, `make p05` for one practice, or `make dev` for the course website. The targets require `make`, `python3`, and uv; Node.js is installed locally during setup.

Run commands from the repository root with Python 3.12. Choose uv or conda; both use the committed `uv.lock`.

## uv

Install everything:

```bash
uv sync --locked --extra all
uv run --locked --extra all python scripts/run_practices.py
```

Or install one practice:

```bash
uv sync --locked --extra p05
uv run --locked --extra p05 python scripts/run_practices.py --practice p05
uv run --locked --extra p05 jupyter lab practices/p05-predictive-control/predictive.ipynb
```

Keep the same `--extra` on `uv run`, because uv synchronizes the environment when running commands. Combine profiles when needed, or use `--extra all` throughout.

All `p01` through `p08` aliases select the same complete tutorial environment: MuJoCo 4, Menagerie, NumPy, SciPy, Matplotlib, Mediapy, Jupyter, and PyTorch. This keeps kernels, rendering behavior, and numerical results consistent across practices. Use `--extra all` for the same environment.

The editable `forc` package remains available for lecture figures and website exporters. Practice algorithms are defined in their notebooks; only visualization utilities are shared through `practices/viz.py`. GPU libraries are not required by the classroom runs.

## Conda

```bash
conda env create --file environment.yml
conda activate forc
python scripts/setup_conda.py all
python scripts/run_practices.py
```

For one practice, use `python scripts/setup_conda.py p05`, then run the notebook or checker with `python`. The helper installs locked Python packages into the active conda environment. Plain `uv run` selects the separate uv environment instead.

Select the `forc` conda interpreter in your editor. Register a kernel only when using a Jupyter server outside that environment.

## Tutorials and headless checks

Open the primary notebook for interactive work:

| Practice | Tutorial |
|---|---|
| P01 | `p01-simulation/tutorial.ipynb` |
| P02 | `p02-control-basics/tutorial.ipynb` |
| P03 | `p03-manipulator/torque_control.ipynb` |
| P04 | `p04-lqr/hover.ipynb` |
| P05 | `p05-predictive-control/g1_flip.ipynb` |
| P06 | `p06-imitation/imitation.ipynb` |
| P07 | `p07-reinforcement-learning/learning.ipynb` |
| P08 | `p08-project/project.ipynb` |

The shared runner executes the actual notebook cells and disables visualization in parameterized tutorials:

```bash
python scripts/run_practices.py --practice p02
```

Numerical checks do not need a display or GPU. P02's optional videos need OpenGL and FFmpeg. On headless Linux select `MUJOCO_GL=egl` or `MUJOCO_GL=osmesa` before starting the kernel. Clear notebook outputs before committing; generated plots, videos, and reports are not source material.

## Robot assets

Menagerie downloads XML and meshes on first use and caches them outside the repository. Prefetch all course robots before offline work:

```bash
uv run --locked --extra p01 mujoco-menagerie prefetch universal_robots_ur5e unitree_g1 unitree_go2 skydio_x2
```

With conda, run the same `mujoco-menagerie prefetch ...` command directly.

## Optional interactive and reproduction programs

P01 has a small desktop viewer:

```bash
uv run --locked --extra p01 python practices/p01-simulation/run.py unitree_go2
```

On macOS, use `mjpython` for passive viewers. P04 retains its Go2 stance exercise and viewer. P03 retains the Panda moving-cube exercise.

`practices/legged/` contains the longer G1 and Go2 reproductions. Go2 now imports `mujoco.batch.Batch`; the archived `mjbatch` package and its separate MuJoCo 3.14 environment are no longer used. The P07 notebook is the short guided lesson, while `go2_joystick.py` is the 600-iteration training program.

## Reports

Save your own configuration, exact commands, metrics, and figures for each variation. From P02 onward include the controller card. The weekly rubric checks correctness, one controlled comparison, interpretation, and reproducibility; running an unchanged tutorial is only the baseline.
