# Practice setup

Each practice is a single notebook. It explains the theory, defines its own models and algorithms in visible code cells, runs numerical checks and ends with controlled experiments. Only plotting and rendering helpers are shared, in `practices/viz.py`.

## Install

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then run this from the repository root:

```bash
uv sync --extra lab              # MuJoCo 4, NumPy, SciPy, Matplotlib, Jupyter (~300 MB)
source .venv/bin/activate        # Windows: .venv\Scripts\activate
jupyter lab practices/p01-simulation/tutorial.ipynb
```

- **VS Code:** plain `uv sync` is enough. Select `.venv` as the notebook kernel.
- **P07 (reinforcement learning)** also needs PyTorch. Use `uv sync --extra rl --extra lab`. On Linux this installs the CPU-only wheel.
- **No local Python?** Use the devcontainer in `.devcontainer/` (VS Code → "Reopen in Container").

Once the environment is activated, run `python` and `jupyter` directly. If you use `uv run` instead, pass the same `--extra` flags as `uv sync`: uv re-syncs the environment and would otherwise remove PyTorch or JupyterLab.

## Practices

| Practice | Notebook |
|---|---|
| P01 | `p01-simulation/tutorial.ipynb` |
| P02 | `p02-control-basics/tutorial.ipynb` |
| P03 | `p03-manipulator/torque_control.ipynb` |
| P04 | `p04-lqr/hover.ipynb` |
| P05 | `p05-predictive-control/g1_flip.ipynb` |
| P06 | `p06-imitation/imitation.ipynb` |
| P07 | `p07-reinforcement-learning/learning.ipynb` |
| P08 | `p08-project/project.ipynb` |

Check a notebook headless, without a display or GPU:

```bash
python scripts/run_practices.py --practice p02
```

## Rendering

Robot images and videos need OpenGL and FFmpeg. Install FFmpeg with your OS package manager; the devcontainer already includes it. On headless Linux, set `MUJOCO_GL=egl` (or `osmesa`) before starting the kernel. On macOS, desktop viewers need `mjpython` instead of `python`.

## Offline use

Menagerie downloads robot models on first use and caches them outside the repository. Before an offline class, prefetch them:

```bash
mujoco-menagerie prefetch universal_robots_ur5e unitree_g1 unitree_go2 skydio_x2 franka_emika_panda
```

## Reports

Save your configuration, exact commands, metrics and figures for each variation. From P02 on, include the controller card. Clear notebook outputs before committing. Running an unchanged tutorial is only the baseline.
