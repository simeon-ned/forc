---
layout: course.njk
title: Setup and reproducible workflow
permalink: /setup/
---

## Make shortcuts

With `make`, `python3`, and uv installed, the complete workflow is:

~~~bash
make setup
make dev
~~~

The setup target installs the shared Python environment, the pinned local Node.js toolchain, and website packages. `make dev` serves [the course](http://localhost:8080/). Other targets are `make practices`, `make p05`, `make drafts`, `make test`, `make build`, and `make check`. Run `make help` for a short list.

The sections below expose the underlying commands for customization and conda users.

## Python with uv

Run from the repository root with Python 3.12. Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then install the complete practice environment:

~~~bash
uv sync --locked --extra all
uv run --locked --extra all python scripts/run_practices.py
uv run --locked --extra all jupyter lab practices/p01-simulation/tutorial.ipynb
~~~

Every alias `p01` through `p08` selects that same environment: **MuJoCo 4**, Menagerie, NumPy, SciPy, Matplotlib, Mediapy, Jupyter, and PyTorch. This keeps rendering, kernels, and numerical dependencies consistent across all tutorials. For example:

~~~bash
uv sync --locked --extra p05
uv run --locked --extra p05 python scripts/run_practices.py --practice p05
uv run --locked --extra p05 jupyter lab practices/p05-predictive-control/predictive.ipynb
~~~

Practice notebooks define their own models and algorithms. Shared plotting and robot visualization live in `practices/viz.py`. Select `.venv` as the editor kernel.

## Python with conda

~~~bash
conda env create --file environment.yml
conda activate forc
python scripts/setup_conda.py all
python scripts/run_practices.py
python -m jupyterlab practices/p01-simulation/tutorial.ipynb
~~~

Conda supplies Python, uv, and FFmpeg. The helper installs Python dependencies from `uv.lock` into the active conda environment. Use `python` inside that environment rather than `uv run`. Practice aliases select the same shared dependencies as uv.

## Rendering and verification

The automated runner executes the actual tutorial cells with robot rendering disabled. In Jupyter, shared helpers render robot images and trajectory videos and Matplotlib displays plots. OpenGL and FFmpeg are needed for those optional visuals. Conda and the devcontainer include FFmpeg; install it with your OS package manager when using uv. On headless Linux, select `MUJOCO_GL=egl` or `MUJOCO_GL=osmesa` before starting a rendering kernel.

P01 also has a desktop viewer:

~~~bash
uv run --locked --extra all python practices/p01-simulation/run.py unitree_go2
~~~

Use `mjpython` on macOS. Menagerie downloads UR5e, G1, Go2, and Skydio X2 on first use and caches them locally:

~~~bash
uv run --locked --extra all mujoco-menagerie prefetch universal_robots_ur5e unitree_g1 unitree_go2 skydio_x2
uv run --locked --extra all --group dev pytest
uv run --locked --extra all python scripts/check_practice_envs.py
uv run --locked --extra all python scripts/run_practices.py --drafts
~~~

The last command runs the core tutorials, including G1 backflip iLQR, plus the draft MPPI and system-identification notebooks. Clear saved notebook outputs before committing. Store your own experiment configurations, metrics, and reports separately for each variation.

## Notes and slides

The site uses Eleventy, with Reveal.js and KaTeX served locally:

~~~bash
npm --prefix site ci
npm --prefix site run build
npm --prefix site run check
COURSE_PATH_PREFIX= npm --prefix site run dev
~~~

Local development uses port 8080. Production defaults to `/forc/`. Set `COURSE_PATH_PREFIX` to an empty string for root hosting or to the deployment subpath.

## Legged planning and learning

The shared environment runs the short P07 Go2 tutorial and the saved G1 replay. Native `mujoco.batch.Batch` replaces the archived `mjbatch` package, including in the longer training and replanning programs. Follow the [legged reproduction instructions]({{ '/legged-setup/' | url }}) for the 600-iteration run and optional policy comparisons.
