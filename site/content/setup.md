---
layout: course.njk
title: Setup and reproducible workflow
permalink: /setup/
---

## Python with uv

Run from the repository root with Python 3.12 (`.python-version`). Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then choose all eight current practices:

~~~bash
uv sync --locked --extra all
uv run --locked --extra all python scripts/run_practices.py
uv run --locked --extra all jupyter lab practices/p01-simulation/tutorial.ipynb
~~~

For only one practice, use its short ID on both commands:

~~~bash
uv sync --locked --extra p05
uv run --locked --extra p05 python practices/p05-predictive-control/run.py
uv run --locked --extra p05 --extra notebooks jupyter lab practices/p05-predictive-control/swingup.ipynb
~~~

Profiles `p01` through `p08` install only their required features. Combine multiple `--extra` flags to keep several selected. The p01 and p03 profiles include their notebooks and Menagerie; p02 adds SciPy for control basics; p05 and p06 do not require MuJoCo. Practice 7's Go2 batch uses a separate environment, because mjbatch pins MuJoCo 3.14 and this course pins 3.13. uv manages `.venv`; select it in your editor. Keep the profile on `uv run`, which also synchronizes dependencies.

## Python with conda

~~~bash
conda env create --file environment.yml
conda activate forc
python scripts/setup_conda.py all
python scripts/run_practices.py
python -m jupyterlab practices/p01-simulation/tutorial.ipynb
~~~

Replace `all` with a practice ID to select a smaller install. Conda supplies Python, uv, and FFmpeg. The helper installs Python dependencies from the same `uv.lock` into the active conda environment without pruning conda's packages. Use `python` inside that environment rather than `uv run`.

The repository's `practices/README.md` covers editor kernels, offline Menagerie caching, and environment maintenance. The root `.devcontainer` provides the all-practices environment with FFmpeg and software OpenGL.

## Rendering and verification

The automated reference checks are headless CPU experiments. P01’s `run.py` is an interactive desktop viewer; `check.py` provides its finite headless checks. Run `uv run --locked --extra p01 python practices/p01-simulation/run.py` to open the viewer (use `mjpython` on macOS), and stop it with Ctrl+C or by closing the window. Notebook robot renders use OpenGL in P01–P05 and P07. P01–P03 also use FFmpeg for video; install FFmpeg with your OS package manager when using uv. Conda and the devcontainer include it. On headless Linux the rendering notebooks select EGL automatically. For software rendering with Mesa installed, set `MUJOCO_GL=osmesa` before starting the kernel. Menagerie downloads UR5e, G1, Go2, and Skydio X2 on first use and caches them locally.

~~~bash
uv run --locked --extra p01 mujoco-menagerie prefetch universal_robots_ur5e unitree_g1 unitree_go2 skydio_x2
uv run --locked --extra all --group dev pytest
uv run --locked --extra all python scripts/check_practice_envs.py
~~~

`pyproject.toml` defines profiles and `uv.lock` pins Python packages. Update the lock only when changing dependencies intentionally. Reference programs save metrics and traces under `outputs/`. Practice 02 keeps its parameters, calculations, and inline results in one notebook. Clear its saved outputs before committing. For programs with YAML configurations, keep each comparison's configuration and output directory separate. Optional `mjx` and `comparison` extras are available for extensions; they are not part of `all`.

## Notes and slides

The site uses Eleventy, with Reveal.js and KaTeX served locally from the built site.

~~~bash
npm --prefix site ci
npm --prefix site run build
npm --prefix site run check
COURSE_PATH_PREFIX= npm --prefix site run dev
~~~

Local development uses port 8080. Production defaults to /forc/. Set COURSE_PATH_PREFIX to an empty string for root hosting, or to the actual deployment subpath. The generated static site is site/_site/.

## Reading lectures online

Use [Start lecture 01]({{ '/notes/01-modeling/' | url }}) to read the modeling lecture in the browser. Each lecture page includes section navigation, typeset equations, figures, references, and links to its slides and practice.

The [slide deck]({{ '/lectures/01-modeling/' | url }}) is also a web page. Use the arrow keys to navigate and open the lecture page for the full explanation. No Markdown reader is needed.

## Editing and release

Changing notes, notebooks, slides, or YAML rebuilds the local site. Restart the server after changing the hosting path prefix. Run tests and the site link check before release. This edition is a teaching draft; publication requires instructor review and an explicit deployment step. No DOI has been assigned.

See [the course]({{ '/' | url }}), [notation]({{ '/notation/' | url }}), and [source map]({{ '/sources/' | url }}).

## Legged planning and learning

The `all` environment runs every student notebook, including the Go2 checkpoint and saved G1 replay. For an individual notebook, use the launch command on its practice page. The P05, P06 and P07 minimal profiles above support their lightweight reference programs. For the optional batched solve, joystick retraining and G1 policy comparison, follow the [separate robot environment instructions]({{ '/legged-setup/' | url }}).
