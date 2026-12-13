# Fundamentals of Robot Control (FORC)

Independent course repository: 12 lecture units, web lecture pages, Reveal.js slides, eight practice briefs, Python reference experiments, and assessments.

## Start

Students: install [uv](https://docs.astral.sh/uv/getting-started/installation/) and follow the [practice setup guide](practices/README.md). In short, `uv sync --extra lab`, then open a notebook.

Instructors (also needs Node.js >= 20):

~~~bash
make setup      # full Python environment (incl. PyTorch, JupyterLab) and website packages
make check      # tests, all practices headless, site build, link and lab checks
make dev        # http://localhost:8080/
~~~

Run `make help` for the other targets.

## Current material

- [modules/](modules/): module metadata and shared web/presentation sources.
- [practices/](practices/): current labs use p01- through p08- directory names, each with YAML metadata and a theory-first runnable notebook. All aliases share one MuJoCo 4/Jupyter/plotting/rendering/PyTorch environment; only visualization utilities are shared in `practices/viz.py`. Draft MPPI and SysID tutorials live under `practices/drafts/`; G1 backflip iLQR is the core P05 tutorial.
- [src/forc/](src/forc/): local Python models, numerical utilities, and reference experiments.
- [assessments/](assessments/): two take-homes and the project, with rubrics.
- [course.yml](course.yml), [references](references/references.yml), and [CITATION.cff](CITATION.cff): metadata and attribution.
- [site/](site/): independent static-site build. The modeling course is not a dependency.

## Build and verify

~~~bash
npm --prefix site run build
npm --prefix site run check
~~~

Production uses `/forc/` by default, so the public title page is https://simeon-ned.github.io/forc/. `COURSE_PATH_PREFIX` selects another hosting subpath. Every push to `main` or `master` builds, validates, and publishes only `site/_site` through GitHub Pages; the workflow can also be started manually.

## Earlier material

Historical notes, notebooks and the old `hw/` templates are preserved at git tag `archive-2025`. Current teaching content is authored in `modules/` and rendered by Eleventy. The [syllabus](site/content/syllabus.md) is the current 12-lecture schedule.

This is a teaching draft with original explanations and links to the requested CMU/MIT sources. It is not a video transcript or a peer-reviewed release. New material retains the repository's [Apache-2.0 license](LICENSE); linked external material retains its own licensing.

## Seven-week teaching sequence

Week 3 moves from LQR at an equilibrium to tracking and optimizing a cart-pole swing-up. Week 4 turns a finite-horizon plan into an MPC controller and introduces MPPI. Weeks 5–6 cover BC, DAgger, and the reinforcement-learning backup. Week 7 is the architecture lecture, a project clinic, and the project exam. See the [calendar](site/content/syllabus.md), [guided self-study](site/content/self-study.md), and [legged practice instructions](practices/legged/README.md).

With the local site running, open [Control experiments](http://localhost:8080/experiments/control/) for quadrotor hover, cart-pole swing-up, live Go2 joystick inference and G1 tracking/recovery replays. Practice notebooks use the same model parameters and exported policy. Publishable lecture content is in notes.md; marked excerpts also generate the slide deck linked at the top of each lecture.
