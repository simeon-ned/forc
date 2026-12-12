# Fundamentals of Robot Control (FORC)

Independent course repository: 12 lecture units, web lecture pages, Reveal.js slides, eight practice briefs, Python reference experiments, and assessments.

## Start

Requires `make`, `python3`, and [uv](https://docs.astral.sh/uv/getting-started/installation/). The setup also installs the pinned Node.js toolchain locally under `.tools/`.

~~~bash
make setup      # Python, practices, Node.js, and website dependencies
make check      # Tests, tutorials, site build, and link checks
make dev        # http://localhost:8080/
~~~

Use `make practices` for all tutorials, `make p05` for one practice, and `make drafts` to include the MPPI and SysID drafts. Run `make help` to list targets.

Open [lecture 01 in your browser](http://localhost:8080/notes/01-modeling/) or the [course homepage](http://localhost:8080/). See [TEACHING_GUIDE.md](TEACHING_GUIDE.md) for the teaching rhythm and release checklist.

For a single alias such as `--extra p01` (or `p02` through `p08`), use `uv sync --locked --extra p01`. Every practice alias selects the same MuJoCo 4, Jupyter, plotting, rendering, SciPy, and PyTorch environment. The [practice setup guide](practices/README.md) includes conda, the tutorials, shared visualization, and the devcontainer.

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

Historical source notes and notebooks remain under `_legacy/content/`; obsolete Jekyll, Quarto, and standalone lecture-site bundles have been removed. Current teaching content is authored in `modules/` and rendered by Eleventy. The [syllabus](site/content/syllabus.md) is the current 12-lecture schedule.

This is a teaching draft with original explanations and links to the requested CMU/MIT sources. It is not a video transcript or a peer-reviewed release. New material retains the repository's [Apache-2.0 license](LICENSE); linked external material retains its own licensing.

## Seven-week teaching sequence

Week 3 moves from LQR at an equilibrium to tracking and optimizing a cart-pole swing-up. Week 4 turns a finite-horizon plan into an MPC controller and introduces MPPI. Weeks 5–6 cover BC, DAgger, and the reinforcement-learning backup. Week 7 is the architecture lecture, a project clinic, and the project exam. See the [calendar](site/content/syllabus.md), [guided self-study](site/content/self-study.md), and [legged practice instructions](practices/legged/README.md).

With the local site running, open [Control experiments](http://localhost:8080/experiments/control/) for quadrotor hover, cart-pole swing-up, live Go2 joystick inference and G1 tracking/recovery replays. Practice notebooks use the same model parameters and exported policy. Publishable lecture content is in notes.md; marked excerpts also generate the slide deck linked at the top of each lecture.
