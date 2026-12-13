# Fundamentals of Robot Control (FORC)

A seven-week course with 12 lectures, eight practice notebooks, two take-homes and a final project. It covers feedback, optimal and predictive control, imitation learning and reinforcement learning, with MuJoCo experiments. Published at https://simeon-ned.github.io/forc/.

## Start

**Students:** install [uv](https://docs.astral.sh/uv/getting-started/installation/) and follow the [practice setup guide](practices/README.md). In short: run `uv sync --extra lab`, then open a notebook.

**Instructors** (this also needs Node.js 20 or newer):

~~~bash
make setup      # full Python environment (incl. PyTorch, JupyterLab) and website packages
make check      # tests, all practices headless, site build, link and lab checks
make dev        # http://localhost:8080/
~~~

Run `make help` for the other targets. The [teaching guide](TEACHING_GUIDE.md) covers the lecture rhythm, the authoring conventions and the release checklist.

## Layout

| Path | Contents |
|---|---|
| [modules/](modules/) | One folder per lecture: `module.yml` metadata and `notes.md`. Sections marked `<!-- present -->` also become the Reveal.js slides. |
| [practices/](practices/) | `p01`–`p08`: each has a self-contained notebook, `practice.yml` and README. `legged/` holds the longer G1/Go2 programs, and `drafts/` the MPPI and SysID drafts. |
| [assessments/](assessments/) | TH1, TH2 and the final project, with rubrics and weights. |
| [src/forc/](src/forc/) | Models and helpers used by the optional desktop exercises and by the exporters in `scripts/`. |
| [scripts/](scripts/) | Headless practice runner, figure generators and site data exporters. |
| [site/](site/) | Eleventy site with in-browser MuJoCo experiments (see [site/README.md](site/README.md)). |
| [course.yml](course.yml), [references/](references/references.yml), [CITATION.cff](CITATION.cff) | Course metadata and attribution. |

The [syllabus](site/content/syllabus.md) holds the week-by-week schedule. Older notes, notebooks and homework templates are preserved at git tag `archive-2025`.

## Publishing

Every push to `main` or `master` runs the Python and site checks, then publishes `site/_site` to GitHub Pages under `/forc/`. Set `COURSE_PATH_PREFIX` to host under another path.

This is a teaching draft with original explanations and links to CMU/MIT sources. It is not a peer-reviewed release. New material is under the [Apache-2.0 license](LICENSE); linked external material keeps its own license.
