# Teaching edition 0.2.0

This independent repository contains 12 original lecture units, eight practice briefs, executable reference experiments, and assessments. Current content lives in modules/, practices/p*/, src/forc/, and site/. Earlier material is preserved at git tag `archive-2025` and may use older conventions.

## Suggested teaching rhythm

For each 90-minute lecture: 10 minutes of prerequisite recall and the opening question, 25 minutes of derivation using the notes, 15 minutes of the worked example, 20 minutes of the linked live experiment, 15 minutes for the exercise and discussion, and 5 minutes to summarize assumptions and assign reading. The slide decks are teaching aids; the companion notes contain the detailed derivations and answer checks.

Each weekly practice reserves about two hours. Students first reproduce the working baseline, then change one parameter or assumption and explain the result. Reference implementations are public formative material. The take-homes require additional experiments and analysis, so merely rerunning the reference program is not a complete submission.

## Lecture 01 before practice 01

Start with [the modeling chapter](modules/01-modeling/notes.md) in reading or presentation mode. They preserve the legacy `01_modeling` progression and its eight original figures. Suggested allocation for 90 minutes:

- **0–15 min:** robotic system, dynamical systems, and mathematical models (sections 1–3).
- **15–35 min:** ODEs, state space, linear systems, and the mass–spring–damper (4–6).
- **35–55 min:** nonlinear systems, pendulum, and variable-mass lander (7).
- **55–80 min:** generalized mechanics; floating body, satellite, and cart-pole (8).
- **80–90 min:** questions, then assign sections 9–12 before practice 01.

Sections 9–12 are the reading before the lab, not the last half hour of class. Use the detailed Jacobian and energy checks in that reading if the class needs more time on state construction. The analytical examples introduce modeling choices; executable practice uses Menagerie's UR5e, G1, and Go2. Figure captions translate the archived symbols, while the text gives corrected equations. The archive and copied PNGs remain unchanged.

Feedback is lecture 02, linked to practice 02. The course home page, sidebar, slide decks, and citation index derive their order from the module metadata.

## Reuse contract

Keep stable module IDs and URLs between offerings. Change schedule metadata rather than duplicating all notes for a new year. Each course owns its code and content; there is no sibling-repository import or runtime dependency. A future template should copy this structure and tests, not force shared teaching content.

## Before an assessed offering

Review mathematical claims, select optional extensions appropriate to prerequisites, confirm grading weights and calendar, run the numerical suite, and review source rights. Mark teaching-draft until instructor review is complete. A lockfile and CITATION.cff make a release reproducible and citable, but do not imply peer review or an assigned DOI.

## Validation commands

~~~bash
make setup
make check
~~~

`make check` covers the Python tests, every practice notebook run headless, the site build, link checks and the WASM lab tests. The Playwright browser suite (`npm --prefix site run test:browser`) runs in CI.

## Release checklist

This edition is a teaching draft, not a published or peer-reviewed course release.

- Review the lecture notes, worked examples, slide decks and assessment rubrics. Confirm dates, grading weights, prerequisites and optional topics.
- Run `make setup` and `make check`. Check both the root-hosted preview (`make dev`) and the production `/forc/` prefix (`make build`).
- Verify external links and source licenses. Playlist links are companion material; transcripts have not been reviewed or copied.
- Keep generated datasets, environments, notebook outputs and temporary files out of commits.
- Tag the release and update the version in `course.yml`, `pyproject.toml` and `CITATION.cff` together. `CITATION.cff` has no DOI or release date yet.
- Pushing to `main`/`master` publishes `site/_site` to GitHub Pages only after the Python and site checks pass.

## Tutorial-first practices

P01–P08 share one base environment (MuJoCo 4, SciPy, plotting, rendering); P07 adds PyTorch through the `rl` extra. Each primary notebook derives its method, defines the model and algorithm in visible code cells, runs numerical checks, and proposes controlled experiments. Only rendering and plotting utilities are shared in `practices/viz.py`; practice algorithms do not import `forc` or other hidden implementations. `scripts/run_practices.py` executes the notebook cells with shared rendering disabled. Keep committed outputs empty.

G1 backflip iLQR is the core P05 tutorial. Draft MPPI and SysID tutorials live under `practices/drafts/`. Run them together with the core notebooks using `scripts/run_practices.py --drafts`. Their metadata marks them as drafts, and each notebook lists the work needed before becoming an assessed practice.

## Control-basics practice

Practice 02 bridges simulation and manipulator control. Its self-contained `tutorial.ipynb` is the single lesson source: the website renders its Markdown/code cells and embedded diagrams directly. Model definitions and all helper functions appear in the notebook; plots and inline MuJoCo videos are generated only when it runs. Keep committed outputs empty. The shared `scripts/run_practices.py --practice p02` checker executes the actual notebook cells with `VISUALIZE = False`, and the physics tests use those same definitions. Sections 1–5 form the core; nonlinear systems and cart-pole form a guided follow-up.

## Seven-week teaching edition

Follow the site syllabus for the current lecture order. End L05 at the upright cart-pole. Start L06 by moving the linearization along a feasible swing, then use iLQR and collocation to construct that swing. Compare the planned and replayed terminal angles. Open L07 by pausing the same swing after a push and asking which inputs the controller can still change. Use the G1 planning windows to discuss commitment time before introducing MPPI in L08. Weeks 5–6 cover BC, DAgger, and the reinforcement-learning backup. Week 7 is the architecture lecture, a project clinic, and the project exam. Book a guest in week 7 only after a name and topic exist. Select the core P02 cells before the P03 arm practice.

Edit the lecture in notes.md. Sections enclosed in `<!-- present -->` and `<!-- end present -->` appear in both the reading view and Reveal. The section link jumps to its slide. Update the shared block to change both versions. Teach the method before opening the application. Derivations in the reading view can be expanded during discussion. A visible simulation starts automatically. Press Space to hold a frame, drag normally to orbit, or hold Ctrl and right-drag to apply a force. G1 starts with a recording. A Ctrl-drag seeds a live MuJoCo run at the displayed state and replays the saved actuator commands, which lets the class isolate the effect of the additional force.

## Teaching with the worked figures

In the lecture page, **Discuss** gives a question and an answer to use when interpreting a figure. In presentation mode the same text appears in Reveal's speaker view (press **S**). Give students a moment to predict the sign, timing, or failure before explaining the trace. For example, pause L05 when pitch first passes through zero. In L06, ask whether an accurate collocation solution will stay inside the rail during open-loop replay.

The per-lecture reading questions are on the [source map](site/content/sources.md). To regenerate the analytical plots and figures from saved experiments, use `python scripts/lecture_case_figures.py` in the course environment. The three-robot and G1 flip renders use the P01 environment and its cached assets with `MUJOCO_GL=egl python scripts/lecture_robot_plate.py`.

The robot scenes share a blue adaptation of mjbatch’s studio in `src/forc/studio.xml`. Prefetch the four Menagerie packages listed in the setup guide before an offline class. Run `python scripts/export_robot_meshes.py` to regenerate the browser meshes. The existing preset and legged exporters regenerate dynamics, trajectories and policy data separately.
