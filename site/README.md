# FORC site

Eleventy documentation site for **Fundamentals of Robot Control**.

```bash
make setup    # from the repository root; installs local Node.js too
make dev      # http://localhost:8080/
```

For direct site-only work, use `npm ci` and `COURSE_PATH_PREFIX= npm run dev` inside `site/`. `npm run build` writes `_site/` with the production `/forc` prefix.

Local lecture: http://localhost:8080/notes/01-modeling/

Local slides: http://localhost:8080/lectures/01-modeling/

Published URL: https://simeon-ned.github.io/forc/

- Title page: `content/index.njk` (`/`)
- Layout / CSS: `src/`
- Cite: `content/cite.md`

## Interactive Go2 experiment

The normal build and development commands also bundle the browser lab. Install
from the lockfile with `npm ci` (inside `site/`). No separate frontend dev server
or Python service is needed.

- Modeling: http://localhost:8080/experiments/go2/?lesson=models
- Joint feedback: http://localhost:8080/experiments/go2/?lesson=control
- Both are embedded in their corresponding lectures, with full-page links.

The browser runs the official `@mujoco/mujoco@4.0.0` single-threaded WASM engine
inside a dedicated Web Worker. This does not require cross-origin isolation.
Three.js renders the compiled mesh vertices and geom poses; uPlot displays
selected signals. The normal `/forc/` deployment prefix is supported. The Python
practices use the matching 4.0.0 Python API and native CPU batching.

### Model assets

`experiments/go2/model.json` pins the Menagerie revision, complete file list,
byte sizes, and SHA-256 checksums. The site build compresses the engine to 2.8 MB and emits both the engine and the Go2 archive in content-versioned 256 KiB parts. The viewer downloads up to six parts at a time and reports progress. It reconstructs the engine in memory, checks each Go2 file, and mounts the model in the WASM filesystem. CacheStorage can retain the verified archive for the next lesson.

To update the robot, replace the archive with the pinned model files and LICENSE, update the manifest checksums and sizes, and rerun both test suites. The Go2 license is
retained in `experiments/go2/NOTICE.txt`. The rendered page links to the pinned
source and license.

### Simulation and observation contract

- Fixed timestep: 0.002 s, implicitfast integrator, controller evaluated each step.
- 10 physics steps per worker publication (50 Hz at real time).
- Requested PD torques are clipped to the original motor limits. Gains apply to
  all twelve joints; the target offset affects only the selected control joint.
- Selecting a **plot** joint does not change the controller.
- Every CSV row is sampled after `mj_forward`, before integration, so states,
  applied torque and contact forces describe the same instant.
- Contact telemetry is the sum of contact-frame normal-force magnitudes, not a
  world-frame resultant or a per-foot force estimate.
- The 30 N disturbance acts in world +y at the base COM for exactly 50 steps.
- Reset restores the keyframe, applies the chosen base-height offset, clears
  keyframe control values and pending pushes, and clears the current recording.
  Run A remains available until explicitly cleared.
- Raw samples cover the most recent 15 simulation seconds. Charts update at most
  20 Hz and reduce display points while preserving local extrema. CSV retains
  every recorded sample; empty reference cells mean no reference in passive mode.
- Settings export includes version, model revision, reset configuration and
  timestamped settings/push events. Run A metadata is included when present;
  download its CSV before replacing the current run if its raw samples are needed.
- A slow browser reduces wall-clock playback speed; it does not increase the
  physics timestep. Hidden pages pause and need an explicit Play to resume.
- No arbitrary student code is evaluated. This first lab provides supplied
  controllers and parameter tuning. Joint PD is not a balance controller.

### Development and checks

```bash
npm run build
npm run check
npm run test:lab       # Real Go2 physics in the shipped WASM engine
npx playwright install chromium
npm run test:browser   # Starts the local site if it is not already running
```

To use an installed Chrome, set `CHROME_EXECUTABLE=/path/to/google-chrome` when
running `npm run test:browser`. The numerical suite downloads and checksum-checks
the pinned assets on first use and caches them under the system temporary
directory. The browser suite exercises real model loading, plots, controls,
exports, cache reuse, lecture embeds, and narrow viewports. It needs network
access for its first asset load. Neither test changes the Python environment.

Implementation boundaries:

- `experiments/go2/engine.mjs`: simulation, controller, sampling and reset contract.
- `experiments/go2/worker.mjs`: browser scheduling and message protocol.
- `experiments/go2/assets.mjs`: verified downloads and compiled mesh extraction.
- `experiments/go2/renderer.mjs`: mesh/primitive rendering and camera controls.
- `experiments/go2/plots.mjs`: chart data and display downsampling.
- `experiments/go2/main.mjs`: controls, bounded recording, comparison and exports.
- `content/go2-experiment.njk`: accessible page layout.
- `lib/experiments.cjs`: build hook; `.lab-build/` is generated and ignored.

The renderer intentionally uses simple materials, not MuJoCo's full Filament
appearance. Physics uses the original collision geometry. To add another robot,
review its asset manifest, supported geometry, joint transmissions, keyframe,
force limits, and observation mappings rather than assuming `qpos[:nu]` matches
actuated joints.

## Course control experiments

Open `/experiments/control/` and select hover, cart-pole, G1 flip, Go2 joystick, or G1 balance. The task query parameter opens a preset directly. Add `embed=1` for the reading view. Hover, cart-pole and Go2 step MuJoCo WASM. The G1 flip shows a closed-loop replay, reference motion and the solver's prediction window. The G1 push comparison plays the measured fixed-support and stepping-policy rollouts.

The flight and swing-up presets can be regenerated with `OPENBLAS_NUM_THREADS=1 uv run --locked --extra all python scripts/export_control_presets.py`. The robot assets and checkpoint provenance are described in [legged practices](../practices/legged/README.md). The course's figures can be regenerated with `OPENBLAS_NUM_THREADS=1 uv run --locked --extra all python scripts/teaching_figures.py`.
