# Draft practices

These notebooks are development material, not additional assessed practices in the seven-week syllabus. They use the same environment and shared visualization as P01–P08.

- `mppi/mppi.ipynb`: receding-horizon exponential-weighted sampling with native `Batch.rollout`, based on the upstream predictive-sampling example.
- `sysid/sysid.ipynb`: multisine excitation, a hand-derived inertial/damping regressor, least-squares fitting, and held-out validation, based on the upstream Rizon identification workflow.

Run all draft notebooks after the core practices:

```bash
uv run --locked --extra all python scripts/run_practices.py --drafts
```

Or open one directly:

```bash
uv run --locked --extra all jupyter lab practices/drafts/mppi/mppi.ipynb
```

Each notebook lists the simplifications and development work required before it becomes an assignable practice. Algorithms remain in the notebook; `practices/viz.py` supplies only plotting and rendering utilities.
