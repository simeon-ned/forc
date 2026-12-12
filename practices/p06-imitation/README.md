# P06 · Behavior cloning and DAgger

`imitation.ipynb` builds the expert and double-integrator plant, splits complete episodes, fits behavior cloning, evaluates closed-loop distribution shift, aggregates expert labels at student-visited states, compares matched label budgets, and demonstrates missing-velocity ambiguity.

All algorithms run directly in the notebook with NumPy. Allow about two hours.

## Run

```bash
uv sync --locked --extra p06
uv run --locked --extra p06 jupyter lab practices/p06-imitation/imitation.ipynb
uv run --locked --extra p06 python scripts/run_practices.py --practice p06
```

With conda, use `python scripts/setup_conda.py p06` and open the notebook with `python -m jupyterlab`.

## Submit

Before each aggregation run, predict whether rollout cost rises or falls. Repeat with three training seeds and one regularization change. Report expert queries, held-out action error, independent rollout cost, and every worsening round. Keep evaluation initial states paired and separate from training.

Include the controller card, exact commands, dataset splits, labeled figures, and one failure interpretation. The weekly rubric awards 40% for correctness and checks, 30% for controlled comparison, 20% for interpretation, and 10% for reproducibility.
