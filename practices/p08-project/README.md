# P08 · Reproducible control project

`project.ipynb` turns a controller demonstration into a defensible comparison. It defines the experimental contract, analyzes paired G1 push-recovery traces on a common interval, preserves failure information, and shows how to choose an ablation that answers the stated question.

Allow about two hours for the project clinic.

## Run

```bash
uv sync --locked --extra p08
uv run --locked --extra p08 jupyter lab practices/p08-project/project.ipynb
uv run --locked --extra p08 python scripts/run_practices.py --practice p08
```

With conda, use `python scripts/setup_conda.py p08` and open the notebook with `python -m jupyterlab`.

## Project milestones

1. **Week 4:** one-page proposal with task, baseline, one change, and success number.
2. **Week 5:** one reproducible baseline command with units, frames, and rates.
3. **Week 6:** paired trials, one ablation, and one failure.
4. **Week 7:** code, environment lock, YAML configuration, metrics, figures, short demonstration, and defense.

The supplied G1 traces are an example baseline. Your assessed contribution must answer a new question with reproducible evidence. Include all tested seeds, failed episodes, the controller card, and a discussion of simulation fidelity and hardware evidence.
