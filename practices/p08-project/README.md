## Aim

Start a project from a known working robot baseline, then investigate one bounded question.

**Time:** about 120 minutes. Start with the linked lectures and the course notation contract. The reference program is complete and runnable; your work is to explain it, modify it, and test the results.

## Run from this repository

Run from the repository root. See the [shared setup guide](../README.md) for uv, conda, rendering, and installing all practices.

~~~bash
uv sync --locked --extra p08
uv run --locked --extra p08 python practices/p08-project/run.py
~~~

For the notebook, start JupyterLab with the plotting and simulation dependencies from the repository root.

~~~bash
uv run --locked --extra p08 --extra notebooks jupyter lab practices/p08-project/project.ipynb
~~~

With the course conda environment activated:

~~~bash
python scripts/setup_conda.py p08
python practices/p08-project/run.py
~~~

The program writes configuration, MuJoCo version, and metrics to outputs/p08-project/metrics.json. Experiments with a time history also write trajectory.csv. These are generated results and are not source material.

Use a separate configuration and output directory for each variation:

~~~bash
uv run --locked --extra p08 python practices/p08-project/run.py --config practices/p08-project/config.yml --output outputs/p08-project/baseline
~~~

Keep the original configuration as the baseline. Record all changes in your report; avoid changing several physical and numerical parameters at once.

## Tasks

1. Run this harness to reproduce the cart-pole and quadrotor LQR baseline from Practice 4. The traces run before the project fields are filled.
2. Fill `question`, `baseline`, `change`, and `failure_case` in `config.yml`. The project section does not count while any of them is empty. Define success, actuator limits, and evaluation conditions before modification.
3. Implement one controller change and one ablation. Keep paired test cases.
4. Submit the final project brief's report, commands, configuration, metrics, and a short demonstration.

## Expected checks

The supplied harness is a starting baseline, not a completed project. Your assessed contribution must answer a new question and include failures and limitations.

## Submission

Submit your YAML configuration, a short explanation of the equations and assumptions, labeled plots or numerical comparisons with units, and a paragraph explaining a failure or limitation. Include the exact run command. Paste the [controller card](../../site/content/controller-card.md) into the report. The weekly practice rubric awards 40% for correctness and checks, 30% for the controlled comparison, 20% for interpretation, and 10% for reproducibility. A missing card costs the reproducibility points.

## Extension

Use a contact-rich robot only after a small CPU experiment runs reliably. Simulator success alone does not establish hardware safety.

## Reading

[@mit-underactuated] · [@mit-manipulation]

## A paired push-recovery experiment

[Open the practice notebook](project.ipynb).

[Open the balance browser experiment](https://simeon-ned.github.io/forc/experiments/control/?task=balance).
