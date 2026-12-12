"""Run this practice from the repository root.

The comparison is withheld until config.yml sets label_budget to a positive
integer. Predict whether rollout cost rises or falls before that run.
The reference experiment itself is forc.labs.imitation; the tests call it directly.
"""
import sys
from pathlib import Path

import yaml

PRACTICE = Path(__file__).resolve().parent


def load_config(argv):
    path = PRACTICE / "config.yml"
    if "--config" in argv:
        path = Path(argv[argv.index("--config") + 1])
    with path.open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("Configuration must be a YAML mapping.")
    return config


def budget_ready(config):
    budget = config.get("label_budget")
    return isinstance(budget, int) and not isinstance(budget, bool) and budget > 0


def main():
    config = load_config(sys.argv[1:])
    if not budget_ready(config):
        print("Set label_budget in the configuration to a positive integer.")
        print("Before that run, write whether rollout cost rises or falls as the expert-label count grows.")
        print("Expert queries are printed against rollout cost only after the field is set.")
        raise SystemExit(0)
    from forc.labs import imitation
    from forc.numerics import run_cli

    run_cli(imitation, PRACTICE)


if __name__ == "__main__":
    main()
