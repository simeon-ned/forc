"""Run this practice from the repository root.

The cart-pole and quadrotor traces always run. The project section counts
only after question, baseline, change, and failure_case are filled in.
"""
from pathlib import Path

import yaml

PRACTICE = Path(__file__).resolve().parent
PROJECT_FIELDS = ("question", "baseline", "change", "failure_case")


def load_config(argv):
    path = PRACTICE / "config.yml"
    if "--config" in argv:
        path = Path(argv[argv.index("--config") + 1])
    with path.open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("Configuration must be a YAML mapping.")
    return config


def missing_project_fields(config):
    missing = []
    for key in PROJECT_FIELDS:
        value = config.get(key)
        if not isinstance(value, str) or not value.strip():
            missing.append(key)
    return missing


def main():
    import sys

    from forc.labs import lqr
    from forc.numerics import run_cli

    config = load_config(sys.argv[1:])
    run_cli(lqr, PRACTICE)
    missing = missing_project_fields(config)
    if missing:
        print("Reference traces are above.")
        print("Fill " + ", ".join(missing) + " in the configuration before this run counts as the project section.")
        raise SystemExit(0)


if __name__ == "__main__":
    main()
