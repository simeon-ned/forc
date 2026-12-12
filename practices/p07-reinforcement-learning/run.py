"""Run this practice from the repository root.

The time-limit mask has to be filled before any robot steps. The Go2 batch
itself needs the isolated mjbatch environment from the practice README.
MuJoCo 3.14, which mjbatch pins, is not the course 3.13 environment.
"""
import sys
from pathlib import Path

import yaml

PRACTICE = Path(__file__).resolve().parent
sys.path.insert(0, str(PRACTICE))

from ppo import bootstrap_ready  # noqa: E402


def load_config(argv):
    path = PRACTICE / "config.yml"
    if "--config" in argv:
        path = Path(argv[argv.index("--config") + 1])
    with path.open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("Configuration must be a YAML mapping.")
    return config


def main():
    if not bootstrap_ready():
        print("Fill bootstrap_mask in ppo.py before the batch run.")
        print("A fall is terminal. A time limit is not. Bootstrap only the time limit.")
        raise SystemExit(0)
    try:
        import mjbatch  # noqa: F401
    except ImportError:
        print("The time-limit mask is ready.")
        print("The Go2 batch uses mjbatch and MuJoCo 3.14. Run it from the isolated environment in the practice README.")
        raise SystemExit(0)
    from locomotion import session

    session(load_config(sys.argv[1:]))


if __name__ == "__main__":
    main()
