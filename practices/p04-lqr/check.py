"""Run the course reference trials for automated headless practice checks."""
from pathlib import Path
from forc.labs import lqr
from forc.numerics import run_cli

if __name__ == "__main__":
    run_cli(lqr, Path(__file__).resolve().parent)
