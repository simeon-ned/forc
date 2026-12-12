"""Verify the shared practice environment in a clean temporary installation."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    uv = shutil.which("uv")
    if uv is None:
        raise SystemExit("Install uv before running the environment check.")
    with tempfile.TemporaryDirectory(prefix="forc-practices-") as directory:
        directory = Path(directory)
        env = os.environ.copy()
        env.pop("VIRTUAL_ENV", None)
        env.pop("CONDA_PREFIX", None)
        env["UV_PROJECT_ENVIRONMENT"] = str(directory / "venv")
        python = directory / "venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
        commands = [
            [uv, "sync", "--locked", "--no-default-groups", "--extra", "all"],
            [uv, "pip", "check", "--python", str(python)],
            [str(python), "-c",
             "import mujoco, mujoco_menagerie, scipy, torch, mediapy, matplotlib, "
             "ipykernel, jupyterlab; from mujoco.batch import Batch; "
             "assert mujoco.__version__.startswith('4.')"],
            [str(python), str(ROOT / "scripts/run_practices.py"), "--practice", "p06"],
        ]
        for command in commands:
            result = subprocess.run(command, cwd=ROOT, env=env, text=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            if result.returncode:
                print(result.stdout)
                raise SystemExit(result.returncode)
        print("PASS: clean shared install, MuJoCo 4 native batch, dependencies, tutorial execution")


if __name__ == "__main__":
    main()
