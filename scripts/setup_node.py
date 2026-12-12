"""Install the course's pinned Node.js toolchain inside .tools/."""
import argparse
import hashlib
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_VERSION = "v22.24.0"


def target():
    if sys.platform == "darwin":
        system = "darwin"
    elif sys.platform == "linux":
        system = "linux"
    else:
        raise SystemExit("Use Node 22 from https://nodejs.org/ on this platform.")
    machine = platform.machine().lower()
    if machine in ("arm64", "aarch64"):
        architecture = "arm64"
    elif machine in ("x86_64", "amd64"):
        architecture = "x64"
    else:
        raise SystemExit(f"Unsupported Node architecture: {machine}")
    return system, architecture


def active_installation(tools, version):
    link = tools / "node"
    if not link.exists():
        return False
    node = link / "bin" / "node"
    if not node.is_file():
        raise SystemExit(f"Unexpected local Node installation at {link}")
    installed = subprocess.check_output([node, "--version"], text=True).strip()
    if installed != version:
        raise SystemExit(f"Expected {version}, found {installed} at {link}")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", default=DEFAULT_VERSION)
    args = parser.parse_args()
    tools = ROOT / ".tools"
    if active_installation(tools, args.version):
        print(f"Node {args.version} is already installed at {tools / 'node'}")
        return

    system, architecture = target()
    archive = f"node-{args.version}-{system}-{architecture}.tar.gz"
    base = f"https://nodejs.org/dist/{args.version}"
    tools.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=tools) as temporary:
        temporary = Path(temporary)
        package = temporary / archive
        checksums = temporary / "SHASUMS256.txt"
        with urlopen(f"{base}/{archive}") as response:
            package.write_bytes(response.read())
        with urlopen(f"{base}/SHASUMS256.txt") as response:
            checksums.write_bytes(response.read())
        expected = next(line.split()[0] for line in checksums.read_text().splitlines()
                        if line.endswith(archive))
        actual = hashlib.sha256(package.read_bytes()).hexdigest()
        if actual != expected:
            raise SystemExit("Node archive checksum mismatch")
        with tarfile.open(package) as bundle:
            bundle.extractall(temporary, filter="data")
        extracted = temporary / archive.removesuffix(".tar.gz")
        destination = tools / extracted.name
        if destination.exists():
            shutil.rmtree(destination)
        shutil.move(str(extracted), destination)

    link = tools / "node"
    if link.is_symlink():
        link.unlink()
    elif link.exists():
        raise SystemExit(f"Refusing to replace non-symlink path {link}")
    link.symlink_to(destination.name, target_is_directory=True)
    node = link / "bin" / "node"
    print(subprocess.check_output([node, "--version"], text=True).strip())
    env = os.environ.copy()
    env["PATH"] = str(link / "bin") + os.pathsep + env["PATH"]
    print("npm " + subprocess.check_output([link / "bin" / "npm", "--version"],
                                           text=True, env=env).strip())


if __name__ == "__main__":
    main()
