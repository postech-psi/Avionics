"""Start the ground station or build firmware using project-local tools."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import venv

ROOT = Path(__file__).resolve().parent
GROUND = ROOT / "ground-station"
FIRMWARE = ROOT / "flight-computer"


def interpreter(project, requirements):
    env = project / ".venv"
    python = env / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    stamp = env / ".psi-requirements"
    if not python.is_file():
        print(f"Creating {env}", flush=True)
        venv.create(env, with_pip=True)
        stamp.unlink(missing_ok=True)

    # Compare contents so subsequent launches work without a network.
    if not stamp.is_file() or stamp.read_bytes() != requirements.read_bytes():
        subprocess.run(
            [python, "-m", "pip", "install", "--disable-pip-version-check",
             "-r", requirements], check=True, cwd=ROOT,
        )
        stamp.write_bytes(requirements.read_bytes())
    return python


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check", action="store_true", help="Check the GUI and logs offline")
    modes.add_argument("--build", action="store_true", help="Build both cores without uploading")
    args = parser.parse_args()
    if args.build:
        python = interpreter(FIRMWARE, FIRMWARE / "requirements-build.txt")
        command = [python, "-m", "platformio", "run", "-d", FIRMWARE]
    else:
        python = interpreter(GROUND, GROUND / "requirements.txt")
        command = [python, GROUND / ("check_install.py" if args.check else "Groundstation.py")]
    return 0 if subprocess.call(command, cwd=ROOT) == 0 else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f"Setup failed: {error}")
