# Pre-script PlatformIO: hasilkan drive_config.hpp di build dir tiap environment.
# Env native memakai fixture sintetis; target board memakai config/ asli.
import subprocess
from pathlib import Path

Import("env")  # noqa: F821  (disediakan SCons)

root = Path(env["PROJECT_DIR"])
out_dir = Path(env.subst("$BUILD_DIR")) / "generated"
native = env["PIOENV"] == "native"
if native:
    boards = root / "tests/fixtures/qualified/boards.yaml"
    drive = root / "tests/fixtures/qualified/drive.yaml"
else:
    boards = root / "config/hardware/boards.yaml"
    drive = root / "config/control/drive.yaml"

cmd = [env.subst("$PYTHONEXE"), str(root / "tools/calibration/generate_drive_config.py"),
       "--boards", str(boards), "--drive", str(drive),
       "--out", str(out_dir / "drive_config.hpp")]
if native:
    cmd.append("--allow-synthetic")
if subprocess.call(cmd) != 0:
    env.Exit(1)
env.Append(CPPPATH=[str(out_dir)])
