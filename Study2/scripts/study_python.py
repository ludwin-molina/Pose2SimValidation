"""Start the Study2 scripts with an available Pose2Sim interpreter."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

STUDY = Path(__file__).resolve().parents[1]
REPO = STUDY.parent
CANDIDATES = [
    STUDY / ".venv" / "Scripts" / "python.exe",
    REPO / "Study1" / ".venv" / "Scripts" / "python.exe",
]


def study_interpreter() -> Path | None:
    for path in CANDIDATES:
        if path.is_file():
            return path
    return None


def use_study_environment() -> None:
    """Re-run this command with the study interpreter when another Python was used."""
    interpreter = study_interpreter()
    if interpreter is None:
        return
    if Path(sys.executable).resolve() == interpreter.resolve():
        return
    raise SystemExit(subprocess.call([str(interpreter), *sys.argv]))
