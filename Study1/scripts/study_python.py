"""Start the study scripts with the Study1 virtual environment."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

VENV_PYTHON = Path(__file__).resolve().parents[1] / ".venv" / "Scripts" / "python.exe"


def use_study_environment() -> None:
    """Re-run this command with the study interpreter when another Python was used."""
    if not VENV_PYTHON.is_file():
        return
    if Path(sys.executable).resolve() == VENV_PYTHON.resolve():
        return
    raise SystemExit(subprocess.call([str(VENV_PYTHON), *sys.argv]))
