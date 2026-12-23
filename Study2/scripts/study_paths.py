"""Paths and file links for the seated knee-flexion study."""

from __future__ import annotations

import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
STUDY = REPO / "Study2"
WORK = STUDY / "work"
RESULTS = STUDY / "results"
OPENSIM = STUDY / "opensim"
DEMO_CONFIG = REPO / "Pose2Sim" / "Demo_SinglePerson" / "Config.toml"

CAMERAS = ["cam01", "cam02", "cam03", "cam04"]
PARTICIPANT_HEIGHT_M = 1.84
PARTICIPANT_MASS_KG = 90.0
SHANK_CUFF_MASS_KG = 3.0

_DLL_DIRECTORIES: list[object] = []


def _first_nonempty_line(path: Path) -> str:
    for line in path.read_text(encoding="utf-8").splitlines():
        text = line.strip()
        if text:
            return text
    raise FileNotFoundError(f"{path} is empty")


def resolve_data_root(explicit: str | Path | None = None) -> Path:
    """Return the Study2 raw-data folder.

    Order:
    1. An explicit folder, when the caller provides one.
    2. Study2/data_root.local.
    3. Study2/Data inside the repository.
    """
    if explicit is not None:
        path = Path(explicit).expanduser()
        if not path.is_dir():
            raise FileNotFoundError(f"The data folder does not exist: {path}")
        return path.resolve()

    local_file = STUDY / "data_root.local"
    if local_file.is_file():
        folder = Path(_first_nonempty_line(local_file)).expanduser()
        if not folder.is_dir():
            raise FileNotFoundError(
                f"{local_file} points to a folder that does not exist: {folder}"
            )
        return folder.resolve()

    candidate = STUDY / "Data"
    if candidate.is_dir():
        return candidate.resolve()
    raise FileNotFoundError(
        "Study2 data were not found. Place them in Study2/Data or set Study2/data_root.local."
    )


def enable_cuda_dlls() -> None:
    """Put pip-installed CUDA libraries on the loader path before ONNX Runtime imports."""
    nvidia_root = Path(sys.prefix) / "Lib" / "site-packages" / "nvidia"
    if not nvidia_root.is_dir():
        return
    bin_dirs = sorted({path.parent for path in nvidia_root.rglob("*.dll")})
    if not bin_dirs:
        return
    bin_text = [str(path) for path in bin_dirs]
    os.environ["PATH"] = os.pathsep.join(bin_text + [os.environ.get("PATH", "")])
    if hasattr(os, "add_dll_directory"):
        for path in bin_text:
            _DLL_DIRECTORIES.append(os.add_dll_directory(path))


def pose_device() -> tuple[str, int, str]:
    """Return Pose2Sim device, worker count, and a short reason."""
    enable_cuda_dlls()
    import onnxruntime as ort

    providers = ort.get_available_providers()
    if "CUDAExecutionProvider" in providers:
        return "CUDA", len(CAMERAS), "CUDAExecutionProvider is available"
    return "CPU", 1, "CUDAExecutionProvider is not available; pose estimation will use the CPU"


def link_file(source: Path, destination: Path) -> str:
    """Point destination at source without copying. Return 'symlink' or 'hardlink'."""
    if not source.is_file():
        raise FileNotFoundError(source)
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists() or destination.is_symlink():
        try:
            if destination.resolve() == source.resolve():
                return "symlink" if destination.is_symlink() else "hardlink"
        except OSError:
            pass
        destination.unlink()
    try:
        os.symlink(source, destination)
        return "symlink"
    except OSError:
        os.link(source, destination)
        return "hardlink"


def require_file(path: Path) -> Path:
    if not path.is_file():
        raise FileNotFoundError(path)
    return path
