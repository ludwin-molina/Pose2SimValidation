"""Paths, trial selection, file links, and readers for the OpenCap Pose2Sim study."""

from __future__ import annotations

import json
import os
import re
import struct
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
STUDY = REPO / "Study1"
STUDY_NAME = "Study1"
WORK = STUDY / "work"
RESULTS = STUDY / "results"
DEMO_CONFIG = REPO / "Pose2Sim" / "Demo_SinglePerson" / "Config.toml"
LAI_NAME = "LaiArnoldModified2017_poly_withArms_weldHand_generic.osim"

CAMERAS = ["Cam0", "Cam1", "Cam2", "Cam3", "Cam4"]
SUBJECTS = [
    "subject2",
    "subject3",
    "subject4",
    "subject5",
    "subject7",
    "subject8",
    "subject9",
    "subject10",
    "subject11",
]
EXCLUDED_SUBJECTS = {
    "subject6": "This participant did not share videos.",
}

ACTIVITIES = {
    "squat": {
        "session": "Session0",
        "pattern": re.compile(r"^squats(\d+)$"),
        "cutoff_hz": 4.0,
    },
    "sit_to_stand": {
        "session": "Session0",
        "pattern": re.compile(r"^STS(\d+)$"),
        "cutoff_hz": 4.0,
    },
    "drop_jump": {
        "session": "Session0",
        "pattern": re.compile(r"^DJ(\d+)$"),
        "cutoff_hz": 30.0,
    },
    "walking": {
        "session": "Session1",
        "pattern": re.compile(r"^walking(\d+)$"),
        "cutoff_hz": 6.0,
    },
}
STATIC_CUTOFF_HZ = 6.0
CONFIDENCE_THRESHOLD = 0.3
MIN_CAMERAS = 2
COMPLETENESS_SENSITIVITY = 0.80
DURATION_TOLERANCE_S = 0.25
FPS_NOMINAL = 60.0

# Required HALPE landmarks. foot_any must have at least one member valid.
ANGLE_LANDMARKS = {
    "hip_flexion_r": {"all": ["Hip", "RHip", "RKnee"], "any": []},
    "hip_flexion_l": {"all": ["Hip", "LHip", "LKnee"], "any": []},
    "knee_angle_r": {"all": ["RHip", "RKnee", "RAnkle"], "any": []},
    "knee_angle_l": {"all": ["LHip", "LKnee", "LAnkle"], "any": []},
    "ankle_angle_r": {"all": ["RKnee", "RAnkle"], "any": ["RBigToe", "RHeel"]},
    "ankle_angle_l": {"all": ["LKnee", "LAnkle"], "any": ["LBigToe", "LHeel"]},
}
ANGLE_META = {
    "hip_flexion_r": ("hip", "right"),
    "hip_flexion_l": ("hip", "left"),
    "knee_angle_r": ("knee", "right"),
    "knee_angle_l": ("knee", "left"),
    "ankle_angle_r": ("ankle", "right"),
    "ankle_angle_l": ("ankle", "left"),
}

_DLL_DIRECTORIES = []
_EXPLICIT_DATA_ROOT: Path | None = None


def _first_nonempty_line(path: Path) -> str:
    for line in path.read_text(encoding="utf-8").splitlines():
        text = line.strip()
        if text:
            return text
    raise ValueError(f"{path} has no data-folder path on its first non-empty line.")


def resolve_data_root(
    explicit: str | Path | None = None,
    study: str | None = STUDY_NAME,
) -> Path:
    """Return the dataset folder for one study.

    Order:
    1. An explicit folder, when the caller provides one.
    2. The first non-empty line of <study>/data_root.local, then data_root.local
       at the repository root. A missing target folder is an error.
    3. Data or data inside the repository. A study subfolder is used when it exists.
    """
    if explicit is not None:
        path = Path(explicit).expanduser()
        if not path.is_dir():
            raise FileNotFoundError(f"The data folder does not exist: {path}")
        return path.resolve()

    local_files: list[Path] = []
    if study:
        local_files.append(REPO / study / "data_root.local")
    local_files.append(REPO / "data_root.local")
    for local_file in local_files:
        if not local_file.is_file():
            continue
        folder = Path(_first_nonempty_line(local_file)).expanduser()
        if not folder.is_dir():
            raise FileNotFoundError(
                f"{local_file} points to a folder that does not exist: {folder}"
            )
        return folder.resolve()

    for name in ("Data", "data"):
        candidate = REPO / name
        if not candidate.is_dir():
            continue
        if study:
            study_candidate = candidate / study
            if study_candidate.is_dir():
                return study_candidate.resolve()
        return candidate.resolve()
    return (REPO / "Data").resolve()


def set_data_root(explicit: str | Path | None = None) -> Path:
    """Remember an explicit data folder for later dataset_dir() calls."""
    global _EXPLICIT_DATA_ROOT
    if explicit is None:
        _EXPLICIT_DATA_ROOT = None
        return dataset_dir()
    _EXPLICIT_DATA_ROOT = resolve_data_root(explicit=explicit, study=STUDY_NAME)
    return _EXPLICIT_DATA_ROOT


def dataset_dir() -> Path:
    """Dataset folder used by Study1 calculations."""
    if _EXPLICIT_DATA_ROOT is not None:
        return _EXPLICIT_DATA_ROOT
    return resolve_data_root(study=STUDY_NAME)


def relative_to_dataset(path: Path) -> str:
    """Path inside the dataset, without a machine-specific prefix."""
    resolved = path.resolve()
    try:
        return resolved.relative_to(dataset_dir().resolve()).as_posix()
    except ValueError:
        return resolved.as_posix()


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


def session_folder(subject: str, dataset_session: str) -> Path:
    name = "session0" if dataset_session == "Session0" else "session1"
    return WORK / subject / name


def video_source(subject: str, dataset_session: str, camera: str, trial: str) -> Path:
    return (
        dataset_dir()
        / subject
        / "VideoData"
        / dataset_session
        / camera
        / trial
        / f"{trial}_syncdWithMocap.avi"
    )


def calibration_source(subject: str, dataset_session: str, camera: str) -> Path:
    return (
        dataset_dir()
        / subject
        / "VideoData"
        / dataset_session
        / camera
        / "cameraIntrinsicsExtrinsics.pickle"
    )


def published_reference_mot(subject: str, trial: str) -> Path:
    """Inverse kinematics shipped with the OpenCap dataset. Drop jumps are cropped."""
    return dataset_dir() / subject / "OpenSimData" / "Mocap" / "IK" / f"{trial}.mot"


def full_duration_reference_mot(subject: str, trial: str) -> Path:
    """Marker IK recomputed on the whole marker trial. See rerun_mocap_ik.py."""
    return WORK / "mocap_ik" / subject / f"{trial}.mot"


def reference_mot(subject: str, trial: str) -> Path:
    """Reference angles. A full-duration rerun replaces a cropped published file."""
    full = full_duration_reference_mot(subject, trial)
    if full.is_file():
        return full
    return published_reference_mot(subject, trial)


def lai_model(subject: str) -> Path:
    return dataset_dir() / subject / "OpenSimData" / "Mocap" / "Model" / LAI_NAME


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


def avi_info(path: Path) -> tuple[int, int, int, float]:
    data = path.read_bytes()[:4096]
    index = data.find(b"avih")
    if index < 0:
        raise ValueError(f"No AVI header in {path}")
    microseconds, _, _, _, frames, _, _, _, width, height = struct.unpack_from(
        "<10I", data, index + 8
    )
    fps = 1e6 / microseconds if microseconds else 0.0
    return width, height, frames, fps


def lowest_trial(subject: str, dataset_session: str, pattern: re.Pattern[str]) -> str | None:
    camera_dir = dataset_dir() / subject / "VideoData" / dataset_session / "Cam0"
    if not camera_dir.is_dir():
        return None
    matches = []
    for folder in camera_dir.iterdir():
        if not folder.is_dir():
            continue
        found = pattern.fullmatch(folder.name)
        if found:
            matches.append((int(found.group(1)), folder.name))
    if not matches:
        return None
    matches.sort()
    return matches[0][1]


def trial_record(subject: str, activity: str, dataset_session: str, trial: str, cutoff_hz: float) -> dict:
    """Describe one selected recording, or why it cannot be used."""
    record = {
        "subject": subject,
        "activity": activity,
        "session": dataset_session,
        "trial": trial or "",
        "cutoff_hz": cutoff_hz,
        "status": "selected",
        "reason": "",
        "frames": "",
        "fps": "",
        "width": "",
        "height": "",
        "link_kind": "",
        "extrinsics": "",
        "reference_mot": "",
    }
    if not trial:
        record["status"] = "excluded"
        record["reason"] = f"No normal {activity} trial in {dataset_session}"
        return record
    missing = [
        camera
        for camera in CAMERAS
        if not video_source(subject, dataset_session, camera, trial).is_file()
    ]
    missing_calib = [
        camera
        for camera in CAMERAS
        if not calibration_source(subject, dataset_session, camera).is_file()
    ]
    if missing or missing_calib:
        record["status"] = "excluded"
        record["reason"] = (
            f"Missing videos: {', '.join(missing) or 'none'}; "
            f"missing extrinsics: {', '.join(missing_calib) or 'none'}"
        )
        return record
    counts = []
    for camera in CAMERAS:
        width, height, frames, fps = avi_info(video_source(subject, dataset_session, camera, trial))
        counts.append((width, height, frames, round(fps, 3)))
    if len(set(counts)) != 1:
        record["status"] = "excluded"
        record["reason"] = f"Cameras do not share geometry or length: {counts}"
        return record
    width, height, frames, fps = counts[0]
    if abs(fps - FPS_NOMINAL) > 1.0:
        record["status"] = "excluded"
        record["reason"] = f"Frame rate is {fps}, expected about {FPS_NOMINAL}"
        return record
    reference = reference_mot(subject, trial)
    if activity != "static" and not reference.is_file():
        record["status"] = "excluded"
        record["reason"] = f"Reference inverse kinematics file is missing: {reference}"
        return record
    record.update(
        {
            "frames": frames,
            "fps": fps,
            "width": width,
            "height": height,
            "extrinsics": relative_to_dataset(calibration_source(subject, dataset_session, "Cam0").parent.parent),
            "reference_mot": "" if activity == "static" else relative_to_dataset(reference),
        }
    )
    return record


def selected_trials(subject: str) -> list[dict]:
    """Static scaling trial plus one normal recording per activity."""
    rows = [
        trial_record(subject, "static", "Session0", "static1", STATIC_CUTOFF_HZ),
    ]
    for activity, spec in ACTIVITIES.items():
        trial = lowest_trial(subject, spec["session"], spec["pattern"])
        rows.append(trial_record(subject, activity, spec["session"], trial, spec["cutoff_hz"]))
    return rows


def halpe_name_to_id() -> dict[str, int]:
    from anytree import RenderTree
    from Pose2Sim.skeletons import HALPE_26

    return {node.name: node.id for _, _, node in RenderTree(HALPE_26) if node.id is not None}


def frame_index(path: Path) -> int:
    numbers = re.findall(r"\d+", path.name)
    if not numbers:
        raise ValueError(f"No frame index in {path.name}")
    return int(numbers[-1])


def json_dirs(pose_dir: Path) -> list[Path]:
    dirs = [path for path in pose_dir.iterdir() if path.is_dir() and path.name.endswith("_json")]

    def camera_number(path: Path) -> int:
        numbers = re.findall(r"\d+", path.name)
        return int(numbers[-1]) if numbers else 10**9

    return sorted(dirs, key=camera_number)


def _best_person(people: list) -> list | None:
    best = None
    best_score = -1.0
    for person in people:
        coords = person.get("pose_keypoints_2d") or []
        finite = [
            float(value)
            for value in coords[2::3]
            if value is not None and np.isfinite(float(value))
        ]
        score = float(np.sum(finite)) if finite else -1.0
        if score > best_score:
            best = coords
            best_score = score
    return best


def load_confidence(pose_dir: Path, name_to_id: dict[str, int]) -> tuple[list[int], dict[str, np.ndarray]]:
    """Return frame ids and confidence arrays shaped (n_frames, n_cameras)."""
    cameras = json_dirs(pose_dir)
    if len(cameras) != len(CAMERAS):
        raise RuntimeError(f"Expected {len(CAMERAS)} pose folders in {pose_dir}, found {len(cameras)}")
    frame_ids = sorted({frame_index(path) for path in cameras[0].glob("*.json")})
    if not frame_ids:
        raise RuntimeError(f"No pose JSON frames in {cameras[0]}")
    names = list(name_to_id)
    cube = {
        name: np.zeros((len(frame_ids), len(cameras)), dtype=float)
        for name in names
    }
    lookup = {frame_id: index for index, frame_id in enumerate(frame_ids)}
    for camera_index, camera_dir in enumerate(cameras):
        for path in camera_dir.glob("*.json"):
            position = lookup.get(frame_index(path))
            if position is None:
                continue
            text = path.read_text(encoding="utf-8")
            if "NaN" in text:
                text = text.replace("NaN", "null")
            people = json.loads(text).get("people") or []
            coords = _best_person(people)
            if not coords:
                continue
            for name, keypoint_id in name_to_id.items():
                score_index = keypoint_id * 3 + 2
                if score_index >= len(coords) or coords[score_index] is None:
                    continue
                value = float(coords[score_index])
                if np.isfinite(value):
                    cube[name][position, camera_index] = value
    return frame_ids, cube


def landmark_valid(confidence: dict[str, np.ndarray], spec: dict) -> np.ndarray:
    """True when every required landmark is seen by at least two cameras."""
    def seen(name: str) -> np.ndarray:
        return np.sum(confidence[name] >= CONFIDENCE_THRESHOLD, axis=1) >= MIN_CAMERAS

    valid = np.ones(next(iter(confidence.values())).shape[0], dtype=bool)
    for name in spec["all"]:
        valid &= seen(name)
    if spec["any"]:
        any_seen = np.zeros_like(valid)
        for name in spec["any"]:
            any_seen |= seen(name)
        valid &= any_seen
    return valid


def read_mot(path: Path):
    import pandas as pd

    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    in_degrees = True
    header_row = None
    for index, line in enumerate(lines):
        if "indegrees" in line.lower():
            in_degrees = "yes" in line.lower()
        if line.strip() == "endheader":
            header_row = index + 1
            break
    if header_row is None:
        raise ValueError(f"No endheader in {path}")
    columns = lines[header_row].split()
    data = np.loadtxt(lines[header_row + 1 :])
    if data.ndim == 1:
        data = data.reshape(1, -1)
    frame = pd.DataFrame(data, columns=columns)
    if not in_degrees:
        for column in frame.columns:
            if column != "time":
                frame[column] = np.degrees(frame[column])
    return frame


def filtered_trc(trial_dir: Path) -> Path:
    pose3d = trial_dir / "pose-3d"
    candidates = [
        path
        for path in pose3d.glob("*.trc")
        if "filt" in path.name and "_LSTM" not in path.name and "_scaling" not in path.name
    ]
    if not candidates:
        candidates = [path for path in pose3d.glob("*.trc") if "_LSTM" not in path.name]
    if len(candidates) != 1:
        names = ", ".join(path.name for path in candidates) or "(none)"
        raise FileNotFoundError(f"Expected one filtered TRC in {pose3d}, found: {names}")
    return candidates[0]


def scaled_model(subject: str) -> Path:
    kinematics = session_folder(subject, "Session0") / "static1" / "kinematics"
    models = [
        path
        for path in kinematics.glob("*.osim")
        if "setup" not in path.name.lower()
    ]
    if len(models) != 1:
        names = ", ".join(path.name for path in models) or "(none)"
        raise FileNotFoundError(f"Expected one scaled model in {kinematics}, found: {names}")
    return models[0]


def effective_butterworth_cutoff_hz(cutoff_hz: float, sample_rate: float) -> float:
    """Cutoff that stays below Nyquist. Needed for 30 Hz filtering at 60 fps video."""
    nyquist = 0.5 * float(sample_rate)
    if nyquist <= 0:
        return float(cutoff_hz)
    return min(float(cutoff_hz), 0.99 * nyquist)


def butterworth(values: np.ndarray, sample_rate: float, cutoff_hz: float, order: int = 4) -> np.ndarray:
    """4th-order zero-lag low-pass filter. Gaps are interpolated only for the filter."""
    from scipy.signal import butter, filtfilt

    series = np.asarray(values, dtype=float).copy()
    valid = np.isfinite(series)
    if int(valid.sum()) < max(15, order * 3):
        return series
    if not valid.all():
        index = np.arange(len(series))
        series[~valid] = np.interp(index[~valid], index[valid], series[valid])
    nyquist = 0.5 * sample_rate
    normalized = effective_butterworth_cutoff_hz(cutoff_hz, sample_rate) / nyquist
    if normalized <= 0:
        return series
    coefficients_b, coefficients_a = butter(order, normalized, btype="low")
    pad_length = 3 * max(len(coefficients_a), len(coefficients_b))
    if len(series) <= pad_length:
        return series
    filtered = filtfilt(coefficients_b, coefficients_a, series)
    filtered = np.asarray(filtered, dtype=float)
    filtered[~valid] = np.nan
    return filtered


def resample_reference(reference_time: np.ndarray, reference_values: np.ndarray, pose_time: np.ndarray) -> np.ndarray:
    return np.interp(pose_time, reference_time, reference_values)


def rmse_mae(estimate: np.ndarray, reference: np.ndarray) -> tuple[float, float, int]:
    mask = np.isfinite(estimate) & np.isfinite(reference)
    count = int(mask.sum())
    if count == 0:
        return float("nan"), float("nan"), 0
    error = estimate[mask] - reference[mask]
    return float(np.sqrt(np.mean(error**2))), float(np.mean(np.abs(error))), count


def variability(cycles: list[np.ndarray]) -> float:
    """V_theta in degrees. Each cycle is already normalized to the same length."""
    if len(cycles) < 2:
        return float("nan")
    stack = np.vstack(cycles)
    variance = np.var(stack, axis=0, ddof=1)
    return float(np.sqrt(np.mean(variance)))


def normalize_cycle(values: np.ndarray, points: int = 101) -> np.ndarray:
    if len(values) < 2 or not np.isfinite(values).any():
        return np.full(points, np.nan)
    source = np.linspace(0.0, 100.0, len(values))
    target = np.linspace(0.0, 100.0, points)
    finite = np.isfinite(values)
    if finite.sum() < 2:
        return np.full(points, np.nan)
    filled = values.copy()
    if not finite.all():
        index = np.arange(len(values))
        filled[~finite] = np.interp(index[~finite], index[finite], values[finite])
    return np.interp(target, source, filled)
