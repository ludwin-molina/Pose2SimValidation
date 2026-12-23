"""Keep the participant, restore cam03 on the seated trial, and stabilize markers."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, filtfilt

import study_python

study_python.use_study_environment()

from study_paths import CAMERAS, REPO, WORK, enable_cuda_dlls

if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

enable_cuda_dlls()

from Pose2Sim.common import computeP, reprojection, weighted_triangulation

NECK = 18
CHAINS = [
    ("RHip", "RKnee"),
    ("RKnee", "RAnkle"),
    ("RAnkle", "RHeel"),
    ("RHeel", "RBigToe"),
    ("LHip", "LKnee"),
    ("LKnee", "LAnkle"),
    ("LAnkle", "LHeel"),
    ("LHeel", "LBigToe"),
]
STAMP_NAME = "refine_stamp.json"
REFINE_VERSION = 5
STABLE_KEYPOINTS = (5, 6, 11, 12, 18, 19)
LEFT_FOOT = ("LAnkle", "LHeel", "LBigToe", "LSmallToe")
PELVIS_MARKERS = ("Hip", "RHip", "LHip")
N_KEYPOINTS = 26


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(payload), encoding="utf-8")


def person_array(person: dict) -> np.ndarray | None:
    pts = person.get("pose_keypoints_2d") or []
    if len(pts) < 3:
        return None
    return np.asarray(pts, dtype=float).reshape(-1, 3)


def bbox_area(person: dict) -> float:
    arr = person_array(person)
    if arr is None:
        return 0.0
    good = arr[:, 2] > 0.3
    if good.sum() < 4:
        return 0.0
    xy = arr[good, :2]
    return float((xy[:, 0].max() - xy[:, 0].min()) * (xy[:, 1].max() - xy[:, 1].min()))


def keep_participant(path: Path) -> None:
    payload = load_json(path)
    people = payload.get("people") or []
    if len(people) <= 1:
        return
    chosen = max(people, key=bbox_area)
    payload["people"] = [chosen]
    write_json(path, payload)


def filter_trial_people(project: Path) -> None:
    sync = project / "pose-sync"
    for camera in CAMERAS:
        folder = sync / f"{camera}_json"
        for path in sorted(folder.glob("*.json")):
            keep_participant(path)


def load_person(path: Path) -> np.ndarray | None:
    people = load_json(path).get("people") or []
    if not people:
        return None
    return person_array(people[0])


def estimate_cam03_shift(project: Path) -> np.ndarray:
    """One image shift for cam03, from stable torso keypoints and cameras 1, 2 and 4."""
    calib = project / "calibration" / "Calib_board.toml"
    projection = computeP(calib)
    residuals = []
    files = sorted((project / "pose-sync" / "cam01_json").glob("*.json"))
    for path in files[::2]:
        people = []
        for camera in CAMERAS:
            person = load_person(project / "pose-sync" / f"{camera}_json" / path.name.replace("cam01", camera))
            if person is None:
                people = []
                break
            people.append(person)
        if len(people) != 4:
            continue
        for keypoint in STABLE_KEYPOINTS:
            xy = np.array([person[keypoint, :2] for person in people])
            likelihood = np.array([person[keypoint, 2] for person in people])
            if np.any(likelihood[[0, 1, 3]] < 0.4) or likelihood[2] < 0.4:
                continue
            point = weighted_triangulation(
                [projection[0], projection[1], projection[3]],
                xy[[0, 1, 3], 0],
                xy[[0, 1, 3], 1],
                likelihood[[0, 1, 3]],
            )
            x_calc, y_calc = reprojection([projection[2]], point)
            residuals.append(xy[2] - np.array([x_calc[0], y_calc[0]]))
    if len(residuals) < 20:
        raise RuntimeError(f"Not enough frames to estimate the cam03 shift in {project}")
    shift = np.median(np.asarray(residuals, dtype=float), axis=0)
    print(f"{project.name}: cam03 shift dx {shift[0]:.1f} px, dy {shift[1]:.1f} px from {len(residuals)} samples")
    return shift


def apply_cam03_shift(project: Path, shift: np.ndarray) -> None:
    folder = project / "pose-sync" / "cam03_json"
    for path in sorted(folder.glob("*.json")):
        payload = load_json(path)
        people = payload.get("people") or []
        if not people or "pose_keypoints_2d" not in people[0]:
            continue
        pts = people[0]["pose_keypoints_2d"]
        for i in range(0, len(pts), 3):
            if pts[i + 2] <= 0:
                continue
            pts[i] = float(pts[i] - shift[0])
            pts[i + 1] = float(pts[i + 1] - shift[1])
        write_json(path, payload)


def read_trc(path: Path) -> tuple[list[str], list[str], np.ndarray]:
    lines = path.read_text(encoding="utf-8").splitlines()
    names = [name for name in lines[3].split("\t")[2:] if name]
    rows = []
    for line in lines[5:]:
        if line.strip():
            rows.append([float(value) for value in line.split("\t") if value != ""])
    return lines[:5], names, np.asarray(rows, dtype=float)


def marker_slice(names: list[str], name: str) -> slice:
    index = names.index(name)
    start = 2 + 3 * index
    return slice(start, start + 3)


def median_length(data: np.ndarray, names: list[str], first: str, second: str) -> float:
    delta = data[:, marker_slice(names, first)] - data[:, marker_slice(names, second)]
    return float(np.median(np.linalg.norm(delta, axis=1)))


def constrain_chain(data: np.ndarray, names: list[str], proximal: str, distal: str, length: float) -> None:
    prox = data[:, marker_slice(names, proximal)]
    dist = data[:, marker_slice(names, distal)]
    direction = dist - prox
    norm = np.linalg.norm(direction, axis=1, keepdims=True)
    valid = norm[:, 0] > 1e-6
    direction[valid] = direction[valid] / norm[valid]
    data[valid, marker_slice(names, distal)] = prox[valid] + direction[valid] * length


def smooth_markers(data: np.ndarray, fs: float = 30.0, cutoff: float = 4.0) -> np.ndarray:
    b, a = butter(4, cutoff / (fs / 2.0), btype="low")
    smoothed = data.copy()
    for column in range(2, data.shape[1]):
        smoothed[:, column] = filtfilt(b, a, data[:, column])
    return smoothed


def smooth_planted_foot(data: np.ndarray, names: list[str], fs: float = 30.0, cutoff: float = 2.0) -> np.ndarray:
    """The left foot stays on the floor, so its markers can take a slower filter."""
    b, a = butter(4, cutoff / (fs / 2.0), btype="low")
    smoothed = data.copy()
    for name in LEFT_FOOT:
        if name not in names:
            continue
        columns = marker_slice(names, name)
        for column in range(columns.start, columns.stop):
            smoothed[:, column] = filtfilt(b, a, data[:, column])
    return smoothed


def write_trc(path: Path, header: list[str], data: np.ndarray) -> None:
    lines = list(header)
    parts = lines[2].split("\t")
    if len(parts) >= 3:
        parts[2] = str(data.shape[0])
    if len(parts) >= 8:
        parts[7] = str(data.shape[0])
    lines[2] = "\t".join(parts)
    with path.open("w", encoding="utf-8", newline="\n") as handle:
        for line in lines:
            handle.write(line + "\n")
        for row in data:
            values = [f"{row[0]:.0f}", f"{row[1]:.7f}"]
            values.extend(f"{value:.7f}" for value in row[2:])
            handle.write("\t".join(values) + "\n")


def stabilize_trial(project: Path, marker_name: str, reference_lengths: dict[tuple[str, str], float] | None) -> dict[tuple[str, str], float]:
    source = project / "pose-3d" / marker_name
    header, names, data = read_trc(source)
    lengths = reference_lengths or {
        pair: median_length(data, names, pair[0], pair[1]) for pair in CHAINS
    }
    for proximal, distal in CHAINS:
        constrain_chain(data, names, proximal, distal, lengths[(proximal, distal)])
    data = smooth_markers(data)
    if project.name == "movement":
        data = smooth_planted_foot(data, names)
    write_trc(source, header, data)
    print(f"{project.name}: stabilized {source.name}")
    return lengths


def refine_sync(project: Path, trial: str) -> dict:
    filter_trial_people(project)
    report = {
        "trial": trial,
        "refine_version": REFINE_VERSION,
        "participant_filtered": True,
        "cam03_shift_px": [0.0, 0.0],
    }
    # The standing cameras already agree within a few pixels. A small standing
    # shift moved the foot markers and made the scaled feet too short.
    if trial == "movement":
        shift = estimate_cam03_shift(project)
        if np.linalg.norm(shift) >= 6.0:
            apply_cam03_shift(project, shift)
            report["cam03_shift_px"] = [float(shift[0]), float(shift[1])]
    (project / STAMP_NAME).write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def hip_offsets(names: list[str], data: np.ndarray) -> dict[str, np.ndarray]:
    hip = data[:, marker_slice(names, "Hip")]
    offsets = {}
    for name in ("RHip", "LHip"):
        offsets[name] = np.median(data[:, marker_slice(names, name)] - hip, axis=0)
    return offsets


def hold_marker_height(data: np.ndarray, names: list[str], marker_names: tuple[str, ...]) -> None:
    for name in marker_names:
        if name not in names:
            continue
        column = marker_slice(names, name).start + 1
        data[:, column] = np.median(data[:, column])


def hold_planted_foot(data: np.ndarray, names: list[str]) -> None:
    """The left foot stays on the floor, so its markers stay at the trial median."""
    for name in LEFT_FOOT:
        if name not in names:
            continue
        columns = marker_slice(names, name)
        data[:, columns] = np.median(data[:, columns], axis=0)


def smooth_pelvis(data: np.ndarray, names: list[str], fs: float = 30.0, cutoff: float = 2.0) -> np.ndarray:
    """A seated pelvis should not bounce at the pose-estimation rate."""
    b, a = butter(4, cutoff / (fs / 2.0), btype="low")
    smoothed = data.copy()
    for name in PELVIS_MARKERS:
        if name not in names:
            continue
        columns = marker_slice(names, name)
        for column in range(columns.start, columns.stop):
            smoothed[:, column] = filtfilt(b, a, data[:, column])
    return smoothed


def constrain_all(data: np.ndarray, names: list[str], lengths: dict[tuple[str, str], float]) -> None:
    for proximal, distal in CHAINS:
        constrain_chain(data, names, proximal, distal, lengths[(proximal, distal)])


def restore_hip_width(data: np.ndarray, names: list[str], offsets: dict[str, np.ndarray]) -> None:
    """Keep the seated hip markers on the standing pelvis width.

    HALPE places the hips farther apart once the participant sits, and a rigid
    pelvis cannot follow both the wider hips and the knee markers.
    """
    hip = data[:, marker_slice(names, "Hip")]
    right = data[:, marker_slice(names, "RHip")]
    left = data[:, marker_slice(names, "LHip")]
    axis = left - right
    axis[:, 1] = 0.0
    norm = np.linalg.norm(axis, axis=1, keepdims=True)
    valid = norm[:, 0] > 1e-6
    axis[valid] = axis[valid] / norm[valid]
    half = 0.5 * float(np.linalg.norm(offsets["LHip"] - offsets["RHip"]))
    data[valid, marker_slice(names, "RHip")] = hip[valid] - axis[valid] * half
    data[valid, marker_slice(names, "LHip")] = hip[valid] + axis[valid] * half
    data[valid, marker_slice(names, "RHip").start + 1] = hip[valid, 1] + offsets["RHip"][1]
    data[valid, marker_slice(names, "LHip").start + 1] = hip[valid, 1] + offsets["LHip"][1]


def stabilize_markers() -> None:
    scaling = WORK / "scaling"
    movement = WORK / "movement"
    lengths = stabilize_trial(scaling, "scaling_filt_butterworth.trc", None)
    scale_header, scale_names, scale_data = read_trc(scaling / "pose-3d" / "scaling_filt_butterworth.trc")
    offsets = hip_offsets(scale_names, scale_data)
    restore_hip_width(scale_data, scale_names, offsets)
    constrain_all(scale_data, scale_names, lengths)
    write_trc(scaling / "pose-3d" / "scaling_filt_butterworth.trc", scale_header, scale_data)
    print("scaling: restored standing hip width")
    stabilize_trial(movement, "movement_filt_butterworth.trc", lengths)
    header, names, data = read_trc(movement / "pose-3d" / "movement_filt_butterworth.trc")
    restore_hip_width(data, names, offsets)
    data = smooth_pelvis(data, names)
    hold_marker_height(data, names, ("Hip",))
    restore_hip_width(data, names, offsets)
    constrain_all(data, names, lengths)
    # Hold the foot after the shank constraint. That constraint moves the
    # ankle with the knee, and a planted foot must not follow that motion.
    hold_planted_foot(data, names)
    for proximal, distal in (("LAnkle", "LHeel"), ("LHeel", "LBigToe")):
        constrain_chain(data, names, proximal, distal, lengths[(proximal, distal)])
    write_trc(movement / "pose-3d" / "movement_filt_butterworth.trc", header, data)
    print("movement: restored seated hip width and held the planted left foot")
    note = {
        "segment_lengths_m": {f"{a}-{b}": lengths[(a, b)] for a, b in CHAINS},
        "source": "Standing median lengths after cam03 correction and 4 Hz filtering.",
    }
    (WORK / "marker_refine.json").write_text(json.dumps(note, indent=2), encoding="utf-8")
    for project in (scaling, movement):
        stamp_path = project / STAMP_NAME
        stamp = load_json(stamp_path) if stamp_path.is_file() else {"trial": project.name}
        stamp["refine_version"] = REFINE_VERSION
        stamp_path.write_text(json.dumps(stamp, indent=2), encoding="utf-8")
