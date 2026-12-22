"""Phase segmentation, tracking completeness, variability, and reference error."""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import study_python

study_python.use_study_environment()

import numpy as np
from scipy.signal import find_peaks

from study_common import (
    ANGLE_LANDMARKS,
    ANGLE_META,
    COMPLETENESS_SENSITIVITY,
    DURATION_TOLERANCE_S,
    RESULTS,
    SUBJECTS,
    butterworth,
    filtered_trc,
    halpe_name_to_id,
    landmark_valid,
    load_confidence,
    normalize_cycle,
    read_mot,
    reference_mot,
    resample_reference,
    rmse_mae,
    selected_trials,
    session_folder,
    set_data_root,
    variability,
)


def write_table(path: Path, rows: list[dict], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def read_table(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def replace_rows(path: Path, rows: list[dict], fieldnames: list[str], pairs: set[tuple[str, str]]) -> None:
    kept = [
        row
        for row in read_table(path)
        if (row.get("subject"), row.get("activity")) not in pairs
    ]
    write_table(path, kept + rows, fieldnames)


def marker_vertical(trc_path: Path, marker: str, pose_time: np.ndarray) -> np.ndarray:
    from Pose2Sim.common import read_trc

    trc_data, _, time_col, markers, _ = read_trc(str(trc_path))
    if marker not in markers:
        raise KeyError(f"{marker} is not in {trc_path}")
    indexes = [index for index, name in enumerate(trc_data.columns) if name == marker]
    vertical = trc_data.iloc[:, indexes[1]].to_numpy(dtype=float)
    return np.interp(pose_time, time_col.to_numpy(dtype=float), vertical)


def mean_columns(frame, columns: list[str]) -> np.ndarray:
    rows = []
    for column in columns:
        values = frame[column]
        if hasattr(values, "to_numpy"):
            values = values.to_numpy(dtype=float)
        rows.append(np.asarray(values, dtype=float))
    return np.nanmean(np.vstack(rows), axis=0)


def local_minimum_before(values: np.ndarray, peak: int, farthest: int) -> int | None:
    start = max(0, peak - farthest)
    window = values[start:peak]
    if window.size == 0:
        return None
    return start + int(np.argmin(window))


def local_minimum_after(values: np.ndarray, peak: int, farthest: int) -> int | None:
    stop = min(len(values), peak + farthest)
    window = values[peak + 1 : stop]
    if window.size == 0:
        return None
    return peak + 1 + int(np.argmin(window))


def cycle_is_complete(values: np.ndarray, left: int, peak: int, right: int) -> bool:
    span = float(values[peak] - min(values[left], values[right]))
    if span < 30.0:
        return False
    if left == 0 and values[left] > values[peak] - 0.5 * span:
        return False
    if right == len(values) - 1 and values[right] > values[peak] - 0.5 * span:
        return False
    return True


def bottom_bounds(values: np.ndarray, left: int, peak: int, right: int) -> tuple[int, int]:
    standing = min(float(values[left]), float(values[right]))
    threshold = float(values[peak]) - 0.1 * (float(values[peak]) - standing)
    segment = values[left : right + 1]
    inside = np.where(segment >= threshold)[0]
    if inside.size == 0:
        return peak, peak + 1
    return left + int(inside[0]), left + int(inside[-1]) + 1


def squat_phases(knee: np.ndarray, sample_rate: float) -> tuple[list[dict], list[str]]:
    distance = max(1, int(0.8 * sample_rate))
    peaks, _ = find_peaks(knee, distance=distance, prominence=20.0)
    phases = []
    notes = []
    cycle = 0
    for peak in peaks:
        left = local_minimum_before(knee, int(peak), int(2.5 * sample_rate))
        right = local_minimum_after(knee, int(peak), int(2.5 * sample_rate))
        if left is None or right is None or not cycle_is_complete(knee, left, int(peak), right):
            notes.append(f"squat cycle at frame {int(peak)} excluded: boundaries are ambiguous")
            continue
        bottom_start, bottom_stop = bottom_bounds(knee, left, int(peak), right)
        phases.extend(
            [
                {"name": "descent", "start": left, "stop": bottom_start, "cycle": cycle},
                {"name": "bottom", "start": bottom_start, "stop": bottom_stop, "cycle": cycle},
                {"name": "ascent", "start": bottom_stop, "stop": right + 1, "cycle": cycle},
            ]
        )
        cycle += 1
    if cycle == 0:
        notes.append("no complete squat cycle was detected")
    return phases, notes


def sit_to_stand_phases(knee: np.ndarray, sample_rate: float) -> tuple[list[dict], list[str]]:
    distance = max(1, int(0.8 * sample_rate))
    sitting, _ = find_peaks(knee, distance=distance, prominence=20.0)
    standing, _ = find_peaks(-knee, distance=distance, prominence=20.0)
    phases = []
    notes = []
    cycle = 0
    for sit in sitting:
        later = [index for index in standing if index > sit]
        if not later:
            notes.append(f"sit-to-stand at frame {int(sit)} excluded: no following standing event")
            continue
        stand = int(later[0])
        span = float(knee[sit] - knee[stand])
        if span < 30.0:
            notes.append(f"sit-to-stand at frame {int(sit)} excluded: knee range is below 30 degrees")
            continue
        sit_threshold = float(knee[sit]) - 0.1 * span
        stand_threshold = float(knee[stand]) + 0.1 * span
        rise = knee[int(sit) : stand + 1]
        sit_inside = np.where(rise >= sit_threshold)[0]
        stand_inside = np.where(rise <= stand_threshold)[0]
        sit_stop = int(sit) + (int(sit_inside[-1]) + 1 if sit_inside.size else 1)
        stand_start = int(sit) + (int(stand_inside[0]) if stand_inside.size else stand - int(sit))
        phases.extend(
            [
                {"name": "sitting", "start": int(sit), "stop": max(sit_stop, int(sit) + 1), "cycle": cycle},
                {"name": "rising", "start": max(sit_stop, int(sit)), "stop": max(stand_start, sit_stop + 1), "cycle": cycle},
                {"name": "standing", "start": stand_start, "stop": stand + 1, "cycle": cycle},
            ]
        )
        earlier = [index for index in sitting if index > stand]
        if earlier:
            next_sit = int(earlier[0])
            phases.append({"name": "lowering", "start": stand, "stop": next_sit + 1, "cycle": cycle})
        cycle += 1
    if cycle == 0:
        notes.append("no complete sit-to-stand cycle was detected")
    return phases, notes


def gait_phases(ankle_vertical: np.ndarray, sample_rate: float) -> tuple[list[dict], list[str]]:
    distance = max(1, int(0.45 * sample_rate))
    strikes, _ = find_peaks(-ankle_vertical, distance=distance, prominence=0.015)
    phases = []
    notes = []
    cycle = 0
    minimum_frames = int(0.6 * sample_rate)
    maximum_frames = int(2.2 * sample_rate)
    for start, stop in zip(strikes[:-1], strikes[1:]):
        length = int(stop - start)
        if length < minimum_frames or length > maximum_frames:
            notes.append(f"gait cycle at frame {int(start)} excluded: duration is outside 0.6–2.2 s")
            continue
        segment = ankle_vertical[int(start) : int(stop)]
        velocity = np.gradient(segment, 1.0 / sample_rate)
        search_end = max(2, int(0.7 * len(velocity)))
        toe_off = int(start) + int(np.argmax(velocity[:search_end]))
        if toe_off <= int(start) + int(0.1 * length) or toe_off >= int(stop) - 2:
            notes.append(f"gait cycle at frame {int(start)} excluded: toe-off is ambiguous")
            continue
        phases.extend(
            [
                {"name": "stance", "start": int(start), "stop": toe_off, "cycle": cycle},
                {"name": "swing", "start": toe_off, "stop": int(stop), "cycle": cycle},
            ]
        )
        cycle += 1
    if cycle == 0:
        notes.append("no complete gait cycle was detected")
    return phases, notes


def drop_jump_phases(hip_vertical: np.ndarray, knee: np.ndarray, sample_rate: float) -> tuple[list[dict], list[str]]:
    notes = []
    if len(knee) < int(0.4 * sample_rate):
        return [], ["drop jump is too short to segment"]
    contact = int(np.nanargmin(hip_vertical))
    peak_before = int(np.nanargmax(hip_vertical[: contact + 1])) if contact > 1 else 0
    descent = hip_vertical[peak_before : contact + 1]
    flight_start = peak_before
    if descent.size > 2:
        velocity = np.gradient(descent, 1.0 / sample_rate)
        falling = np.where(velocity < -0.1)[0]
        if falling.size:
            flight_start = peak_before + int(falling[0])
    after = knee[contact:]
    if after.size < 3:
        return [], ["drop-jump landing could not be segmented"]
    flexion_peak = contact + int(np.nanargmax(after))
    phases = [
        {"name": "flight", "start": flight_start, "stop": max(contact, flight_start + 1), "cycle": 0},
        {"name": "landing", "start": contact, "stop": max(flexion_peak, contact + 1), "cycle": 0},
    ]
    if flexion_peak < len(knee) - int(0.1 * sample_rate):
        rebound_end = flexion_peak + int(np.nanargmin(knee[flexion_peak:]))
        if knee[flexion_peak] - knee[rebound_end] >= 15.0 and rebound_end > flexion_peak + 1:
            phases.append({"name": "rebound", "start": flexion_peak, "stop": rebound_end + 1, "cycle": 0})
        else:
            notes.append("no rebound phase: knee extension after landing is under 15 degrees")
    notes.append("within-person variability is not estimated for a single drop jump")
    return phases, notes


def segment(activity: str, angles, sample_rate: float, trc_path: Path, pose_time: np.ndarray) -> tuple[list[dict], list[str]]:
    knee = mean_columns(angles, ["knee_angle_r", "knee_angle_l"])
    if activity == "squat":
        return squat_phases(knee, sample_rate)
    if activity == "sit_to_stand":
        return sit_to_stand_phases(knee, sample_rate)
    if activity == "walking":
        right = marker_vertical(trc_path, "RAnkle", pose_time)
        left = marker_vertical(trc_path, "LAnkle", pose_time)
        right_phases, right_notes = gait_phases(right, sample_rate)
        left_phases, left_notes = gait_phases(left, sample_rate)
        for phase in right_phases:
            phase["side"] = "right"
        for phase in left_phases:
            phase["side"] = "left"
            phase["cycle"] += 1000
        return right_phases + left_phases, [f"right: {note}" for note in right_notes] + [
            f"left: {note}" for note in left_notes
        ]
    if activity == "drop_jump":
        hip = marker_vertical(trc_path, "Hip", pose_time)
        return drop_jump_phases(hip, knee, sample_rate)
    raise KeyError(activity)


def gap_stats(valid: np.ndarray) -> tuple[int, int]:
    count = 0
    longest = 0
    current = 0
    for flag in valid:
        if not flag:
            current += 1
            longest = max(longest, current)
        elif current:
            count += 1
            current = 0
    if current:
        count += 1
    return count, longest


def slice_valid(valid: np.ndarray, phase: dict) -> np.ndarray:
    return valid[phase["start"] : phase["stop"]]


def analyze_row(subject: str, row: dict, name_to_id: dict[str, int]) -> tuple[list[dict], list[dict], list[dict], list[dict]]:
    activity = row["activity"]
    trial = row["trial"]
    trial_dir = session_folder(subject, row["session"]) / trial
    pose_dir = trial_dir / "pose"
    motion_path = trial_dir / "kinematics" / f"{trial}.mot"
    if not motion_path.is_file():
        raise FileNotFoundError(motion_path)

    frame_ids, confidence = load_confidence(pose_dir, name_to_id)
    angles = read_mot(motion_path)
    pose_time = angles["time"].to_numpy(dtype=float)
    sample_rate = float(np.median(np.diff(pose_time))) if len(pose_time) > 1 else 1.0
    sample_rate = 1.0 / sample_rate if sample_rate else 60.0
    cutoff = float(row["cutoff_hz"])
    filtered = {
        coordinate: butterworth(angles[coordinate].to_numpy(dtype=float), sample_rate, cutoff)
        for coordinate in ANGLE_LANDMARKS
    }
    valid = {
        coordinate: landmark_valid(confidence, spec)
        for coordinate, spec in ANGLE_LANDMARKS.items()
    }
    count = min(len(pose_time), *(len(series) for series in valid.values()))
    pose_time = pose_time[:count]
    for coordinate in list(filtered):
        filtered[coordinate] = filtered[coordinate][:count]
        valid[coordinate] = valid[coordinate][:count]

    phases, notes = segment(activity, filtered, sample_rate, filtered_trc(trial_dir), pose_time)
    for phase in phases:
        phase.setdefault("side", "both")
    phases.append({"name": "whole_trial", "start": 0, "stop": count, "cycle": 0, "side": "both"})

    exclusions = [
        {
            "subject": subject,
            "activity": activity,
            "trial": trial,
            "phase": "",
            "coordinate": "",
            "reason": note,
        }
        for note in notes
    ]

    reference_frame = None
    accuracy_reason = ""
    reference_path = reference_mot(subject, trial)
    if reference_path.is_file():
        reference_frame = read_mot(reference_path)
        reference_time = reference_frame["time"].to_numpy(dtype=float)
        duration_gap = abs((pose_time[-1] - pose_time[0]) - (reference_time[-1] - reference_time[0]))
        start_gap = abs(float(pose_time[0]) - float(reference_time[0]))
        if duration_gap > DURATION_TOLERANCE_S or start_gap > DURATION_TOLERANCE_S:
            accuracy_reason = (
                f"time bases differ by {max(duration_gap, start_gap):.3f} s, "
                f"above the {DURATION_TOLERANCE_S:.1f} s limit"
            )
            exclusions.append(
                {
                    "subject": subject,
                    "activity": activity,
                    "trial": trial,
                    "phase": "whole_trial",
                    "coordinate": "",
                    "reason": accuracy_reason,
                }
            )
            reference_frame = None

    completeness_rows = []
    variability_rows = []
    accuracy_rows = []
    for coordinate, (angle_name, side) in ANGLE_META.items():
        used_phases = [
            phase
            for phase in phases
            if phase["side"] in {side, "both"} or phase["name"] == "whole_trial"
        ]
        for phase in used_phases:
            window = slice_valid(valid[coordinate], phase)
            if window.size == 0:
                continue
            n_valid = int(window.sum())
            n_total = int(window.size)
            gaps, longest = gap_stats(window)
            completeness_rows.append(
                {
                    "subject": subject,
                    "activity": activity,
                    "trial": trial,
                    "phase": phase["name"],
                    "cycle": phase["cycle"],
                    "angle": angle_name,
                    "side": side,
                    "coordinate": coordinate,
                    "tc_percent": round(100.0 * n_valid / n_total, 3),
                    "n_valid": n_valid,
                    "n_total": n_total,
                    "gap_count": gaps,
                    "max_gap_frames": longest,
                }
            )
        if reference_frame is not None:
            resampled = resample_reference(
                reference_frame["time"].to_numpy(dtype=float),
                reference_frame[coordinate].to_numpy(dtype=float),
                pose_time,
            )
            for phase in used_phases:
                estimate = filtered[coordinate][phase["start"] : phase["stop"]]
                reference = resampled[phase["start"] : phase["stop"]]
                error_rmse, error_mae, n_frames = rmse_mae(estimate, reference)
                accuracy_rows.append(
                    {
                        "subject": subject,
                        "activity": activity,
                        "trial": trial,
                        "phase": phase["name"],
                        "cycle": phase["cycle"],
                        "angle": angle_name,
                        "side": side,
                        "coordinate": coordinate,
                        "rmse_deg": "" if not np.isfinite(error_rmse) else round(error_rmse, 4),
                        "mae_deg": "" if not np.isfinite(error_mae) else round(error_mae, 4),
                        "n_frames": n_frames,
                        "excluded_reason": "",
                    }
                )
        elif accuracy_reason:
            accuracy_rows.append(
                {
                    "subject": subject,
                    "activity": activity,
                    "trial": trial,
                    "phase": "whole_trial",
                    "cycle": 0,
                    "angle": angle_name,
                    "side": side,
                    "coordinate": coordinate,
                    "rmse_deg": "",
                    "mae_deg": "",
                    "n_frames": 0,
                    "excluded_reason": accuracy_reason,
                }
            )

        phase_names = sorted({phase["name"] for phase in used_phases if phase["name"] != "whole_trial"})
        for phase_name in phase_names:
            cycles = [phase for phase in used_phases if phase["name"] == phase_name]
            curves = []
            sensitive = []
            for phase in cycles:
                piece = filtered[coordinate][phase["start"] : phase["stop"]]
                window = slice_valid(valid[coordinate], phase)
                if piece.size < 2:
                    continue
                curves.append(normalize_cycle(piece))
                if window.size and float(window.mean()) >= COMPLETENESS_SENSITIVITY:
                    sensitive.append(normalize_cycle(piece))
            value = variability(curves)
            sensitive_value = variability(sensitive)
            note = ""
            if len(curves) < 2:
                note = "not estimated because fewer than two valid cycles were found"
            variability_rows.append(
                {
                    "subject": subject,
                    "activity": activity,
                    "trial": trial,
                    "phase": phase_name,
                    "angle": angle_name,
                    "side": side,
                    "coordinate": coordinate,
                    "n_cycles": len(curves),
                    "v_theta_deg": "" if not np.isfinite(value) else round(value, 4),
                    "v_theta_sensitivity_deg": ""
                    if not np.isfinite(sensitive_value)
                    else round(sensitive_value, 4),
                    "note": note,
                }
            )
    return completeness_rows, variability_rows, accuracy_rows, exclusions


COMPLETENESS_FIELDS = [
    "subject", "activity", "trial", "phase", "cycle", "angle", "side", "coordinate",
    "tc_percent", "n_valid", "n_total", "gap_count", "max_gap_frames",
]
VARIABILITY_FIELDS = [
    "subject", "activity", "trial", "phase", "angle", "side", "coordinate",
    "n_cycles", "v_theta_deg", "v_theta_sensitivity_deg", "note",
]
ACCURACY_FIELDS = [
    "subject", "activity", "trial", "phase", "cycle", "angle", "side", "coordinate",
    "rmse_deg", "mae_deg", "n_frames", "excluded_reason",
]
EXCLUSION_FIELDS = ["subject", "activity", "trial", "phase", "coordinate", "reason"]


def analyze(subject: str | None, activity: str | None) -> None:
    name_to_id = halpe_name_to_id()
    subjects = [subject] if subject else SUBJECTS
    completeness: list[dict] = []
    variability_rows: list[dict] = []
    accuracy_rows: list[dict] = []
    exclusions: list[dict] = []
    pairs: set[tuple[str, str]] = set()
    for name in subjects:
        for row in selected_trials(name):
            if row["activity"] == "static" or row["status"] != "selected":
                continue
            if activity and row["activity"] != activity:
                continue
            print(f"Analyzing {name} {row['activity']} ({row['trial']})")
            pairs.add((name, row["activity"]))
            part_c, part_v, part_a, part_e = analyze_row(name, row, name_to_id)
            completeness.extend(part_c)
            variability_rows.extend(part_v)
            accuracy_rows.extend(part_a)
            exclusions.extend(part_e)
    if not completeness:
        raise RuntimeError("No trials were analyzed. Run pose and inverse kinematics first.")
    replace_rows(RESULTS / "completeness.csv", completeness, COMPLETENESS_FIELDS, pairs)
    replace_rows(RESULTS / "variability.csv", variability_rows, VARIABILITY_FIELDS, pairs)
    replace_rows(RESULTS / "accuracy.csv", accuracy_rows, ACCURACY_FIELDS, pairs)
    replace_rows(RESULTS / "exclusions.csv", exclusions, EXCLUSION_FIELDS, pairs)
    print(f"Wrote metrics for {len({row['subject'] + row['activity'] for row in completeness})} subject-activities")


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Compute completeness, variability, and reference error.")
    parser.add_argument("--subject", choices=SUBJECTS)
    parser.add_argument("--activity", choices=["squat", "sit_to_stand", "drop_jump", "walking"])
    parser.add_argument("--data-dir", help="Study1 dataset folder. Overrides data_root.local and Data.")
    return parser.parse_args(argv)


if __name__ == "__main__":
    arguments = parse_args(sys.argv[1:])
    if arguments.data_dir:
        set_data_root(arguments.data_dir)
    analyze(arguments.subject, arguments.activity)
