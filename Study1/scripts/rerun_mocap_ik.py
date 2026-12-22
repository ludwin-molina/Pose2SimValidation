"""Recompute marker inverse kinematics when the published file crops the trial.

OpenCap drop-jump setups set a short time_range. The marker file and the
synchronized video are longer. Other activities already use the full marker
trial and are left as published.

The recomputed motion must match the published coordinates on the shared
window. Sagittal RMSE above 1 degree aborts that trial.

Examples
--------
python Study1/scripts/rerun_mocap_ik.py
python Study1/scripts/rerun_mocap_ik.py --subject subject2
"""

from __future__ import annotations

import argparse
import locale
import re
import shutil
import sys
from pathlib import Path

import study_python

study_python.use_study_environment()

import numpy as np

from study_common import (
    SUBJECTS,
    dataset_dir,
    full_duration_reference_mot,
    published_reference_mot,
    read_mot,
    selected_trials,
    set_data_root,
)

SCALED_MODEL = "LaiArnoldModified2017_poly_withArms_weldHand_scaled.osim"
SAGITTAL = (
    "hip_flexion_r",
    "hip_flexion_l",
    "knee_angle_r",
    "knee_angle_l",
    "ankle_angle_r",
    "ankle_angle_l",
)
MAX_WINDOW_RMSE_DEG = 1.0


def marker_trc(subject: str, trial: str) -> Path:
    return dataset_dir() / subject / "MarkerData" / "Mocap" / f"{trial}.trc"


def scaled_lai_model(subject: str) -> Path:
    return dataset_dir() / subject / "OpenSimData" / "Mocap" / "Model" / SCALED_MODEL


def trc_time_range(path: Path) -> tuple[float, float, int]:
    times = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split()
        if len(parts) > 2 and parts[0].isdigit():
            times.append(float(parts[1]))
    if len(times) < 2:
        raise ValueError(f"No marker samples in {path}")
    return times[0], times[-1], len(times)


def published_time_range(path: Path) -> str:
    text = path.read_text(encoding="utf-8", errors="replace")
    match = re.search(r"<time_range>\s*([^<]+)</time_range>", text)
    if match is None:
        raise ValueError(f"No time_range in {path}")
    return match.group(1).strip()


def motion_span(path: Path) -> tuple[float, float, int]:
    frame = read_mot(path)
    time = frame["time"].to_numpy(dtype=float)
    return float(time[0]), float(time[-1]), len(time)


def needs_rerun(subject: str, trial: str) -> bool:
    """True when the published setup does not cover the marker file."""
    setup = published_reference_mot(subject, trial).with_name(f"{trial}_setup_ik.xml")
    if published_time_range(setup).lower() == "-inf inf":
        return False
    start, end, _ = trc_time_range(marker_trc(subject, trial))
    mot_start, mot_end, _ = motion_span(published_reference_mot(subject, trial))
    return (mot_start - start) > 0.05 or (end - mot_end) > 0.05


def write_setup(
    subject: str,
    trial: str,
    start: float,
    end: float,
    output: Path,
) -> Path:
    source = published_reference_mot(subject, trial).with_name(f"{trial}_setup_ik.xml")
    text = source.read_text(encoding="utf-8")
    results = output.parent
    replacements = {
        "results_directory": results.resolve().as_posix(),
        "model_file": scaled_lai_model(subject).resolve().as_posix(),
        "time_range": f"{start:.8f} {end:.8f}",
        "output_motion_file": output.resolve().as_posix(),
        "marker_file": marker_trc(subject, trial).resolve().as_posix(),
    }
    for tag, value in replacements.items():
        text, count = re.subn(
            rf"(<{tag}>)[^<]*(</{tag}>)",
            rf"\g<1>{value}\g<2>",
            text,
            count=1,
        )
        if count != 1:
            raise ValueError(f"{source} has no <{tag}>")
    setup = results / f"{trial}_setup_ik.xml"
    setup.write_text(text, encoding="utf-8")
    return setup


def window_rmse(published: Path, recomputed: Path) -> dict[str, float]:
    """RMSE, in degrees, of the recomputed IK on the published time window."""
    old = read_mot(published)
    new = read_mot(recomputed)
    old_time = old["time"].to_numpy(dtype=float)
    new_time = new["time"].to_numpy(dtype=float)
    errors = {}
    for coordinate in SAGITTAL:
        if coordinate not in old.columns or coordinate not in new.columns:
            raise RuntimeError(f"{coordinate} is missing from {published.name} or {recomputed.name}")
        resampled = np.interp(old_time, new_time, new[coordinate].to_numpy(dtype=float))
        difference = resampled - old[coordinate].to_numpy(dtype=float)
        errors[coordinate] = float(np.sqrt(np.mean(difference**2)))
    return errors


def solve_trial(subject: str, trial: str) -> Path:
    destination = full_duration_reference_mot(subject, trial)
    destination.parent.mkdir(parents=True, exist_ok=True)
    start, end, samples = trc_time_range(marker_trc(subject, trial))
    if destination.is_file():
        got_start, got_end, got_samples = motion_span(destination)
        if abs(got_start - start) < 1e-3 and abs(got_end - end) < 1e-3 and got_samples == samples:
            errors = window_rmse(published_reference_mot(subject, trial), destination)
            worst = max(errors.values())
            print(
                f"{subject} {trial}: full-duration IK already covers {start:.2f}-{end:.2f} s "
                f"(window RMSE {worst:.3f} deg)"
            )
            return destination

    partial = destination.with_suffix(".mot.partial")
    if partial.exists():
        partial.unlink()
    setup = write_setup(subject, trial, start, end, partial)
    print(f"{subject} {trial}: inverse kinematics {start:.2f}-{end:.2f} s ({samples} samples)")

    import opensim

    opensim.Logger.setLevelString("Error")
    try:
        opensim.Logger.removeFileSink()
    except Exception:
        pass
    opensim.InverseKinematicsTool(str(setup)).run()
    if not partial.is_file():
        raise RuntimeError(f"Inverse kinematics did not write {partial}")

    got_start, got_end, got_samples = motion_span(partial)
    if abs(got_end - got_start) + 1e-6 < (end - start) - 0.02:
        raise RuntimeError(
            f"{subject} {trial} IK still ends early: {got_start:.3f}-{got_end:.3f} s, "
            f"markers run {start:.3f}-{end:.3f} s"
        )
    errors = window_rmse(published_reference_mot(subject, trial), partial)
    worst = max(errors, key=errors.get)
    summary = ", ".join(f"{name} {value:.3f}" for name, value in errors.items())
    print(f"{subject} {trial}: overlap RMSE deg: {summary}")
    if errors[worst] > MAX_WINDOW_RMSE_DEG:
        raise RuntimeError(
            f"{subject} {trial} does not reproduce the published window: "
            f"{worst} RMSE {errors[worst]:.3f} deg"
        )
    shutil.move(partial, destination)
    print(f"{subject} {trial}: wrote {got_samples} samples, {got_start:.2f}-{got_end:.2f} s")
    return destination


def rerun(subject: str | None, activity: str | None) -> list[Path]:
    """Recompute cropped marker IK for the selected trials."""
    locale.setlocale(locale.LC_NUMERIC, "C")
    subjects = [subject] if subject else SUBJECTS
    written = []
    for name in subjects:
        for row in selected_trials(name):
            if row["status"] != "selected" or row["activity"] == "static":
                continue
            if activity and row["activity"] != activity:
                continue
            trial = row["trial"]
            if not needs_rerun(name, trial):
                continue
            written.append(solve_trial(name, trial))
    if not written and activity not in {None, "drop_jump"}:
        print("No cropped marker IK in this selection.")
    elif not written:
        print("No cropped marker IK files needed a rerun.")
    else:
        print(f"Full-duration marker IK: {len(written)} trials")
    return written


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Recompute cropped marker inverse kinematics.")
    parser.add_argument("--subject", choices=SUBJECTS)
    parser.add_argument("--activity", choices=["squat", "sit_to_stand", "drop_jump", "walking"])
    parser.add_argument("--data-dir", help="Study1 dataset folder. Overrides data_root.local and Data.")
    return parser.parse_args(argv)


if __name__ == "__main__":
    arguments = parse_args(sys.argv[1:])
    if arguments.data_dir:
        set_data_root(arguments.data_dir)
    rerun(arguments.subject, arguments.activity)
    sys.exit(0)
