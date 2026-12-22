"""Copy Pose2Sim and marker-based inverse kinematics into results/data.

The processing tree stays split by session. This export puts each activity in
one place, with both motion files side by side and one scaled model per person.

Examples
--------
python Study1/scripts/export_kinematics.py
"""

from __future__ import annotations

import csv
import shutil
import sys

import study_python

study_python.use_study_environment()

import numpy as np

from study_common import (
    RESULTS,
    SUBJECTS,
    read_mot,
    reference_mot,
    scaled_model,
    selected_trials,
    session_folder,
)

DATA = RESULTS / "data"
FOLDER_NAMES = {
    "squat": "squat",
    "sit_to_stand": "sit-to-stand",
    "drop_jump": "drop-jump",
    "walking": "walking",
}
FIELDNAMES = [
    "subject",
    "activity",
    "trial",
    "pose2sim_rows",
    "mocap_rows",
    "pose2sim_hz",
    "mocap_hz",
    "pose2sim_mot",
    "mocap_mot",
    "model",
]


def sample_rate_hz(frame) -> float:
    """Median sampling rate from the motion time column."""
    time = frame["time"].to_numpy(dtype=float)
    step = np.diff(time)
    step = step[np.isfinite(step) & (step > 0)]
    if step.size == 0:
        raise ValueError("Motion file has no positive time step")
    return float(1.0 / np.median(step))


def collect() -> list[dict]:
    """Check every selected trial and scaled model before writing anything."""
    records = []
    for subject in SUBJECTS:
        model = scaled_model(subject)
        if not model.is_file():
            raise FileNotFoundError(f"Scaled model is missing: {model}")
        for row in selected_trials(subject):
            if row["activity"] == "static" or row["status"] != "selected":
                continue
            trial = row["trial"]
            pose = session_folder(subject, row["session"]) / trial / "kinematics" / f"{trial}.mot"
            mocap = reference_mot(subject, trial)
            if not pose.is_file():
                raise FileNotFoundError(f"Pose2Sim inverse kinematics file is missing: {pose}")
            if not mocap.is_file():
                raise FileNotFoundError(f"Marker-based inverse kinematics file is missing: {mocap}")
            folder = FOLDER_NAMES[row["activity"]]
            pose_frame = read_mot(pose)
            mocap_frame = read_mot(mocap)
            records.append(
                {
                    "subject": subject,
                    "activity": folder,
                    "trial": trial,
                    "pose2sim_rows": len(pose_frame),
                    "mocap_rows": len(mocap_frame),
                    "pose2sim_hz": round(sample_rate_hz(pose_frame), 3),
                    "mocap_hz": round(sample_rate_hz(mocap_frame), 3),
                    "pose2sim_mot": f"{folder}/{subject}/pose2sim.mot",
                    "mocap_mot": f"{folder}/{subject}/mocap.mot",
                    "model": f"models/{subject}.osim",
                    "pose_source": pose,
                    "mocap_source": mocap,
                    "model_source": model,
                }
            )
    if not records:
        raise RuntimeError("No selected activity trials to export.")
    return records


def write_index(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)


def write_tree(staging: Path, records: list[dict]) -> None:
    copied_models: set[str] = set()
    rows = []
    for record in records:
        pose_dest = staging / record["pose2sim_mot"]
        mocap_dest = staging / record["mocap_mot"]
        pose_dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(record["pose_source"], pose_dest)
        shutil.copy2(record["mocap_source"], mocap_dest)
        if record["subject"] not in copied_models:
            model_dest = staging / record["model"]
            model_dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(record["model_source"], model_dest)
            copied_models.add(record["subject"])
        rows.append({key: record[key] for key in FIELDNAMES})
    write_index(staging / "index.csv", rows)


def publish(staging: Path, destination: Path) -> None:
    """Replace destination only after the staged tree is complete."""
    backup = destination.with_name(destination.name + "_previous")
    if backup.exists():
        shutil.rmtree(backup)
    if destination.exists():
        destination.rename(backup)
    try:
        staging.rename(destination)
    except Exception:
        if not destination.exists() and backup.exists():
            backup.rename(destination)
        raise
    if backup.exists():
        shutil.rmtree(backup)


def export() -> Path:
    """Rebuild results/data from the selected trials. Motion files are not resampled."""
    records = collect()
    staging = RESULTS / "_data_staging"
    if staging.exists():
        shutil.rmtree(staging)
    try:
        write_tree(staging, records)
        publish(staging, DATA)
    except Exception:
        if staging.exists():
            shutil.rmtree(staging)
        raise
    subjects = len({record["subject"] for record in records})
    print(f"Exported {len(records)} trials and {subjects} scaled models to {DATA}")
    return DATA


if __name__ == "__main__":
    export()
    sys.exit(0)
