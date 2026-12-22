"""Build linked Pose2Sim projects and the recording inventory.

Videos and calibration pickles stay in the OpenCap dataset. Each Pose2Sim
input is a symlink, or a hard link when Windows refuses the symlink.
"""

from __future__ import annotations

import argparse
import csv
import sys

import study_python

study_python.use_study_environment()

import rtoml

from study_common import (
    ACTIVITIES,
    CAMERAS,
    DEMO_CONFIG,
    EXCLUDED_SUBJECTS,
    RESULTS,
    SUBJECTS,
    WORK,
    calibration_source,
    lai_model,
    effective_butterworth_cutoff_hz,
    link_file,
    selected_trials,
    session_folder,
    set_data_root,
    video_source,
)


def session_config() -> dict:
    config = rtoml.load(DEMO_CONFIG)
    config["project"]["frame_rate"] = 60
    config["project"]["frame_range"] = "all"
    config["project"]["multi_person"] = False
    config["project"]["participant_height"] = "auto"
    config["project"]["participant_mass"] = 70.0
    config["project"]["exclude_from_batch"] = []
    config["pose"]["pose_model"] = "Body_with_feet"
    config["pose"]["mode"] = "balanced"
    config["pose"]["backend"] = "onnxruntime"
    config["pose"]["device"] = "CPU"
    config["pose"]["parallel_workers_pose"] = 1
    config["pose"]["display_detection"] = False
    config["pose"]["save_video"] = "to_video"
    config["pose"]["blur_faces"] = False
    config["pose"]["overwrite_pose"] = False
    config["pose"]["output_format"] = "openpose"
    config["synchronization"]["synchronization_gui"] = False
    config["synchronization"]["display_sync_plots"] = False
    config["synchronization"]["save_sync_plots"] = False
    config["calibration"]["calibration_type"] = "convert"
    config["calibration"]["convert"]["convert_from"] = "opencap"
    config["triangulation"]["make_c3d"] = False
    config["triangulation"]["likelihood_threshold_triangulation"] = 0.3
    config["triangulation"]["min_cameras_for_triangulation"] = 2
    config["filtering"]["display_figures"] = False
    config["filtering"]["save_filt_plots"] = False
    config["filtering"]["make_c3d"] = False
    config["filtering"]["filter"] = True
    config["filtering"]["type"] = "butterworth"
    config["filtering"]["reject_outliers"] = True
    config["filtering"]["butterworth"]["cut_off_frequency"] = 6
    config["filtering"]["butterworth"]["order"] = 4
    config["kinematics"]["use_augmentation"] = False
    config["kinematics"]["use_simple_model"] = False
    config["kinematics"]["filter_ik"] = False
    config["kinematics"]["make_bvh"] = False
    config["kinematics"]["remove_individual_scaling_setup"] = False
    config["kinematics"]["remove_individual_ik_setup"] = False
    config["logging"]["use_custom_logging"] = False
    return config


def write_project(subject: str, dataset_session: str, trials: list[dict]) -> None:
    project = session_folder(subject, dataset_session)
    project.mkdir(parents=True, exist_ok=True)
    rtoml.dump(session_config(), project / "Config.toml", pretty=True)

    calibration = project / "calibration"
    calibration.mkdir(parents=True, exist_ok=True)
    for camera in CAMERAS:
        source = calibration_source(subject, dataset_session, camera)
        destination = calibration / f"{camera}_cameraIntrinsicsExtrinsics.pickle"
        kind = link_file(source, destination)
        print(f"{kind}: {destination.name} -> {source}")

    model_dir = project / "model"
    model_dir.mkdir(parents=True, exist_ok=True)
    generic = lai_model(subject)
    link_file(generic, model_dir / generic.name)

    for row in trials:
        if row["session"] != dataset_session or row["status"] != "selected":
            continue
        trial = row["trial"]
        trial_dir = project / trial
        video_dir = trial_dir / "videos"
        video_dir.mkdir(parents=True, exist_ok=True)
        link_kind = ""
        for index, camera in enumerate(CAMERAS):
            source = video_source(subject, dataset_session, camera, trial)
            link_kind = link_file(source, video_dir / f"cam{index}.avi")
        row["link_kind"] = link_kind
        sample_rate = float(row.get("fps") or 60)
        cutoff_hz = effective_butterworth_cutoff_hz(float(row["cutoff_hz"]), sample_rate)
        trial_config = {
            "project": {"frame_range": "all"},
            "filtering": {"butterworth": {"cut_off_frequency": cutoff_hz}},
        }
        rtoml.dump(trial_config, trial_dir / "Config.toml", pretty=True)
        label = f"{cutoff_hz:g} Hz"
        if cutoff_hz < float(row["cutoff_hz"]):
            label = f"{label} (nominal {row['cutoff_hz']:g} Hz, capped below Nyquist at {sample_rate:g} fps)"
        print(f"{subject} {dataset_session} {trial}: linked 5 cameras, filter {label}")


def write_inventory(rows: list[dict]) -> None:
    RESULTS.mkdir(parents=True, exist_ok=True)
    path = RESULTS / "inventory.csv"
    fieldnames = [
        "subject",
        "activity",
        "session",
        "trial",
        "status",
        "reason",
        "frames",
        "fps",
        "width",
        "height",
        "cutoff_hz",
        "link_kind",
        "extrinsics",
        "reference_mot",
    ]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Inventory written to {path}")


def prepare() -> list[dict]:
    rows = []
    for subject, reason in EXCLUDED_SUBJECTS.items():
        rows.append(
            {
                "subject": subject,
                "activity": "",
                "session": "",
                "trial": "",
                "status": "excluded",
                "reason": reason,
                "frames": "",
                "fps": "",
                "width": "",
                "height": "",
                "cutoff_hz": "",
                "link_kind": "",
                "extrinsics": "",
                "reference_mot": "",
            }
        )
    WORK.mkdir(parents=True, exist_ok=True)
    for subject in SUBJECTS:
        subject_rows = selected_trials(subject)
        rows.extend(subject_rows)
        write_project(subject, "Session0", subject_rows)
        write_project(subject, "Session1", subject_rows)
    write_inventory(rows)
    return rows


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Link Study1 videos and write the recording inventory.")
    parser.add_argument("--data-dir", help="Study1 dataset folder. Overrides data_root.local and Data.")
    return parser.parse_args(argv)


if __name__ == "__main__":
    arguments = parse_args(sys.argv[1:])
    if arguments.data_dir:
        set_data_root(arguments.data_dir)
    prepare()
