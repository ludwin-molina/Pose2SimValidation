"""Pose estimation, calibration, triangulation, scaling, and inverse kinematics.

Skeleton videos are written during pose estimation. The synchronized cuts are
not shifted. The model scaled on static1 is reused for every activity,
including walking, which keeps its own Session1 extrinsics.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import study_python

study_python.use_study_environment()

import rtoml

from study_common import (
    CAMERAS,
    RESULTS,
    SUBJECTS,
    effective_butterworth_cutoff_hz,
    enable_cuda_dlls,
    filtered_trc,
    pose_device,
    scaled_model,
    selected_trials,
    session_folder,
)

enable_cuda_dlls()


def update_pose_settings(project: Path, device: str, workers: int, overwrite: bool) -> None:
    path = project / "Config.toml"
    config = rtoml.load(path)
    config["pose"]["device"] = device
    config["pose"]["backend"] = "onnxruntime"
    config["pose"]["parallel_workers_pose"] = workers
    config["pose"]["display_detection"] = False
    config["pose"]["save_video"] = "to_video"
    config["pose"]["overwrite_pose"] = overwrite
    config["pose"]["blur_faces"] = False
    rtoml.dump(config, path, pretty=True)


def skeleton_videos(trial_dir: Path) -> list[Path]:
    pose = trial_dir / "pose"
    return [pose / f"cam{index}_pose.mp4" for index in range(len(CAMERAS))]


def pose_is_complete(trial_dir: Path) -> bool:
    pose = trial_dir / "pose"
    if not pose.is_dir():
        return False
    json_dirs = [path for path in pose.iterdir() if path.is_dir() and path.name.endswith("_json")]
    if len(json_dirs) < len(CAMERAS):
        return False
    return all(path.is_file() and path.stat().st_size > 0 for path in skeleton_videos(trial_dir))


def calibration_is_complete(project: Path) -> bool:
    folder = project / "calibration"
    return folder.is_dir() and any(folder.glob("*.toml"))


def convert_calibration(project: Path) -> None:
    if calibration_is_complete(project):
        print(f"Calibration already converted: {project}")
        return
    from Pose2Sim import Pose2Sim

    previous = Path.cwd()
    os.chdir(project)
    try:
        print(f"Converting OpenCap extrinsics in {project}")
        Pose2Sim.calibration()
    finally:
        os.chdir(previous)
    if not calibration_is_complete(project):
        raise RuntimeError(f"OpenCap conversion did not write a calibration toml in {project}")


def zero_offset_sync(trial_dir: Path) -> None:
    """Copy pose JSON across cameras without shifting frames."""
    destination = trial_dir / "pose-sync"
    report_path = trial_dir / "sync_offsets.json"
    if destination.is_dir() and report_path.is_file():
        stored = json.loads(report_path.read_text(encoding="utf-8"))
        if stored.get("offsets_frames") and set(stored["offsets_frames"]) == {0}:
            print(f"Zero-offset sync already present: {trial_dir.name}")
            return
    source = trial_dir / "pose"
    if not source.is_dir():
        raise FileNotFoundError(source)
    if destination.exists():
        shutil.rmtree(destination)
    shutil.copytree(
        source,
        destination,
        ignore=shutil.ignore_patterns("*.mp4", "*_img"),
    )
    cameras = sorted(path.name for path in destination.iterdir() if path.is_dir())
    report = {
        "offsets_frames": [0] * len(cameras),
        "cameras": cameras,
        "reason": "Input videos are the syncdWithMocap cuts. Offsets are forced to zero.",
    }
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Zero-offset sync: {trial_dir.name} ({len(cameras)} cameras)")


def estimate_pose(project: Path, trial: str, device: str) -> None:
    from Pose2Sim import Pose2Sim

    trial_dir = project / trial
    if pose_is_complete(trial_dir):
        print(f"Pose and skeleton videos already present: {trial}")
        return
    pose_dir = trial_dir / "pose"
    json_ready = pose_dir.is_dir() and len(list(pose_dir.glob("*_json"))) >= len(CAMERAS)
    overwrite = json_ready and not pose_is_complete(trial_dir)
    if overwrite and pose_dir.exists():
        print(f"Pose JSON exists for {trial} but skeleton videos do not. Re-running pose.")
    workers = len(CAMERAS) if device == "CUDA" else 1
    attempts = [workers, 2, 1] if device == "CUDA" else [1]
    seen = []
    last_error = None
    for count in attempts:
        if count in seen or count < 1:
            continue
        seen.append(count)
        update_pose_settings(project, device, count, overwrite=overwrite or count != attempts[0])
        try:
            print(f"Pose estimation {trial} on {device} with {count} workers")
            Pose2Sim.poseEstimation(str(trial_dir / "Config.toml"))
            if pose_is_complete(trial_dir):
                print(f"Skeleton videos written in {trial_dir / 'pose'}")
                return
            raise RuntimeError(f"Pose finished but skeleton videos are missing for {trial}")
        except Exception as error:
            last_error = error
            print(f"Pose estimation {trial} failed with {count} workers: {error}")
            if pose_dir.exists():
                shutil.rmtree(pose_dir)
            overwrite = True
    raise RuntimeError(f"Pose estimation failed for {trial}") from last_error


def apply_safe_filter_cutoff(trial_dir: Path) -> None:
    """Pose2Sim uses int cutoffs; at 60 fps a nominal 30 Hz DJ filter must sit below Nyquist."""
    config_path = trial_dir / "Config.toml"
    config = rtoml.load(config_path)
    butterworth = config.setdefault("filtering", {}).setdefault("butterworth", {})
    nominal = float(butterworth.get("cut_off_frequency", 6))
    pose3d = trial_dir / "pose-3d"
    raw_paths = [path for path in pose3d.glob("*.trc") if "filt" not in path.name]
    if not raw_paths:
        return
    from Pose2Sim.common import read_trc

    _, _, time_col, _, _ = read_trc(str(raw_paths[0]))
    sample_rate = float(1 / time_col.diff().mean())
    effective = effective_butterworth_cutoff_hz(nominal, sample_rate)
    if effective < nominal - 1e-6:
        print(
            f"{trial_dir.name}: filter cutoff {nominal:g} Hz -> {effective:g} Hz "
            f"at {sample_rate:g} Hz sampling"
        )
    butterworth["cut_off_frequency"] = effective
    rtoml.dump(config, config_path, pretty=True)


def reconstruct(trial_dir: Path) -> None:
    from Pose2Sim import Pose2Sim

    if filtered_trc_exists(trial_dir):
        print(f"Filtered TRC already present: {trial_dir.name}")
        return
    config = str(trial_dir / "Config.toml")
    zero_offset_sync(trial_dir)
    print(f"Person association, triangulation, and filtering: {trial_dir.name}")
    Pose2Sim.personAssociation(config)
    Pose2Sim.triangulation(config)
    apply_safe_filter_cutoff(trial_dir)
    Pose2Sim.filtering(config)
    filtered_trc(trial_dir)


def filtered_trc_exists(trial_dir: Path) -> bool:
    pose3d = trial_dir / "pose-3d"
    if not pose3d.is_dir():
        return False
    return any(
        "filt" in path.name and "_LSTM" not in path.name and "_scaling" not in path.name
        for path in pose3d.glob("*.trc")
    )


def scale_static(project: Path) -> Path:
    from Pose2Sim import Pose2Sim

    trial_dir = project / "static1"
    try:
        model = scaled_model(trial_dir.parents[1].name)
        if model.is_file():
            print(f"Scaled model already present: {model}")
            return model
    except FileNotFoundError:
        pass
    print("Scaling the Pose2Sim full-body model on static1")
    Pose2Sim.kinematics(str(trial_dir / "Config.toml"))
    model = scaled_model(project.parent.name)
    print(f"Scaled model: {model}")
    return model


def run_inverse_kinematics(trial_dir: Path, model: Path) -> Path:
    """Inverse kinematics on the static-scaled model. Does not scale again."""
    output = trial_dir / "kinematics" / f"{trial_dir.name}.mot"
    if output.is_file() and output.stat().st_size > 0:
        print(f"Inverse kinematics already present: {output.name}")
        return output

    import locale
    import xml.etree.ElementTree as etree

    import opensim

    from Pose2Sim.kinematics import get_IK_Setup, get_opensim_setup_dir
    from study_common import filtered_trc as find_trc

    trc = find_trc(trial_dir)
    kinematics_dir = trial_dir / "kinematics"
    kinematics_dir.mkdir(parents=True, exist_ok=True)
    setup_dir = get_opensim_setup_dir()
    locale.setlocale(locale.LC_NUMERIC, "C")
    opensim.Logger.setLevelString("Info")
    try:
        opensim.Logger.removeFileSink()
    except Exception:
        pass
    opensim.Logger.addFileSink(str(kinematics_dir / "opensim_logs.txt"))
    opensim.ModelVisualizer.addDirToGeometrySearchPaths(str(setup_dir / "Geometry"))

    from Pose2Sim.common import read_trc

    _, _, time_col, _, _ = read_trc(str(trc))
    start_time = float(time_col.iloc[0])
    end_time = float(time_col.iloc[-1])
    ik_tree = etree.parse(get_IK_Setup("HALPE_26", setup_dir))
    ik_root = ik_tree.getroot()
    ik_root.find(".//model_file").text = str(model.resolve())
    ik_root.find(".//time_range").text = f"{start_time} {end_time}"
    ik_root.find(".//output_motion_file").text = str(output.resolve())
    ik_root.find(".//marker_file").text = str(trc.resolve())
    setup_path = kinematics_dir / f"{trial_dir.name}_ik_setup.xml"
    ik_tree.write(setup_path, xml_declaration=True, encoding="utf-8")
    print(f"Inverse kinematics {trial_dir.name} with {model.name}")
    opensim.InverseKinematicsTool(str(setup_path)).run()
    if not output.is_file():
        raise RuntimeError(f"Inverse kinematics did not write {output}")
    return output


def link_scaled_model(subject: str, model: Path) -> None:
    from study_common import link_file

    destination = session_folder(subject, "Session1") / "model" / "scaled_on_static1.osim"
    link_file(model, destination)
    print(f"Linked scaled model into the walking project: {destination}")


def process_trial(subject: str, row: dict, device: str, model: Path | None) -> Path | None:
    if row["status"] != "selected":
        print(f"Skipping {subject} {row['activity']}: {row['reason']}")
        return model
    project = session_folder(subject, row["session"])
    trial = row["trial"]
    trial_dir = project / trial
    convert_calibration(project)
    estimate_pose(project, trial, device)
    reconstruct(trial_dir)
    if row["activity"] == "static":
        model = scale_static(project)
        link_scaled_model(subject, model)
        return model
    if model is None or not model.is_file():
        raise RuntimeError(f"Scale static1 before inverse kinematics of {trial}")
    run_inverse_kinematics(trial_dir, model)
    return model


def rows_to_run(subject: str, activity: str | None) -> list[dict]:
    rows = [row for row in selected_trials(subject) if row["status"] == "selected"]
    if activity is None:
        return rows
    wanted = {"static", activity}
    return [row for row in rows if row["activity"] in wanted]


def run(subject: str | None, activity: str | None) -> None:
    device, workers, reason = pose_device()
    print(f"Pose device: {device} ({reason}); requested workers: {workers}")
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "pose_device.txt").write_text(f"{device}\n{reason}\n", encoding="utf-8")
    subjects = [subject] if subject else SUBJECTS
    for name in subjects:
        model = None
        static_kinematics = session_folder(name, "Session0") / "static1" / "kinematics"
        if static_kinematics.is_dir() and list(static_kinematics.glob("*.osim")):
            try:
                model = scaled_model(name)
            except FileNotFoundError:
                model = None
        for row in rows_to_run(name, activity):
            model = process_trial(name, row, device, model)


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run Pose2Sim on the selected OpenCap trials.")
    parser.add_argument("--subject", choices=SUBJECTS)
    parser.add_argument(
        "--activity",
        choices=["squat", "sit_to_stand", "drop_jump", "walking"],
        help="Also processes static1 when the scaled model is missing.",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    arguments = parse_args(sys.argv[1:])
    run(arguments.subject, arguments.activity)
