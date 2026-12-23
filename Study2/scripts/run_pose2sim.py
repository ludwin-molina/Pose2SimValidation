"""Run Pose2Sim on the raw videos and write skeleton overlay videos."""

from __future__ import annotations

import argparse
import json
import os
import shutil
from pathlib import Path

import sys

import study_python

study_python.use_study_environment()

import rtoml

from refine_pose import REFINE_VERSION, STAMP_NAME, refine_sync, stabilize_markers
from study_paths import CAMERAS, REPO, RESULTS, WORK, enable_cuda_dlls, resolve_data_root

if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

enable_cuda_dlls()


def markers_ready(project: Path, name: str) -> bool:
    return (project / "pose-3d" / name).is_file()


def skeleton_videos_ready(project: Path) -> bool:
    pose = project / "pose"
    return all((pose / f"{camera}_pose.mp4").is_file() for camera in CAMERAS)


def pose_json_ready(project: Path) -> bool:
    pose = project / "pose"
    return all((pose / f"{camera}_json").is_dir() for camera in CAMERAS)


def zero_offset_sync(project: Path) -> None:
    """Keep camera frames aligned. Auto-sync is unreliable on the standing trial."""
    destination = project / "pose-sync"
    source = project / "pose"
    if not source.is_dir():
        raise FileNotFoundError(source)
    if destination.exists():
        shutil.rmtree(destination)
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns("*.mp4", "*_img"))
    cameras = sorted(path.name for path in destination.iterdir() if path.is_dir())
    report = {
        "offsets_frames": [0] * len(cameras),
        "cameras": cameras,
        "reason": "The four KneeFlex cameras recorded the same frame range. Offsets are forced to zero.",
    }
    (project / "sync_offsets.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"{project.name}: zero-offset sync ({len(cameras)} cameras)")


def trial_config(project: Path) -> dict:
    return {"project": {"project_dir": str(project.resolve())}}


def set_pose_workers(project: Path, workers: int) -> None:
    path = project / "Config.toml"
    config = rtoml.load(path)
    config["pose"]["parallel_workers_pose"] = workers
    config["pose"]["overwrite_pose"] = True
    rtoml.dump(config, path, pretty=True)


def estimate_pose(project: Path) -> None:
    from Pose2Sim import Pose2Sim

    config_path = project / "Config.toml"
    requested = int(rtoml.load(config_path)["pose"].get("parallel_workers_pose", 1) or 1)
    attempts = []
    for count in (requested, 2, 1):
        if count not in attempts and count >= 1:
            attempts.append(count)
    last_error = None
    for count in attempts:
        set_pose_workers(project, count)
        pose_dir = project / "pose"
        if pose_dir.exists():
            shutil.rmtree(pose_dir)
        try:
            print(f"{project.name}: pose estimation with {count} workers")
            Pose2Sim.poseEstimation(trial_config(project))
            if skeleton_videos_ready(project):
                return
            raise RuntimeError(f"Pose finished but skeleton videos are missing in {project}")
        except Exception as error:
            last_error = error
            print(f"{project.name}: pose estimation failed with {count} workers: {error}")
    raise RuntimeError(f"Pose estimation failed for {project}") from last_error


def calibration_ready(project: Path) -> bool:
    calib = project / "calibration" / "Calib_board.toml"
    if not calib.is_file():
        return False
    text = calib.read_text(encoding="utf-8")
    return "rotation" in text and "translation" in text


def run_trial(project: Path) -> None:
    previous = Path.cwd()
    os.chdir(project)
    try:
        from Pose2Sim import Pose2Sim

        config = trial_config(project)
        if calibration_ready(project):
            print(f"{project.name}: using existing Calib_board.toml")
        else:
            Pose2Sim.calibration(config)
        if skeleton_videos_ready(project) and pose_json_ready(project):
            print(f"{project.name}: using existing pose estimation and skeleton videos")
        else:
            estimate_pose(project)
        zero_offset_sync(project)
        refine_sync(project, project.name)
        Pose2Sim.personAssociation(config)
        Pose2Sim.triangulation(config)
        Pose2Sim.filtering(config)
    finally:
        os.chdir(previous)


def publish_skeleton_videos(trial: str, project: Path) -> None:
    destination = RESULTS / "skeleton" / trial
    destination.mkdir(parents=True, exist_ok=True)
    for camera in CAMERAS:
        source = project / "pose" / f"{camera}_pose.mp4"
        if not source.is_file():
            raise FileNotFoundError(f"Missing skeleton video: {source}")
        shutil.copy2(source, destination / f"{camera}_pose.mp4")
        print(f"{trial}: wrote {destination / f'{camera}_pose.mp4'}")


def store_calibration(project: Path) -> None:
    source = project / "calibration" / "Calib_board.toml"
    if not source.is_file():
        return
    destination = WORK / "camera_params" / "Calib_board.toml"
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.is_file() and source.samefile(destination):
        return
    if source.resolve() == destination.resolve():
        return
    shutil.copy2(source, destination)


def markers_refined(project: Path) -> bool:
    stamp = project / STAMP_NAME
    if not stamp.is_file():
        return False
    payload = json.loads(stamp.read_text(encoding="utf-8"))
    return int(payload.get("refine_version", 0)) >= REFINE_VERSION


def update_trial_thresholds(project: Path) -> None:
    path = project / "Config.toml"
    config = rtoml.load(path)
    config["personAssociation"]["single_person"]["reproj_error_threshold_association"] = 20
    config["triangulation"]["reproj_error_threshold_triangulation"] = 15
    rtoml.dump(config, path, pretty=True)


def ensure_markers(force: bool = False) -> None:
    resolve_data_root()
    trials = {
        "scaling": "scaling_filt_butterworth.trc",
        "movement": "movement_filt_butterworth.trc",
    }
    rebuilt = False
    for trial, marker_name in trials.items():
        project = WORK / trial
        if not project.is_dir():
            raise FileNotFoundError(f"Prepare the session first: {project}")
        ready = (
            markers_ready(project, marker_name)
            and skeleton_videos_ready(project)
            and markers_refined(project)
        )
        if ready and not force:
            print(f"{trial}: using existing markers and skeleton videos")
            publish_skeleton_videos(trial, project)
            continue
        print(f"{trial}: running Pose2Sim")
        update_trial_thresholds(project)
        run_trial(project)
        produced = [
            path
            for path in (project / "pose-3d").glob("*filt_butterworth.trc")
            if path.name != marker_name
        ]
        if not produced:
            raise FileNotFoundError(f"Pose2Sim did not write a filtered TRC in {project / 'pose-3d'}")
        source = max(produced, key=lambda path: path.stat().st_mtime)
        target = project / "pose-3d" / marker_name
        target.write_bytes(source.read_bytes())
        store_calibration(project)
        publish_skeleton_videos(trial, project)
        print(f"{trial}: wrote {target}")
        rebuilt = True
    if rebuilt or force:
        stabilize_markers()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()
    ensure_markers(force=args.force)


if __name__ == "__main__":
    main()
