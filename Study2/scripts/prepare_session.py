"""Link the raw KneeFlex recordings into Pose2Sim work folders."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import study_python

study_python.use_study_environment()

import rtoml

from study_paths import (
    CAMERAS,
    DEMO_CONFIG,
    PARTICIPANT_HEIGHT_M,
    PARTICIPANT_MASS_KG,
    WORK,
    link_file,
    pose_device,
    require_file,
    resolve_data_root,
)


def pose_config() -> dict:
    device, workers, reason = pose_device()
    print(f"Pose device: {device} ({reason})")
    config = rtoml.load(DEMO_CONFIG)
    config["project"]["frame_rate"] = "auto"
    config["project"]["frame_range"] = "all"
    config["project"]["multi_person"] = False
    config["project"]["participant_height"] = PARTICIPANT_HEIGHT_M
    config["project"]["participant_mass"] = PARTICIPANT_MASS_KG
    config["pose"]["pose_model"] = "Body_with_feet"
    config["pose"]["mode"] = "performance"
    config["pose"]["det_frequency"] = 1
    config["pose"]["backend"] = "onnxruntime"
    config["pose"]["device"] = device
    config["pose"]["parallel_workers_pose"] = workers
    config["pose"]["display_detection"] = False
    config["pose"]["save_video"] = "to_video"
    config["pose"]["overwrite_pose"] = True
    config["pose"]["blur_faces"] = False
    config["pose"]["average_likelihood_threshold"] = 0.5
    config["pose"]["handle_LR_swap"] = False
    config["pose"]["undistort_points"] = False
    config["synchronization"]["synchronization_gui"] = False
    config["synchronization"]["display_sync_plots"] = False
    config["synchronization"]["save_sync_plots"] = False
    config["calibration"]["calibration_type"] = "calculate"
    calculate = config["calibration"]["calculate"]
    calculate["save_debug_images"] = False
    calculate["intrinsics"]["overwrite_intrinsics"] = False
    calculate["intrinsics"]["intrinsics_extension"] = "mp4"
    calculate["intrinsics"]["show_detection_intrinsics"] = False
    calculate["extrinsics"]["calculate_extrinsics"] = True
    calculate["extrinsics"]["extrinsics_method"] = "chess_static"
    calculate["extrinsics"]["extrinsics_extension"] = "mp4"
    calculate["extrinsics"]["show_reprojection_error"] = False
    config["personAssociation"]["single_person"]["likelihood_threshold_association"] = 0.4
    config["personAssociation"]["single_person"]["reproj_error_threshold_association"] = 25
    config["triangulation"]["likelihood_threshold_triangulation"] = 0.4
    config["triangulation"]["reproj_error_threshold_triangulation"] = 25
    config["triangulation"]["handle_LR_swap"] = False
    config["triangulation"]["undistort_points"] = False
    config["triangulation"]["interp_if_gap_smaller_than"] = 15
    config["triangulation"]["interpolation"] = "cubic"
    config["triangulation"]["fill_large_gaps_with"] = "last_value"
    config["triangulation"]["make_c3d"] = False
    config["filtering"]["reject_outliers"] = True
    config["filtering"]["filter"] = True
    config["filtering"]["type"] = "butterworth"
    config["filtering"]["display_figures"] = False
    config["filtering"]["save_filt_plots"] = False
    config["filtering"]["make_c3d"] = False
    config["filtering"]["butterworth"]["cut_off_frequency"] = 4
    config["filtering"]["butterworth"]["order"] = 4
    config["kinematics"]["use_augmentation"] = False
    config["kinematics"]["use_simple_model"] = False
    config["logging"]["use_custom_logging"] = False
    return config


def link_calibration(data_root: Path, project: Path) -> None:
    calib_src = data_root / "calibration"
    calib_dst = project / "calibration"
    processed = WORK / "camera_params" / "Calib_board.toml"
    if processed.is_file():
        link_file(processed, calib_dst / "Calib_board.toml")
        config = rtoml.load(project / "Config.toml")
        config["calibration"]["calculate"]["extrinsics"]["calculate_extrinsics"] = False
        rtoml.dump(config, project / "Config.toml", pretty=True)
    for camera in CAMERAS:
        index = camera[-2:]
        intrinsic = require_file(calib_src / "intrinsics" / camera / f"{camera}.mp4")
        extrinsic = require_file(calib_src / "extrinsics" / camera / f"{camera}.mp4")
        link_file(intrinsic, calib_dst / "intrinsics" / f"int_cam{index}" / f"{camera}.mp4")
        link_file(extrinsic, calib_dst / "extrinsics" / f"ext_cam{index}" / f"{camera}.mp4")


def link_videos(data_root: Path, project: Path, trial: str) -> None:
    for camera in CAMERAS:
        source = require_file(data_root / trial / "videos" / f"{camera}.mp4")
        link_file(source, project / "videos" / f"{camera}.mp4")


def prepare(data_root: Path | None = None) -> Path:
    root = resolve_data_root(data_root)
    require_file(root / "emg" / "right_knee_flexion.asc")
    WORK.mkdir(parents=True, exist_ok=True)
    config = pose_config()
    for trial in ("scaling", "movement"):
        project = WORK / trial
        project.mkdir(parents=True, exist_ok=True)
        rtoml.dump(config, project / "Config.toml", pretty=True)
        link_calibration(root, project)
        link_videos(root, project, trial)
        print(f"{trial}: raw videos linked")
    shutil.copy2(root / "emg" / "right_knee_flexion.asc", WORK / "right_knee_flexion.asc")
    print(f"Data root: {root}")
    print(f"Work folder: {WORK}")
    return root


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, default=None)
    args = parser.parse_args()
    prepare(args.data_root)


if __name__ == "__main__":
    main()
