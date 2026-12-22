"""Run inventory, Pose2Sim, metrics, the English report, and the kinematics export.

Examples
--------
python Study1/scripts/run_study.py
python Study1/scripts/run_study.py --subject subject2 --activity squat
"""

from __future__ import annotations

import argparse
import sys

import study_python

study_python.use_study_environment()

from analyze_trials import analyze
from export_kinematics import export
from prepare_session import prepare
from rerun_mocap_ik import rerun
from run_pose2sim import run as run_pose
from study_common import SUBJECTS, set_data_root
from write_report import write_report


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the Pose2Sim OpenCap validation study.")
    parser.add_argument("--subject", choices=SUBJECTS)
    parser.add_argument("--activity", choices=["squat", "sit_to_stand", "drop_jump", "walking"])
    parser.add_argument("--data-dir", help="Study1 dataset folder. Overrides data_root.local and Data.")
    return parser.parse_args(argv)


def main(argv: list[str]) -> None:
    arguments = parse_args(argv)
    if arguments.data_dir:
        set_data_root(arguments.data_dir)
    prepare()
    run_pose(arguments.subject, arguments.activity)
    rerun(arguments.subject, arguments.activity)
    analyze(arguments.subject, arguments.activity)
    write_report()
    export()


if __name__ == "__main__":
    main(sys.argv[1:])
