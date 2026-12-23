# Pose2Sim validation studies

This repository is a local checkout of [Pose2Sim](https://github.com/perfanalytics/pose2sim). `Study1` estimates 3D lower-limb kinematics from the OpenCap laboratory validation videos and compares hip, knee, and ankle flexion with the marker-based reference. `Study2` reconstructs a seated knee-flexion trial from four cameras, tracks that motion with a Gait2392 model that contacts the chair, and compares the estimated muscle excitations with the recorded EMG.

The protocol is [Study1/PROTOCOL.md](Study1/PROTOCOL.md). The original conference proposal is [Study1/ICCC_2027_proposal.md](Study1/ICCC_2027_proposal.md). The OpenCap paper is [Study1/OpenCap_validation_paper.pdf](Study1/OpenCap_validation_paper.pdf), and [Study1/OpenCap_dataset_notes.txt](Study1/OpenCap_dataset_notes.txt) is a short note on that public dataset. Pose2Sim's own manual is [docs/Pose2Sim.md](docs/Pose2Sim.md). The library remains under the BSD-3-Clause license.

## What is analyzed

Nine participants who shared video (subject2–subject5 and subject7–subject11). subject6 has no videos. One normal, motion-capture-synchronized recording per person for the squat, sit-to-stand, drop vertical jump, and walking. Modified trials are not used. Each activity is triangulated with that participant and session's camera extrinsics. `static1` only scales the model.

The analysis reads the Study1 inputs from `Data`. Place those files as described in [Data/README.md](Data/README.md). The study links them; it does not copy them.

Study2 is documented in [Study2/README.md](Study2/README.md). Its raw recordings belong in `Study2/Data`, as described in [Study2/Data/README.md](Study2/Data/README.md). Pose2Sim kinematics run in Python, on CUDA when it is available. OpenSim scaling, inverse kinematics, MocoTrack, and the EMG comparison run in MATLAB.

## How to run it

Open a terminal in this repository and activate the study environment. If another Python is used, the scripts switch to this environment before they import their packages:

```powershell
.\Study1\.venv\Scripts\Activate.ps1
python Study1/scripts/run_study.py
```

That prepares every linked session, runs pose estimation on the GPU when CUDA is available, writes one skeleton video per camera, scales the model, runs inverse kinematics, and writes metric CSVs in `Study1/results`. Publication-ready figures and tables (PDF, per `Study1/Results.md`) are written by `write_report.py` into `Study1/results/publication`, with a combined copy at `Study1/results/report.pdf`.

A single participant and activity:

```powershell
python Study1/scripts/run_study.py --subject subject2 --activity squat
```

Separate steps:

```powershell
python Study1/scripts/prepare_session.py
python Study1/scripts/run_pose2sim.py --subject subject2 --activity squat
python Study1/scripts/analyze_trials.py --subject subject2 --activity squat
python Study1/scripts/write_report.py
```

Completed trials are skipped. Five-camera pose estimation is the long step.

## Where the files go

| Path | Contents |
|---|---|
| `Study1/scripts/` | Inventory, Pose2Sim runner, phase metrics, and the report |
| `Study1/work/<subject>/session0/` | Session0 extrinsics, static trial, squat, sit-to-stand, and drop jump |
| `Study1/work/<subject>/session1/` | Session1 extrinsics and the selected walking trial |
| `Study1/results/` | Inventory, outcome CSVs, and `report.pdf` (combined manuscript package) |
| `Study1/results/publication/` | Vector PDF figures and tables (Figures 1–4, Tables 1–2), plus 300 dpi PNG previews |
| `Study1/Results.md` | Layout and caption plan for the conference figures and tables |
| `Study1/.venv/` | Python environment for the study. It is not committed |

Skeleton videos are `cam0_pose.mp4` through `cam4_pose.mp4` in each trial's `pose` folder.
