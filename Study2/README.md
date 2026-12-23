# Study2: seated knee flexion, chair contact, and EMG

This study estimates right-leg muscle excitations for one participant who sat and flexed the right knee four times. Four cameras recorded the movement. Surface EMG was recorded from vastus medialis, vastus lateralis, rectus femoris, and biceps femoris. A 3 kg cuff was worn on the right shank.

The protocol is [PROTOCOL.md](PROTOCOL.md). Pose2Sim's manual is [docs/Pose2Sim.md](../docs/Pose2Sim.md). Study1, the OpenCap validation, is described in the repository [README.md](../README.md).

## Data

Place the raw recordings in `Study2/Data` as described in [Data/README.md](Data/README.md). On the machine used to prepare this study, `Study2/data_root.local` points to `D:\Data\KneeFlex`. That folder holds only the videos and the recorded EMG. The study links those files into `Study2/work`; it does not keep a second copy of the videos in the data folder.

## How to run it

Kinematics use Python and Pose2Sim. If `CUDAExecutionProvider` is available, pose estimation runs on CUDA. Pose2Sim writes a skeleton overlay video for each camera in `Study2/results/skeleton`. Scaling, inverse kinematics, the seated model, MocoTrack, and the EMG comparison run in MATLAB R2026b with OpenSim 4.5. MATLAB uses the GPU for EMG filtering when Parallel Computing Toolbox can see it.

From the repository root:

```powershell
python Study2/scripts/prepare_session.py
python Study2/scripts/run_pose2sim.py
matlab -batch "addpath('Study2/opensim'); run_study('skip-kinematics')"
```

Or run the MATLAB entry point, which calls the Python kinematics steps first:

```powershell
matlab -batch "addpath('Study2/opensim'); run_study()"
```

Separate analysis steps:

```powershell
python Study2/scripts/prepare_session.py
python Study2/scripts/run_pose2sim.py
matlab -batch "addpath('Study2/opensim'); scale_and_ik; check_ik; build_seated_model; compare_emg('align'); run_moco_track; compare_emg('compare')"
```

`run_study('skip-moco')` stops after alignment and writes the EMG envelope figure. `python Study2/scripts/run_pose2sim.py --force` rebuilds pose estimation and the skeleton videos. If pose JSON already exists, the same command keeps those detections, restores camera 3 on the seated trial, and rewrites the filtered markers.

## Where the files go

| Path | Contents |
|---|---|
| `Study2/Data/` | GitHub placeholder for the raw videos and EMG |
| `Study2/scripts/` | Session preparation and Pose2Sim kinematics |
| `Study2/opensim/` | Gait2392, HALPE marker set, scale/IK, seated model, MocoTrack, EMG comparison |
| `Study2/work/` | Linked Pose2Sim projects, calibration, markers, and OpenSim outputs. Not committed |
| `Study2/results/` | Alignment note, EMG envelope figure, and skeleton videos. The Moco comparison is written only after `compare_emg('compare')` |
