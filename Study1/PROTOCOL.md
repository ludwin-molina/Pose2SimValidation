# Protocol: Pose2Sim kinematics on the OpenCap validation videos

This is the operational protocol for the study. The original conference proposal remains in `ICCC_2027_proposal.md`. The choices below replace the parts of that proposal that do not match the available data or the agreed analysis.

## Question

How do movement task and movement phase affect pose-tracking completeness, within-participant variability, and error against marker-based motion capture for sagittal hip, knee, and ankle flexion estimated with Pose2Sim?

## Participants and recordings

The source dataset is the OpenCap laboratory validation set (Uhlrich et al., 2023; local copy of the paper: `OpenCap_validation_paper.pdf`; short dataset note: `OpenCap_dataset_notes.txt`). The files belong in `Data`, as described in [Data/README.md](../Data/README.md). Files in that folder are never copied or moved. Each file Pose2Sim reads is a symbolic link, or a hard link if Windows refuses the symlink.

Participants with video are subject2, subject3, subject4, subject5, subject7, subject8, subject9, subject10, and subject11. subject6 shared no videos and is excluded.

One normal recording is analyzed per person and activity. Modified trials are excluded by name: `Asym`, `TS`, and `weakLegs`. The checkerboard clips named `extrinsics` are not analyzed.

| Activity | Session | Selected file |
|---|---|---|
| Squat | Session0 | `squats1` |
| Sit-to-stand | Session0 | `STS1` |
| Drop vertical jump | Session0 | Lowest `DJ` plus digits only (`DJ1`, otherwise `DJ2`, and so on) |
| Walking | Session1 | Lowest `walking` plus digits only (`walking1`, otherwise `walking2`, and so on) |

The video is `<trial>_syncdWithMocap.avi` from Cam0 through Cam4. A missing camera excludes that trial. `static1` in Session0 is used only to scale the body model. It is not an outcome.

## Camera calibration

Each camera has one `cameraIntrinsicsExtrinsics.pickle` per session. These pickles contain the extrinsic rotation and translation. They were checked on disk:

- Every participant with video has ten pickles (five cameras by two sessions). subject6 has none.
- There is no extrinsic file inside a trial folder.
- Intrinsics match between Session0 and Session1 for the same phone. Extrinsics do not. They also differ across participants.
- Squat, sit-to-stand, drop jump, and static therefore share that participant's Session0 extrinsics, because that is the only set stored for that scene. Walking uses only that participant's Session1 extrinsics.

Pose2Sim converts those five pickles with `calibration_type = convert` and `convert_from = opencap`. Translation in the pickle is in millimetres; the converter divides by 1000. A walking project never reuses Session0 extrinsics, and one participant never reuses another participant's pickles.

`mocapToVideoTransform.yaml` is a motion-capture-to-video transform. It is not a camera extrinsic and is not used.

## Pose estimation and model

Pose estimation uses one fixed setting: RTMPose `Body_with_feet`, mode `balanced`, backend `onnxruntime`. If `CUDAExecutionProvider` is available, pose estimation runs on CUDA with one worker per camera and `display_detection = false`. If it is not available, the same model runs on CPU. Triangulation, filtering, and inverse kinematics stay on CPU.

Each camera writes a skeleton video (`cam0_pose.mp4` through `cam4_pose.mp4`) during pose estimation. Faces are not blurred. The synchronized cuts are not shifted: pose files are copied to `pose-sync` with all offsets forced to zero.

The participant's Lai generic model is linked into the project:

`OpenSimData/Mocap/Model/LaiArnoldModified2017_poly_withArms_weldHand_generic.osim`

That file is the model that produced the published reference angles. Pose2Sim cannot attach its HALPE marker set to it, because the marker set includes a head marker and the Lai model has no head body. Markerless inverse kinematics therefore uses Pose2Sim's full-body model (`use_simple_model = false`, `Model_Pose2Sim_muscles_flex.osim`). The sagittal coordinates share names with the Lai reference: `hip_flexion_r`, `hip_flexion_l`, `knee_angle_r`, `knee_angle_l`, `ankle_angle_r`, and `ankle_angle_l`. The model is scaled once on `static1` and that scaled model is linked into the walking project for inverse kinematics.

Three-dimensional keypoints are low-pass filtered with a 4th-order zero-lag Butterworth at the cutoff used for that task in the OpenCap paper: walking 6 Hz, squat 4 Hz, sit-to-stand 4 Hz, drop jump 30 Hz. Synchronized videos are 60 Hz, so a nominal 30 Hz cutoff is applied as `min(30 Hz, 0.99 × Nyquist)` before filtering. Pose2Sim stores the cutoff as an integer hertz value. The inverse-kinematics angles are filtered again with the same effective cutoff before variability and error are computed. The published reference is already filtered and is not filtered again. Tracking completeness uses the raw 2D detections and does not use either filter.

## Outcomes

### Tracking completeness

For each person, task, phase, and angle:

`TC = N_valid / N_total × 100%`.

A frame is valid only when every landmark required for that angle has 2D confidence of at least 0.3 in at least two cameras. Interpolated points do not count. The HALPE landmarks are:

- Hip flexion: mid-hip, the side hip, and the side knee.
- Knee flexion: the side hip, knee, and ankle.
- Ankle flexion: the side knee, ankle, and at least one of big toe or heel.

Missing-data run lengths are stored with the completeness table. A frame can be complete for the knee and incomplete for the ankle.

### Phases

Events that are ambiguous are excluded and listed. They are not guessed.

- Walking: foot-strike and toe-off from the vertical ankle trajectory of that side. Stance, then swing. Repeated gait cycles inside the one file are the repetitions.
- Squat: cycles of sagittal knee flexion. Descent, a bottom window within 10% of the peak-to-standing range around peak flexion, and ascent.
- Sit-to-stand: sitting, rising, and standing. The return from standing to sitting is reported as lowering.
- Drop jump: flight, landing absorption until peak knee flexion, and rebound only if the knee extends again after landing. A countermovement before the drop is not invented. Variability is not estimated when fewer than two cycles exist.

### Within-participant variability

`V_theta` is the square root of the time-averaged across-cycle variance, in degrees, after each valid cycle is normalized to 101 points (0–100%). It is computed for all six sagittal coordinates. At least two valid cycles are required. A sensitivity check removes cycles whose completeness for that angle is below 80%.

### Error against the marker reference

The reference is marker-based inverse kinematics at 100 Hz, in degrees. Squat, sit-to-stand, and walking use `OpenSimData/Mocap/IK/<trial>.mot` unchanged: those setup files already set `time_range` to `-Inf Inf`, so the motion covers the marker trial. Drop jumps do not. Their published setup files restrict `time_range` to about one second inside `MarkerData/Mocap/<trial>.trc`, while the synchronized video and that marker file both cover the whole recording (about 2.3–2.9 s). Drop-jump reference angles are therefore solved again with the same scaled Lai model, the same marker tasks, and the same marker file, from the first marker sample to the last. The new files are written to `work/mocap_ik/` and are not written back into the OpenCap dataset. On the published window they must match the published coordinates; the check fails if sagittal RMSE exceeds 1°. The reference is linearly resampled onto the video clock. Time zero of the synchronized cut is the alignment. RMSE and MAE, in degrees, are reported for the six coordinates, for the whole trial and for each retained phase. These AVI files can decode a few frames short of the header frame count, so a trial stays in the accuracy table when both clocks start together and the durations differ by at most 0.25 s. A larger mismatch is recorded and that trial is left out of the accuracy table.

## Reporting

Results are written in English under `Study1/results`: an inventory (including the session whose extrinsics were used), completeness, variability, accuracy, a list of exclusions, figures, and `report.pdf`. With nine participants the summaries are descriptive. They are not population estimates.
