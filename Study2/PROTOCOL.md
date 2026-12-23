# Protocol: seated knee flexion with chair contact and EMG

## Question

When a scaled Gait2392 model with chair contact tracks the seated knee-flexion trial, do the estimated excitations of vastus medialis, vastus lateralis, rectus femoris, and biceps femoris follow the recorded EMG envelopes?

## Recordings

One participant, height 1.84 m, mass 90 kg, wore a 3 kg cuff on the right shank. Four cameras recorded a standing scaling trial and one seated trial of 33.7 s at 30 Hz. The seated trial contains four right-knee flexion-extension cycles. The left knee stayed flexed. EMG was recorded at 2000 Hz on the right side only. The EMG file is 91 s long and contains more bursts than the video trial. No MVC trial and no hardware sync pulse were stored.

The raw videos and EMG belong in the Study2 data folder described in [Data/README.md](Data/README.md). Calibration files and filtered HALPE trajectories are processed outputs and stay in `Study2/work`. If those trajectories are absent, Pose2Sim rebuilds them from the videos.

## Pose2Sim and Gait2392

Camera calibration uses the checkerboard videos. Pose estimation uses RTMPose `Body_with_feet`, mode `performance`, with person detection on every frame, backend `onnxruntime`. If CUDA is available, pose estimation runs on the GPU. Pose2Sim writes one skeleton overlay video per camera. The four cameras keep the same frame index; automatic synchronization is not applied, because the standing trial has too little motion for a reliable offset. Camera 1 also sees a second person in the background, so only the larger detection is kept. On the seated trial, camera 3 has a stable image offset relative to the other cameras. That offset is measured from the torso keypoints of cameras 1, 2 and 4, and the same shift is removed from every camera-3 keypoint before triangulation. The standing trial is left unshifted, because its cameras already agree and a small correction shortened the reconstructed feet. After filtering, the standing and seated hip markers are placed back on the standing pelvis width, because the detections otherwise pull the hips farther apart than the scaled model. The seated pelvis markers are then filtered at 2 Hz and held at the median pelvis height, the planted left-foot markers are held at their trial median, and the limb segment lengths are restored to the standing medians. Association drops keypoints below likelihood 0.4 and keeps a camera when the reprojection error stays within 20 px. Triangulation keeps a camera when the reprojection error stays within 15 px. Left and right limbs are kept as detected, because swapping them can place a standing leg on the opposite side while the reprojection error stays low. Short gaps are filled with cubic interpolation. The triangulated markers are low-pass filtered at 4 Hz. Segment lengths are then held at the standing medians and the markers are filtered again at 4 Hz. On the seated trial the planted left-foot markers are filtered again at 2 Hz. Before OpenSim, the standing markers are shifted so the floor is Y = 0. The seated markers use the same lab shift, then a vertical correction so the lowest planted left-foot marker matches that floor. Gait2392 is scaled on the quietest two seconds of the standing trial with a HALPE marker set. Marker placement is applied on that same window, with pelvis rotation held near 180 deg. That rotation is written in radians, because OpenSim coordinate tasks use radians.

## Seated inverse kinematics

The earlier Gait2392 solution stored sitting as pelvis tilt near -62 deg and hip flexion near 5-19 deg. That pose is rejected. Inverse kinematics now tracks the hips with a high weight and holds pelvis tilt and the lumbar coordinates near zero so that sitting appears as hip flexion. Head, nose, neck and shoulder markers are left out of the seated solve. The seated HALPE torso is about 19 cm shorter than the standing torso, so those markers cannot be reached by the scaled rigid model and they otherwise dominate the marker RMS. Distal foot markers keep a low weight, subtalar and MTP stay near neutral, the left ankle is held near its initial seated angle so later plantarflexion does not drive the left toe through the floor, and pelvis height is held near the first seated frame so the seat contacts stay shallow. The solved coordinates are low-pass filtered at 4 Hz to reduce vibration from pose-estimation error. The motion is accepted only when:

- mean right and left hip flexion are between 70 and 110 deg
- mean pelvis tilt and lumbar extension stay within 25 deg of zero
- mean pelvis height is above 0.40 m
- the right knee shows four flexion peaks
- the left knee remains flexed
- the filtered right-knee trace stays smooth from frame to frame
- mean marker RMS stays at or below 6.5 cm

## Seated model

The scaled model receives Hunt-Crossley contact spheres on the pelvis and the proximal posterior thighs, a seat plane, floor spheres under the heels and toes, a floor plane, and a 3 kg cuff welded to the right tibia. Distal thigh spheres are not used, because the knees sit near the table edge and those spheres drop when the knee moves. The initial pose is the first inverse-kinematics frame. Seat spheres are placed so their bottoms share one height on that pose, and the seat plane sits on those bottoms. Heel and toe spheres are placed so their bottoms sit on the floor on that pose. The trial starts in contact and without penetration. Seat stiffness is 8e4 N/m^1.5 with dissipation 2.5; floor stiffness is 1e5 with dissipation 2.0. All coordinates stay unlocked for tracking.

## Muscle excitation

OpenSim MocoTrack follows the seated inverse-kinematics states with DeGroote-Fregly muscles and modest reserve actuators. Contact forces are not treated as controls. The aligned 33.7 s trial is solved in 1 s windows with 0.1 s overlap, a 0.05 s mesh, and trapezoidal transcription, because one contact-rich problem for the whole trial is too large. Muscle controls are exported by name: `vas_med_r`, `vas_lat_r`, `rect_fem_r`, and `bifemlh_r`. Torque-driven tracking is not used for the EMG comparison.

## EMG processing and alignment

The MegaWin header is parsed for `SamplingFreq` and `FirstSampleTime`, and all four channels are kept. Each channel is band-pass filtered at 20-450 Hz, rectified, and low-pass filtered at 6 Hz. MATLAB runs those filters on the GPU when one is available. Envelope figures use that sampling frequency for the time axis and are drawn at 100 Hz. Because no MVC is available, each envelope is normalized to its peak in the analysed window. Gait2392 keeps the Thelen muscle names, so the comparison uses `vas_med_r`, `vas_lat_r`, `rect_fem_r`, and `bifemlh_r`.

The video trial is aligned to EMG by correlating right-knee flexion with the mean quadriceps envelope and by matching the four knee-flexion peaks to EMG bursts. The score is the correlation minus 0.05 times the mean peak-timing error. The best offset is accepted only when that score is at least 0.30 and the next distinct window is at least 0.02 lower. EMG outside the overlapping 33.7 s window is excluded. If the match is not unique, the comparison stops and the candidate windows are reported.

## Outcomes

For each muscle the study reports Pearson correlation, RMSE, and peak-timing error between the normalized EMG envelope and the normalized Moco excitation, plus an overlay figure. These values describe this one trial. They are not a population estimate.
