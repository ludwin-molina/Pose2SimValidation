# Study2 data

This folder is the GitHub placeholder for Study2 recordings. Place the files here, or keep them in another folder and point `Study2/data_root.local` at that folder. On the machine used to prepare the study, the local copy is `D:\Data\KneeFlex`.

Only raw recordings belong here: camera videos and the recorded EMG. Calibration, triangulated markers, filtered trajectories, and OpenSim files are processed outputs and stay in `Study2/work`.

```
Study2/Data/
  calibration/
    intrinsics/cam01/cam01.mp4
    intrinsics/cam02/cam02.mp4
    intrinsics/cam03/cam03.mp4
    intrinsics/cam04/cam04.mp4
    extrinsics/cam01/cam01.mp4
    extrinsics/cam02/cam02.mp4
    extrinsics/cam03/cam03.mp4
    extrinsics/cam04/cam04.mp4
  scaling/videos/cam01.mp4
  scaling/videos/cam02.mp4
  scaling/videos/cam03.mp4
  scaling/videos/cam04.mp4
  movement/videos/cam01.mp4
  movement/videos/cam02.mp4
  movement/videos/cam03.mp4
  movement/videos/cam04.mp4
  emg/right_knee_flexion.asc
```

The EMG file is a MegaWin ASCII export at 2000 Hz. The four channels, all on the right side, are vastus medialis, vastus lateralis, rectus femoris, and biceps femoris.

Keep one copy of each video. The study links those files into `Study2/work`; it does not store a second copy in the data folder.

After the files are in place, run the study from the repository root as described in [Study2/README.md](../README.md).
