# Study1 data

This folder holds the input files for Study1. Study1 reads `Data` unless a local `data_root.local` file points somewhere else. Study2 keeps its own raw recordings in `Study2/Data`, as described in [Study2/Data/README.md](../Study2/Data/README.md).

The analysis needs the OpenCap laboratory validation dataset (Uhlrich et al., 2023), with RGB videos. Place the participant folders directly in `Data`:

```
Data/
  subject2/
  subject3/
  subject4/
  subject5/
  subject6/
  subject7/
  subject8/
  subject9/
  subject10/
  subject11/
```

Each participant folder used by the study must contain:

- `VideoData/Session0/` and `VideoData/Session1/`, with Cam0–Cam4
- `cameraIntrinsicsExtrinsics.pickle` in each camera folder
- synchronized trial videos named `<trial>_syncdWithMocap.avi`
- `MarkerData/Mocap/<trial>.trc`
- `OpenSimData/Mocap/IK/<trial>.mot` and the matching `<trial>_setup_ik.xml`
- `OpenSimData/Mocap/Model/LaiArnoldModified2017_poly_withArms_weldHand_generic.osim`
- `OpenSimData/Mocap/Model/LaiArnoldModified2017_poly_withArms_weldHand_scaled.osim`

`subject6` has no videos and is excluded. Keep the original folder names. Do not copy these files into `Study1/work`; the study links them.

After the files are in `Data`, run the study from the repository root:

```powershell
.\Study1\.venv\Scripts\Activate.ps1
python Study1/scripts/run_study.py
```
