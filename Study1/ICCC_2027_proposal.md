# Task- and Phase-Dependent Reliability of Video-Based Lower-Limb Kinematic Analysis During Functional Movements

**Proposed venue:** IEEE ICCC 2027  
**Study type:** Exploratory, repeated-measures methodological study  
**Scope:** Walking, squatting, and jumping; video-based lower-limb kinematics

## 1. Rationale and research gap

Markerless motion capture is increasingly used to estimate joint kinematics during functional movements. Existing evidence shows that validity and reliability vary by movement task, joint, and plane of motion. Global performance summaries may conceal phases where tracking is incomplete or angular trajectories are inconsistent. This study will jointly characterize **pose-tracking completeness** and **within-participant kinematic variability** across movement tasks and phases using a reproducible analysis protocol.

The proposed contribution is methodological and exploratory, not a claim that phase-dependent reliability has never been investigated. Without an independent reference system, the study will assess *consistency*, not absolute angular accuracy.

## 2. Research question

**How do movement task and movement phase influence pose-tracking completeness and the variability of lower-limb joint kinematics estimated from video?**

### Objectives

1. Quantify anatomical-landmark tracking completeness by task and movement phase.
2. Evaluate within-participant variability of sagittal-plane knee kinematics across repeated movements, with hip kinematics as a secondary outcome.
3. Identify task–phase combinations associated with incomplete tracking, kinematic discontinuities, or elevated angular variability.
4. Explore the association between tracking completeness and kinematic variability without assuming causation.

### Hypotheses

- **H1:** Tracking completeness differs across tasks and movement phases.
- **H2:** Estimated joint-angle variability differs across tasks, phases, and joints.
- **H3:** Phases with lower tracking completeness tend to show higher angular variability.

## 3. Study design and data

- **Participants:** Up to five participants represented in the available video dataset, subject to data verification.
- **Activities:** Walking, squatting, and jumping.
- **Design:** Repeated movements within participants; comparisons are primarily within-participant.
- **Unit of analysis:** Participant × task × phase, with individual repetitions retained for variability estimates.
- **Prerequisites:** Multiple usable repetitions per participant/task, sufficient visibility of hip–knee–ankle landmarks, and identifiable movement phases.

Do not treat video frames or repeated trials as independent participants. Report missing tasks and excluded trials transparently.

### Proposed movement phases

| Task | Phases | Primary kinematic outcome |
|---|---|---|
| Walking | Stance; swing | Sagittal-plane knee flexion |
| Squatting | Descent; bottom position; ascent | Sagittal-plane knee flexion |
| Jumping | Countermovement; propulsion; landing | Sagittal-plane knee flexion |

Phase boundaries must be defined using reproducible event-detection rules and checked visually. If an event cannot be determined reliably from video, exclude that phase rather than assigning a speculative boundary.

## 4. Processing pipeline

1. **Video inventory:** Record participant ID, task, repetitions, camera view, frame rate, resolution, and recording conditions.
2. **Pose estimation:** Apply one fixed pose-estimation model and configuration across recordings (e.g., MediaPipe Pose or an equivalent detector).
3. **Tracking quality:** Preserve original landmark coordinates, availability/visibility indicators, and missing detections before any interpolation.
4. **Kinematics:** Calculate knee flexion from hip, knee, and ankle landmarks. Use hip angle only if the required landmarks and geometric definitions are defensible.
5. **Segmentation:** Identify movement cycles and phases using prespecified rules.
6. **Temporal normalization:** Normalize each valid phase to a common percentage scale for repeated-trial comparison.
7. **Quality and variability analysis:** Calculate metrics at the trial and participant levels.

**Dimensionality caveat:** If only a single camera view is available, report the output as *projected 2D angles*, not true 3D joint kinematics. Control camera orientation where possible and avoid interpreting out-of-plane motion as a direct biomechanical angle. Multi-camera calibrated data could support a later Pose2Sim/OpenSim extension, but this is not required for the initial study.

## 5. Outcome measures

### 5.1. Pose-tracking completeness

For each task and phase:

$$
TC = \frac{N_{\mathrm{valid}}}{N_{\mathrm{total}}}\times 100\%.
$$

Here, $N_{\mathrm{valid}}$ is the number of frames in which all landmarks needed for the selected angle meet predefined quality criteria, and $N_{\mathrm{total}}$ is the number of frames in the phase. Interpolated points are **not** counted as original valid detections. Report missing-data run lengths as a secondary descriptor.

### 5.2. Within-participant joint-angle variability

For a participant with $R$ repeated trials and $T$ normalized time points:

$$
V_{\theta}=\sqrt{\frac{1}{T}\sum_{t=1}^{T}\left[\frac{1}{R-1}\sum_{r=1}^{R}\left(\theta_r(t)-\bar{\theta}(t)\right)^2\right]}.
$$

Here, $\theta_r(t)$ is the angle in repetition $r$ and $\bar{\theta}(t)$ is the participant-specific mean trajectory. Report $V_{\theta}$ in degrees. Require at least two valid repetitions and document how gaps and excluded frames were handled.

This metric combines genuine movement-to-movement differences with measurement variability; it is **not** a direct measure of algorithmic error.

### 5.3. Secondary indicators

- Number and duration of tracking gaps.
- Prespecified angular discontinuity events (thresholds adjusted for frame rate).
- Peak knee flexion and range of motion, only when phase tracking is sufficiently complete.
- Exploratory association between tracking completeness and angular variability at the participant/task/phase level.

## 6. Analysis strategy

- Summarize outcomes separately for each participant, task, and phase.
- Display individual participant values and distributions rather than relying on pooled frame-level statistics.
- Compare phases within the same task first; cross-task comparisons are descriptive because task biomechanics differ.
- Examine whether phases with lower completeness also have higher variability, acknowledging confounding by true movement variability and camera geometry.
- With approximately five participants, emphasize effect magnitudes, individual patterns, and uncertainty; avoid strong population-level inference or unsupported claims of statistical equivalence.
- Conduct a sensitivity check excluding phases with substantial missing tracking, using a prespecified completeness threshold.

## 7. Planned figures and tables

| Item | Content | Purpose |
|---|---|---|
| Figure 1 | Video-to-kinematics processing workflow | Reproducibility |
| Figure 2 | Tracking completeness by task and phase, with participant-level points | Locate difficult phases |
| Figure 3 | Repeated knee-angle trajectories for representative participants | Visualize consistency |
| Figure 4 | Participant-level angular variability by task and phase | Compare variability |
| Figure 5 | Completeness versus variability scatterplot | Explore association |
| Table 1 | Dataset and video characteristics | Document feasibility |
| Table 2 | Completeness and variability outcomes by task/phase | Quantitative summary |

## 8. Expected contribution

A compact, reproducible workflow for jointly reporting landmark tracking completeness and within-participant kinematic variability across functional tasks and movement phases. The analysis may reveal task–phase combinations for which video-derived kinematic trajectories require additional caution. The work does not claim to establish accuracy without an independent reference.

## 9. Limitations and safeguards

1. **Small sample:** Results are exploratory and not normative.
2. **No independent reference:** Cannot determine absolute angular accuracy or isolate measurement error from biological variation.
3. **Camera effects:** View angle, occlusion, frame rate, and resolution may affect results.
4. **Phase identification:** Some events may be ambiguous in video alone.
5. **2D projection:** Single-view angles are not interchangeable with anatomical 3D joint angles.
6. **Missing-data handling:** Smoothing or interpolation may mask tracking failures; preserve and report raw completeness separately.

## 10. Execution plan

| Stage | Tasks | Estimated effort |
|---|---|---|
| 1 | Inventory and feasibility audit | 1–2 days |
| 2 | Pose estimation and quality extraction | 2–3 days |
| 3 | Angle computation and phase segmentation | 3–4 days |
| 4 | Variability and sensitivity analyses | 2–3 days |
| 5 | Figures and interpretation | 2 days |
| 6 | Conference paper drafting | 4–5 days |

**Estimated duration:** Approximately 3–4 weeks, conditional on suitable existing recordings and sufficient repeated trials.

## 11. Go/no-go feasibility checks

Before committing to the full analysis, verify:

- Are at least two usable repetitions available for each selected participant/task/phase?
- Are hip, knee, and ankle sufficiently visible for the intended camera view?
- Can movement phases be identified consistently?
- Are camera conditions sufficiently comparable to interpret task differences?

If these conditions are not met, reduce the scope to the best-recorded tasks or report tracking completeness alone rather than forcing unreliable kinematic comparisons.

## 12. Selected references

1. Yoma, M., et al. (2025). *Reliability and validity of lower extremity and trunk kinematics measured with markerless motion capture during sports-related and functional tasks: A systematic review.* Journal of Sports Sciences. https://pubmed.ncbi.nlm.nih.gov/40526450/
2. Lima, Y. L., et al. (2024). *Validity and reliability of trunk and lower-limb kinematics during squatting, hopping, jumping and side-stepping using OpenCap markerless motion capture application.* Journal of Sports Sciences. https://doi.org/10.1080/02640414.2024.2415233
3. Yoma, M., et al. (2025). *Between-Day Reliability of Kinematic Variables Using Markerless Motion Capture for Single-Leg Squat and Single-Leg Landing Tasks.* International Journal of Sports Physical Therapy. https://doi.org/10.26603/001c.141870
4. Pagnon, D., Domalain, M., & Reveret, L. (2021). *Pose2Sim: An End-to-End Workflow for 3D Markerless Sports Kinematics—Part 1: Robustness.* Sensors, 21(19), 6530. https://doi.org/10.3390/s21196530

**Background document:** *Informe_completo_LeapSpace.pdf* (user-provided literature review).
