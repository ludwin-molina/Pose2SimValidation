# Proposed Figures, Tables, and Results

## Pose2Sim Kinematics on the OpenCap Validation Videos

**Target:** IEEE ICCC 2027 conference paper  
**Status:** Analysis and reporting plan; no numerical results are assumed.  
**Primary question:** How do movement task and movement phase affect 2D keypoint availability, within-participant variability, and agreement with marker-based motion capture for sagittal hip, knee, and ankle flexion estimated with Pose2Sim?

## 1. Reporting principles

- Use **2D Keypoint Availability (KA)** throughout, rather than tracking completeness. KA describes availability of sufficiently confident raw 2D landmarks, **not** successful 3D reconstruction or angle accuracy.
- The nine participants are the main units for descriptive summaries. Do not treat frames, cycles, limbs, or trials as independent participants.
- Report right and left sagittal hip, knee, and ankle coordinates; preserve limb-specific results in the underlying data. Where space requires aggregation, state the rule explicitly and do not conceal asymmetry.
- Present medians and interquartile ranges (Q1–Q3) with individual participant points where feasible. Give the number of contributing participants, trials, frames, and valid cycles as appropriate.
- Treat phase comparisons as **within-task** analyses. Do not pool biomechanically different phases across tasks.
- Do not invent results or use population-level inferential claims from this nine-participant descriptive study.
- Distinguish pipeline-level agreement from isolated pose-tracking accuracy: Pose2Sim IK uses a different OpenSim model than the marker-based reference.

## 2. Metrics and definitions

### Primary metrics

**2D Keypoint Availability (KA), %**

\[
KA = 100\,N_{valid}/N_{total}.
\]

A frame is valid for an angle only if every required HALPE landmark has confidence >= 0.3 in at least two cameras. Use raw 2D detections; interpolation does not count. Report by participant, task, phase, angle, and side. The phase denominator includes all frames assigned to that phase. Note that confidence is not a calibrated probability of correctness.

**Joint-angle RMSE, degrees**

\[
RMSE = \sqrt{\frac{1}{N}\sum_{i=1}^{N}(\theta_{P2S,i}-\theta_{ref,i})^2}.
\]

Compute for each sagittal coordinate, whole trial and retained phases, after the specified alignment and filtering. Report the sample count and exclusions.

**Within-participant trajectory variability, degrees**

\[
V_{\theta}=\sqrt{\frac{1}{101}\sum_{j=1}^{101}\operatorname{Var}_{cycles}[\theta_c(j)]}.
\]

Normalize each valid cycle to 101 points. Require at least two valid cycles; label unavailable estimates as not estimable rather than zero. Clarify the sample/population variance convention in Methods. This metric includes genuine cycle-to-cycle movement differences, not just measurement noise.

### Supporting metrics

- **MAE (degrees):** complements RMSE with less emphasis on large deviations.
- **Mean signed error / bias (degrees), recommended addition:** identifies systematic offsets between pipelines; explicitly mark as an extension of the current protocol if adopted.
- **Longest consecutive missing-data run (seconds):** distinguishes scattered low-confidence frames from prolonged tracking loss.
- **Valid cycles (n):** necessary context for interpreting variability.
- **Sensitivity:** recalculate variability after excluding cycles with angle-specific KA < 80%; report the change and number of retained cycles.
- **Optional exploratory association:** KA versus RMSE at participant–task–joint–side level, without treating the relationship as causal.

## 3. Main figures

### Figure 1. 2D Keypoint Availability across tasks and joints

**Recommended graphic:** grouped participant dot plot (not bars).

- **X:** walking, squat, sit-to-stand, drop vertical jump.
- **Y:** KA (%), fixed 0–100% scale.
- **Colors:** hip, knee, ankle.
- **Panels:** right and left limb, with identical axes.
- **Marks:** one dot per participant–task–joint–side; overlay median and Q1–Q3 or a clear median tick. Jitter slightly to avoid overplotting.
- **Optional inset/supplement:** longest missing-data run by task and joint.
- **Main result to describe:** which tasks/joints have lower KA and whether losses are concentrated in a few participants.
- **Avoid:** presenting KA as a direct measure of 3D reconstruction success.

**Proposed caption:** *2D keypoint availability for sagittal hip, knee, and ankle estimation across four movement tasks. Points represent participants; summary markers show median and interquartile range. Availability is determined from raw 2D landmark confidence before interpolation or triangulation.*

### Figure 2. Whole-trial kinematic error across tasks and joints

**Recommended graphic:** two-panel RMSE heatmap.

- **Rows:** walking, squat, sit-to-stand, drop vertical jump.
- **Columns:** hip, knee, ankle.
- **Panels:** right and left limbs.
- **Cell value:** median participant-level whole-trial RMSE in degrees; optionally print the numeric value and contributing participant count.
- **Color scale:** identical across both panels, with a perceptually uniform sequential palette.
- **Main result to describe:** task- and joint-dependent agreement with the marker-based reference.
- **Supporting table/supplement:** participant-level RMSE and MAE, including Q1–Q3.
- **Avoid:** claiming that the heatmap isolates RTMPose error from model/IK differences.

**Proposed caption:** *Whole-trial sagittal joint-angle RMSE between Pose2Sim and the marker-based OpenSim reference. Cells show medians across contributing participants; left and right limbs use a common color scale.*

### Figure 3. Phase-dependent kinematic error

**Recommended graphic:** four small-multiple point-and-interval plots, one panel per task.

- **Y:** phase-specific RMSE (degrees), with a shared scale where legibility allows.
- **X by task:** walking (stance, swing); squat (descent, bottom, ascent); sit-to-stand (sitting, rising, standing, lowering where identifiable); drop jump (flight, landing absorption, rebound only if present).
- **Colors:** hip, knee, ankle.
- **Summary:** median with Q1–Q3; indicate the number of contributing participants per phase.
- **Side handling:** use separate left/right subpanels if readable, otherwise predefine and document a paired-limb summary and retain limb-specific plots in supplement.
- **Main result to describe:** whether errors are concentrated in biomechanically meaningful phases rather than evenly distributed over the trial.
- **Cautions:** event ambiguity and short phases can alter phase-specific RMSE. Report exclusions; do not compare phases from different tasks as if equivalent.

**Proposed caption:** *Phase-specific sagittal joint-angle RMSE for each movement task. Points and intervals show participant-level medians and interquartile ranges. Phase definitions and available sample counts differ by task.*

### Figure 4. Representative joint-angle trajectories

**Recommended graphic:** paired time-series line plots (2 tasks x 3 joints).

- **Rows:** walking and drop vertical jump, chosen to contrast movement characteristics.
- **Columns:** hip, knee, ankle; select one side using an explicit, reproducible rule.
- **Lines:** marker-based reference (solid) and Pose2Sim (dashed).
- **X:** time (seconds), or normalized cycle (%) only where the selected task has a valid cycle definition.
- **Y:** sagittal angle (degrees); use clear sign conventions.
- **Annotations:** vertical phase boundaries or lightly shaded phase regions; optionally show RMSE and bias per panel.
- **Selection rule:** choose the participant/trial closest to the task's median knee RMSE (or another prespecified rule), not the visually best case.
- **Main result to describe:** offsets, amplitude differences, timing discrepancies, and phase-localized errors that summary RMSE may hide.

**Proposed caption:** *Representative sagittal hip, knee, and ankle angle trajectories from Pose2Sim and marker-based inverse kinematics during walking and drop jump. Examples were selected by a prespecified median-error criterion; phase boundaries are indicated.*

## 4. Main tables

### Table 1. Dataset inventory and analysis coverage

**Columns:** Task | Participants with complete five-camera trial (n) | Selected trials (n) | Session/extrinsics | Trials retained for accuracy (n) | Participants/cycles eligible for variability (n) | Main exclusions (n and reason).

- One row per task.
- Identify Session0 for squat, sit-to-stand, and drop jump, and Session1 for walking.
- Explain that static1 is used only for scaling.
- List exclusions separately in a reproducibility appendix or results CSV; do not overwhelm the paper with filenames.

### Table 2. Within-participant kinematic variability

**Columns:** Task | Hip V_theta (degrees) | Knee V_theta (degrees) | Ankle V_theta (degrees) | Eligible participants (n) | Median valid cycles (n).

- Present median [Q1–Q3] over participants, preserving side-specific results in supplementary material or paired rows.
- Use “NE” when fewer than two valid cycles are available.
- Include a concise note on the KA >= 80% sensitivity analysis, or a supplementary table of baseline versus sensitivity V_theta and retained cycles.
- Do not interpret larger V_theta as poorer measurement repeatability without a reference-variability comparison.

## 5. Proposed Results section structure

### 3.1 Data coverage and 2D keypoint availability

Report retained participant–task trials, missing cameras, ambiguous events, and timing mismatches (Table 1). Then present KA by task, joint, side, and relevant phase (Figure 1; phase-specific KA may be supplementary if space is limited). Mention prolonged missing-data runs when they reveal issues not visible from overall KA.

### 3.2 Whole-trial agreement with marker-based kinematics

Report RMSE as the primary accuracy metric and MAE as supporting information (Figure 2). Describe task/joint patterns without asserting causes. Note any strong left/right differences. Use participant-level summaries, not pooled frame counts as independent replicates.

### 3.3 Phase-dependent error

Use Figure 3 to identify phases with relatively larger or smaller errors within each task. Report the number of contributing participants and exclude ambiguous phases. Discuss whether whole-trial summaries conceal localized errors, but avoid inferential claims unsupported by nine participants.

### 3.4 Trajectory characteristics and within-participant variability

Use Figure 4 to illustrate the shape of disagreements and Table 2 for V_theta. Report how many cycles permit variability estimates and whether the >=80% KA sensitivity criterion changes the descriptive pattern. Avoid conflating natural motor variability with tracking noise.

## 6. Discussion priorities

1. **Task dependence:** Which movement characteristics plausibly relate to observed differences (occlusion, rapid movement, large flexion), without claiming causation?
2. **Phase dependence:** Does phase-level analysis reveal localized errors obscured by whole-trial RMSE?
3. **Availability versus accuracy:** Does lower KA coincide with larger RMSE in these data? A high KA does not guarantee correct 3D angles.
4. **Pipeline comparison limitation:** Pose2Sim and the marker-based reference use different OpenSim models; reported differences are pipeline-level agreement, not pure pose-estimator error.
5. **Variability interpretation:** V_theta reflects both true between-cycle changes and estimation variability; incomplete repetitions constrain comparisons.
6. **Scope:** Nine participants and one selected trial per activity per person; results are descriptive, not population estimates.

## 7. Optional supplementary material

- Phase-specific KA dot plots or heatmaps.
- Full six-coordinate participant-level RMSE, MAE, and optional bias.
- Longest missing-data runs and counts.
- V_theta before/after the KA >= 80% cycle exclusion.
- Representative event detection diagnostics and all exclusion reasons.
- Exploratory scatterplots of KA versus RMSE, labeled by task and joint.

## 8. Minimum viable paper package

For a short conference paper, prioritize **Figure 2 (whole-trial RMSE)** and **Figure 3 (phase-specific RMSE)** as the main scientific results; retain **Figure 1 (KA)** to contextualize failures and **Figure 4 (trajectories)** for interpretability. Include **Table 1 (coverage)** and **Table 2 (variability)**. If page limits require reduction, move supplementary KA details and one trajectory row to supplementary material before removing phase-specific results.

## 9. Literature motivating presentation choices

- Pagnon, D., Domalain, M., and Reveret, L. (2022). *Pose2Sim: An End-to-End Workflow for 3D Markerless Sports Kinematics—Part 2: Accuracy*. Sensors, 22, 2712. https://doi.org/10.3390/s22072712. Supports trajectory comparisons and joint-angle error reporting.
- Uhlrich, S. D., et al. (2023). *OpenCap: Human movement dynamics from smartphone videos*. PLOS Computational Biology. https://doi.org/10.1371/journal.pcbi.1011462. Source dataset and markerless-versus-reference validation context.
- Lima, Y. L., et al. (2024). *Validity and reliability of trunk and lower-limb kinematics during squatting, hopping, jumping and side-stepping using OpenCap markerless motion capture application*. Journal of Sports Sciences. https://doi.org/10.1080/02640414.2024.2415233. Supports task- and joint-specific error reporting.
- Chaumeil, A., et al. (2025). *A Confidence-Based Multibody Kinematics Optimization for Markerless Motion Capture: A Proof of Concept*. International Journal for Numerical Methods in Biomedical Engineering. https://doi.org/10.1002/cnm.70079. Demonstrates the relevance of frame availability under missing keypoints.
- Chen, Z., et al. (2026). *Evaluation and Error Characterization of a Multi-View 3D Markerless Motion Capture System for Human Kinematics*. Sensors. https://doi.org/10.3390/s26216773. Supports explicit consideration of landmark visibility and camera configuration.

**Interpretation note:** KA is an operational metric defined for this study, not a universally standardized benchmark. The figures above are proposed layouts, not existing results.
