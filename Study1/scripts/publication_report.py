"""Publication-quality figures and tables (IEEE-style PDF) from study outcome CSVs."""

from __future__ import annotations

import csv
import shutil
from collections import defaultdict
from pathlib import Path

import study_python

study_python.use_study_environment()

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Patch

from publication_style import (
    ANGLE_COLORS,
    ANGLE_LABELS,
    ANGLE_ORDER,
    PHASE_LABELS,
    PHASES_BY_TASK,
    TASK_LABELS,
    TASK_ORDER,
    apply_publication_style,
)
from study_common import (
    ANGLE_LANDMARKS,
    RESULTS,
    butterworth,
    filtered_trc,
    read_mot,
    reference_mot,
    resample_reference,
    selected_trials,
    session_folder,
)

PUBLICATION = RESULTS / "publication"
COORDINATE = {
    ("hip", "right"): "hip_flexion_r",
    ("hip", "left"): "hip_flexion_l",
    ("knee", "right"): "knee_angle_r",
    ("knee", "left"): "knee_angle_l",
    ("ankle", "right"): "ankle_angle_r",
    ("ankle", "left"): "ankle_angle_l",
}


def read_table(name: str) -> list[dict]:
    path = RESULTS / name
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def to_float(value: str | None) -> float:
    if value is None or value == "":
        return float("nan")
    return float(value)


def median_iqr(values: list[float]) -> tuple[float, float, float, int]:
    series = np.asarray([value for value in values if np.isfinite(value)], dtype=float)
    if series.size == 0:
        return float("nan"), float("nan"), float("nan"), 0
    return (
        float(np.median(series)),
        float(np.percentile(series, 25)),
        float(np.percentile(series, 75)),
        int(series.size),
    )


def format_median_iqr(median: float, q1: float, q3: float, precision: int = 1) -> str:
    if not np.isfinite(median):
        return "NE"
    if not np.isfinite(q1) or not np.isfinite(q3):
        return f"{median:.{precision}f}"
    return f"{median:.{precision}f} ({q1:.{precision}f}–{q3:.{precision}f})"


def save_figure(figure: plt.Figure, stem: str) -> Path:
    PUBLICATION.mkdir(parents=True, exist_ok=True)
    pdf_path = PUBLICATION / f"{stem}.pdf"
    figure.savefig(pdf_path, format="pdf")
    figure.savefig(PUBLICATION / f"{stem}.png", format="png", dpi=300)
    plt.close(figure)
    return pdf_path


def whole_trial_ka(rows: list[dict]) -> list[dict]:
    return [row for row in rows if row.get("phase") == "whole_trial"]


def participant_phase_rmse(rows: list[dict]) -> dict[tuple, float]:
    """Median RMSE across cycles for each participant, task, phase, angle, and side."""
    grouped: dict[tuple, list[float]] = defaultdict(list)
    for row in rows:
        if not row.get("rmse_deg"):
            continue
        value = to_float(row["rmse_deg"])
        if not np.isfinite(value):
            continue
        key = (row["subject"], row["activity"], row["phase"], row["angle"], row["side"])
        grouped[key].append(value)
    return {key: float(np.median(values)) for key, values in grouped.items() if values}


def draw_summary_median_iqr(
    axis,
    x_center: float,
    values: list[float],
    color: str,
    width: float = 0.22,
) -> None:
    median, q1, q3, count = median_iqr(values)
    if count == 0 or not np.isfinite(median):
        return
    axis.plot([x_center, x_center], [q1, q3], color=color, linewidth=2.0, solid_capstyle="round", zorder=3)
    axis.scatter([x_center], [median], s=36, color=color, edgecolor="white", linewidth=0.6, zorder=4)


def figure1_keypoint_availability(completeness: list[dict]) -> Path:
    rows = whole_trial_ka(completeness)
    figure, axes = plt.subplots(1, 2, figsize=(7.2, 3.4), sharey=True)
    for axis, side in zip(axes, ("right", "left")):
        offsets = np.linspace(-0.22, 0.22, len(ANGLE_ORDER))
        for angle_index, angle in enumerate(ANGLE_ORDER):
            summary_lists: dict[str, list[float]] = {task: [] for task in TASK_ORDER}
            for task_index, task in enumerate(TASK_ORDER):
                x_base = float(task_index)
                points = [
                    to_float(row["tc_percent"])
                    for row in rows
                    if row["activity"] == task
                    and row["angle"] == angle
                    and row["side"] == side
                ]
                points = [value for value in points if np.isfinite(value)]
                summary_lists[task].extend(points)
                jitter = (hash(f"{angle}{task}{side}") % 11 - 5) * 0.015
                for point_index, value in enumerate(points):
                    jitter += (point_index % 3 - 1) * 0.01
                    axis.scatter(
                        x_base + offsets[angle_index] + jitter,
                        value,
                        s=18,
                        color=ANGLE_COLORS[angle],
                        alpha=0.85,
                        linewidths=0,
                        zorder=2,
                    )
                draw_summary_median_iqr(
                    axis,
                    x_base + offsets[angle_index],
                    points,
                    ANGLE_COLORS[angle],
                )
        axis.set_xticks(range(len(TASK_ORDER)))
        axis.set_xticklabels([TASK_LABELS[task] for task in TASK_ORDER])
        axis.set_ylim(0, 100)
        axis.set_xlim(-0.6, len(TASK_ORDER) - 0.4)
        axis.set_title(f"{side.capitalize()} limb")
        axis.set_ylabel("2D keypoint availability (%)")
        axis.grid(axis="y", color="#dddddd", linewidth=0.6)
    handles = [Patch(facecolor=ANGLE_COLORS[angle], label=ANGLE_LABELS[angle]) for angle in ANGLE_ORDER]
    figure.legend(handles=handles, ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.02), frameon=False)
    figure.suptitle(
        "Figure 1. 2D keypoint availability across tasks and joints",
        fontsize=10,
        y=1.06,
    )
    figure.text(
        0.5,
        0.01,
        "Points: participants (n = 9). Markers show median and interquartile range. "
        "Availability uses raw 2D landmark confidence before triangulation.",
        ha="center",
        va="bottom",
        fontsize=7.5,
        wrap=True,
    )
    figure.subplots_adjust(bottom=0.18, top=0.84, wspace=0.08)
    return save_figure(figure, "figure1_keypoint_availability")


def figure2_rmse_heatmap(accuracy: list[dict]) -> Path:
    participant_rmse = participant_phase_rmse(
        [row for row in accuracy if row.get("phase") == "whole_trial"]
    )
    figure, axes = plt.subplots(1, 2, figsize=(7.0, 3.6), sharex=True)
    cell_values: list[float] = []
    side_blocks: list[np.ndarray] = []
    annotations: list[list[list[str]]] = []
    for side in ("right", "left"):
        block = np.full((len(TASK_ORDER), len(ANGLE_ORDER)), np.nan)
        block_ann: list[list[str]] = []
        for row_index, task in enumerate(TASK_ORDER):
            ann_row = []
            for col_index, angle in enumerate(ANGLE_ORDER):
                values = [
                    participant_rmse[key]
                    for key in participant_rmse
                    if key[1] == task and key[3] == angle and key[4] == side
                ]
                median, _, _, count = median_iqr(values)
                block[row_index, col_index] = median
                ann_row.append(f"{median:.1f}\n(n={count})" if np.isfinite(median) else "—")
                if np.isfinite(median):
                    cell_values.append(median)
            block_ann.append(ann_row)
        side_blocks.append(block)
        annotations.append(block_ann)
    vmin = float(np.nanmin(cell_values)) if cell_values else 0.0
    vmax = float(np.nanmax(cell_values)) if cell_values else 20.0
    if vmin == vmax:
        vmax = vmin + 1.0

    image = None
    for axis, block, block_ann in zip(axes, side_blocks, annotations):
        image = axis.imshow(block, aspect="auto", cmap="cividis", vmin=vmin, vmax=vmax)
        axis.set_xticks(range(len(ANGLE_ORDER)))
        axis.set_xticklabels([ANGLE_LABELS[angle] for angle in ANGLE_ORDER])
        axis.set_yticks(range(len(TASK_ORDER)))
        axis.set_yticklabels([TASK_LABELS[task] for task in TASK_ORDER])
        side = "right" if axis is axes[0] else "left"
        axis.set_title(f"{side.capitalize()} limb")
        for row_index in range(len(TASK_ORDER)):
            for col_index in range(len(ANGLE_ORDER)):
                axis.text(
                    col_index,
                    row_index,
                    block_ann[row_index][col_index],
                    ha="center",
                    va="center",
                    fontsize=7,
                    color="white" if np.isfinite(block[row_index, col_index]) and block[row_index, col_index] > (vmin + vmax) * 0.55 else "black",
                )
    cbar = figure.colorbar(image, ax=axes.ravel().tolist(), fraction=0.03, pad=0.02)
    cbar.set_label("RMSE (degrees)")
    figure.suptitle("Figure 2. Whole-trial sagittal joint-angle RMSE", fontsize=10, y=1.02)
    figure.text(
        0.5,
        0.01,
        "Median participant-level RMSE vs marker-based inverse kinematics. "
        "Common color scale across limbs; values are pipeline-level agreement.",
        ha="center",
        fontsize=7.5,
    )
    figure.subplots_adjust(bottom=0.16, top=0.88, wspace=0.25)
    return save_figure(figure, "figure2_whole_trial_rmse")


def figure3_phase_rmse(accuracy: list[dict]) -> Path:
    participant_rmse = participant_phase_rmse(accuracy)
    figure, axes = plt.subplots(2, 2, figsize=(7.2, 6.0), sharey=False)
    axes_list = axes.ravel()
    y_values: list[float] = []
    for values in participant_rmse.values():
        if np.isfinite(values):
            y_values.append(values)

    for axis, task in zip(axes_list, TASK_ORDER):
        phases = [phase for phase in PHASES_BY_TASK[task] if phase != "rebound" or any(
            key[2] == "rebound" and key[1] == task for key in participant_rmse
        )]
        offsets = np.linspace(-0.24, 0.24, len(ANGLE_ORDER))
        ymax = 0.0
        for phase_index, phase in enumerate(phases):
            for angle_index, angle in enumerate(ANGLE_ORDER):
                for side in ("right", "left"):
                    x_center = phase_index + offsets[angle_index] + (0.04 if side == "left" else -0.04)
                    values = [
                        participant_rmse[key]
                        for key in participant_rmse
                        if key[1] == task and key[2] == phase and key[3] == angle and key[4] == side
                    ]
                    for point_index, value in enumerate(values):
                        jitter = (point_index % 5 - 2) * 0.02
                        axis.scatter(
                            x_center + jitter,
                            value,
                            s=16,
                            color=ANGLE_COLORS[angle],
                            alpha=0.45 if side == "left" else 0.95,
                            marker="o" if side == "right" else "^",
                            linewidths=0,
                        )
                    draw_summary_median_iqr(axis, x_center, values, ANGLE_COLORS[angle], width=0.12)
                    if values:
                        ymax = max(ymax, max(values))
        axis.set_xticks(range(len(phases)))
        axis.set_xticklabels([PHASE_LABELS.get(phase, phase) for phase in phases], rotation=20, ha="right")
        axis.set_title(TASK_LABELS[task])
        axis.set_ylabel("RMSE (degrees)")
        axis.set_ylim(0, max(ymax * 1.1, 5))
        axis.grid(axis="y", color="#dddddd", linewidth=0.6)
    handles = [
        Patch(facecolor=ANGLE_COLORS[angle], label=ANGLE_LABELS[angle]) for angle in ANGLE_ORDER
    ]
    handles.append(plt.Line2D([0], [0], marker="o", color="w", markerfacecolor="#666666", label="Right", markersize=6))
    handles.append(plt.Line2D([0], [0], marker="^", color="w", markerfacecolor="#666666", label="Left", markersize=6))
    figure.legend(handles=handles, ncol=5, loc="upper center", bbox_to_anchor=(0.5, 1.01), frameon=False, fontsize=7)
    figure.suptitle("Figure 3. Phase-specific sagittal joint-angle RMSE", fontsize=10, y=1.04)
    figure.text(
        0.5,
        0.01,
        "Participant-level medians across cycles within each phase. Faded markers: left limb; solid circles: right. "
        "Sample counts vary by task because of phase definitions and exclusions.",
        ha="center",
        fontsize=7.5,
    )
    figure.subplots_adjust(bottom=0.12, top=0.9, hspace=0.45, wspace=0.28)
    return save_figure(figure, "figure3_phase_rmse")


def pick_representative_subject(activity: str, accuracy: list[dict], side: str = "right") -> str | None:
    candidates = []
    for row in accuracy:
        if row["activity"] != activity or row["phase"] != "whole_trial" or row["angle"] != "knee":
            continue
        if row["side"] != side or not row.get("rmse_deg"):
            continue
        candidates.append((row["subject"], to_float(row["rmse_deg"])))
    if candidates:
        medians = [value for _, value in candidates]
        target = float(np.median(medians))
        return min(candidates, key=lambda item: abs(item[1] - target))[0]
    inventory = read_table("inventory.csv")
    subjects = sorted(
        {
            row["subject"]
            for row in inventory
            if row.get("activity") == activity and row.get("status") == "selected"
        }
    )
    return subjects[len(subjects) // 2] if subjects else None


def load_trial_series(subject: str, activity: str, side: str) -> tuple[np.ndarray, dict[str, np.ndarray], np.ndarray, dict[str, np.ndarray], dict] | None:
    record = next(
        (
            row
            for row in selected_trials(subject)
            if row["activity"] == activity and row["status"] == "selected"
        ),
        None,
    )
    if record is None:
        return None
    trial_dir = session_folder(subject, record["session"]) / record["trial"]
    motion_path = trial_dir / "kinematics" / f"{record['trial']}.mot"
    reference_path = reference_mot(subject, record["trial"])
    if not motion_path.is_file() or not reference_path.is_file():
        return None
    motion = read_mot(motion_path)
    reference = read_mot(reference_path)
    pose_time = motion["time"].to_numpy(dtype=float)
    sample_rate = 1.0 / float(np.median(np.diff(pose_time))) if len(pose_time) > 1 else 60.0
    filtered = {
        coordinate: butterworth(motion[coordinate].to_numpy(dtype=float), sample_rate, float(record["cutoff_hz"]))
        for coordinate in ANGLE_LANDMARKS
    }
    coordinates = {
        angle: filtered[COORDINATE[(angle, side)]]
        for angle in ANGLE_ORDER
    }
    reference_coordinates = {}
    ref_time = reference["time"].to_numpy(dtype=float)
    for angle in ANGLE_ORDER:
        name = COORDINATE[(angle, side)]
        aligned = resample_reference(ref_time, reference[name].to_numpy(dtype=float), pose_time)
        reference_coordinates[angle] = aligned
    from analyze_trials import segment

    phases, _ = segment(activity, filtered, sample_rate, filtered_trc(trial_dir), pose_time)
    return pose_time, coordinates, pose_time, reference_coordinates, {"subject": subject, "trial": record["trial"], "phases": phases}


def figure4_trajectories(accuracy: list[dict]) -> Path:
    figure, axes = plt.subplots(2, 3, figsize=(7.2, 4.8), sharex="col")
    tasks = ["walking", "drop_jump"]
    for row_index, task in enumerate(tasks):
        subject = pick_representative_subject(task, accuracy)
        if subject is None:
            for axis in axes[row_index]:
                axis.set_axis_off()
            axes[row_index, 1].text(0.5, 0.5, f"No data for {TASK_LABELS[task]}", ha="center")
            continue
        loaded = load_trial_series(subject, task, "right")
        if loaded is None:
            continue
        time_axis, pose, _, reference, meta = loaded
        for col_index, angle in enumerate(ANGLE_ORDER):
            axis = axes[row_index, col_index]
            axis.plot(time_axis, reference[angle], color="#333333", linestyle="-", label="Marker IK")
            axis.plot(time_axis, pose[angle], color=ANGLE_COLORS[angle], linestyle="--", label="Pose2Sim")
            for phase in meta["phases"]:
                if phase["name"] == "whole_trial" or phase.get("side", "both") not in {"right", "both"}:
                    continue
                axis.axvspan(
                    time_axis[phase["start"]],
                    time_axis[min(phase["stop"] - 1, len(time_axis) - 1)],
                    color="#cccccc",
                    alpha=0.25,
                    linewidth=0,
                )
            if row_index == 0:
                axis.set_title(ANGLE_LABELS[angle])
            if col_index == 0:
                axis.set_ylabel(f"{TASK_LABELS[task]}\nFlexion (°)")
            axis.grid(color="#dddddd", linewidth=0.6)
            axis.set_xlabel("Time (s)")
        axes[row_index, 0].text(
            0.02,
            0.98,
            f"{subject}, {meta['trial']}",
            transform=axes[row_index, 0].transAxes,
            va="top",
            fontsize=7,
        )
    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.02), frameon=False)
    figure.suptitle("Figure 4. Representative sagittal trajectories (right limb)", fontsize=10, y=1.05)
    figure.text(
        0.5,
        0.01,
        "Examples chosen by closest whole-trial right-knee RMSE to the task median among participants with valid accuracy; "
        "drop jump uses the same rule when available. Shading marks detected phases.",
        ha="center",
        fontsize=7.5,
    )
    figure.subplots_adjust(bottom=0.14, top=0.86, hspace=0.35, wspace=0.28)
    return save_figure(figure, "figure4_trajectories")


def build_table1_rows(
    inventory: list[dict],
    accuracy: list[dict],
    variability: list[dict],
    exclusions: list[dict],
) -> list[dict]:
    rows = []
    for task in TASK_ORDER:
        selected = [row for row in inventory if row.get("activity") == task and row.get("status") == "selected"]
        participants = sorted({row["subject"] for row in selected})
        session = "Session1 extrinsics" if task == "walking" else "Session0 extrinsics"
        accuracy_subjects = {
            row["subject"]
            for row in accuracy
            if row.get("activity") == task
            and row.get("phase") == "whole_trial"
            and row.get("rmse_deg")
        }
        var_subjects = {
            row["subject"]
            for row in variability
            if row.get("activity") == task and row.get("n_cycles") and int(row["n_cycles"]) >= 2
        }
        task_exclusions = [
            row for row in exclusions if row.get("activity") == task and row.get("reason")
        ]
        summary_reasons = defaultdict(int)
        for row in task_exclusions:
            reason = row["reason"].split(":")[0].strip()
            summary_reasons[reason[:72]] += 1
        exclusion_text = "; ".join(f"{count}× {reason}" for reason, count in sorted(summary_reasons.items())[:3])
        if not exclusion_text:
            exclusion_text = "—"
        rows.append(
            {
                "task": TASK_LABELS[task],
                "participants_video": str(len(participants)),
                "trials_selected": str(len(selected)),
                "extrinsics": session,
                "trials_accuracy": str(len(accuracy_subjects)),
                "participants_variability": str(len(var_subjects)),
                "exclusions": exclusion_text,
            }
        )
    rows.append(
        {
            "task": "Static trial (scaling only)",
            "participants_video": str(
                len({row["subject"] for row in inventory if row.get("activity") == "static" and row.get("status") == "selected"})
            ),
            "trials_selected": str(
                len([row for row in inventory if row.get("activity") == "static" and row.get("status") == "selected"])
            ),
            "extrinsics": "Session0 extrinsics",
            "trials_accuracy": "—",
            "participants_variability": "—",
            "exclusions": "Not an outcome trial",
        }
    )
    return rows


def build_table2_rows(variability: list[dict]) -> list[dict]:
    rows = []
    for task in TASK_ORDER:
        cells = {}
        eligible = set()
        cycle_counts = []
        for angle in ANGLE_ORDER:
            per_participant: dict[str, list[float]] = defaultdict(list)
            for row in variability:
                if row.get("activity") != task or row.get("angle") != angle:
                    continue
                if not row.get("n_cycles") or int(row["n_cycles"]) < 2:
                    continue
                value = to_float(row.get("v_theta_deg", ""))
                if np.isfinite(value):
                    per_participant[row["subject"]].append(value)
                    eligible.add(row["subject"])
                    cycle_counts.append(int(row["n_cycles"]))
            participant_values = [float(np.median(values)) for values in per_participant.values() if values]
            median, q1, q3, _ = median_iqr(participant_values)
            cells[angle] = format_median_iqr(median, q1, q3)
        median_cycles, _, _, _ = median_iqr([float(value) for value in cycle_counts])
        rows.append(
            {
                "task": TASK_LABELS[task],
                "hip": cells.get("hip", "NE"),
                "knee": cells.get("knee", "NE"),
                "ankle": cells.get("ankle", "NE"),
                "participants": str(len(eligible)) if eligible else "0",
                "median_cycles": f"{median_cycles:.0f}" if np.isfinite(median_cycles) else "NE",
            }
        )
    return rows


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def table_figure(
    title: str,
    columns: list[str],
    header_labels: list[str],
    rows: list[dict],
    stem: str,
) -> Path:
    figure, axis = plt.subplots(figsize=(7.2, 0.45 + 0.28 * max(len(rows), 1)))
    axis.axis("off")
    cell_text = [[str(row.get(column, "")) for column in columns] for row in rows]
    table = axis.table(
        cellText=cell_text,
        colLabels=header_labels,
        loc="center",
        cellLoc="left",
    )
    table.auto_set_font_size(False)
    table.set_fontsize(8)
    table.scale(1.0, 1.35)
    for (row, col), cell in table.get_celld().items():
        if row == 0:
            cell.set_text_props(weight="bold")
            cell.set_facecolor("#f0f0f0")
    axis.set_title(title, loc="left", fontsize=10, pad=12)
    return save_figure(figure, stem)


def write_publication_package() -> Path:
    apply_publication_style()
    completeness = read_table("completeness.csv")
    accuracy = read_table("accuracy.csv")
    variability = read_table("variability.csv")
    inventory = read_table("inventory.csv")
    exclusions = read_table("exclusions.csv")
    if not completeness:
        raise RuntimeError("No completeness.csv results found. Run analyze_trials.py first.")

    paths = [
        figure1_keypoint_availability(completeness),
        figure2_rmse_heatmap(accuracy),
        figure3_phase_rmse(accuracy),
        figure4_trajectories(accuracy),
        table_figure(
            "Table 1. Dataset inventory and analysis coverage",
            [
                "task",
                "participants_video",
                "trials_selected",
                "extrinsics",
                "trials_accuracy",
                "participants_variability",
                "exclusions",
            ],
            [
                "Task",
                "Participants with 5-camera trial (n)",
                "Selected trials (n)",
                "Session / extrinsics",
                "Participants in accuracy (n)",
                "Participants with ≥2 cycles (n)",
                "Main exclusions (count × reason)",
            ],
            build_table1_rows(inventory, accuracy, variability, exclusions),
            "table1_coverage",
        ),
        table_figure(
            "Table 2. Within-participant kinematic variability (Vθ, degrees)",
            ["task", "hip", "knee", "ankle", "participants", "median_cycles"],
            [
                "Task",
                "Hip Vθ",
                "Knee Vθ",
                "Ankle Vθ",
                "Eligible participants (n)",
                "Median valid cycles (n)",
            ],
            build_table2_rows(variability),
            "table2_variability",
        ),
    ]

    table1_rows = build_table1_rows(inventory, accuracy, variability, exclusions)
    table2_rows = build_table2_rows(variability)
    _write_csv(PUBLICATION / "table1_coverage.csv", table1_rows)
    _write_csv(PUBLICATION / "table2_variability.csv", table2_rows)

    package = PUBLICATION / "manuscript_figures_tables.pdf"
    merged = False
    for import_path in ("pypdf", "PyPDF2"):
        try:
            if import_path == "pypdf":
                from pypdf import PdfReader, PdfWriter
            else:
                from PyPDF2 import PdfReader, PdfWriter

            writer = PdfWriter()
            for path in paths:
                reader = PdfReader(str(path))
                for page in reader.pages:
                    writer.add_page(page)
            with package.open("wb") as handle:
                writer.write(handle)
            merged = True
            break
        except ImportError:
            continue
    if not merged:
        with PdfPages(package) as pdf:
            for path in paths:
                png = path.with_suffix(".png")
                if not png.is_file():
                    continue
                figure = plt.figure(figsize=(7.2, 5.0))
                axis = figure.add_subplot(111)
                axis.imshow(plt.imread(png))
                axis.axis("off")
                pdf.savefig(figure, bbox_inches="tight")
                plt.close(figure)

    shutil.copy2(package, RESULTS / "report.pdf")
    print(f"Publication figures and tables written to {PUBLICATION}")
    print(f"Combined PDF: {package}")
    print(f"Copied combined PDF to {RESULTS / 'report.pdf'}")
    return package