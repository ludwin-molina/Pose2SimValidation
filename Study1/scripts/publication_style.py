"""Matplotlib defaults for publication-ready vector figures."""

from __future__ import annotations

import matplotlib as mpl

TASK_ORDER = ["walking", "squat", "sit_to_stand", "drop_jump"]
TASK_LABELS = {
    "walking": "Walking",
    "squat": "Squat",
    "sit_to_stand": "Sit-to-stand",
    "drop_jump": "Drop jump",
}
ANGLE_ORDER = ["hip", "knee", "ankle"]
ANGLE_LABELS = {"hip": "Hip", "knee": "Knee", "ankle": "Ankle"}
ANGLE_COLORS = {
    "hip": "#E69F00",
    "knee": "#0072B2",
    "ankle": "#009E73",
}
PHASES_BY_TASK = {
    "walking": ["stance", "swing"],
    "squat": ["descent", "bottom", "ascent"],
    "sit_to_stand": ["sitting", "rising", "standing", "lowering"],
    "drop_jump": ["flight", "landing", "rebound"],
}
PHASE_LABELS = {
    "stance": "Stance",
    "swing": "Swing",
    "descent": "Descent",
    "bottom": "Bottom",
    "ascent": "Ascent",
    "sitting": "Sitting",
    "rising": "Rising",
    "standing": "Standing",
    "lowering": "Lowering",
    "flight": "Flight",
    "landing": "Landing",
    "rebound": "Rebound",
}


def apply_publication_style() -> None:
    mpl.rcParams.update(
      {
          "font.family": "sans-serif",
          "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],
          "font.size": 9,
          "axes.labelsize": 9,
          "axes.titlesize": 10,
          "axes.titleweight": "normal",
          "xtick.labelsize": 8,
          "ytick.labelsize": 8,
          "legend.fontsize": 8,
          "figure.dpi": 100,
          "savefig.dpi": 300,
          "savefig.bbox": "tight",
          "savefig.pad_inches": 0.02,
          "pdf.fonttype": 42,
          "ps.fonttype": 42,
          "axes.linewidth": 0.8,
          "xtick.major.width": 0.8,
          "ytick.major.width": 0.8,
          "lines.linewidth": 1.5,
        }
    )