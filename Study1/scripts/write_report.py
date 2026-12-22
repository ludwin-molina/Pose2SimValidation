"""Build publication-ready PDF figures and tables from study outcome CSVs."""

from __future__ import annotations

import study_python

study_python.use_study_environment()

from publication_report import write_publication_package


def write_report():
    """Generate IEEE-style figures, tables, and the combined manuscript PDF."""
    return write_publication_package()


if __name__ == "__main__":
    write_report()