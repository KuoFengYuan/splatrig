# SPDX-License-Identifier: MIT
"""Output location shared by the desktop launcher, CLI and live server."""

import os
from pathlib import Path


def default_output_root() -> Path:
    """Use the launcher's checkout or the editable install, independent of cwd."""
    if repo := os.environ.get("SPLATRIG_REPO"):
        return Path(repo).expanduser().resolve() / "runs"
    source = Path(__file__).resolve().parents[1]
    if source.name == "src" and (source.parent / "pyproject.toml").is_file():
        return source.parent / "runs"
    # A standalone wheel has no checkout. Keep outputs outside site-packages.
    return Path.cwd() / "runs"
