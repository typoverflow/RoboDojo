"""Shared path resolution for the YAM helper scripts.

The YAM description lives in Assets.local/Robots/yam/ and is symlinked into
Assets/Robots/yam/ by scripts/init_assets.sh. On a fresh clone the overlay has not been
built yet, so resolve against whichever exists.
"""
import pathlib

REPO = pathlib.Path(__file__).resolve().parents[2]


def yam_dir() -> pathlib.Path:
    """Directory holding the YAM description, preferring the assembled overlay."""
    for candidate in (REPO / "Assets" / "Robots" / "yam",
                      REPO / "Assets.local" / "Robots" / "yam"):
        if candidate.is_dir():
            return candidate
    raise SystemExit(
        "YAM assets not found. Run: bash scripts/internal/fetch_yam_assets.sh"
    )
