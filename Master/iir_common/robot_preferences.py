"""Read the preferences persisted by the robot's settings service."""

import json
from pathlib import Path

DEFAULT_PREFS_PATH = '/opt/iir/shared/state/robot_prefs.json'


def load_prefs(path: str | Path) -> dict:
    """Return the stored JSON object, or an empty object if unavailable or invalid."""
    try:
        with open(path, encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}
