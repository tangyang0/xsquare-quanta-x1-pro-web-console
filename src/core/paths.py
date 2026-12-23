"""Resource paths independent of the process working directory."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOCAL = ROOT / "config" / "local"
DESKTOP = ROOT / "src" / "robots" / "desktop"
WHEELED = ROOT / "src" / "robots" / "wheeled"
