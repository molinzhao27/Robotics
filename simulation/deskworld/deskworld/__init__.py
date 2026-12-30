"""Desk scene for the Deskarm. Importing this puts the frozen arm copy on the path."""

import json
import os
import sys
from pathlib import Path

ARM = Path(__file__).resolve().parents[1] / "arm"
STAMP = json.loads((ARM / "stamp.json").read_text())
# The arm's math reads this when it is imported and silently defaults to an older, shorter arm.
os.environ["DESKARM_VARIANT"] = STAMP["variant"]
sys.path.insert(0, str(ARM))
