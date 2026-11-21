"""pytest setup for the W4 perception tests: import paths and shared fixtures.

Claude-written (2026-11-20). Run from the repo root in the container:
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest project/perception/tests -q
(the image's apt pytest 6 and pip anyio plugin clash; autoload off avoids it).
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))          # perception_lib
sys.path.insert(0, str(HERE / "fixtures"))    # synthetic
