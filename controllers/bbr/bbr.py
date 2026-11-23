"""Webots entry point for the BBR controller.

Webots 只从 controllers/<name>/<name>.py 加载控制器，所以这里只做路径和启动，
真正的实现在 scripts/bbr/bbr_controller.py。
"""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.bbr.bbr_controller import main

if __name__ == "__main__":
    sys.exit(main())
