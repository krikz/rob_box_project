"""Тесты пакета rob_box_sim без ROS: модули импортируются прямо из src/.

Стенд слоя карты (#4369) считает по тем же порогам и форматам, что робот, — рядом нужны и эти пакеты.
"""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
for package in ("rob_box_nav_common", "rob_box_perception", "rob_box_sim"):
    sys.path.insert(0, str(REPO_ROOT / "src" / package))
