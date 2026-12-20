#!/usr/bin/env python3
"""Camera/LiDAR drone example for Isaac Sim 6.x and the updated Pegasus extension.

Based on Marcelo Jacinto's 8_camera_vehicle.py (BSD-3-Clause, 2024).
"""
from pathlib import Path
import sys

if __name__ == '__main__' and not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.isaacsim_app import main

if __name__ == '__main__':
    main()
